//! Physics server calls Godot makes from other threads.
//!
//! Godot creates, configures and frees shapes on whichever thread loads a resource: `ResourceLoader.load_threaded_request`,
//! the editor's script-docs rebuild (it compiles every script on a loader thread, resolving preloads) and any `Thread`. A
//! Shape2D/Shape3D constructor calls `*_shape_create` and `shape_set_data`, its setters call `shape_set_data` and its
//! destructor `free_rid` (scene/resources/2d/*shape_2d.cpp, 3d/*shape_3d.cpp).
//!
//! All physics state lives in `physics_data()`, which only the main thread may touch. So on another thread those calls never
//! reach it: a shape's RID is allocated at once (an atomic counter in Godot), and its creation and data are queued here, to be
//! applied by the main thread before anything there can look the shape up ([`apply_pending_shapes`]). Frees are queued too
//! and applied at the next step (as upstream's #660 does), since a free can drop state an outer call is still using. Reads
//! of a shape's type or data on another thread answer from a mirror kept here for every shape, never from `physics_data()`.
//! Any other call that reaches `physics_data()` from another thread fails there with a clear error.
//!
//! Data another thread sets on a shape a body or area already uses waits for the next step (see
//! [`apply_pending_shapes`]); until then the main thread still reads the old data, other threads the new.
//!
//! Shape data crosses threads as [`PlainData`] (numbers, vectors and packed arrays copied into Rust values), never as a
//! `Variant`, which godot-rust doesn't let cross threads.

use std::cell::Cell;
use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

#[cfg(feature = "dim2")]
use godot::classes::physics_server_2d::ShapeType;
#[cfg(feature = "dim3")]
use godot::classes::physics_server_3d::ShapeType;
use godot::prelude::*;
use hashbrown::HashMap;

thread_local! {
    /// 0 = not known yet, 1 = another thread, 2 = the main thread.
    static ON_MAIN: Cell<u8> = const { Cell::new(0) };
}

/// Whether this is Godot's main thread (cached per thread: `physics_data()` asks on every call).
pub fn on_main_thread() -> bool {
    ON_MAIN.with(|on_main| {
        if on_main.get() == 0 {
            on_main.set(if godot::init::is_main_thread() { 2 } else { 1 });
        }
        on_main.get() == 2
    })
}

static NEXT_ID: AtomicU64 = AtomicU64::new(0);

/// A new id for a physics object (the counter `RapierPhysicsServerImpl` kept, here so the queue can be applied without it).
pub fn next_id() -> u64 {
    NEXT_ID.fetch_add(1, Ordering::Relaxed) + 1
}

/// The last id handed out (`get_global_id`).
pub fn current_id() -> u64 {
    NEXT_ID.load(Ordering::Relaxed)
}

/// Sets the id counter (`set_global_id`, and its resets to 0).
pub fn set_current_id(id: u64) {
    NEXT_ID.store(id, Ordering::Relaxed);
}

/// The kinds of shape `RapierPhysicsServerImpl` can create.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ShapeKind {
    WorldBoundary,
    SeparationRay,
    #[cfg(feature = "dim2")]
    Segment,
    Circle,
    Rectangle,
    Capsule,
    #[cfg(feature = "dim3")]
    Cylinder,
    ConvexPolygon,
    ConcavePolygon,
    #[cfg(feature = "dim3")]
    HeightMap,
}

impl ShapeKind {
    pub fn shape_type(self) -> ShapeType {
        match self {
            ShapeKind::WorldBoundary => ShapeType::WORLD_BOUNDARY,
            ShapeKind::SeparationRay => ShapeType::SEPARATION_RAY,
            #[cfg(feature = "dim2")]
            ShapeKind::Segment => ShapeType::SEGMENT,
            #[cfg(feature = "dim2")]
            ShapeKind::Circle => ShapeType::CIRCLE,
            #[cfg(feature = "dim3")]
            ShapeKind::Circle => ShapeType::SPHERE,
            #[cfg(feature = "dim2")]
            ShapeKind::Rectangle => ShapeType::RECTANGLE,
            #[cfg(feature = "dim3")]
            ShapeKind::Rectangle => ShapeType::BOX,
            ShapeKind::Capsule => ShapeType::CAPSULE,
            #[cfg(feature = "dim3")]
            ShapeKind::Cylinder => ShapeType::CYLINDER,
            ShapeKind::ConvexPolygon => ShapeType::CONVEX_POLYGON,
            ShapeKind::ConcavePolygon => ShapeType::CONCAVE_POLYGON,
            #[cfg(feature = "dim3")]
            ShapeKind::HeightMap => ShapeType::HEIGHTMAP,
        }
    }
}

/// Shape data as plain Rust values: every type Godot's shapes pass to `shape_set_data`, and the containers they use.
#[derive(Clone, Debug, PartialEq)]
pub enum PlainData {
    Nil,
    Bool(bool),
    Int(i64),
    Float(f64),
    Vector2(Vector2),
    Vector3(Vector3),
    Rect2(Rect2),
    Plane(Plane),
    Vector2s(Vec<Vector2>),
    Vector3s(Vec<Vector3>),
    Floats32(Vec<f32>),
    Floats64(Vec<f64>),
    Array(Vec<PlainData>),
    Dictionary(Vec<(PlainData, PlainData)>),
    String(String),
}

impl PlainData {
    /// The value's plain copy, or None for a type shape data never holds (an Object, a Callable...).
    pub fn from_variant(value: &Variant) -> Option<Self> {
        Some(match value.get_type() {
            VariantType::NIL => PlainData::Nil,
            VariantType::BOOL => PlainData::Bool(value.try_to().ok()?),
            VariantType::INT => PlainData::Int(value.try_to().ok()?),
            VariantType::FLOAT => PlainData::Float(value.try_to().ok()?),
            VariantType::VECTOR2 => PlainData::Vector2(value.try_to().ok()?),
            VariantType::VECTOR3 => PlainData::Vector3(value.try_to().ok()?),
            VariantType::RECT2 => PlainData::Rect2(value.try_to().ok()?),
            VariantType::PLANE => PlainData::Plane(value.try_to().ok()?),
            VariantType::PACKED_VECTOR2_ARRAY => {
                PlainData::Vector2s(value.try_to::<PackedVector2Array>().ok()?.to_vec())
            }
            VariantType::PACKED_VECTOR3_ARRAY => {
                PlainData::Vector3s(value.try_to::<PackedVector3Array>().ok()?.to_vec())
            }
            VariantType::PACKED_FLOAT32_ARRAY => {
                PlainData::Floats32(value.try_to::<PackedFloat32Array>().ok()?.to_vec())
            }
            VariantType::PACKED_FLOAT64_ARRAY => {
                PlainData::Floats64(value.try_to::<PackedFloat64Array>().ok()?.to_vec())
            }
            VariantType::STRING | VariantType::STRING_NAME => PlainData::String(value.to_string()),
            VariantType::ARRAY => {
                let array: VarArray = value.try_to().ok()?;
                let mut items = Vec::with_capacity(array.len());
                for item in array.iter_shared() {
                    items.push(Self::from_variant(&item)?);
                }
                PlainData::Array(items)
            }
            VariantType::DICTIONARY => {
                let dictionary: VarDictionary = value.try_to().ok()?;
                let mut entries = Vec::with_capacity(dictionary.len());
                for (key, item) in dictionary.iter_shared() {
                    entries.push((Self::from_variant(&key)?, Self::from_variant(&item)?));
                }
                PlainData::Dictionary(entries)
            }
            _ => return None,
        })
    }

    pub fn to_variant(&self) -> Variant {
        match self {
            PlainData::Nil => Variant::nil(),
            PlainData::Bool(value) => value.to_variant(),
            PlainData::Int(value) => value.to_variant(),
            PlainData::Float(value) => value.to_variant(),
            PlainData::Vector2(value) => value.to_variant(),
            PlainData::Vector3(value) => value.to_variant(),
            PlainData::Rect2(value) => value.to_variant(),
            PlainData::Plane(value) => value.to_variant(),
            PlainData::Vector2s(values) => PackedVector2Array::from(values.as_slice()).to_variant(),
            PlainData::Vector3s(values) => PackedVector3Array::from(values.as_slice()).to_variant(),
            PlainData::Floats32(values) => PackedFloat32Array::from(values.as_slice()).to_variant(),
            PlainData::Floats64(values) => PackedFloat64Array::from(values.as_slice()).to_variant(),
            PlainData::String(value) => GString::from(value.as_str()).to_variant(),
            PlainData::Array(items) => {
                let mut array = VarArray::new();
                for item in items {
                    array.push(&item.to_variant());
                }
                array.to_variant()
            }
            PlainData::Dictionary(entries) => {
                let mut dictionary = VarDictionary::new();
                for (key, item) in entries {
                    dictionary.set(&key.to_variant(), &item.to_variant());
                }
                dictionary.to_variant()
            }
        }
    }
}

/// A shape as the other threads see it.
struct Mirror {
    shape_type: ShapeType,
    data: Option<PlainData>,
}

enum Pending {
    Create(Rid, ShapeKind),
    SetData(Rid, PlainData),
}

#[derive(Default)]
struct OffThread {
    shapes: Vec<Pending>,
    frees: Vec<Rid>,
    mirror: HashMap<Rid, Mirror>,
}

static STATE: Mutex<Option<OffThread>> = Mutex::new(None);
/// True while `shapes` holds work, so the main thread's check is one load.
static SHAPES_PENDING: AtomicBool = AtomicBool::new(false);

fn with_state<R>(f: impl FnOnce(&mut OffThread) -> R) -> R {
    // A panic while the lock was held leaves plain data behind: keep using it.
    let mut state = STATE.lock().unwrap_or_else(|poisoned| poisoned.into_inner());
    f(state.get_or_insert_with(OffThread::default))
}

/// On another thread: queue a shape's creation (its RID is already allocated).
pub fn queue_create(rid: Rid, kind: ShapeKind) {
    with_state(|state| {
        state.shapes.push(Pending::Create(rid, kind));
        state.mirror.insert(
            rid,
            Mirror {
                shape_type: kind.shape_type(),
                data: None,
            },
        );
        SHAPES_PENDING.store(true, Ordering::Release);
    });
}

/// On another thread: queue new data for a shape. False if the data holds a type shapes never use (nothing is queued).
pub fn queue_set_data(rid: Rid, data: &Variant) -> bool {
    let Some(plain) = PlainData::from_variant(data) else {
        return false;
    };
    with_state(|state| {
        if let Some(mirror) = state.mirror.get_mut(&rid) {
            mirror.data = Some(plain.clone());
        }
        state.shapes.push(Pending::SetData(rid, plain));
        SHAPES_PENDING.store(true, Ordering::Release);
    });
    true
}

/// On another thread: queue a free for the next step.
pub fn queue_free(rid: Rid) {
    with_state(|state| state.frees.push(rid));
}

/// On the main thread: record a shape it created, so other threads can read it.
pub fn mirror_created(rid: Rid, kind: ShapeKind) {
    with_state(|state| {
        state.mirror.insert(
            rid,
            Mirror {
                shape_type: kind.shape_type(),
                data: None,
            },
        );
    });
}

/// On the main thread: record a shape's new data (None if it can't be copied: other threads then read nil). If another
/// thread queued data for it since, that data is applied after this and is what the mirror keeps.
pub fn mirror_set_data(rid: Rid, data: &Variant) {
    let plain = PlainData::from_variant(data);
    with_state(|state| {
        let queued_since = state.shapes.iter().any(|op| matches!(op, Pending::SetData(id, _) if *id == rid));
        if let Some(mirror) = state.mirror.get_mut(&rid)
            && !queued_since
        {
            mirror.data = plain;
        }
    });
}

/// On the main thread: a shape is gone.
pub fn mirror_freed(rid: Rid) {
    with_state(|state| {
        state.mirror.remove(&rid);
    });
}

/// On another thread: a shape's type, as `shape_get_type` answers it (None: not a shape).
pub fn mirrored_type(rid: Rid) -> Option<ShapeType> {
    with_state(|state| state.mirror.get(&rid).map(|mirror| mirror.shape_type))
}

/// On another thread: a shape's data, as `shape_get_data` answers it.
pub fn mirrored_data(rid: Rid) -> Variant {
    // Copied out under the lock; the Variant is built after it is released.
    let data = with_state(|state| state.mirror.get(&rid).and_then(|mirror| mirror.data.clone()));
    data.map_or(Variant::nil(), |data| data.to_variant())
}

/// On the main thread: the queued shape creations and data, in order. `create` makes a shape; `set_data` gives one data.
/// Unless `all`, data for a shape something already uses (`in_use`) stays queued for the step, with any later data for it:
/// applying it tells its owners, which a query from inside a physics callback mustn't do mid-flush. Cheap when nothing is
/// queued; does nothing off the main thread. Call it before any lookup of a shape by RID.
pub fn apply_pending_shapes(
    all: bool,
    mut create: impl FnMut(Rid, ShapeKind),
    mut set_data: impl FnMut(Rid, Variant),
    in_use: impl Fn(Rid) -> bool,
) {
    if !on_main_thread() || !SHAPES_PENDING.load(Ordering::Acquire) {
        return;
    }
    let pending = with_state(|state| {
        // Cleared under the lock that takes the queue, so a push in between isn't lost.
        SHAPES_PENDING.store(false, Ordering::Release);
        std::mem::take(&mut state.shapes)
    });
    let mut kept = Vec::new();
    for op in pending {
        match op {
            Pending::Create(rid, kind) => create(rid, kind),
            Pending::SetData(rid, data) => {
                let held = kept.iter().any(|op| matches!(op, Pending::SetData(id, _) if *id == rid));
                if !all && (held || in_use(rid)) {
                    kept.push(Pending::SetData(rid, data));
                } else {
                    set_data(rid, data.to_variant());
                }
            }
        }
    }
    if !kept.is_empty() {
        with_state(|state| {
            // Ahead of anything queued meanwhile, which came later.
            kept.append(&mut state.shapes);
            state.shapes = kept;
            SHAPES_PENDING.store(true, Ordering::Release);
        });
    }
}

/// On the main thread, at a step: the queued frees.
pub fn take_pending_frees() -> Vec<Rid> {
    with_state(|state| std::mem::take(&mut state.frees))
}

/// Whether nothing is queued (the id counter may only restart from 0 then).
pub fn nothing_pending() -> bool {
    with_state(|state| state.shapes.is_empty() && state.frees.is_empty())
}
