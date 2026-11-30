//! Rapier's equivalent of Godot's PhysicsServerWrapMT command queue.
//!
//! Workers reserve RIDs and enqueue writes without waiting for the main thread. A waiting getter
//! would hold the GDExtension server's borrow and could deadlock a main thread joining a worker.
//! Shape getters use plain data in a mirror so resource loaders can read their own writes.
use std::cell::{Cell, RefCell};
use std::collections::VecDeque;
use std::ops::Deref;
use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

#[cfg(feature = "dim2")]
use godot::classes::physics_server_2d::ShapeType;
#[cfg(feature = "dim3")]
use godot::classes::physics_server_3d::ShapeType;
use godot::prelude::*;
use hashbrown::HashMap;

use super::rapier_physics_server_impl::{RapierPhysicsServerImpl, create_shape_now};

thread_local! {
    /// 0 = not known yet, 1 = another thread, 2 = the main thread.
    static ON_MAIN: Cell<u8> = const { Cell::new(0) };
    static CALL_DEPTH: Cell<usize> = const { Cell::new(0) };
    static REPLAYING: Cell<bool> = const { Cell::new(false) };
    static FLUSHING_SPACES: RefCell<Vec<Rid>> = const { RefCell::new(Vec::new()) };
    static RELEASES: RefCell<Releases> = const { RefCell::new(Releases {
        values: Vec::new(), scheduled: false, closing: false,
    }) };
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

/// A new internal id for a physics object.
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
    pending_data_writes: usize,
}

type Command = Box<dyn FnOnce(&mut RapierPhysicsServerImpl) + Send>;

#[derive(Default)]
struct OffThread {
    commands: VecDeque<Command>,
    mirror: HashMap<Rid, Mirror>,
    closed: bool,
}

static STATE: Mutex<Option<OffThread>> = Mutex::new(None);
static HAS_COMMANDS: AtomicBool = AtomicBool::new(false);

fn with_state<R>(f: impl FnOnce(&mut OffThread) -> R) -> R {
    let mut state = STATE
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner());
    f(state.get_or_insert_with(OffThread::default))
}

impl OffThread {
    fn push(&mut self, command: Command) {
        self.commands.push_back(command);
        HAS_COMMANDS.store(true, Ordering::Release);
    }
}

/// Holds a Godot value whose last reference may run a script destructor. The physics
/// implementation must release it after Godot gives up its borrow of the server.
#[derive(Debug)]
pub(crate) struct DeferredGodot<T: 'static> {
    value: Option<T>,
    defer: bool,
}

impl<T> DeferredGodot<T> {
    pub(crate) fn new(value: T) -> Self {
        Self {
            value: Some(value),
            defer: true,
        }
    }
}

impl DeferredGodot<Variant> {
    pub(crate) fn variant(value: Variant) -> Self {
        let defer = matches!(
            value.get_type(),
            VariantType::OBJECT
                | VariantType::CALLABLE
                | VariantType::ARRAY
                | VariantType::DICTIONARY
        );
        Self {
            value: Some(value),
            defer,
        }
    }
}

impl<T> Deref for DeferredGodot<T> {
    type Target = T;

    fn deref(&self) -> &T {
        self.value.as_ref().unwrap()
    }
}

impl<T> Drop for DeferredGodot<T> {
    fn drop(&mut self) {
        // A rejected off-thread call still owns its argument on the caller's thread.
        if self.defer && on_main_thread() {
            let value = self.value.take().unwrap();
            defer_release(move || drop(value));
        }
    }
}

struct Releases {
    values: Vec<Box<dyn FnOnce()>>,
    scheduled: bool,
    closing: bool,
}

pub(crate) fn defer_release(release: impl FnOnce() + 'static) {
    RELEASES.with_borrow_mut(|releases| releases.values.push(Box::new(release)));
    schedule_releases();
}

fn schedule_releases() {
    if CALL_DEPTH.get() != 0 {
        return;
    }
    let schedule = RELEASES.with_borrow_mut(|releases| {
        if releases.values.is_empty() || releases.scheduled || releases.closing {
            return false;
        }
        releases.scheduled = true;
        true
    });
    if schedule {
        if let Some(mut server) = super::try_rapier_physics_server() {
            // The queued call only carries the instance ID. If finish releases its values
            // and Godot deletes the server, the message queue skips the missing target.
            server.call_deferred("_release_deferred_physics_values", &[]);
        } else {
            // With another engine selected there is no Rapier server borrow to wait for.
            release_pending();
        }
    }
}

pub(super) fn release_deferred() {
    if !on_main_thread() {
        return;
    }
    if CALL_DEPTH.get() == 0 {
        release_pending();
    } else {
        // ResourceLoader can pump the message queue from a physics callback. This
        // consumes the wakeup. The outermost call schedules it again when it exits.
        RELEASES.with_borrow_mut(|releases| releases.scheduled = false);
    }
}

pub(crate) struct ServerCall;
impl Drop for ServerCall {
    fn drop(&mut self) {
        CALL_DEPTH.set(CALL_DEPTH.get() - 1);
        schedule_releases();
    }
}

pub(crate) fn enter_call() -> Option<ServerCall> {
    if on_main_thread() {
        CALL_DEPTH.set(CALL_DEPTH.get() + 1);
        Some(ServerCall)
    } else {
        None
    }
}

pub(super) fn begin_server_call(server: &RefCell<RapierPhysicsServerImpl>) -> Option<ServerCall> {
    let call = enter_call();
    drain(server);
    call
}

pub(super) fn release_pending() {
    loop {
        let values = RELEASES.with_borrow_mut(|releases| {
            if releases.values.is_empty() {
                releases.scheduled = false;
            }
            std::mem::take(&mut releases.values)
        });
        if values.is_empty() {
            return;
        }
        // Destructors may call back into the server and add values to the release list.
        for release in values {
            release();
        }
    }
}

pub(super) fn release_owned_values() {
    use crate::bodies::rapier_collision_object::IRapierCollisionObject;

    let data = super::rapier_physics_singleton::physics_data();
    for object in data.collision_objects.values_mut() {
        if let Some(body) = object.get_mut_body() {
            body.release_callbacks();
            body.release_direct_state();
        } else if let Some(area) = object.get_mut_area() {
            area.monitor_callback = None;
            area.area_monitor_callback = None;
        }
    }
    for space in data.spaces.values_mut() {
        space.release_direct_state();
    }
    for fluid in data.fluids.values_mut() {
        fluid.release_effects();
    }
}

pub(super) fn close_releases() {
    RELEASES.with_borrow_mut(|releases| releases.closing = true);
}

pub(crate) fn releases_closing() -> bool {
    RELEASES.with_borrow(|releases| releases.closing)
}

/// Only owned Godot arguments to queued calls use this. With experimental-threads, the
/// bindings accept the arguments on the calling thread and Godot's reference counts are atomic.
/// As with Godot's own server queue, the caller must supply payloads valid for use and destruction
/// on the server thread. For Rust callbacks that means Callable::from_sync_fn (or RustCallable).
/// We only move the handle in transit and unwrap or drop it on the main thread.
pub(super) struct SendBox<T: 'static>(Option<T>);

// SAFETY: callers pass owned Godot arguments allowed across the server boundary described above.
// The private field is only used or destroyed once the handle reaches the main thread.
unsafe impl<T> Send for SendBox<T> {}

impl<T> SendBox<T> {
    /// SAFETY: The Godot handle and the value behind it must be valid to use and drop on
    /// the server thread. In particular, a callable must allow main-thread invocation.
    pub(super) unsafe fn new(value: T) -> Self {
        Self(Some(value))
    }

    pub(super) fn into_inner(mut self) -> T {
        assert!(on_main_thread());
        self.0.take().unwrap()
    }
}

impl<T> Drop for SendBox<T> {
    fn drop(&mut self) {
        if let Some(value) = self.0.take() {
            if !on_main_thread() {
                // A wrong-thread drop would run T's destructor during unwinding.
                std::mem::forget(value);
                panic!("A queued physics argument was dropped off the main thread");
            }
            defer_release(move || drop(value));
        }
    }
}

pub(super) fn enqueue(make: impl FnOnce() -> Command) {
    // If shutdown has started, drop the original arguments outside the lock, on the caller.
    let mut make = Some(make);
    with_state(|state| {
        if !state.closed {
            state.push(make.take().unwrap()());
        }
    });
}

pub(super) fn create(
    server: &RefCell<RapierPhysicsServerImpl>,
    shape: Option<ShapeKind>,
    create_with_rid: impl FnOnce(&mut RapierPhysicsServerImpl, Rid) + Send + 'static,
) -> Rid {
    let _call = begin_server_call(server);
    if on_main_thread() && releases_closing() {
        return Rid::Invalid;
    }
    let rid = godot::global::rid_from_int64(godot::global::rid_allocate_id());
    let mirror = shape.map(|kind| Mirror {
        shape_type: kind.shape_type(),
        data: None,
        pending_data_writes: 0,
    });
    if on_main_thread() {
        create_with_rid(&mut server.borrow_mut(), rid);
        if let Some(mirror) = mirror {
            with_state(|state| state.mirror.insert(rid, mirror));
        }
        return rid;
    }
    with_state(|state| {
        if state.closed {
            return Rid::Invalid;
        }
        if let Some(mirror) = mirror {
            state.mirror.insert(rid, mirror);
        }
        state.push(Box::new(move |server| create_with_rid(server, rid)));
        rid
    })
}

pub(super) fn create_shape(server: &RefCell<RapierPhysicsServerImpl>, kind: ShapeKind) -> Rid {
    create(server, Some(kind), move |_, rid| {
        create_shape_now(rid, kind)
    })
}

pub(super) fn queue_shape_data(rid: Rid, data: &Variant) {
    let Some(data) = PlainData::from_variant(data) else {
        godot_error!("shape_set_data: off the main thread, shape data must contain plain values");
        return;
    };
    with_state(|state| {
        if state.closed {
            return;
        }
        let mirrored = if let Some(mirror) = state.mirror.get_mut(&rid) {
            mirror.data = Some(data.clone());
            mirror.pending_data_writes += 1;
            true
        } else {
            false
        };
        state.push(Box::new(move |server| {
            if mirrored {
                with_state(|state| {
                    if let Some(mirror) = state.mirror.get_mut(&rid) {
                        mirror.pending_data_writes -= 1;
                    }
                });
            }
            server.shape_set_data_now(rid, &data.to_variant());
        }));
    });
}

pub(super) fn mirror_set_data(rid: Rid, data: &Variant) {
    let plain = PlainData::from_variant(data);
    with_state(|state| {
        // A worker can enqueue after the main call drains. Its data will replay after
        // this write, so leave the most recent pending data visible to worker readers.
        if let Some(mirror) = state.mirror.get_mut(&rid)
            && mirror.pending_data_writes == 0
        {
            mirror.data = plain;
        }
    });
}

pub(super) fn mirrored_type(rid: Rid) -> ShapeType {
    with_state(|state| state.mirror.get(&rid).map(|mirror| mirror.shape_type))
        .unwrap_or(ShapeType::CUSTOM)
}

pub(super) fn mirrored_data(rid: Rid) -> Variant {
    let plain = with_state(|state| {
        state
            .mirror
            .get(&rid)
            .and_then(|mirror| mirror.data.clone())
    });
    plain.map_or_else(Variant::nil, |data| data.to_variant())
}

pub(super) fn mirror_freed(rid: Rid) {
    with_state(|state| state.mirror.remove(&rid));
}

pub(super) fn nothing_pending() -> bool {
    !HAS_COMMANDS.load(Ordering::Acquire)
}

struct Replay;
impl Drop for Replay {
    fn drop(&mut self) {
        REPLAYING.set(false);
    }
}

pub(crate) struct Flush;
impl Flush {
    pub(crate) fn begin(space: Rid) -> Option<Self> {
        FLUSHING_SPACES.with_borrow_mut(|spaces| {
            if spaces.contains(&space) {
                return None;
            }
            spaces.push(space);
            Some(Self)
        })
    }
}
impl Drop for Flush {
    fn drop(&mut self) {
        FLUSHING_SPACES.with_borrow_mut(|spaces| spaces.pop());
    }
}

pub(crate) fn flushing_callbacks() -> bool {
    FLUSHING_SPACES.with_borrow(|spaces| !spaces.is_empty())
}

fn can_drain() -> bool {
    on_main_thread() && !REPLAYING.get() && !nothing_pending()
}

pub(super) fn drain(server: &RefCell<RapierPhysicsServerImpl>) {
    if can_drain() {
        REPLAYING.set(true);
        let _replay = Replay;
        let mut server = server.borrow_mut();
        while let Some(command) = with_state(|state| {
            let command = state.commands.pop_front();
            HAS_COMMANDS.store(!state.commands.is_empty(), Ordering::Release);
            command
        }) {
            command(&mut server);
        }
    }
}

pub(crate) fn drain_singleton() {
    if can_drain()
        && let Some(server) = super::try_rapier_physics_server()
    {
        drain(&server.bind().implementation);
    }
}

pub(super) fn open_queue() {
    with_state(|state| state.closed = false);
    RELEASES.with_borrow_mut(|releases| releases.closing = false);
}

pub(super) fn close_queue() {
    with_state(|state| state.closed = true);
}

pub(crate) fn require_main(call: &str) -> bool {
    if !on_main_thread() {
        godot_error!("{call}: Rapier physics was called off the main thread");
        return false;
    }
    true
}

macro_rules! server_set {
    ($this:ident,  $method:ident($($arg:ident),* $(,)?) $(; $($transfer:ident),+)?) => {{
        let implementation = &$this.implementation;
        let _call = $crate::servers::rapier_off_thread::begin_server_call(implementation);
        if !$crate::servers::rapier_off_thread::on_main_thread() {
            $crate::servers::rapier_off_thread::enqueue(move || {
                $(
                    // Godot's server API requires arguments usable on the server thread.
                    $(let $transfer = unsafe { $crate::servers::rapier_off_thread::SendBox::new($transfer) };)+
                )?
                Box::new(move |server| {
                    $( $(let $transfer = $transfer.into_inner();)+ )?
                    server.$method($($arg),*);
                })
            });
        } else {
            implementation.borrow_mut().$method($($arg),*);
        }
    }};
}
pub(super) use server_set;

// Used by main-thread-only static extensions and direct state virtuals.
macro_rules! main_thread_call {
    ($call:ident $(; $fallback:expr)?) => {
        if !$crate::servers::rapier_off_thread::require_main(stringify!($call)) {
            return $crate::servers::rapier_off_thread::main_thread_call!(@default $($fallback)?);
        }
        let _call = $crate::servers::rapier_off_thread::enter_call();
        $crate::servers::rapier_off_thread::drain_singleton();
    };
    (@default $fallback:expr) => { $fallback };
    (@default) => { Default::default() };
}
pub(crate) use main_thread_call;

macro_rules! server_read {
    ($this:ident, $call:ident $(, $default:expr)?) => {
        if !$crate::servers::rapier_off_thread::require_main(stringify!($call)) {
            return server_read!(@default $($default)?);
        }
        let _call = $crate::servers::rapier_off_thread::begin_server_call(&$this.implementation);
    };
    (@default $default:expr) => { $default };
    (@default) => { Default::default() };
}
pub(super) use server_read;
