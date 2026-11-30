use std::cell::UnsafeCell;

use godot::prelude::*;
use hashbrown::HashMap;

use crate::bodies::rapier_collision_object::RapierCollisionObject;
use crate::fluids::rapier_fluid::RapierFluid;
use crate::joints::rapier_joint::RapierJoint;
use crate::rapier_wrapper::prelude::*;
use crate::shapes::rapier_shape::RapierShape;
use crate::spaces::rapier_space::RapierSpace;
pub type PhysicsShapes = HashMap<Rid, RapierShape>;
pub type PhysicsSpaces = HashMap<Rid, RapierSpace>;
pub type PhysicsActiveSpaces = HashMap<WorldHandle, Rid>;
pub type RapierId = u64;
pub type PhysicsIds = HashMap<RapierId, Rid>;
pub type PhysicsCollisionObjects = HashMap<Rid, RapierCollisionObject>;
pub type PhysicsJoints = HashMap<Rid, RapierJoint>;
pub type PhysicsFluids = HashMap<Rid, RapierFluid>;
#[derive(Default)]
pub struct PhysicsData {
    pub shapes: PhysicsShapes,
    pub spaces: PhysicsSpaces,
    pub active_spaces: PhysicsActiveSpaces,
    pub collision_objects: PhysicsCollisionObjects,
    pub joints: PhysicsJoints,
    pub fluids: PhysicsFluids,
    pub physics_engine: PhysicsEngine,
    pub ids: PhysicsIds,
}
struct PhysicsDataCell {
    data: UnsafeCell<Option<PhysicsData>>,
}
unsafe impl Sync for PhysicsDataCell {}
static PHYSICS_SINGLETON: PhysicsDataCell = PhysicsDataCell {
    data: UnsafeCell::new(None),
};
/// All physics state. Main thread only: other threads' shape calls go through rapier_off_thread.rs, and any other call from
/// another thread stops here (godot-rust reports the panic as an error and the call returns its default).
pub fn physics_data() -> &'static mut PhysicsData {
    if !super::rapier_off_thread::on_main_thread() {
        panic!("Rapier physics was called off the main thread. Only creating shapes, setting their data, reading them and freeing \
            are supported there; make other physics server calls (or instantiate physics nodes) on the main thread.");
    }
    unsafe {
        let data_ptr = PHYSICS_SINGLETON.data.get();
        if (*data_ptr).is_none() {
            *data_ptr = Some(PhysicsData {
                shapes: HashMap::default(),
                spaces: HashMap::default(),
                active_spaces: HashMap::default(),
                collision_objects: HashMap::default(),
                joints: HashMap::default(),
                fluids: HashMap::default(),
                physics_engine: PhysicsEngine::default(),
                ids: HashMap::default(),
            });
        }
        (*data_ptr).as_mut().unwrap()
    }
}
pub fn get_id_rid(id: RapierId, physics_ids: &PhysicsIds) -> Rid {
    *physics_ids.get(&id).unwrap_or(&Rid::Invalid)
}
pub fn insert_id_rid(id: RapierId, rid: Rid, physics_ids: &mut PhysicsIds) {
    if id == RapierId::default() {
        godot_error!("RapierId cannot be 0");
    }
    physics_ids.insert(id, rid);
}
pub fn remove_id_rid(id: RapierId, physics_ids: &mut PhysicsIds) {
    physics_ids.remove(&id);
}
