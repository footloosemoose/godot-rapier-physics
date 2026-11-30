use crate::servers::rapier_off_thread::main_thread_call;
use godot::classes::*;
use godot::prelude::*;

use super::rapier_collision_object::IRapierCollisionObject;
use super::rapier_direct_body_state_impl::RapierDirectBodyStateImpl;
use crate::servers::rapier_physics_singleton::physics_data;
use crate::spaces::RapierDirectSpaceState;
use crate::spaces::rapier_space::RapierSpace;
use crate::types::*;
#[derive(GodotClass)]
#[class(base=PhysicsDirectBodyState3DExtension,tool)]
/// The direct body state singleton implemented for Rapier Physics.
/// For methods exposed see [PhysicsDirectBodyState3D].
pub struct RapierDirectBodyState3D {
    implementation: RapierDirectBodyStateImpl,
    base: Base<PhysicsDirectBodyState3DExtension>,
}
impl RapierDirectBodyState3D {
    pub fn set_body(&mut self, body: Rid) {
        self.implementation.set_body(body);
    }

    fn get_space_state_impl(&mut self) -> Gd<PhysicsDirectSpaceState3D> {
        let physics_data = physics_data();
        if let Some(body) = physics_data
            .collision_objects
            .get(self.implementation.get_body())
            && let Some(space) = physics_data
                .spaces
                .get(&body.get_base().get_space(&physics_data.ids))
            && let Some(state) = space.get_direct_state().clone()
        {
            return state;
        }
        // Error case, should never happen
        godot_error!(
            "RapierDirectBodyState3D: could not get space state for body {:?}",
            self.implementation.get_body()
        );
        RapierDirectSpaceState::new_alloc().upcast()
    }
}
#[godot_api]
impl IPhysicsDirectBodyState3DExtension for RapierDirectBodyState3D {
    fn init(base: Base<PhysicsDirectBodyState3DExtension>) -> Self {
        Self {
            implementation: RapierDirectBodyStateImpl::default(),
            base,
        }
    }

    fn get_total_gravity(&self) -> Vector {
        main_thread_call!(get_total_gravity);
        self.implementation.get_total_gravity()
    }

    fn get_total_linear_damp(&self) -> f32 {
        main_thread_call!(get_total_linear_damp);
        self.implementation.get_total_linear_damp()
    }

    fn get_total_angular_damp(&self) -> f32 {
        main_thread_call!(get_total_angular_damp);
        self.implementation.get_total_angular_damp()
    }

    fn get_center_of_mass(&self) -> Vector {
        main_thread_call!(get_center_of_mass);
        self.implementation.get_center_of_mass()
    }

    fn get_center_of_mass_local(&self) -> Vector {
        main_thread_call!(get_center_of_mass_local);
        self.implementation.get_center_of_mass_local()
    }

    fn get_inverse_mass(&self) -> f32 {
        main_thread_call!(get_inverse_mass);
        self.implementation.get_inverse_mass()
    }

    fn get_inverse_inertia(&self) -> Angle {
        main_thread_call!(get_inverse_inertia);
        self.implementation.get_inverse_inertia()
    }

    fn get_inverse_inertia_tensor(&self) -> Basis {
        main_thread_call!(get_inverse_inertia_tensor);
        self.implementation.get_inverse_inertia_tensor()
    }

    fn get_principal_inertia_axes(&self) -> Basis {
        main_thread_call!(get_principal_inertia_axes);
        self.implementation.get_principal_inertia_axes()
    }

    fn set_linear_velocity(&mut self, velocity: Vector) {
        main_thread_call!(set_linear_velocity);
        self.implementation.set_linear_velocity(velocity)
    }

    fn get_linear_velocity(&self) -> Vector {
        main_thread_call!(get_linear_velocity);
        self.implementation.get_linear_velocity()
    }

    fn set_angular_velocity(&mut self, velocity: Angle) {
        main_thread_call!(set_angular_velocity);
        self.implementation.set_angular_velocity(velocity)
    }

    fn get_angular_velocity(&self) -> Angle {
        main_thread_call!(get_angular_velocity);
        self.implementation.get_angular_velocity()
    }

    fn set_transform(&mut self, transform: Transform) {
        main_thread_call!(set_transform);
        self.implementation.set_transform(transform)
    }

    fn get_transform(&self) -> Transform {
        main_thread_call!(get_transform);
        self.implementation.get_transform()
    }

    fn get_velocity_at_local_position(&self, local_position: Vector) -> Vector {
        main_thread_call!(get_velocity_at_local_position);
        self.implementation
            .get_velocity_at_local_position(local_position)
    }

    fn apply_central_impulse(&mut self, impulse: Vector) {
        main_thread_call!(apply_central_impulse);
        self.implementation.apply_central_impulse(impulse)
    }

    fn apply_impulse(&mut self, impulse: Vector, position: Vector) {
        main_thread_call!(apply_impulse);
        self.implementation.apply_impulse(impulse, position)
    }

    fn apply_torque_impulse(&mut self, impulse: Angle) {
        main_thread_call!(apply_torque_impulse);
        self.implementation.apply_torque_impulse(impulse)
    }

    fn apply_central_force(&mut self, force: Vector) {
        main_thread_call!(apply_central_force);
        self.implementation.apply_central_force(force)
    }

    fn apply_force(&mut self, force: Vector, position: Vector) {
        main_thread_call!(apply_force);
        self.implementation.apply_force(force, position)
    }

    fn apply_torque(&mut self, torque: Angle) {
        main_thread_call!(apply_torque);
        self.implementation.apply_torque(torque)
    }

    fn add_constant_central_force(&mut self, force: Vector) {
        main_thread_call!(add_constant_central_force);
        self.implementation.add_constant_central_force(force)
    }

    fn add_constant_force(&mut self, force: Vector, position: Vector) {
        main_thread_call!(add_constant_force);
        self.implementation.add_constant_force(force, position)
    }

    fn add_constant_torque(&mut self, torque: Angle) {
        main_thread_call!(add_constant_torque);
        self.implementation.add_constant_torque(torque)
    }

    fn set_constant_force(&mut self, force: Vector) {
        main_thread_call!(set_constant_force);
        self.implementation.set_constant_force(force)
    }

    fn get_constant_force(&self) -> Vector {
        main_thread_call!(get_constant_force);
        self.implementation.get_constant_force()
    }

    fn set_constant_torque(&mut self, torque: Angle) {
        main_thread_call!(set_constant_torque);
        self.implementation.set_constant_torque(torque)
    }

    fn get_constant_torque(&self) -> Angle {
        main_thread_call!(get_constant_torque);
        self.implementation.get_constant_torque()
    }

    fn set_sleep_state(&mut self, enabled: bool) {
        main_thread_call!(set_sleep_state);
        self.implementation.set_sleep_state(enabled)
    }

    fn is_sleeping(&self) -> bool {
        main_thread_call!(is_sleeping);
        self.implementation.is_sleeping()
    }

    fn get_contact_count(&self) -> i32 {
        main_thread_call!(get_contact_count);
        self.implementation.get_contact_count()
    }

    fn get_contact_local_position(&self, contact_idx: i32) -> Vector {
        main_thread_call!(get_contact_local_position);
        self.implementation.get_contact_local_position(contact_idx)
    }

    fn get_contact_local_normal(&self, contact_idx: i32) -> Vector {
        main_thread_call!(get_contact_local_normal);
        self.implementation.get_contact_local_normal(contact_idx)
    }

    fn get_contact_local_shape(&self, contact_idx: i32) -> i32 {
        main_thread_call!(get_contact_local_shape);
        self.implementation.get_contact_local_shape(contact_idx)
    }

    fn get_contact_local_velocity_at_position(&self, contact_idx: i32) -> Vector {
        main_thread_call!(get_contact_local_velocity_at_position);
        self.implementation
            .get_contact_local_velocity_at_position(contact_idx)
    }

    fn get_contact_collider(&self, contact_idx: i32) -> Rid {
        main_thread_call!(get_contact_collider; Rid::Invalid);
        self.implementation.get_contact_collider(contact_idx)
    }

    fn get_contact_collider_position(&self, contact_idx: i32) -> Vector {
        main_thread_call!(get_contact_collider_position);
        self.implementation
            .get_contact_collider_position(contact_idx)
    }

    fn get_contact_collider_id(&self, contact_idx: i32) -> u64 {
        main_thread_call!(get_contact_collider_id);
        self.implementation.get_contact_collider_id(contact_idx)
    }

    fn get_contact_collider_object(&self, contact_idx: i32) -> Option<Gd<Object>> {
        main_thread_call!(get_contact_collider_object);
        self.implementation.get_contact_collider_object(contact_idx)
    }

    fn get_contact_collider_shape(&self, contact_idx: i32) -> i32 {
        main_thread_call!(get_contact_collider_shape);
        self.implementation.get_contact_collider_shape(contact_idx)
    }

    fn get_contact_collider_velocity_at_position(&self, contact_idx: i32) -> Vector {
        main_thread_call!(get_contact_collider_velocity_at_position);
        self.implementation
            .get_contact_collider_velocity_at_position(contact_idx)
    }

    fn get_contact_impulse(&self, contact_idx: i32) -> Vector {
        main_thread_call!(get_contact_impulse);
        self.implementation.get_contact_impulse(contact_idx)
    }

    fn get_step(&self) -> f32 {
        main_thread_call!(get_step);
        RapierSpace::get_last_step()
    }

    fn integrate_forces(&mut self) {
        main_thread_call!(integrate_forces);
        self.implementation.integrate_forces();
    }

    #[cfg(any(feature = "api-4-4", feature = "api-4-5"))]
    fn get_space_state(&mut self) -> Option<Gd<PhysicsDirectSpaceState3D>> {
        main_thread_call!(get_space_state);
        Some(self.get_space_state_impl())
    }

    #[cfg(not(any(feature = "api-4-4", feature = "api-4-5")))]
    fn get_space_state(&mut self) -> Gd<PhysicsDirectSpaceState3D> {
        assert!(
            crate::servers::rapier_off_thread::on_main_thread(),
            "get_space_state: Rapier physics was called off the main thread"
        );
        let _call = crate::servers::rapier_off_thread::enter_call();
        crate::servers::rapier_off_thread::drain_singleton();
        self.get_space_state_impl()
    }

    #[cfg(not(feature = "api-4-4"))]
    fn set_collision_layer(&mut self, layer: u32) {
        main_thread_call!(set_collision_layer);
        self.implementation.set_collision_layer(layer);
    }

    #[cfg(not(feature = "api-4-4"))]
    fn get_collision_layer(&self) -> u32 {
        main_thread_call!(get_collision_layer);
        self.implementation.get_collision_layer()
    }

    #[cfg(not(feature = "api-4-4"))]
    fn set_collision_mask(&mut self, mask: u32) {
        main_thread_call!(set_collision_mask);
        self.implementation.set_collision_mask(mask);
    }

    #[cfg(not(feature = "api-4-4"))]
    fn get_collision_mask(&self) -> u32 {
        main_thread_call!(get_collision_mask);
        self.implementation.get_collision_mask()
    }
}
