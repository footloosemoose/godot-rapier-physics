use godot::classes::IPhysicsServer3DExtension;
use godot::classes::PhysicsServer3DExtension;
use godot::classes::PhysicsServer3DRenderingServerHandler;
use godot::classes::native::PhysicsServer3DExtensionMotionResult;
use godot::classes::physics_server_3d;
use godot::classes::physics_server_3d::*;
use godot::classes::{self};
use godot::meta::conv::RawPtr;
use godot::prelude::*;
use std::cell::RefCell;

use super::rapier_off_thread::{self as off_thread, ShapeKind, server_read, server_set};
use super::rapier_physics_server_impl::RapierPhysicsServerImpl;
use super::rapier_physics_singleton::physics_data;
use crate::make_rapier_server_godot_impl;
use crate::types::*;
#[derive(GodotClass, Default)]
#[class(base=Object,init,tool)]
/// Used to create the [RapierPhysicsServer3D] singleton. Do not use directly.
pub struct RapierPhysicsServerFactory3D;
#[godot_api]
impl RapierPhysicsServerFactory3D {
    #[func]
    /// Creates a new [RapierPhysicsServer3D] singleton. Do not use directly.
    fn create_server() -> Gd<RapierPhysicsServer3D> {
        RapierPhysicsServer3D::new_alloc()
    }
}
#[derive(GodotClass)]
#[class(base=PhysicsServer3DExtension, tool)]
/// The physics server singleton implemented for Rapier Physics. Adds new methods exposed by rapier.
/// For documentation about the methods implemented from Godot, see [PhysicsServer3D].
pub struct RapierPhysicsServer3D {
    // Godot declares many getters with &self. They drain writes through this cell on the main
    // thread before they borrow the implementation to read it.
    pub(super) implementation: RefCell<RapierPhysicsServerImpl>,
    base: Base<PhysicsServer3DExtension>,
}
#[godot_api]
impl IPhysicsServer3DExtension for RapierPhysicsServer3D {
    fn init(base: Base<PhysicsServer3DExtension>) -> Self {
        Self {
            implementation: RefCell::new(RapierPhysicsServerImpl::default()),
            base,
        }
    }

    fn world_boundary_shape_create(&mut self) -> Rid {
        off_thread::create_shape(&self.implementation, ShapeKind::WorldBoundary)
    }

    fn separation_ray_shape_create(&mut self) -> Rid {
        off_thread::create_shape(&self.implementation, ShapeKind::SeparationRay)
    }

    fn sphere_shape_create(&mut self) -> Rid {
        off_thread::create_shape(&self.implementation, ShapeKind::Circle)
    }

    fn box_shape_create(&mut self) -> Rid {
        off_thread::create_shape(&self.implementation, ShapeKind::Rectangle)
    }

    fn capsule_shape_create(&mut self) -> Rid {
        off_thread::create_shape(&self.implementation, ShapeKind::Capsule)
    }

    fn cylinder_shape_create(&mut self) -> Rid {
        off_thread::create_shape(&self.implementation, ShapeKind::Cylinder)
    }

    fn convex_polygon_shape_create(&mut self) -> Rid {
        off_thread::create_shape(&self.implementation, ShapeKind::ConvexPolygon)
    }

    fn concave_polygon_shape_create(&mut self) -> Rid {
        off_thread::create_shape(&self.implementation, ShapeKind::ConcavePolygon)
    }

    fn heightmap_shape_create(&mut self) -> Rid {
        off_thread::create_shape(&self.implementation, ShapeKind::HeightMap)
    }

    fn custom_shape_create(&mut self) -> Rid {
        off_thread::drain(&self.implementation);
        Rid::Invalid
    }

    fn shape_set_data(&mut self, shape: Rid, data: Variant) {
        off_thread::drain(&self.implementation);
        if off_thread::should_queue(&[shape]) {
            off_thread::queue_shape_data(shape, &data);
        } else {
            off_thread::mirror_set_data(shape, &data);
            self.implementation
                .borrow_mut()
                .shape_set_data_now(shape, data);
        }
    }

    fn shape_set_custom_solver_bias(&mut self, _shape: Rid, _bias: f32) {
        off_thread::drain(&self.implementation);
    }

    fn shape_get_type(&self, shape: Rid) -> ShapeType {
        if !off_thread::on_main_thread() {
            return off_thread::mirrored_type(shape);
        }
        off_thread::drain(&self.implementation);
        if !off_thread::rid_ready("shape_get_type", &[shape]) {
            return ShapeType::CUSTOM;
        }
        self.implementation.borrow().shape_get_type(shape)
    }

    fn shape_set_margin(&mut self, shape: Rid, margin: real) {
        server_set!(self, [shape], shape_set_margin(shape, margin));
    }

    fn shape_get_margin(&self, shape: Rid) -> real {
        if !off_thread::on_main_thread() {
            return 0.0;
        }
        off_thread::drain(&self.implementation);
        if !off_thread::rid_ready("shape_get_margin", &[shape]) {
            return Default::default();
        }
        self.implementation.borrow().shape_get_margin(shape)
    }

    fn shape_get_data(&self, shape: Rid) -> Variant {
        if !off_thread::on_main_thread() {
            return off_thread::mirrored_data(shape);
        }
        off_thread::drain(&self.implementation);
        if !off_thread::rid_ready("shape_get_data", &[shape]) {
            return Default::default();
        }
        self.implementation.borrow().shape_get_data(shape)
    }

    fn shape_get_custom_solver_bias(&self, shape: Rid) -> f32 {
        if !off_thread::on_main_thread() {
            return 0.0;
        }
        off_thread::drain(&self.implementation);
        if !off_thread::rid_ready("shape_get_custom_solver_bias", &[shape]) {
            return Default::default();
        }
        self.implementation
            .borrow()
            .shape_get_custom_solver_bias(shape)
    }

    fn space_create(&mut self) -> Rid {
        off_thread::create(
            &self.implementation,
            None,
            RapierPhysicsServerImpl::space_create_with_rid,
        )
    }

    fn space_set_active(&mut self, space_rid: Rid, active: bool) {
        server_set!(self, [space_rid], space_set_active(space_rid, active));
    }

    fn space_is_active(&self, space: Rid) -> bool {
        server_read!(self, space_is_active, [space]);
        self.implementation.borrow().space_is_active(space)
    }

    fn space_set_param(&mut self, space: Rid, param: SpaceParameter, value: f32) {
        server_set!(self, [space], space_set_param(space, param, value));
    }

    fn space_get_param(&self, space: Rid, param: SpaceParameter) -> f32 {
        server_read!(self, space_get_param, [space]);
        self.implementation.borrow().space_get_param(space, param)
    }

    fn space_get_direct_state(
        &mut self,
        space: Rid,
    ) -> Option<Gd<classes::PhysicsDirectSpaceState3D>> {
        server_read!(self, space_get_direct_state, [space]);
        self.implementation
            .borrow_mut()
            .space_get_direct_state(space)
    }

    fn space_set_debug_contacts(&mut self, space: Rid, max_contacts: i32) {
        server_set!(self, [space], space_set_debug_contacts(space, max_contacts));
    }

    fn space_get_contacts(&self, space: Rid) -> PackedVectorArray {
        server_read!(self, space_get_contacts, [space]);
        self.implementation.borrow().space_get_contacts(space)
    }

    fn space_get_contact_count(&self, space: Rid) -> i32 {
        server_read!(self, space_get_contact_count, [space]);
        self.implementation.borrow().space_get_contact_count(space)
    }

    fn area_create(&mut self) -> Rid {
        off_thread::create(
            &self.implementation,
            None,
            RapierPhysicsServerImpl::area_create_with_rid,
        )
    }

    fn area_set_space(&mut self, area: Rid, space: Rid) {
        server_set!(self, [area, space], area_set_space(area, space));
    }

    fn area_get_space(&self, area: Rid) -> Rid {
        server_read!(self, area_get_space, [area], Rid::Invalid);
        self.implementation.borrow().area_get_space(area)
    }

    fn area_add_shape(&mut self, area: Rid, shape: Rid, transform: Transform, disabled: bool) {
        server_set!(
            self,
            [area, shape],
            area_add_shape(area, shape, transform, disabled)
        );
    }

    fn area_set_shape(&mut self, area: Rid, shape_idx: i32, shape: Rid) {
        server_set!(self, [area, shape], area_set_shape(area, shape_idx, shape));
    }

    fn area_set_shape_transform(&mut self, area: Rid, shape_idx: i32, transform: Transform) {
        server_set!(
            self,
            [area],
            area_set_shape_transform(area, shape_idx, transform)
        );
    }

    fn area_set_shape_disabled(&mut self, area: Rid, shape_idx: i32, disabled: bool) {
        server_set!(
            self,
            [area],
            area_set_shape_disabled(area, shape_idx, disabled)
        );
    }

    fn area_get_shape_count(&self, area: Rid) -> i32 {
        server_read!(self, area_get_shape_count, [area]);
        self.implementation.borrow().area_get_shape_count(area)
    }

    fn area_get_shape(&self, area: Rid, shape_idx: i32) -> Rid {
        server_read!(self, area_get_shape, [area], Rid::Invalid);
        self.implementation.borrow().area_get_shape(area, shape_idx)
    }

    fn area_get_shape_transform(&self, area: Rid, shape_idx: i32) -> Transform {
        server_read!(self, area_get_shape_transform, [area]);
        self.implementation
            .borrow()
            .area_get_shape_transform(area, shape_idx)
    }

    fn area_remove_shape(&mut self, area: Rid, shape_idx: i32) {
        server_set!(self, [area], area_remove_shape(area, shape_idx));
    }

    fn area_clear_shapes(&mut self, area: Rid) {
        server_set!(self, [area], area_clear_shapes(area));
    }

    fn area_attach_object_instance_id(&mut self, area: Rid, id: u64) {
        server_set!(self, [area], area_attach_object_instance_id(area, id));
    }

    fn area_get_object_instance_id(&self, area: Rid) -> u64 {
        server_read!(self, area_get_object_instance_id, [area]);
        self.implementation
            .borrow()
            .area_get_object_instance_id(area)
    }

    fn area_set_param(&mut self, area: Rid, param: AreaParameter, value: Variant) {
        server_set!(self, [area], area_set_param(area, param, value); value);
    }

    fn area_set_transform(&mut self, area: Rid, transform: Transform) {
        server_set!(self, [area], area_set_transform(area, transform));
    }

    fn area_get_param(&self, area: Rid, param: AreaParameter) -> Variant {
        server_read!(self, area_get_param, [area]);
        self.implementation.borrow().area_get_param(area, param)
    }

    fn area_get_transform(&self, area: Rid) -> Transform {
        server_read!(self, area_get_transform, [area]);
        self.implementation.borrow().area_get_transform(area)
    }

    fn area_set_collision_layer(&mut self, area: Rid, layer: u32) {
        server_set!(self, [area], area_set_collision_layer(area, layer));
    }

    fn area_get_collision_layer(&self, area: Rid) -> u32 {
        server_read!(self, area_get_collision_layer, [area]);
        self.implementation.borrow().area_get_collision_layer(area)
    }

    fn area_set_collision_mask(&mut self, area: Rid, mask: u32) {
        server_set!(self, [area], area_set_collision_mask(area, mask));
    }

    fn area_get_collision_mask(&self, area: Rid) -> u32 {
        server_read!(self, area_get_collision_mask, [area]);
        self.implementation.borrow().area_get_collision_mask(area)
    }

    fn area_set_monitorable(&mut self, area: Rid, monitorable: bool) {
        server_set!(self, [area], area_set_monitorable(area, monitorable));
    }

    fn area_set_ray_pickable(&mut self, area: Rid, pickable: bool) {
        server_set!(self, [area], area_set_ray_pickable(area, pickable));
    }

    fn area_set_monitor_callback(&mut self, area: Rid, callback: Callable) {
        server_set!(self, [area], area_set_monitor_callback(area, callback); callback);
    }

    fn area_set_area_monitor_callback(&mut self, area: Rid, callback: Callable) {
        server_set!(self, [area], area_set_area_monitor_callback(area, callback); callback);
    }

    fn body_create(&mut self) -> Rid {
        off_thread::create(
            &self.implementation,
            None,
            RapierPhysicsServerImpl::body_create_with_rid,
        )
    }

    fn body_set_space(&mut self, body: Rid, space: Rid) {
        server_set!(self, [body, space], body_set_space(body, space));
    }

    fn body_get_space(&self, body: Rid) -> Rid {
        server_read!(self, body_get_space, [body], Rid::Invalid);
        self.implementation.borrow().body_get_space(body)
    }

    fn body_set_mode(&mut self, body: Rid, mode: BodyMode) {
        server_set!(self, [body], body_set_mode(body, mode));
    }

    fn body_get_mode(&self, body: Rid) -> BodyMode {
        server_read!(self, body_get_mode, [body], BodyMode::STATIC);
        self.implementation.borrow().body_get_mode(body)
    }

    fn body_add_shape(&mut self, body: Rid, shape: Rid, transform: Transform, disabled: bool) {
        server_set!(
            self,
            [body, shape],
            body_add_shape(body, shape, transform, disabled)
        );
    }

    fn body_set_shape(&mut self, body: Rid, shape_idx: i32, shape: Rid) {
        server_set!(self, [body, shape], body_set_shape(body, shape_idx, shape));
    }

    fn body_set_shape_transform(&mut self, body: Rid, shape_idx: i32, transform: Transform) {
        server_set!(
            self,
            [body],
            body_set_shape_transform(body, shape_idx, transform)
        );
    }

    fn body_get_shape_count(&self, body: Rid) -> i32 {
        server_read!(self, body_get_shape_count, [body]);
        self.implementation.borrow().body_get_shape_count(body)
    }

    fn body_get_shape(&self, body: Rid, shape_idx: i32) -> Rid {
        server_read!(self, body_get_shape, [body], Rid::Invalid);
        self.implementation.borrow().body_get_shape(body, shape_idx)
    }

    fn body_get_shape_transform(&self, body: Rid, shape_idx: i32) -> Transform {
        server_read!(self, body_get_shape_transform, [body]);
        self.implementation
            .borrow()
            .body_get_shape_transform(body, shape_idx)
    }

    fn body_set_shape_disabled(&mut self, body: Rid, shape_idx: i32, disabled: bool) {
        server_set!(
            self,
            [body],
            body_set_shape_disabled(body, shape_idx, disabled)
        );
    }

    fn body_remove_shape(&mut self, body: Rid, shape_idx: i32) {
        server_set!(self, [body], body_remove_shape(body, shape_idx));
    }

    fn body_clear_shapes(&mut self, body: Rid) {
        server_set!(self, [body], body_clear_shapes(body));
    }

    fn body_attach_object_instance_id(&mut self, body: Rid, id: u64) {
        server_set!(self, [body], body_attach_object_instance_id(body, id));
    }

    fn body_get_object_instance_id(&self, body: Rid) -> u64 {
        server_read!(self, body_get_object_instance_id, [body]);
        self.implementation
            .borrow()
            .body_get_object_instance_id(body)
    }

    fn body_set_enable_continuous_collision_detection(&mut self, body: Rid, enable: bool) {
        server_set!(
            self,
            [body],
            body_set_enable_continuous_collision_detection(body, enable)
        );
    }

    fn body_is_continuous_collision_detection_enabled(&self, body: Rid) -> bool {
        server_read!(self, body_is_continuous_collision_detection_enabled, [body]);
        self.implementation
            .borrow()
            .body_is_continuous_collision_detection_enabled(body)
    }

    fn body_set_collision_layer(&mut self, body: Rid, layer: u32) {
        server_set!(self, [body], body_set_collision_layer(body, layer));
    }

    fn body_get_collision_layer(&self, body: Rid) -> u32 {
        server_read!(self, body_get_collision_layer, [body]);
        self.implementation.borrow().body_get_collision_layer(body)
    }

    fn body_set_collision_mask(&mut self, body: Rid, mask: u32) {
        server_set!(self, [body], body_set_collision_mask(body, mask));
    }

    fn body_get_collision_mask(&self, body: Rid) -> u32 {
        server_read!(self, body_get_collision_mask, [body]);
        self.implementation.borrow().body_get_collision_mask(body)
    }

    fn body_set_collision_priority(&mut self, body: Rid, priority: f32) {
        server_set!(self, [body], body_set_collision_priority(body, priority));
    }

    fn body_get_collision_priority(&self, body: Rid) -> f32 {
        server_read!(self, body_get_collision_priority, [body]);
        self.implementation
            .borrow()
            .body_get_collision_priority(body)
    }

    fn body_set_user_flags(&mut self, body: Rid, flags: u32) {
        server_set!(self, [body], body_set_user_flags(body, flags));
    }

    fn body_get_user_flags(&self, body: Rid) -> u32 {
        server_read!(self, body_get_user_flags, [body]);
        self.implementation.borrow().body_get_user_flags(body)
    }

    fn body_set_param(&mut self, body: Rid, param: BodyParameter, value: Variant) {
        server_set!(self, [body], body_set_param(body, param, value); value);
    }

    fn body_get_param(&self, body: Rid, param: BodyParameter) -> Variant {
        server_read!(self, body_get_param, [body]);
        self.implementation.borrow().body_get_param(body, param)
    }

    fn body_reset_mass_properties(&mut self, body: Rid) {
        server_set!(self, [body], body_reset_mass_properties(body));
    }

    fn body_set_state(&mut self, body: Rid, state: BodyState, value: Variant) {
        server_set!(self, [body], body_set_state(body, state, value); value);
    }

    fn body_get_state(&self, body: Rid, state: BodyState) -> Variant {
        server_read!(self, body_get_state, [body]);
        self.implementation.borrow().body_get_state(body, state)
    }

    fn body_apply_central_impulse(&mut self, body: Rid, impulse: Vector) {
        server_set!(self, [body], body_apply_central_impulse(body, impulse));
    }

    fn body_apply_torque_impulse(&mut self, body: Rid, impulse: Angle) {
        server_set!(self, [body], body_apply_torque_impulse(body, impulse));
    }

    fn body_apply_impulse(&mut self, body: Rid, impulse: Vector, position: Vector) {
        server_set!(self, [body], body_apply_impulse(body, impulse, position));
    }

    fn body_apply_central_force(&mut self, body: Rid, force: Vector) {
        server_set!(self, [body], body_apply_central_force(body, force));
    }

    fn body_apply_force(&mut self, body: Rid, force: Vector, position: Vector) {
        server_set!(self, [body], body_apply_force(body, force, position));
    }

    fn body_apply_torque(&mut self, body: Rid, torque: Angle) {
        server_set!(self, [body], body_apply_torque(body, torque));
    }

    fn body_add_constant_central_force(&mut self, body: Rid, force: Vector) {
        server_set!(self, [body], body_add_constant_central_force(body, force));
    }

    fn body_add_constant_force(&mut self, body: Rid, force: Vector, position: Vector) {
        server_set!(self, [body], body_add_constant_force(body, force, position));
    }

    fn body_add_constant_torque(&mut self, body: Rid, torque: Angle) {
        server_set!(self, [body], body_add_constant_torque(body, torque));
    }

    fn body_set_constant_force(&mut self, body: Rid, force: Vector) {
        server_set!(self, [body], body_set_constant_force(body, force));
    }

    fn body_get_constant_force(&self, body: Rid) -> Vector {
        server_read!(self, body_get_constant_force, [body]);
        self.implementation.borrow().body_get_constant_force(body)
    }

    fn body_set_constant_torque(&mut self, body: Rid, torque: Angle) {
        server_set!(self, [body], body_set_constant_torque(body, torque));
    }

    fn body_get_constant_torque(&self, body: Rid) -> Angle {
        server_read!(self, body_get_constant_torque, [body]);
        self.implementation.borrow().body_get_constant_torque(body)
    }

    fn body_set_axis_velocity(&mut self, body: Rid, axis_velocity: Vector) {
        server_set!(self, [body], body_set_axis_velocity(body, axis_velocity));
    }

    fn body_set_axis_lock(&mut self, body: Rid, axis: BodyAxis, lock: bool) {
        server_set!(self, [body], body_set_axis_lock(body, axis, lock));
    }

    fn body_is_axis_locked(&self, body: Rid, axis: BodyAxis) -> bool {
        server_read!(self, body_is_axis_locked, [body]);
        self.implementation.borrow().body_is_axis_locked(body, axis)
    }

    fn body_add_collision_exception(&mut self, body: Rid, excepted_body: Rid) {
        server_set!(
            self,
            [body, excepted_body],
            body_add_collision_exception(body, excepted_body)
        );
    }

    fn body_remove_collision_exception(&mut self, body: Rid, excepted_body: Rid) {
        server_set!(
            self,
            [body, excepted_body],
            body_remove_collision_exception(body, excepted_body)
        );
    }

    fn body_get_collision_exceptions(&self, body: Rid) -> Array<Rid> {
        server_read!(self, body_get_collision_exceptions, [body]);
        self.implementation
            .borrow()
            .body_get_collision_exceptions(body)
    }

    fn body_set_max_contacts_reported(&mut self, body: Rid, amount: i32) {
        server_set!(self, [body], body_set_max_contacts_reported(body, amount));
    }

    fn body_get_max_contacts_reported(&self, body: Rid) -> i32 {
        server_read!(self, body_get_max_contacts_reported, [body]);
        self.implementation
            .borrow()
            .body_get_max_contacts_reported(body)
    }

    fn body_set_contacts_reported_depth_threshold(&mut self, body: Rid, threshold: f32) {
        server_set!(
            self,
            [body],
            body_set_contacts_reported_depth_threshold(body, threshold)
        );
    }

    fn body_get_contacts_reported_depth_threshold(&self, body: Rid) -> f32 {
        server_read!(self, body_get_contacts_reported_depth_threshold, [body]);
        self.implementation
            .borrow()
            .body_get_contacts_reported_depth_threshold(body)
    }

    fn body_set_omit_force_integration(&mut self, body: Rid, enable: bool) {
        server_set!(self, [body], body_set_omit_force_integration(body, enable));
    }

    fn body_is_omitting_force_integration(&self, body: Rid) -> bool {
        server_read!(self, body_is_omitting_force_integration, [body]);
        self.implementation
            .borrow()
            .body_is_omitting_force_integration(body)
    }

    fn body_set_state_sync_callback(&mut self, body: Rid, callable: Callable) {
        server_set!(self, [body], body_set_state_sync_callback(body, callable); callable);
    }

    fn body_set_force_integration_callback(
        &mut self,
        body: Rid,
        callable: Callable,
        userdata: Variant,
    ) {
        server_set!(self, [body], body_set_force_integration_callback(body, callable, userdata); callable, userdata);
    }

    fn body_set_ray_pickable(&mut self, body: Rid, pickable: bool) {
        server_set!(self, [body], body_set_ray_pickable(body, pickable));
    }

    fn body_get_direct_state(&mut self, body: Rid) -> Option<Gd<PhysicsDirectBodyState>> {
        server_read!(self, body_get_direct_state, [body]);
        self.implementation.borrow_mut().body_get_direct_state(body)
    }

    unsafe fn body_test_motion_rawptr(
        &self,
        body: Rid,
        from: Transform,
        motion: Vector,
        margin: f32,
        max_collisions: i32,
        collide_separation_ray: bool,
        recovery_as_collision: bool,
        result: RawPtr<*mut PhysicsServer3DExtensionMotionResult>,
    ) -> bool {
        server_read!(self, body_test_motion, [body]);
        unsafe {
            self.implementation.borrow().body_test_motion(
                body,
                from,
                motion,
                margin,
                max_collisions,
                collide_separation_ray,
                recovery_as_collision,
                result,
            )
        }
    }

    fn soft_body_create(&mut self) -> Rid {
        off_thread::drain(&self.implementation);
        Rid::Invalid
    }

    fn soft_body_update_rendering_server(
        &mut self,
        _body: Rid,
        _rendering_server_handler: Option<Gd<PhysicsServer3DRenderingServerHandler>>,
    ) {
        off_thread::drain(&self.implementation);
        if off_thread::should_queue(&[_body]) {
            off_thread::enqueue(&[_body], move || {
                // This is an owned Godot rendering-server handle.
                let handler = unsafe { off_thread::SendBox::new(_rendering_server_handler) };
                Box::new(move |_| drop(handler))
            });
        }
    }

    fn soft_body_set_space(&mut self, _body: Rid, _space: Rid) {
        off_thread::drain(&self.implementation);
    }

    fn soft_body_get_space(&self, _body: Rid) -> Rid {
        server_read!(self, soft_body_get_space, [_body], Rid::Invalid);
        Rid::Invalid
    }

    fn soft_body_set_ray_pickable(&mut self, _body: Rid, _enable: bool) {
        off_thread::drain(&self.implementation);
    }

    fn soft_body_set_collision_layer(&mut self, _body: Rid, _layer: u32) {
        off_thread::drain(&self.implementation);
    }

    fn soft_body_get_collision_layer(&self, _body: Rid) -> u32 {
        server_read!(self, soft_body_get_collision_layer, [_body]);
        0
    }

    fn soft_body_set_collision_mask(&mut self, _body: Rid, _mask: u32) {
        off_thread::drain(&self.implementation);
    }

    fn soft_body_get_collision_mask(&self, _body: Rid) -> u32 {
        server_read!(self, soft_body_get_collision_mask, [_body]);
        0
    }

    fn soft_body_add_collision_exception(&mut self, _body: Rid, _body_b: Rid) {
        off_thread::drain(&self.implementation);
    }

    fn soft_body_remove_collision_exception(&mut self, _body: Rid, _body_b: Rid) {
        off_thread::drain(&self.implementation);
    }

    fn soft_body_get_collision_exceptions(&self, _body: Rid) -> Array<Rid> {
        server_read!(self, soft_body_get_collision_exceptions, [_body]);
        Array::new()
    }

    fn soft_body_set_state(
        &mut self,
        _body: Rid,
        _state: physics_server_3d::BodyState,
        _variant: Variant,
    ) {
        off_thread::drain(&self.implementation);
    }

    fn soft_body_get_state(&self, _body: Rid, _state: physics_server_3d::BodyState) -> Variant {
        server_read!(self, soft_body_get_state, [_body]);
        Variant::nil()
    }

    fn soft_body_set_transform(&mut self, _body: Rid, _transform: Transform3D) {
        off_thread::drain(&self.implementation);
    }

    fn soft_body_set_simulation_precision(&mut self, _body: Rid, _simulation_precision: i32) {
        off_thread::drain(&self.implementation);
    }

    fn soft_body_get_simulation_precision(&self, _body: Rid) -> i32 {
        server_read!(self, soft_body_get_simulation_precision, [_body]);
        0
    }

    fn soft_body_set_total_mass(&mut self, _body: Rid, _total_mass: f32) {
        off_thread::drain(&self.implementation);
    }

    fn soft_body_get_total_mass(&self, _body: Rid) -> f32 {
        server_read!(self, soft_body_get_total_mass, [_body]);
        0.0
    }

    fn soft_body_set_linear_stiffness(&mut self, _body: Rid, _linear_stiffness: f32) {
        off_thread::drain(&self.implementation);
    }

    fn soft_body_get_linear_stiffness(&self, _body: Rid) -> f32 {
        server_read!(self, soft_body_get_linear_stiffness, [_body]);
        0.0
    }

    fn soft_body_set_pressure_coefficient(&mut self, _body: Rid, _pressure_coefficient: f32) {
        off_thread::drain(&self.implementation);
    }

    fn soft_body_get_pressure_coefficient(&self, _body: Rid) -> f32 {
        server_read!(self, soft_body_get_pressure_coefficient, [_body]);
        0.0
    }

    fn soft_body_set_damping_coefficient(&mut self, _body: Rid, _damping_coefficient: f32) {
        off_thread::drain(&self.implementation);
    }

    fn soft_body_get_damping_coefficient(&self, _body: Rid) -> f32 {
        server_read!(self, soft_body_get_damping_coefficient, [_body]);
        0.0
    }

    fn soft_body_set_drag_coefficient(&mut self, _body: Rid, _drag_coefficient: f32) {
        off_thread::drain(&self.implementation);
    }

    fn soft_body_get_drag_coefficient(&self, _body: Rid) -> f32 {
        server_read!(self, soft_body_get_drag_coefficient, [_body]);
        0.0
    }

    fn soft_body_set_mesh(&mut self, _body: Rid, _mesh: Rid) {
        off_thread::drain(&self.implementation);
    }

    fn soft_body_get_bounds(&self, _body: Rid) -> Aabb {
        server_read!(self, soft_body_get_bounds, [_body]);
        Aabb::default()
    }

    fn soft_body_move_point(&mut self, _body: Rid, _point_index: i32, _global_position: Vector3) {
        off_thread::drain(&self.implementation);
    }

    fn soft_body_get_point_global_position(&self, _body: Rid, _point_index: i32) -> Vector3 {
        server_read!(self, soft_body_get_point_global_position, [_body]);
        Vector3::default()
    }

    fn soft_body_remove_all_pinned_points(&mut self, _body: Rid) {
        off_thread::drain(&self.implementation);
    }

    fn soft_body_pin_point(&mut self, _body: Rid, _point_index: i32, _pin: bool) {
        off_thread::drain(&self.implementation);
    }

    fn soft_body_is_point_pinned(&self, _body: Rid, _point_index: i32) -> bool {
        server_read!(self, soft_body_is_point_pinned, [_body]);
        false
    }

    #[cfg(not(feature = "api-4-4"))]
    fn soft_body_set_shrinking_factor(&mut self, _: godot::prelude::Rid, _: f32) {
        off_thread::drain(&self.implementation);
    }

    #[cfg(not(feature = "api-4-4"))]
    fn soft_body_get_shrinking_factor(&self, _: godot::prelude::Rid) -> f32 {
        if !off_thread::require_main("soft_body_get_shrinking_factor") {
            return Default::default();
        }
        off_thread::drain(&self.implementation);
        0.0
    }

    #[cfg(not(feature = "api-4-4"))]
    fn soft_body_apply_point_impulse(
        &mut self,
        _: godot::prelude::Rid,
        _: i32,
        _: godot::prelude::Vector3,
    ) {
        off_thread::drain(&self.implementation);
    }

    #[cfg(not(feature = "api-4-4"))]
    fn soft_body_apply_point_force(
        &mut self,
        _: godot::prelude::Rid,
        _: i32,
        _: godot::prelude::Vector3,
    ) {
        off_thread::drain(&self.implementation);
    }

    #[cfg(not(feature = "api-4-4"))]
    fn soft_body_apply_central_impulse(
        &mut self,
        _: godot::prelude::Rid,
        _: godot::prelude::Vector3,
    ) {
        off_thread::drain(&self.implementation);
    }

    #[cfg(not(feature = "api-4-4"))]
    fn soft_body_apply_central_force(
        &mut self,
        _: godot::prelude::Rid,
        _: godot::prelude::Vector3,
    ) {
        off_thread::drain(&self.implementation);
    }

    fn joint_create(&mut self) -> Rid {
        off_thread::create(
            &self.implementation,
            None,
            RapierPhysicsServerImpl::joint_create_with_rid,
        )
    }

    fn joint_clear(&mut self, rid: Rid) {
        server_set!(self, [rid], joint_clear(rid));
    }

    fn joint_make_pin(
        &mut self,
        joint: Rid,
        body_a: Rid,
        local_a: Vector3,
        body_b: Rid,
        local_b: Vector3,
    ) {
        server_set!(
            self,
            [joint, body_a, body_b],
            joint_make_pin(joint, body_a, local_a, body_b, local_b)
        );
    }

    fn pin_joint_set_param(&mut self, joint: Rid, param: PinJointParam, value: f32) {
        server_set!(self, [joint], pin_joint_set_param(joint, param, value));
    }

    fn pin_joint_get_param(&self, joint: Rid, param: PinJointParam) -> f32 {
        server_read!(self, pin_joint_get_param, [joint]);
        self.implementation
            .borrow()
            .pin_joint_get_param(joint, param)
    }

    fn pin_joint_set_local_a(&mut self, joint: Rid, local_a: Vector3) {
        server_set!(self, [joint], pin_joint_set_local_a(joint, local_a));
    }

    fn pin_joint_get_local_a(&self, joint: Rid) -> Vector3 {
        server_read!(self, pin_joint_get_local_a, [joint]);
        self.implementation.borrow().pin_joint_get_local_a(joint)
    }

    fn pin_joint_set_local_b(&mut self, joint: Rid, local_b: Vector3) {
        server_set!(self, [joint], pin_joint_set_local_b(joint, local_b));
    }

    fn pin_joint_get_local_b(&self, joint: Rid) -> Vector3 {
        server_read!(self, pin_joint_get_local_b, [joint]);
        self.implementation.borrow().pin_joint_get_local_b(joint)
    }

    fn joint_make_hinge(
        &mut self,
        joint: Rid,
        body_a: Rid,
        hinge_a: Transform3D,
        body_b: Rid,
        hinge_b: Transform3D,
    ) {
        server_set!(
            self,
            [joint, body_a, body_b],
            joint_make_hinge(joint, body_a, hinge_a, body_b, hinge_b)
        );
    }

    fn joint_make_hinge_simple(
        &mut self,
        joint: Rid,
        body_a: Rid,
        pivot_a: Vector3,
        axis_a: Vector3,
        body_b: Rid,
        pivot_b: Vector3,
        axis_b: Vector3,
    ) {
        server_set!(
            self,
            [joint, body_a, body_b],
            joint_make_hinge_simple(joint, body_a, pivot_a, axis_a, body_b, pivot_b, axis_b)
        );
    }

    fn hinge_joint_set_param(&mut self, joint: Rid, param: HingeJointParam, value: f32) {
        server_set!(self, [joint], hinge_joint_set_param(joint, param, value));
    }

    fn hinge_joint_get_param(&self, joint: Rid, param: HingeJointParam) -> f32 {
        server_read!(self, hinge_joint_get_param, [joint]);
        self.implementation
            .borrow()
            .hinge_joint_get_param(joint, param)
    }

    fn hinge_joint_set_flag(&mut self, joint: Rid, flag: HingeJointFlag, enabled: bool) {
        server_set!(self, [joint], hinge_joint_set_flag(joint, flag, enabled));
    }

    fn hinge_joint_get_flag(&self, joint: Rid, flag: HingeJointFlag) -> bool {
        server_read!(self, hinge_joint_get_flag, [joint]);
        self.implementation
            .borrow()
            .hinge_joint_get_flag(joint, flag)
    }

    fn joint_make_slider(
        &mut self,
        joint: Rid,
        body_a: Rid,
        local_ref_a: Transform3D,
        body_b: Rid,
        local_ref_b: Transform3D,
    ) {
        server_set!(
            self,
            [joint, body_a, body_b],
            joint_make_slider(joint, body_a, local_ref_a, body_b, local_ref_b)
        );
    }

    fn slider_joint_set_param(
        &mut self,
        joint: Rid,
        param: physics_server_3d::SliderJointParam,
        value: f32,
    ) {
        server_set!(self, [joint], slider_joint_set_param(joint, param, value));
    }

    fn slider_joint_get_param(
        &self,
        joint: Rid,
        param: physics_server_3d::SliderJointParam,
    ) -> f32 {
        server_read!(self, slider_joint_get_param, [joint]);
        self.implementation
            .borrow()
            .slider_joint_get_param(joint, param)
    }

    fn joint_make_cone_twist(
        &mut self,
        joint: Rid,
        body_a: Rid,
        local_ref_a: Transform3D,
        body_b: Rid,
        local_ref_b: Transform3D,
    ) {
        server_set!(
            self,
            [joint, body_a, body_b],
            joint_make_cone_twist(joint, body_a, local_ref_a, body_b, local_ref_b)
        );
    }

    fn cone_twist_joint_set_param(
        &mut self,
        joint: Rid,
        param: physics_server_3d::ConeTwistJointParam,
        value: f32,
    ) {
        server_set!(
            self,
            [joint],
            cone_twist_joint_set_param(joint, param, value)
        );
    }

    fn cone_twist_joint_get_param(
        &self,
        joint: Rid,
        param: physics_server_3d::ConeTwistJointParam,
    ) -> f32 {
        server_read!(self, cone_twist_joint_get_param, [joint]);
        self.implementation
            .borrow()
            .cone_twist_joint_get_param(joint, param)
    }

    fn joint_make_generic_6dof(
        &mut self,
        joint: Rid,
        body_a: Rid,
        local_ref_a: Transform3D,
        body_b: Rid,
        local_ref_b: Transform3D,
    ) {
        server_set!(
            self,
            [joint, body_a, body_b],
            joint_make_generic_6dof(joint, body_a, local_ref_a, body_b, local_ref_b)
        );
    }

    fn generic_6dof_joint_set_param(
        &mut self,
        joint: Rid,
        axis: Vector3Axis,
        param: physics_server_3d::G6dofJointAxisParam,
        value: f32,
    ) {
        server_set!(
            self,
            [joint],
            generic_6dof_joint_set_param(joint, axis, param, value)
        );
    }

    fn generic_6dof_joint_get_param(
        &self,
        joint: Rid,
        axis: Vector3Axis,
        param: physics_server_3d::G6dofJointAxisParam,
    ) -> f32 {
        server_read!(self, generic_6dof_joint_get_param, [joint]);
        self.implementation
            .borrow()
            .generic_6dof_joint_get_param(joint, axis, param)
    }

    fn generic_6dof_joint_set_flag(
        &mut self,
        joint: Rid,
        axis: Vector3Axis,
        flag: physics_server_3d::G6dofJointAxisFlag,
        enable: bool,
    ) {
        server_set!(
            self,
            [joint],
            generic_6dof_joint_set_flag(joint, axis, flag, enable)
        );
    }

    fn generic_6dof_joint_get_flag(
        &self,
        joint: Rid,
        axis: Vector3Axis,
        flag: physics_server_3d::G6dofJointAxisFlag,
    ) -> bool {
        server_read!(self, generic_6dof_joint_get_flag, [joint]);
        self.implementation
            .borrow()
            .generic_6dof_joint_get_flag(joint, axis, flag)
    }

    fn joint_disable_collisions_between_bodies(&mut self, joint: Rid, disable: bool) {
        server_set!(
            self,
            [joint],
            joint_disable_collisions_between_bodies(joint, disable)
        );
    }

    fn joint_is_disabled_collisions_between_bodies(&self, joint: Rid) -> bool {
        server_read!(self, joint_is_disabled_collisions_between_bodies, [joint]);
        self.implementation
            .borrow()
            .joint_is_disabled_collisions_between_bodies(joint)
    }

    fn joint_set_solver_priority(&mut self, joint: Rid, priority: i32) {
        server_set!(self, [joint], joint_set_solver_priority(joint, priority));
    }

    fn joint_get_solver_priority(&self, joint: Rid) -> i32 {
        server_read!(self, joint_get_solver_priority, [joint]);
        self.implementation
            .borrow()
            .joint_get_solver_priority(joint)
    }

    fn joint_get_type(&self, joint: Rid) -> JointType {
        server_read!(self, joint_get_type, [joint], JointType::PIN);
        self.implementation.borrow().joint_get_type(joint)
    }

    fn free_rid(&mut self, rid: Rid) {
        off_thread::drain(&self.implementation);
        if off_thread::should_queue(&[rid]) {
            off_thread::enqueue(&[rid], move || {
                Box::new(move |server| server.defer_free(rid))
            });
        } else {
            self.implementation.borrow_mut().free_rid_now(rid);
        }
    }

    fn set_active(&mut self, active: bool) {
        if !off_thread::require_main("set_active") {
            return;
        }
        off_thread::drain(&self.implementation);
        self.implementation.borrow_mut().set_active(active);
    }

    fn init_ext(&mut self) {
        if !off_thread::require_main("init_ext") {
            return;
        }
        off_thread::drain(&self.implementation);
        off_thread::open_queue();
        self.implementation.borrow_mut().init_ext();
    }

    fn step(&mut self, step: f32) {
        if !off_thread::require_main("step") {
            return;
        }
        off_thread::drain(&self.implementation);
        let _scope = off_thread::enter_scope();
        self.implementation.borrow_mut().step(step);
    }

    fn sync(&mut self) {
        if !off_thread::require_main("sync") {
            return;
        }
        off_thread::drain(&self.implementation);
        self.implementation.borrow_mut().sync();
    }

    fn flush_queries(&mut self) {
        if !off_thread::require_main("flush_queries") {
            return;
        }
        off_thread::drain(&self.implementation);
        let _scope = off_thread::enter_scope();
        {
            let mut implementation = self.implementation.borrow_mut();
            if !implementation.active || !implementation.stepped {
                return;
            }
            implementation.flushing_queries = true;
        }
        let spaces: Vec<_> = physics_data().active_spaces.values().copied().collect();
        let guard = self.base_mut();
        for space in &spaces {
            RapierPhysicsServerImpl::space_flush_queries(space);
        }
        drop(guard);
        self.implementation.borrow_mut().flushing_queries = false;
    }

    fn end_sync(&mut self) {
        if !off_thread::require_main("end_sync") {
            return;
        }
        off_thread::drain(&self.implementation);
        self.implementation.borrow_mut().end_sync();
    }

    fn finish(&mut self) {
        if !off_thread::require_main("finish") {
            return;
        }
        off_thread::close_queue();
        off_thread::drain(&self.implementation);
        self.implementation.borrow_mut().free_off_thread_rids();
    }

    fn is_flushing_queries(&self) -> bool {
        if !off_thread::require_main("is_flushing_queries") {
            return Default::default();
        }
        off_thread::drain(&self.implementation);
        self.implementation.borrow().is_flushing_queries()
    }

    fn get_process_info(&mut self, process_info: ProcessInfo) -> i32 {
        if !off_thread::require_main("get_process_info") {
            return Default::default();
        }
        off_thread::drain(&self.implementation);
        self.implementation
            .borrow_mut()
            .get_process_info(process_info)
    }
}
make_rapier_server_godot_impl!(RapierPhysicsServer3D);
