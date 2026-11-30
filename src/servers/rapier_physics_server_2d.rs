use std::cell::RefCell;
use std::ffi::c_void;

use godot::classes::IPhysicsServer2DExtension;
use godot::classes::PhysicsServer2DExtension;
use godot::classes::native::PhysicsServer2DExtensionMotionResult;
use godot::classes::physics_server_2d::*;
use godot::classes::{self};
use godot::meta::conv::RawPtr;
use godot::prelude::*;

use super::rapier_off_thread::{self as off_thread, ShapeKind, server_read, server_set};
use super::rapier_physics_server_impl::RapierPhysicsServerImpl;
use super::rapier_physics_singleton::physics_data;
use crate::make_rapier_server_godot_impl;
use crate::types::*;
#[derive(GodotClass, Default)]
#[class(base=Object,init,tool)]
/// Used to create the [RapierPhysicsServer2D] singleton. Do not use directly.
pub struct RapierPhysicsServerFactory2D;
#[godot_api]
impl RapierPhysicsServerFactory2D {
    #[func]
    /// Creates a new [RapierPhysicsServer2D] singleton. Do not use directly.
    fn create_server() -> Gd<RapierPhysicsServer2D> {
        RapierPhysicsServer2D::new_alloc()
    }
}
#[derive(GodotClass)]
#[class(base=PhysicsServer2DExtension, tool)]
/// The physics server singleton implemented for Rapier Physics. Adds new methods exposed by rapier.
/// For documentation about the methods implemented from Godot, see [PhysicsServer2D].
pub struct RapierPhysicsServer2D {
    // Godot declares many getters with &self. They drain writes through this cell on the main
    // thread before they borrow the implementation to read it.
    pub(super) implementation: RefCell<RapierPhysicsServerImpl>,
    base: Base<PhysicsServer2DExtension>,
}
#[godot_api]
impl IPhysicsServer2DExtension for RapierPhysicsServer2D {
    fn init(base: Base<PhysicsServer2DExtension>) -> Self {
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

    fn segment_shape_create(&mut self) -> Rid {
        off_thread::create_shape(&self.implementation, ShapeKind::Segment)
    }

    fn circle_shape_create(&mut self) -> Rid {
        off_thread::create_shape(&self.implementation, ShapeKind::Circle)
    }

    fn rectangle_shape_create(&mut self) -> Rid {
        off_thread::create_shape(&self.implementation, ShapeKind::Rectangle)
    }

    fn capsule_shape_create(&mut self) -> Rid {
        off_thread::create_shape(&self.implementation, ShapeKind::Capsule)
    }

    fn convex_polygon_shape_create(&mut self) -> Rid {
        off_thread::create_shape(&self.implementation, ShapeKind::ConvexPolygon)
    }

    fn concave_polygon_shape_create(&mut self) -> Rid {
        off_thread::create_shape(&self.implementation, ShapeKind::ConcavePolygon)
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

    unsafe fn shape_collide_rawptr(
        &mut self,
        shape_a: Rid,
        xform_a: Transform,
        motion_a: Vector,
        shape_b: Rid,
        xform_b: Transform,
        motion_b: Vector,
        results: RawPtr<*mut c_void>,
        result_max: i32,
        result_count: RawPtr<*mut i32>,
    ) -> bool {
        server_read!(self, shape_collide, [shape_a, shape_b]);
        unsafe {
            self.implementation.borrow_mut().shape_collide(
                shape_a,
                xform_a,
                motion_a,
                shape_b,
                xform_b,
                motion_b,
                results,
                result_max,
                result_count,
            )
        }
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
    ) -> Option<Gd<classes::PhysicsDirectSpaceState2D>> {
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

    fn area_attach_canvas_instance_id(&mut self, area: Rid, id: u64) {
        server_set!(self, [area], area_attach_canvas_instance_id(area, id));
    }

    fn area_get_canvas_instance_id(&self, area: Rid) -> u64 {
        server_read!(self, area_get_canvas_instance_id, [area]);
        self.implementation
            .borrow()
            .area_get_canvas_instance_id(area)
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

    fn area_set_pickable(&mut self, area: Rid, pickable: bool) {
        server_set!(self, [area], area_set_pickable(area, pickable));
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

    #[cfg(any(feature = "api-4-7", feature = "api-custom"))]
    fn body_set_shape_as_one_way_collision(
        &mut self,
        body: Rid,
        shape_idx: i32,
        enable: bool,
        margin: f32,
        direction: Vector2,
    ) {
        server_set!(
            self,
            [body],
            body_set_shape_as_one_way_collision(body, shape_idx, enable, margin, direction)
        );
    }

    #[cfg(not(any(feature = "api-4-7", feature = "api-custom")))]
    fn body_set_shape_as_one_way_collision(
        &mut self,
        body: Rid,
        shape_idx: i32,
        enable: bool,
        margin: f32,
    ) {
        let direction = Vector2::DOWN;
        server_set!(
            self,
            [body],
            body_set_shape_as_one_way_collision(body, shape_idx, enable, margin, direction)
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

    fn body_attach_canvas_instance_id(&mut self, body: Rid, id: u64) {
        server_set!(self, [body], body_attach_canvas_instance_id(body, id));
    }

    fn body_get_canvas_instance_id(&self, body: Rid) -> u64 {
        server_read!(self, body_get_canvas_instance_id, [body]);
        self.implementation
            .borrow()
            .body_get_canvas_instance_id(body)
    }

    fn body_set_continuous_collision_detection_mode(&mut self, body: Rid, mode: CcdMode) {
        server_set!(
            self,
            [body],
            body_set_continuous_collision_detection_mode(body, mode)
        );
    }

    fn body_get_continuous_collision_detection_mode(&self, body: Rid) -> CcdMode {
        server_read!(
            self,
            body_get_continuous_collision_detection_mode,
            [body],
            CcdMode::DISABLED
        );
        self.implementation
            .borrow()
            .body_get_continuous_collision_detection_mode(body)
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

    fn body_apply_torque_impulse(&mut self, body: Rid, impulse: f32) {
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

    fn body_get_constant_torque(&self, body: Rid) -> f32 {
        server_read!(self, body_get_constant_torque, [body]);
        self.implementation.borrow().body_get_constant_torque(body)
    }

    fn body_set_axis_velocity(&mut self, body: Rid, axis_velocity: Vector) {
        server_set!(self, [body], body_set_axis_velocity(body, axis_velocity));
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

    unsafe fn body_collide_shape_rawptr(
        &mut self,
        body: Rid,
        body_shape: i32,
        shape: Rid,
        shape_xform: Transform,
        motion: Vector,
        results: RawPtr<*mut c_void>,
        result_max: i32,
        result_count: RawPtr<*mut i32>,
    ) -> bool {
        server_read!(self, body_collide_shape, [body, shape]);
        unsafe {
            self.implementation.borrow_mut().body_collide_shape(
                body,
                body_shape,
                shape,
                shape_xform,
                motion,
                results,
                result_max,
                result_count,
            )
        }
    }

    fn body_set_pickable(&mut self, body: Rid, pickable: bool) {
        server_set!(self, [body], body_set_pickable(body, pickable));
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
        collide_separation_ray: bool,
        recovery_as_collision: bool,
        result: RawPtr<*mut PhysicsServer2DExtensionMotionResult>,
    ) -> bool {
        server_read!(self, body_test_motion, [body]);
        unsafe {
            self.implementation.borrow().body_test_motion(
                body,
                from,
                motion,
                margin,
                1,
                collide_separation_ray,
                recovery_as_collision,
                result,
            )
        }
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

    fn joint_set_param(&mut self, joint: Rid, param: JointParam, value: f32) {
        server_set!(self, [joint], joint_set_param(joint, param, value));
    }

    fn joint_get_param(&self, joint: Rid, param: JointParam) -> f32 {
        server_read!(self, joint_get_param, [joint]);
        self.implementation.borrow().joint_get_param(joint, param)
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

    fn joint_make_pin(&mut self, rid: Rid, anchor: Vector, body_a: Rid, body_b: Rid) {
        server_set!(
            self,
            [rid, body_a, body_b],
            joint_make_pin(rid, anchor, body_a, body_b)
        );
    }

    fn joint_make_groove(
        &mut self,
        rid: Rid,
        a_groove1: Vector,
        a_groove2: Vector,
        b_anchor: Vector,
        body_a: Rid,
        body_b: Rid,
    ) {
        server_set!(
            self,
            [rid, body_a, body_b],
            joint_make_groove(rid, a_groove1, a_groove2, b_anchor, body_a, body_b)
        );
    }

    fn joint_make_damped_spring(
        &mut self,
        rid: Rid,
        anchor_a: Vector,
        anchor_b: Vector,
        body_a: Rid,
        body_b: Rid,
    ) {
        server_set!(
            self,
            [rid, body_a, body_b],
            joint_make_damped_spring(rid, anchor_a, anchor_b, body_a, body_b)
        );
    }

    fn pin_joint_set_flag(&mut self, joint: Rid, flag: PinJointFlag, enabled: bool) {
        server_set!(self, [joint], pin_joint_set_flag(joint, flag, enabled));
    }

    fn pin_joint_get_flag(&self, joint: Rid, flag: PinJointFlag) -> bool {
        server_read!(self, pin_joint_get_flag, [joint]);
        self.implementation.borrow().pin_joint_get_flag(joint, flag)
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

    fn damped_spring_joint_set_param(&mut self, joint: Rid, param: DampedSpringParam, value: f32) {
        server_set!(
            self,
            [joint],
            damped_spring_joint_set_param(joint, param, value)
        );
    }

    fn damped_spring_joint_get_param(&self, joint: Rid, param: DampedSpringParam) -> f32 {
        server_read!(self, damped_spring_joint_get_param, [joint]);
        self.implementation
            .borrow()
            .damped_spring_joint_get_param(joint, param)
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
make_rapier_server_godot_impl!(RapierPhysicsServer2D);
