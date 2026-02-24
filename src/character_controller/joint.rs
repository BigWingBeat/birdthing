use avian3d::{
    dynamics::{
        joints::EntityConstraint,
        solver::{
            solver_body::{SolverBody, SolverBodyInertia},
            xpbd::{
                AngularConstraint, PositionConstraint, XpbdConstraint, XpbdConstraintSolverData,
                XpbdSolverSystems, prepare_xpbd_joint, solve_xpbd_joint,
            },
        },
    },
    math::{PI, TAU},
    prelude::*,
};
use bevy::{ecs::entity::MapEntities, prelude::*};

pub fn plugin(app: &mut App) {
    app.add_systems(
        PhysicsSchedule,
        prepare_xpbd_joint::<CharacterLegConstraint>.in_set(SolverSystems::PrepareJoints),
    )
    .add_systems(
        SubstepSchedule,
        solve_xpbd_joint::<CharacterLegConstraint>.in_set(XpbdSolverSystems::SolveUserConstraints),
    );
}

/// A constraint that controls the propagation of forces between a body and its feet
#[derive(Component)]
#[require(CharacterLegConstraintSolverData)]
pub struct CharacterLegConstraint {
    pub body: Entity,
    pub foot: Entity,
    /// `m`
    pub rest_distance: f32,
    pub motor: MotorModel,
    /// `N`
    pub max_force: f32,
    /// `m * N`
    pub max_torque: f32,
    pub target_velocity: Vec3,
    pub target_forward: Vec3,
}

impl CharacterLegConstraint {
    pub fn new(
        body: Entity,
        foot: Entity,
        rest_distance: f32,
        motor: MotorModel,
        max_force: f32,
        max_torque: f32,
    ) -> Self {
        Self {
            body,
            foot,
            rest_distance,
            motor,
            max_force,
            max_torque,
            target_velocity: Vec3::ZERO,
            target_forward: Vec3::NEG_Z,
        }
    }
}

/// Solver data for the [`CharacterLegConstraint`].
#[derive(Component, Default, Debug)]
pub struct CharacterLegConstraintSolverData {
    /// The world-space vector from the center of mass of the body
    /// to the center of mass of the foot
    center_difference: Vec3,
    /// The rotation of the body
    body_rotation: Quat,
}

impl XpbdConstraintSolverData for CharacterLegConstraintSolverData {}

impl EntityConstraint<2> for CharacterLegConstraint {
    fn entities(&self) -> [Entity; 2] {
        [self.body, self.foot]
    }
}

impl XpbdConstraint<2> for CharacterLegConstraint {
    type SolverData = CharacterLegConstraintSolverData;

    fn prepare(
        &mut self,
        bodies: [&RigidBodyQueryReadOnlyItem; 2],
        solver_data: &mut CharacterLegConstraintSolverData,
    ) {
        let [body, foot] = bodies;

        // Prepare the base center difference.
        // The solver will compute the updated version based on the position deltas of the bodies.
        solver_data.center_difference = (foot.position.0 - body.position.0)
            + (foot.rotation * foot.center_of_mass.0 - body.rotation * body.center_of_mass.0);

        // Prepare the base rotation difference.
        // solver_data.rotation_difference = body.rotation.0 * foot.rotation.0.inverse();
        solver_data.body_rotation = body.rotation.0;
    }

    // This method is called by the solver to actually solve the constraint.
    // The solver uses special `SolverBody` types that are optimized for performance and memory.
    // They only store the linear and angular velocities, position and rotation deltas, and some bitflags.
    // To compute up-to-date positional information, we apply the position and rotation deltas to the
    // pre-step data computed in the `prepare` method.
    fn solve(
        &mut self,
        bodies: [&mut SolverBody; 2],
        inertias: [&SolverBodyInertia; 2],
        solver_data: &mut CharacterLegConstraintSolverData,
        dt: f32,
    ) {
        let [body, foot] = bodies;
        self.solve_angular([body, foot], inertias, solver_data, dt);
        self.solve_position([body, foot], inertias, solver_data, dt);
    }
}

impl CharacterLegConstraint {
    fn solve_angular(
        &mut self,
        bodies: [&mut SolverBody; 2],
        inertias: [&SolverBodyInertia; 2],
        solver_data: &mut CharacterLegConstraintSolverData,
        dt: f32,
    ) {
        let [body, foot] = bodies;
        let [inertia_body, inertia_foot] = inertias;

        let inv_inertia_body = inertia_body.effective_inv_angular_inertia();
        let inv_inertia_foot = inertia_foot.effective_inv_angular_inertia();

        // let difference = -2.0
        //     * (solver_data.rotation_difference
        //         * body.delta_rotation.0
        //         * foot.delta_rotation.0.inverse())
        //     .xyz();

        // Try to stay vertically upright
        // let velocity = Quat::from_scaled_axis(body.angular_velocity);
        let rotation = body.delta_rotation.0 * solver_data.body_rotation;

        let target = Quat::look_to_rh(self.target_forward, Vec3::Y);
        let rotation_difference = rotation * target;

        // let difference = rotation_difference.to_scaled_axis();
        let difference = rotation_difference.to_scaled_axis() + body.angular_velocity;

        // From here we effectively inline `AngularConstraint::align_orientation` as we need to replace its
        // `compute_lagrange_update` method call with our own `compute_motor_lagrange_update` method
        let Some((axis, angle)) = extract_axis_angle(difference) else {
            return;
        };

        // let angle = rotation_difference.to_axis_angle().1;

        // info!("axis: {axis}, angle: {}", angle.to_degrees());

        // Try to stay still while upright
        let velocity_correction = body.angular_velocity.length();
        // let velocity_correction = 0.0;

        // Compute generalized inverse masses
        let w_body =
            AngularConstraint::compute_generalized_inverse_mass(self, inv_inertia_body, axis);
        let w_foot =
            AngularConstraint::compute_generalized_inverse_mass(self, inv_inertia_foot, axis);

        // Wrap position error to [-PI, PI] for shortest path rotation.
        // let raw_error = motor.target_position - current_angle;
        // let position_error = (raw_error + PI).rem_euclid(TAU) - PI;
        let angle = (angle + PI).rem_euclid(TAU) - PI;
        // let velocity_correction = (velocity_correction + PI).rem_euclid(TAU) - PI;

        let Some(delta_lagrange) = compute_motor_lagrange_update(
            &self.motor,
            angle,
            velocity_correction,
            self.max_torque,
            w_body + w_foot,
            dt,
        ) else {
            return;
        };

        // Provided method from the `AngularConstraint` trait
        self.apply_angular_lagrange_update(
            body,
            foot,
            inv_inertia_body,
            inv_inertia_foot,
            delta_lagrange,
            axis,
        );
    }

    fn solve_position(
        &mut self,
        bodies: [&mut SolverBody; 2],
        inertias: [&SolverBodyInertia; 2],
        solver_data: &mut CharacterLegConstraintSolverData,
        dt: f32,
    ) {
        let [body, foot] = bodies;
        let [body_inertia, foot_inertia] = inertias;

        // Compute the effective inverse masses and angular inertias of the bodies.
        // These consider locked axes and dominance.
        let inv_mass_body = body_inertia.effective_inv_mass();
        let inv_mass_foot = foot_inertia.effective_inv_mass();
        let inv_angular_inertia_body = body_inertia.effective_inv_angular_inertia();
        let inv_angular_inertia_foot = foot_inertia.effective_inv_angular_inertia();

        // Compute the positional difference.
        let center_difference =
            foot.delta_position - body.delta_position + solver_data.center_difference;

        // Input-driven horizontal movement
        let velocity_correction =
            self.target_velocity.with_y(body.linear_velocity.y) - body.linear_velocity;

        // Try to stay vertically upright
        let mut positional_correction = center_difference;
        positional_correction.y = (positional_correction.y + self.rest_distance).max(0.0);
        positional_correction += velocity_correction;

        let Some((axis, magnitude)) = extract_axis_angle(positional_correction) else {
            return;
        };

        let velocity_correction = velocity_correction.length();

        // The world-space anchor points relative to the centers of mass of the bodies.
        // In this case, the offset from the center of mass is just zero.
        let r1 = Vec3::ZERO;
        let r2 = Vec3::ZERO;

        // Compute generalized inverse masses (method from PositionConstraint).
        // In this case, the offset from the center of mass is zero.
        let w_body = PositionConstraint::compute_generalized_inverse_mass(
            self,
            inv_mass_body.max_element(),
            inv_angular_inertia_body,
            r1,
            axis,
        );
        let w_foot = PositionConstraint::compute_generalized_inverse_mass(
            self,
            inv_mass_foot.max_element(),
            inv_angular_inertia_foot,
            r2,
            axis,
        );

        // Compute the Lagrange multiplier update, essentially the signed magnitude of the correction.
        let Some(delta_lagrange) = compute_motor_lagrange_update(
            &self.motor,
            magnitude,
            velocity_correction,
            self.max_force,
            w_body + w_foot,
            dt,
        ) else {
            return;
        };

        // Compute the positional impulse.
        let impulse = delta_lagrange * axis;

        // Apply the positional correction (method from PositionConstraint).
        self.apply_positional_impulse(body, foot, body_inertia, foot_inertia, impulse, r1, r2);
    }
}

impl AngularConstraint for CharacterLegConstraint {}

impl PositionConstraint for CharacterLegConstraint {}

impl MapEntities for CharacterLegConstraint {
    fn map_entities<M: EntityMapper>(&mut self, entity_mapper: &mut M) {
        self.body = entity_mapper.get_mapped(self.body);
        self.foot = entity_mapper.get_mapped(self.foot);
    }
}

/// The same as `Vec3::normalize_and_length()`, but returns `None` on close-to-zero-length vectors instead of a default value
fn extract_axis_angle(axis_angle: Vec3) -> Option<(Vec3, f32)> {
    let angle = axis_angle.length();
    if angle <= f32::EPSILON {
        return None;
    }
    let axis = axis_angle / angle;
    Some((axis, angle))
}

/// Works for both angular and linear motors.
///
/// If you don't want the motor to drive both the position and velocity, the error for the free one should be set to 0.
///
/// `w_sum` is the sum of the generalized inverse masses of the involved bodies.
///
/// Returns the `delta_lagrange`, which is the change in magnitude of the impulse vector along whatever axis the motor should drive.
/// Comparable to the `compute_lagrange_update` method.
fn compute_motor_lagrange_update(
    model: &MotorModel,
    position_error: f32,
    velocity_error: f32,
    max_torque_or_force: f32,
    w_sum: f32,
    dt: f32,
) -> Option<f32> {
    let target_velocity_change = match model {
        MotorModel::SpringDamper {
            frequency,
            damping_ratio,
        } => {
            // Implicit Euler formulation for stable spring-damper behavior.
            let omega = TAU * frequency;
            let omega_sq = omega * omega;
            let two_zeta_omega = 2.0 * damping_ratio * omega;
            let inv_denominator = 1.0 / (1.0 + two_zeta_omega * dt + omega_sq * dt * dt);
            (omega_sq * position_error + two_zeta_omega * velocity_error) * dt * inv_denominator
        }
        MotorModel::ForceBased { stiffness, damping } => {
            // Velocity change = (stiffness * pos_error + damping * vel_error) * inv_mass
            (stiffness * position_error + damping * velocity_error) * w_sum
        }
        MotorModel::AccelerationBased { stiffness, damping } => {
            damping * velocity_error + stiffness * position_error * dt
        }
    };

    let correction = target_velocity_change * dt;
    if correction.abs() <= f32::EPSILON || w_sum <= f32::EPSILON {
        return None;
    }

    let delta_lagrange = correction / w_sum;

    // Clamp to limit instantaneous torque or force per substep.
    let delta_lagrange = if max_torque_or_force < f32::MAX && max_torque_or_force > 0.0 {
        let max_delta = max_torque_or_force * dt * dt;
        delta_lagrange.clamp(-max_delta, max_delta)
    } else {
        delta_lagrange
    };

    Some(delta_lagrange)
}
