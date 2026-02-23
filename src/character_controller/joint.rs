use avian3d::{
    dynamics::{
        joints::EntityConstraint,
        solver::{
            solver_body::{SolverBody, SolverBodyInertia},
            xpbd::{
                AngularConstraint, PositionConstraint, XpbdConstraint, XpbdConstraintSolverData,
                XpbdSolverSystems, compute_lagrange_update, prepare_xpbd_joint, solve_xpbd_joint,
            },
        },
    },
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
    body: Entity,
    foot: Entity,
    rest_distance: f32,
    compliance: f32,
}

/// Solver data for the [`CenterDistanceConstraint`].
#[derive(Component, Default)]
pub struct CharacterLegConstraintSolverData {
    /// The world-space vector from the center of mass of body 1
    /// to the center of mass of body 2.
    center_difference: Vec3,
    /// The rotation difference between the two bodies.
    rotation_difference: Quat,
}

impl XpbdConstraintSolverData for CharacterLegConstraintSolverData {}

impl CharacterLegConstraint {
    /// Creates a new [`CenterDistanceConstraint`] with the given entities and rest distance.
    /// The compliance is set to `0.0` by default.
    pub const fn new(body: Entity, foot: Entity, rest_distance: f32, compliance: f32) -> Self {
        Self {
            body,
            foot,
            rest_distance,
            compliance,
        }
    }
}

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
        solver_data.rotation_difference = body.rotation.0;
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
        let difference = body.delta_rotation.0 * solver_data.rotation_difference;
        let difference = Vec3::Y.cross(difference * Vec3::NEG_Y);

        self.align_orientation(
            body,
            foot,
            inv_inertia_body,
            inv_inertia_foot,
            difference,
            0.0,
            self.compliance,
            dt,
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

        // Try to stay vertically upright
        let mut total_correction = Vec3::ZERO;
        let limiter = DistanceLimit::new(self.rest_distance, f32::MAX);
        total_correction += limiter.compute_correction_along_axis(center_difference, Vec3::NEG_Y);
        let limiter = DistanceLimit::ZERO;
        total_correction += limiter.compute_correction_along_axis(center_difference, Vec3::X);
        total_correction += limiter.compute_correction_along_axis(center_difference, Vec3::Z);

        // The current separation distance
        // let distance = center_difference.length();

        // The value of the constraint function. When this is zero, the constraint is satisfied,
        // and the distance between the bodies is the rest length.
        // let c = distance - self.rest_distance;
        let c = total_correction.length();

        // Avoid division by zero and unnecessary computation.
        // if distance <= 0.0 || c == 0.0 {
        //     return;
        // }

        if c <= f32::EPSILON {
            return;
        }

        // The opposite of the normalized center difference.
        // This is the gradient of the constraint function.
        // let force_direction = -center_difference / distance;
        let force_direction = total_correction / c;

        // The world-space anchor points relative to the centers of mass of the bodies.
        // In this case, the offset from the center of mass is just zero.
        let r1 = Vec3::ZERO;
        let r2 = Vec3::ZERO;

        // Compute generalized inverse masses (method from PositionConstraint).
        // In this case, the offset from the center of mass is zero.
        let w1 = PositionConstraint::compute_generalized_inverse_mass(
            self,
            inv_mass_body.max_element(),
            inv_angular_inertia_body,
            r1,
            force_direction,
        );
        let w2 = PositionConstraint::compute_generalized_inverse_mass(
            self,
            inv_mass_foot.max_element(),
            inv_angular_inertia_foot,
            r2,
            force_direction,
        );

        // Compute the Lagrange multiplier update, essentially the signed magnitude of the correction.
        let lagrange = 0.0;
        let force_magnitude = compute_lagrange_update(lagrange, c, &[w1, w2], self.compliance, dt);

        // Compute the positional impulse.
        let impulse = force_magnitude * force_direction;

        // Apply the positional correction (method from PositionConstraint).
        self.apply_positional_impulse(body, foot, body_inertia, foot_inertia, impulse, r1, r2);
    }
}

impl PositionConstraint for CharacterLegConstraint {}

impl AngularConstraint for CharacterLegConstraint {}

impl MapEntities for CharacterLegConstraint {
    fn map_entities<M: EntityMapper>(&mut self, entity_mapper: &mut M) {
        self.body = entity_mapper.get_mapped(self.body);
        self.foot = entity_mapper.get_mapped(self.foot);
    }
}
