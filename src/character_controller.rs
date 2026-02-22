use avian3d::prelude::*;
use bevy::prelude::*;
use bevy_enhanced_input::prelude::*;

#[derive(Component, Default)]
#[require(AccumulatedInput, RigidBody::Dynamic, LockedAxes::ROTATION_LOCKED)]
pub struct CharacterController;

#[derive(Debug, InputAction)]
#[action_output(Vec2)]
pub struct Walk;

#[derive(Debug, InputAction)]
#[action_output(bool)]
pub struct Jump;

#[derive(Debug, InputAction)]
#[action_output(bool)]
pub struct Crouch;

#[derive(Debug, InputAction)]
#[action_output(bool)]
pub struct PullObject;

#[derive(Debug, InputAction)]
#[action_output(bool)]
pub struct DropObject;

#[derive(Debug, InputAction)]
#[action_output(bool)]
pub struct ThrowObject;

/// Component for a character that points to the forward direction for the character.
/// This controls the direction the character looks towards, and the relative direction of movement.
#[derive(Component)]
#[require(Transform)]
#[relationship(relationship_target = LookHintForCharacters)]
pub struct CharacterLookHint(Entity);

impl CharacterLookHint {
    pub fn new(target: Entity) -> Self {
        Self(target)
    }
}

/// Component for an entity that defines the look direction for one or more characters
#[derive(Component)]
#[require(Transform)]
#[relationship_target(relationship = CharacterLookHint)]
pub struct LookHintForCharacters(Vec<Entity>);

/// Accumulates inputs that happen during the rest of the frame to be processed during `FixedUpdate`
#[derive(Component, Default)]
struct AccumulatedInput {
    walk: Vec2,
}

pub fn plugin(app: &mut App) {
    app.add_systems(FixedUpdate, process_input)
        .add_observer(accumulate_walk)
        .add_observer(cease_walk);
}

fn accumulate_walk(walk: On<Fire<Walk>>, mut accumulator: Query<&mut AccumulatedInput>) {
    if let Ok(mut accumulator) = accumulator.get_mut(walk.context) {
        accumulator.walk = walk.value;
    } else {
        warn!("Walk fired for entity with no AccumulatedInput");
    }
}

fn cease_walk(walk: On<Complete<Walk>>, mut accumulator: Query<&mut AccumulatedInput>) {
    if let Ok(mut accumulator) = accumulator.get_mut(walk.context) {
        accumulator.walk = walk.value;
    } else {
        warn!("Walk completed for entity with no AccumulatedInput");
    }
}

fn process_input(
    mut controllers: Query<(
        &AccumulatedInput,
        &Transform,
        Forces,
        &ColliderMassProperties,
        Option<&CharacterLookHint>,
    )>,
    look_hint_transform: Query<&Transform>,
) {
    for (input, transform, mut forces, mass, look_hint) in controllers.iter_mut() {
        // `LookHintForCharacters` requires `Transform` so this unwrap should always succeed
        let look_hint = look_hint
            .map(|entity| look_hint_transform.get(entity.0).unwrap())
            .unwrap_or(transform);
        let direction = Vec3::new(input.walk.x, 0.0, -input.walk.y);
        let direction = look_hint.rotation * direction;
        let direction = direction.xz();
        let speed = 8.0;
        let target = direction.normalize_or_zero() * speed;

        let current = forces.linear_velocity().xz();

        let delta = (target - current).normalize_or_zero() * speed;

        // Time in seconds to go from current velocity to target velocity
        let accel_time = 0.2;

        let accel = delta / accel_time;
        let force = accel * mass.mass;

        forces.apply_local_force(Vec3::new(force.x, 0.0, force.y));
    }
}
