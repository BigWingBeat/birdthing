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

/// Accumulates inputs that happen during the rest of the frame to be processed during `FixedUpdate`
#[derive(Component, Default)]
struct AccumulatedInput {
    walk: Vec2,
}

pub fn plugin(app: &mut App) {
    app.add_systems(FixedUpdate, process_input)
        .add_observer(accumulate_walk);
}

fn accumulate_walk(walk: On<Fire<Walk>>, mut accumulator: Query<&mut AccumulatedInput>) {
    if let Ok(mut accumulator) = accumulator.get_mut(walk.context) {
        accumulator.walk = walk.value;
    } else {
        warn!("Walk fired for entity with no AccumulatedInput");
    }
}

fn process_input(mut controllers: Query<(&AccumulatedInput, &mut LinearVelocity)>) {
    for (input, mut velocity) in controllers.iter_mut() {
        velocity.x = input.walk.x;
        velocity.z = input.walk.y;
    }
}
