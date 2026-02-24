use avian3d::prelude::*;
use bevy::{prelude::*, scene::SceneInstanceReady};
use bevy_enhanced_input::prelude::*;

use crate::character_controller::joint::CharacterLegConstraint;

mod joint;

#[derive(Component, Default)]
#[require(AccumulatedInput, RigidBody::Dynamic)]
pub struct CharacterController;

/// Marker component for central body of a character.
/// Feet are related by being added as siblings of the body to a mutual parent entity
#[derive(Component, Default, Reflect)]
#[reflect(Component, Default)]
pub struct Body;

/// Marker component for a foot of a character
/// Bodies are related by being added as siblings of the feet to a mutual parent entity
#[derive(Component, Default, Reflect)]
#[reflect(Component, Default)]
pub struct Foot;

/// Relationship for a body that points to sibling feet
#[derive(Component)]
#[relationship_target(relationship = FootOf)]
struct Feet(Vec<Entity>);

/// Relationship for a foot that points to the sibling body
#[derive(Component)]
#[relationship(relationship_target = Feet)]
struct FootOf(Entity);

impl FootOf {
    pub fn new(target: Entity) -> Self {
        Self(target)
    }
}

#[derive(Component)]
struct Leg;

#[derive(Component)]
struct LegJoint(Entity);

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
    app.add_plugins(joint::plugin)
        .add_systems(FixedUpdate, process_input)
        .add_observer(accumulate_walk)
        .add_observer(cease_walk);
}

pub fn join_bodies_and_feet(
    _: On<SceneInstanceReady>,
    mut commands: Commands,
    bodies: Query<Entity, With<Body>>,
    feet: Query<Entity, With<Foot>>,
    siblings: Query<(Option<&ChildOf>, Option<&Children>)>,
) {
    for foot in feet.iter() {
        let mut found_body = false;
        for sibling in siblings.iter_siblings(foot) {
            if let Ok(body) = bodies.get(sibling) {
                if found_body {
                    warn!("Foot has multiple sibling bodies");
                } else {
                    info!("found foot and body");
                }
                commands
                    .entity(foot)
                    .insert((Friction::new(10.0), FootOf::new(body)));
                let joint = commands
                    .spawn((
                        Leg,
                        CharacterLegConstraint::new(
                            body,
                            foot,
                            1.5,
                            MotorModel::SpringDamper {
                                frequency: 5.0,
                                damping_ratio: 1.0,
                            },
                            f32::MAX,
                            f32::MAX,
                        ),
                        DistanceJoint::new(body, foot).with_limits(0.0, 3.0),
                        // PrismaticJoint::new(body, foot)
                        //     .with_slider_axis(Vec3::NEG_Y)
                        //     .with_limits(0.0, 3.0)
                        //     .with_limit_compliance(10.0),
                        // .with_motor(
                        //     LinearMotor::default()
                        //         .with_max_force(2.0)
                        //         .with_target_position(1.25),
                        // ),
                    ))
                    .id();
                commands.entity(body).insert(LegJoint(joint));
                found_body = true;
            }
        }

        if !found_body {
            warn!("Foot doesn't have any sibling bodies");
        }
    }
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
    controllers: Query<
        (
            &AccumulatedInput,
            &Transform,
            &LegJoint,
            Option<&CharacterLookHint>,
        ),
        Without<Leg>,
    >,
    mut joints: Query<&mut CharacterLegConstraint, With<Leg>>,
    look_hint_transform: Query<&Transform, Without<Leg>>,
) {
    for (input, transform, joint, look_hint) in controllers.iter() {
        let Ok(mut joint) = joints.get_mut(joint.0) else {
            warn!("LegJoint points to entity without CharacterLegConstraint");
            continue;
        };

        // `LookHintForCharacters` requires `Transform` so this unwrap should always succeed
        let look_hint = look_hint
            .map(|entity| look_hint_transform.get(entity.0).unwrap())
            .unwrap_or(transform);
        let input = Vec3::new(input.walk.x, 0.0, -input.walk.y);
        let (angle, _, _) = look_hint.rotation.to_euler(EulerRot::YXZ);
        let direction = input.rotate_y(angle);

        let speed = 8.0;
        let target = direction.normalize_or_zero() * speed;

        joint.target_velocity = target;
        joint.target_forward = *look_hint.forward();
    }
}
