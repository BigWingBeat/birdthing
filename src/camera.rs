use std::{f32::consts::TAU, ops::Range};

use avian3d::prelude::TransformEasingSystems;
use bevy::prelude::*;
use bevy_ahoy::CharacterLook;
use bevy_enhanced_input::prelude::*;

pub fn plugin(app: &mut App) {
    app.add_systems(
        RunFixedMainLoop,
        (
            copy_camera_to_character_look.in_set(RunFixedMainLoopSystems::BeforeFixedMainLoop),
            translate_cameras.after(TransformEasingSystems::UpdateEasingTick),
        ),
    )
    .add_observer(orbit_cameras)
    .add_input_context::<CameraController>();
}

/// Input context for controlling a camera
#[derive(Component, Reflect, Default)]
#[reflect(Component, Default)]
pub struct CameraController;

/// Action with a `Vec2` output that orbits a camera around its look target.
/// Should typically be bound to mouse motion or an analogue stick.
#[derive(Debug, InputAction)]
#[action_output(Vec2)]
pub struct OrbitCamera;

/// Action with a `Vec2` output that changes the follow distance of a camera.
/// Should typically be bound to mouse wheel.
#[derive(Debug, InputAction)]
#[action_output(Vec2)]
pub struct ZoomCamera;

/// The position in space that a camera will try to follow and look towards.
#[derive(Component)]
#[require(Transform)]
#[relationship_target(relationship = CameraLookingAt)]
pub struct CameraLookTarget(Vec<Entity>);

/// A camera that is trying to follow and look towards the specified position in space
#[derive(Component)]
#[require(Transform, CameraLookParameters)]
#[relationship(relationship_target = CameraLookTarget)]
pub struct CameraLookingAt(Entity);

impl CameraLookingAt {
    pub fn new(target: Entity) -> Self {
        Self(target)
    }
}

/// A component that controls how a camera behaves when trying to follow and look at a target.
#[derive(Component)]
pub struct CameraLookParameters {
    /// The allowed range of distances that the camera will try to stay within, relative to the target.
    follow_distance: Range<f32>,
    /// A relative translation that is applied to the camera position after most other calculations.
    /// Behaves similarly to the Blender's "Orbit Around Selection" setting.
    pivot_offset: Vec3,
}

impl Default for CameraLookParameters {
    fn default() -> Self {
        Self {
            follow_distance: 9.5..10.5,
            pivot_offset: Vec3::ZERO,
        }
    }
}

fn copy_camera_to_character_look(
    cameras: Query<(&Transform, &CameraLookingAt), With<CameraController>>,
    mut character_looks: Query<&mut CharacterLook>,
) {
    for (transform, &CameraLookingAt(entity)) in cameras.iter() {
        let Ok(mut character_look) = character_looks.get_mut(entity) else {
            warn_once!("Camera controller is not looking at character controller");
            continue;
        };

        *character_look = CharacterLook::from_quat(transform.rotation);
    }
}

fn orbit_cameras(
    orbit: On<Fire<OrbitCamera>>,
    mut camera: Query<(&mut Transform, &CameraLookingAt)>,
    target: Query<&Transform, Without<CameraLookingAt>>,
) {
    let Ok((mut transform, &CameraLookingAt(entity))) = camera.get_mut(orbit.context) else {
        warn!("OrbitCamera fired for entity with no Transform component");
        return;
    };

    let Ok(target) = target.get(entity) else {
        warn!("OrbitCamera fired for entity with invalid look target");
        return;
    };

    let distance = transform.translation.distance(target.translation);

    let delta_pitch = -orbit.value.y.to_radians();
    let delta_yaw = -orbit.value.x.to_radians();

    let (yaw, pitch, roll) = transform.rotation.to_euler(EulerRot::YXZ);

    let yaw = yaw + delta_yaw;
    let pitch = (pitch + delta_pitch).clamp(-TAU / 4.0 + 0.01, TAU / 4.0 - 0.01);
    let roll = 0.0;
    // let roll = roll + delta_roll;

    transform.rotation = Quat::from_euler(EulerRot::YXZ, yaw, pitch, roll);
    transform.translation = target.translation - transform.forward() * distance;
}

fn translate_cameras(
    mut cameras: Query<(&mut Transform, &CameraLookingAt, &CameraLookParameters)>,
    targets: Query<&Transform, Without<CameraLookingAt>>,
) {
    for (mut transform, &CameraLookingAt(entity), parameters) in cameras.iter_mut() {
        let Ok(target) = targets.get(entity) else {
            warn_once!("Camera has invalid look target");
            continue;
        };

        let distance = (target.translation - transform.translation).dot(*transform.forward());
        let distance = distance.clamp(
            parameters.follow_distance.start,
            parameters.follow_distance.end,
        );

        transform.translation = target.translation - transform.forward() * distance;
    }
}
