use std::{f32::consts::TAU, ops::Range};

use avian3d::prelude::TransformEasingSystems;
use bevy::{
    ecs::{lifecycle::HookContext, world::DeferredWorld},
    math::FloatPow,
    prelude::*,
};
use bevy_enhanced_input::prelude::*;

pub fn plugin(app: &mut App) {
    app.add_systems(
        RunFixedMainLoop,
        (
            // copy_camera_to_character_look.in_set(RunFixedMainLoopSystems::BeforeFixedMainLoop),
            (translate_cameras, smooth_zoom_cameras)
                .after(TransformEasingSystems::UpdateEasingTick),
        ),
    )
    .add_observer(zoom_cameras)
    .add_observer(rotate_cameras)
    .add_input_context::<CameraController>();
}

/// Input context for controlling an orbiting camera
#[derive(Component, Reflect, Default)]
#[reflect(Component, Default)]
pub struct CameraController;

/// Action with a `Vec2` output that rotates an orbiting camera.
/// Should typically be bound to mouse motion or an analogue stick.
#[derive(Debug, InputAction)]
#[action_output(Vec2)]
pub struct RotateCamera;

/// Action with a `Vec2` output that changes the orbit radius of an orbiting camera.
/// Should typically be bound to mouse wheel.
#[derive(Debug, InputAction)]
#[action_output(Vec2)]
pub struct ZoomCamera;

/// Component that controls the behaviour of an orbit camera
#[derive(Component)]
#[component(on_add = also_add_smoothed_distance)]
pub struct CameraOrbitConfig {
    /// Percentage change in the zoom level for each unit of zoom output by the [`ZoomCamera`] action
    pub percent: f32,
    /// Rate at which the camera is smooth nudged towards a changed orbit distance
    pub decay_rate: f32,
    /// The distance at which the camera orbits the target
    pub distance: f32,
    /// Upper and lower bounds on the orbit distance
    pub distance_clamp: Range<f32>,
}

impl CameraOrbitConfig {
    pub fn new(percent: f32, decay_rate: f32, distance: f32, distance_clamp: Range<f32>) -> Self {
        Self {
            percent,
            decay_rate,
            distance,
            distance_clamp,
        }
    }
}

impl Default for CameraOrbitConfig {
    fn default() -> Self {
        Self::new(0.05, 20.0, 7.5, 0.0..50.0)
    }
}

/// The actual distance the camera is from the target, gets smooth nudged towards the exposed distance to avoid snapping
#[derive(Component)]
struct CameraOrbitSmoothedDistance(f32);

/// Doing it like this with the smoothed distance as a separate component type allows `CameraOrbitConfig` to have only `pub` fields,
/// which makes it more ergonomic to use, with struct update syntax and the like.
fn also_add_smoothed_distance(mut world: DeferredWorld, HookContext { entity, .. }: HookContext) {
    let distance = world.get::<CameraOrbitConfig>(entity).unwrap().distance;
    world
        .commands()
        .entity(entity)
        .insert(CameraOrbitSmoothedDistance(distance));
}

/// Component for a camera that is orbiting around the position of the related entity
#[derive(Component)]
#[require(Transform, CameraOrbitConfig)]
#[relationship(relationship_target = BeingOrbitedByCameras)]
pub struct CameraOrbiting(Entity);

impl CameraOrbiting {
    pub fn new(target: Entity) -> Self {
        Self(target)
    }
}

/// Component for an entity that is being orbited by one or more cameras
#[derive(Component)]
#[require(Transform)]
#[relationship_target(relationship = CameraOrbiting)]
pub struct BeingOrbitedByCameras(Vec<Entity>);

/// Component for an orbiting camera that points to an offset position for the camera to look at instead of the orbit locus.
/// Useful for e.g. having the camera look over the shoulder of a character, rather than looking directly at their center of mass.
#[derive(Component)]
#[require(Transform)]
#[relationship(relationship_target = ShoulderHintForCameras)]
pub struct CameraShoulderHint(Entity);

impl CameraShoulderHint {
    pub fn new(target: Entity) -> Self {
        Self(target)
    }
}

/// Component for an entity that defines the offset position for one or more orbit cameras.
#[derive(Component)]
#[require(Transform)]
#[relationship_target(relationship = CameraShoulderHint)]
pub struct ShoulderHintForCameras(Vec<Entity>);

// fn copy_camera_to_character_look(
//     cameras: Query<(&Transform, &CameraOrbiting), With<CameraController>>,
//     mut character_looks: Query<&mut CharacterLook>,
// ) {
//     for (transform, &CameraOrbiting(entity)) in cameras.iter() {
//         let Ok(mut character_look) = character_looks.get_mut(entity) else {
//             warn_once!("Camera controller is not looking at character controller");
//             continue;
//         };

//         *character_look = CharacterLook::from_quat(transform.rotation);
//     }
// }

fn zoom_cameras(
    zoom: On<Fire<ZoomCamera>>,
    mut camera: Query<(&mut CameraOrbitConfig, Option<&CameraShoulderHint>)>,
    shoulder_hint_transform: Query<&Transform>,
) {
    let Ok((mut config, shoulder_hint)) = camera.get_mut(zoom.context) else {
        warn!("ZoomCamera fired for entity with no CameraOrbitDistance");
        return;
    };

    if let Some(shoulder_hint) = shoulder_hint {
        // ShoulderHintForCameras requires Transform so this should always succeed
        let shoulder_hint = shoulder_hint_transform.get(shoulder_hint.0).unwrap();
        // Trying to go closer than this causes issues, so prevent that from happening
        let min_distance = shoulder_hint.translation.length().next_up();
        config.distance_clamp.start = config.distance_clamp.start.max(min_distance);
    }

    let delta = zoom.value.y;
    config.distance = (config.distance * (config.percent + 1.0).powf(-delta))
        .clamp(config.distance_clamp.start, config.distance_clamp.end);
}

fn smooth_zoom_cameras(
    mut cameras: Query<(&CameraOrbitConfig, &mut CameraOrbitSmoothedDistance)>,
    time: Res<Time>,
) {
    for (config, mut smoothed_distance) in cameras.iter_mut() {
        let target = config.distance;
        let decay_rate = config.decay_rate;
        smoothed_distance
            .0
            .smooth_nudge(&target, decay_rate, time.delta_secs());
    }
}

fn rotate_cameras(rotate: On<Fire<RotateCamera>>, mut camera: Query<&mut Transform>) {
    let Ok(mut transform) = camera.get_mut(rotate.context) else {
        warn!("RotateCamera fired for entity with no Transform");
        return;
    };

    let delta_pitch = -rotate.value.y.to_radians();
    let delta_yaw = -rotate.value.x.to_radians();

    let (yaw, pitch, roll) = transform.rotation.to_euler(EulerRot::YXZ);

    let yaw = yaw + delta_yaw;
    let pitch = (pitch + delta_pitch).clamp(-TAU / 4.0 + 0.01, TAU / 4.0 - 0.01);
    let roll = 0.0;
    // let roll = roll + delta_roll;

    transform.rotation = Quat::from_euler(EulerRot::YXZ, yaw, pitch, roll);
}

fn translate_cameras(
    mut camera: Query<(
        &mut Transform,
        &CameraOrbiting,
        &CameraOrbitSmoothedDistance,
        Option<&CameraShoulderHint>,
    )>,
    other_transforms: Query<&Transform, Without<CameraOrbiting>>,
) {
    for (
        mut transform,
        &CameraOrbiting(entity),
        CameraOrbitSmoothedDistance(distance),
        shoulder_hint,
    ) in camera.iter_mut()
    {
        // `BeingOrbitedByCameras` requires `Transform` so this should always succeed
        let target = other_transforms.get(entity).unwrap();
        // let distance = transform.translation.distance(target.translation);

        let mut shoulder_hint = shoulder_hint
            .and_then(|&CameraShoulderHint(entity)| {
                other_transforms
                    .get(entity)
                    .inspect_err(|_| {
                        warn!("Entity has both ShoulderHintForCameras and CameraOrbiting")
                    })
                    .ok()
            })
            .map(|transform| transform.translation)
            .unwrap_or_default();

        // Offset from the shoulder hint onto the surface of the sphere with the radius of the orbit distance
        // In other words, this ensures that this vector has length equal to the orbit distance
        shoulder_hint.z =
            (distance.squared() - shoulder_hint.x.squared() - shoulder_hint.y.squared()).sqrt();

        let direction = transform.rotation * shoulder_hint;
        transform.translation = target.translation + direction;
    }
}
