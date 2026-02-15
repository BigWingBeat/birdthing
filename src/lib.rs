use avian3d::{PhysicsPlugins, interpolation::PhysicsInterpolationPlugin};
use bevy::asset::AssetMetaCheck;
use bevy::{app::PluginGroupBuilder, prelude::*, scene::SceneInstanceReady};
use bevy_ahoy::{CharacterLook, prelude::*};
use bevy_enhanced_input::prelude::{Press, *};
use bevy_inspector_egui::{bevy_egui::EguiPlugin, quick::WorldInspectorPlugin};
use bevy_skein::SkeinPlugin;

use crate::camera::{
    CameraController, CameraOrbitConfig, CameraOrbiting, CameraShoulderHint, RotateCamera,
    ZoomCamera,
};

mod camera;
mod capture_cursor;

struct Plugins;

impl PluginGroup for Plugins {
    fn build(self) -> PluginGroupBuilder {
        PluginGroupBuilder::start::<Self>()
            .add(camera::plugin)
            .add(capture_cursor::plugin)
    }
}

pub fn main() {
    App::new()
        .add_plugins((
            DefaultPlugins.set(AssetPlugin {
                // Wasm builds will check for meta files (that don't exist) if this isn't set.
                // This causes errors and even panics in web builds on itch.
                // See https://github.com/bevyengine/bevy_github_ci_template/issues/48.
                meta_check: AssetMetaCheck::Never,
                ..default()
            }),
            EguiPlugin::default(),
            WorldInspectorPlugin::new(),
            EnhancedInputPlugin,
            SkeinPlugin::default(),
            PhysicsPlugins::default().set(PhysicsInterpolationPlugin::interpolate_all()),
            AhoyPlugins::default(),
            Plugins,
        ))
        .add_input_context::<PlayerController>()
        .add_systems(Startup, setup)
        .add_observer(init_player_and_camera)
        .run();
}

#[derive(Component, Reflect, Default)]
#[reflect(Component, Default)]
#[require(CharacterLook)]
struct PlayerController;

#[derive(Component, Reflect, Default)]
#[reflect(Component, Default)]
#[require(Transform)]
struct SceneCameraShoulderHint;

fn setup(mut commands: Commands, asset_server: Res<AssetServer>) {
    commands.spawn((
        Name::new("scene root"),
        SceneRoot(asset_server.load(GltfAssetLabel::Scene(0).from_asset("scene.glb"))),
    ));
}

/// The order that scene entities are spawned in is inconsistent, so for relationships we need to wait until everything has been spawned
fn init_player_and_camera(
    _: On<SceneInstanceReady>,
    mut commands: Commands,
    player_controller: Single<(Entity, &Transform), With<PlayerController>>,
    shoulder_hint: Option<Single<Entity, With<SceneCameraShoulderHint>>>,
) {
    commands.entity(player_controller.0).insert((
        CharacterController::default(),
        actions!(PlayerController[
            (
                Action::<Movement>::new(),
                DeadZone::default(),
                Bindings::spawn((
                    Cardinal::wasd_keys(),
                    Axial::left_stick()
                ))
            ),
            (
                Action::<Jump>::new(),
                bindings![KeyCode::Space,  GamepadButton::South],
            ),
            (
                Action::<Crouch>::new(),
                bindings![KeyCode::ControlLeft, GamepadButton::LeftTrigger2],
            ),
        ]),
    ));

    let orbit_distance = 7.5;

    let mut transform = *player_controller.1;
    transform.translation += transform.back() * orbit_distance;

    let mut camera = commands.spawn((
        transform,
        Camera3d::default(),
        CameraOrbiting::new(player_controller.0),
        CameraOrbitConfig {
            distance: orbit_distance,
            ..default()
        },
        CameraController,
        actions!(
            CameraController[
                (
                    Action::<RotateCamera>::new(),
                    Bindings::spawn((
                        Spawn((Binding::mouse_motion(), Scale::splat(0.07))),
                        Axial::right_stick().with((Scale::splat(4.0), DeadZone::default())),
                    ))
                ),
                (
                    Action::<ZoomCamera>::new(),
                    Bindings::spawn((
                        Spawn((Binding::mouse_wheel(), Scale::splat(1.0))),
                    )),
                )
            ]
        ),
    ));

    if let Some(shoulder_hint) = shoulder_hint {
        info!("Shoulder hint exists");
        camera.insert(CameraShoulderHint::new(*shoulder_hint));
    }
}
