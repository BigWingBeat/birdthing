use avian3d::{PhysicsPlugins, interpolation::PhysicsInterpolationPlugin};
use bevy::{app::PluginGroupBuilder, prelude::*, scene::SceneInstanceReady};
use bevy::{
    asset::AssetMetaCheck,
    ecs::{lifecycle::HookContext, world::DeferredWorld},
};
use bevy_ahoy::{CharacterLook, prelude::*};
use bevy_enhanced_input::prelude::*;
use bevy_inspector_egui::{bevy_egui::EguiPlugin, quick::WorldInspectorPlugin};
use bevy_skein::SkeinPlugin;

use crate::camera::{CameraController, CameraLookingAt, OrbitCamera};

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
        .add_observer(init_camera_controller)
        .run();
}

#[derive(Component, Reflect, Default)]
#[reflect(Component, Default)]
#[require(CharacterLook)]
#[component(on_add = on_add_player_controller)]
struct PlayerController;

fn on_add_player_controller(mut world: DeferredWorld, HookContext { entity, .. }: HookContext) {
    let mut commands = world.commands();

    commands.entity(entity).insert((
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
}

/// The order that scene entities are spawned in is inconsistent, so for relationships we need to wait until everything has been spawned
fn init_camera_controller(
    _: On<SceneInstanceReady>,
    mut commands: Commands,
    camera_controller: Single<Entity, With<CameraController>>,
    player_controller: Single<Entity, With<PlayerController>>,
) {
    commands.entity(*camera_controller).insert((
        CameraLookingAt::new(*player_controller),
        actions!(
            CameraController[
                (
                    Action::<OrbitCamera>::new(),
                    Bindings::spawn((
                        Spawn((Binding::mouse_motion(), Scale::splat(0.07))),
                        Axial::right_stick().with((Scale::splat(4.0), DeadZone::default())),
                    ))
                ),
            ]
        ),
    ));
}

fn setup(mut commands: Commands, asset_server: Res<AssetServer>) {
    commands.spawn((
        Name::new("scene root"),
        SceneRoot(asset_server.load(GltfAssetLabel::Scene(0).from_asset("scene.glb"))),
    ));
}
