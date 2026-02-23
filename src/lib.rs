use avian3d::{
    PhysicsPlugins,
    interpolation::PhysicsInterpolationPlugin,
    prelude::{Physics, PhysicsTime},
};
use bevy::asset::AssetMetaCheck;
use bevy::{app::PluginGroupBuilder, prelude::*, scene::SceneInstanceReady};
use bevy_enhanced_input::prelude::{Press, *};
use bevy_inspector_egui::{bevy_egui::EguiPlugin, quick::WorldInspectorPlugin};
use bevy_skein::SkeinPlugin;

use crate::{
    camera::{
    CameraController, CameraOrbitConfig, CameraOrbiting, CameraShoulderHint, RotateCamera,
    ZoomCamera,
    },
    character_controller::{
        CharacterController, CharacterLookHint, Crouch, DropObject, Jump, PullObject, ThrowObject,
        Walk, join_bodies_and_feet,
    },
};

mod camera;
mod capture_cursor;
mod character_controller;

struct Plugins;

impl PluginGroup for Plugins {
    fn build(self) -> PluginGroupBuilder {
        PluginGroupBuilder::start::<Self>()
            .add(camera::plugin)
            .add(capture_cursor::plugin)
            .add(character_controller::plugin)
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
            Plugins,
        ))
        .add_input_context::<PlayerController>()
        .add_systems(Startup, (pause_physics, spawn_level))
        .add_observer(spawn_player)
        .run();
}

#[derive(Component, Reflect, Default)]
#[reflect(Component, Default)]
// #[require(CharacterLook)]
#[require(CharacterController)]
struct PlayerController;

#[derive(Component, Reflect, Default)]
#[reflect(Component, Default)]
#[require(Transform)]
struct ScenePlayerSpawnRoot;

#[derive(Component, Reflect, Default)]
#[reflect(Component, Default)]
#[require(Transform)]
struct SceneCameraShoulderHint;

/// Scenes take a bit of time to fully load in, physics can progress during that time and cause issues
fn pause_physics(mut time: ResMut<Time<Physics>>) {
    time.pause();
}

fn spawn_level(mut commands: Commands, asset_server: Res<AssetServer>) {
    commands.spawn((
        Name::new("scene root"),
        SceneRoot(asset_server.load(GltfAssetLabel::Scene(0).from_asset("scene.glb"))),
    ));
}

fn spawn_player(
    spawn: On<Add, ScenePlayerSpawnRoot>,
    mut commands: Commands,
    transform: Query<&Transform>,
    asset_server: Res<AssetServer>,
) {
    // `ScenePlayerSpawnRoot` requires `Transform` so this unwrap should always succeed
    let &transform = transform.get(spawn.entity).unwrap();
    commands
        .spawn((
            Name::new("player root"),
            transform,
            SceneRoot(
                asset_server.load(GltfAssetLabel::Scene(0).from_asset("player_character.glb")),
            ),
        ))
        // The order that scene entities are spawned in is inconsistent, so for relationships we need to wait until everything has been spawned
        .observe(join_bodies_and_feet)
        .observe(init_player_and_camera);
}

fn init_player_and_camera(
    _: On<SceneInstanceReady>,
    mut commands: Commands,
    player_controller: Single<(Entity, &Transform), With<PlayerController>>,
    shoulder_hint: Option<Single<Entity, With<SceneCameraShoulderHint>>>,
    mut time: ResMut<Time<Physics>>,
) {
    // After this observer runs the player has been fully set up and spawned, so resuming physics simulation should be safe
    time.unpause();

    let orbit_distance = 7.5;

    let mut camera = *player_controller.1;
    camera.translation += camera.back() * orbit_distance;

    let mut camera = commands.spawn((
        camera,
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
        camera.insert(CameraShoulderHint::new(*shoulder_hint));
    }

    let camera = camera.id();
    commands.entity(player_controller.0).insert((
        CharacterLookHint::new(camera),
        // PickupConfig {
        // prop_filter: SpatialQueryFilter::from_mask(CollisionLayer::Prop),
        // actor_filter: SpatialQueryFilter::from_mask(CollisionLayer::Player),
        // obstacle_filter: SpatialQueryFilter::from_mask(CollisionLayer::Default),
        // hold: PickupHoldConfig {
        //     preferred_distance: 0.9,
        //     linear_velocity_easing: 0.8,
        //     ..default()
        // },
        // pull: PickupPullConfig {
        //     max_prop_mass: 1000.0,
        //     ..default()
        // },
        //     ..default()
        // },
        actions!(PlayerController[
            (
                Action::<Walk>::new(),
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
