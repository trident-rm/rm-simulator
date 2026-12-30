// SPDX-License-Identifier: MIT OR Apache-2.0
// Copyright (c) 2026 hxyulin <hxyulin@proton.me>
//! Extracted RMUC CAD scenery. Static instances are rigid; bound joints
//! follow the caller's scene state. Loading is asynchronous and reported
//! through `CadSceneStatus`. No rules, collision or scoring live here.
use crate::sync::{SceneInput, SceneSyncSet};
use bevy::{
    asset::{LoadState, RecursiveDependencyLoadState},
    prelude::*,
    world_serialization::WorldInstanceReady,
};
use std::collections::HashMap;

/// A source optical material driven by a caller-owned detector appearance.
///
/// ```
/// use bevy::prelude::Color;
/// use rm_sim_render::cad::CadTargetLight;
/// let light = CadTargetLight {
///     node: "source-detector".into(), target: 7,
///     source_color: Color::srgb(1., 0., 0.),
///     alternate_source_color: None,
/// };
/// assert_eq!(light.target, 7);
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct CadTargetLight {
    /// Exact glTF source-body node; only descendants of this node are eligible.
    pub node: String,
    /// Identity in [`crate::targets::TargetInput`].
    pub target: u64,
    /// Original optical tint; other materials on the same body remain unchanged.
    pub source_color: Color,
    /// Optional second CAD swatch for the same optical surface.
    pub alternate_source_color: Option<Color>,
}
/// What one imported glTF scene contributes, and how its nodes are treated.
#[derive(Clone, Debug, PartialEq)]
pub enum CadRole {
    /// Bind exported joint motion nodes by their stable extras.rm IDs.
    Semantic {
        /// glTF scene index inside the asset.
        scene: usize,
        /// Exported joints to bind, by `extras.rm.id`.
        joints: Vec<CadJoint>,
        /// Exact source optical surfaces, replacing filled detector overlays.
        target_lights: Vec<CadTargetLight>,
    },
    /// Rigid scenery in its source colours.
    Static,
}
/// A caller-owned link from rule state to an exported joint coordinate.
#[derive(Clone, Debug, PartialEq)]
pub enum JointDriver {
    /// Normalized position along the base dart target rail.
    DartTarget,
    /// Base opening endpoints for one team; 0 is red and 1 is blue.
    BaseOpening {
        /// Team slot whose gate this joint opens.
        team: usize,
    },
    /// Dart door endpoints for one team; 0 is red and 1 is blue.
    DartDoor {
        /// Team slot whose door this joint opens.
        team: usize,
    },
    /// Rune rotation for one rune.
    Rune {
        /// Index into `SceneState::runes`.
        index: u32,
        /// Multiplier applied to the rune angle, normally 1 or -1.
        sign: f32,
    },
    /// Outpost rotor angle for one outpost.
    Outpost {
        /// Index into `SceneState::outposts`.
        index: u32,
    },
}
/// One exported joint coordinate that the caller can drive.
#[derive(Clone, Debug, PartialEq)]
pub struct CadJoint {
    /// `extras.rm.id` of the imported node that carries the joint.
    pub id: String,
    /// Local axis in the node's own frame.
    pub axis: Vec3,
    /// True slides along `axis` in metres, false rotates about it in radians.
    pub prismatic: bool,
    /// Optional travel limits as `[min, max]` in metres or radians.
    pub limits: Option<[f32; 2]>,
    /// Caller-owned value that drives the joint; none holds it at zero.
    pub driver: Option<JointDriver>,
}
/// An imported joint node and the transform it rests at.
#[derive(Component)]
struct JointRest {
    binding: CadJoint,
    rest: Transform,
}

/// One CAD file to load, where to place it and what it contributes.
#[derive(Clone, Debug, PartialEq)]
pub struct CadInstance {
    /// Team paint for duplicated equipment; arena scenery keeps its CAD colours.
    pub team: Option<crate::TeamColor>,
    /// Path relative to the asset root, for example `rune.glb`.
    pub file: String,
    /// Placement in Bevy space, applied to the scene root.
    pub transform: Transform,
    /// What the scene contributes and how its nodes are treated.
    pub role: CadRole,
}

/// Loads and instances the CAD scenery, at most one asset per frame.
pub struct CadScenePlugin {
    /// Assets to load, in spawn order; indices must stay stable.
    pub instances: Vec<CadInstance>,
}
/// Initial scene instances, or instances supplied before loading begins.
/// Once spawning starts, callers must preserve existing instance indices.
#[derive(Resource)]
pub struct CadSceneConfig {
    /// Assets to load, in spawn order.
    pub instances: Vec<CadInstance>,
}
/// Asynchronous load progress, polled by the application.
#[derive(Resource)]
pub struct CadSceneStatus {
    /// Instances the plugin was configured with.
    pub expected: usize,
    /// Instances that have reported a ready event so far.
    pub loaded: usize,
    /// First fatal error; a failure stops further spawning.
    pub failed: Option<String>,
}
impl CadSceneStatus {
    /// Monotonic: a duplicate ready event must not latch loading off forever.
    pub fn ready(&self) -> bool {
        self.loaded >= self.expected
    }
}
/// A mesh entity loaded from field CAD, excluding procedural simulator visuals.
#[derive(Component)]
pub struct CadMesh;

/// Index of the spawned instance in the scene configuration.
#[derive(Component)]
pub struct CadRoot(
    /// Instance index in `CadSceneConfig::instances`.
    pub usize,
);

/// Caller-selected CAD instances replaced by articulated scenery.
#[derive(Resource, Default, PartialEq, Eq)]
pub struct HiddenCadInstances(pub std::collections::BTreeSet<usize>);

/// Whether the CAD scenery draws at all; hide it to look at overlays alone.
#[derive(Resource, Clone, Copy, Debug, PartialEq, Eq)]
pub struct SceneryVisibility(pub bool);
impl Plugin for CadScenePlugin {
    fn build(&self, app: &mut App) {
        app.insert_resource(CadSceneConfig {
            instances: self.instances.clone(),
        })
        .insert_resource(CadSceneStatus {
            expected: self.instances.len(),
            loaded: 0,
            failed: None,
        })
        .insert_resource(SceneryVisibility(true))
        .init_resource::<HiddenCadInstances>()
        .add_systems(Update, spawn)
        .add_observer(loaded)
        .add_systems(
            Update,
            (
                check_loading,
                sync_joints.after(SceneSyncSet),
                apply_scenery_visibility,
            ),
        );
    }
}

/// Show or hide every imported CAD root.
fn apply_scenery_visibility(
    shown: Res<SceneryVisibility>,
    hidden: Res<HiddenCadInstances>,
    mut roots: Query<(&CadRoot, &mut Visibility)>,
) {
    for (root, mut visibility) in &mut roots {
        visibility.set_if_neq(if shown.0 && !hidden.0.contains(&root.0) {
            Visibility::Inherited
        } else {
            Visibility::Hidden
        });
    }
}

/// Spawn at most one instance per frame to spread scene preparation out.
fn spawn(
    mut commands: Commands,
    server: Res<AssetServer>,
    config: Res<CadSceneConfig>,
    mut status: ResMut<CadSceneStatus>,
    mut next: Local<usize>,
    roots: Query<Entity, With<CadRoot>>,
) {
    if config.is_changed() {
        for root in &roots {
            commands.entity(root).despawn();
        }
        *next = 0;
        status.loaded = 0;
        status.failed = None;
    }
    status.expected = config.instances.len();
    if let Some(instance) = config.instances.get(*next) {
        let scene = match instance.role {
            CadRole::Semantic { scene, .. } => scene,
            _ => 0,
        };
        commands.spawn((
            WorldAssetRoot(
                server.load(GltfAssetLabel::Scene(scene).from_asset(instance.file.clone())),
            ),
            instance.transform,
            Visibility::default(),
            CadRoot(*next),
        ));
        *next += 1;
    }
}

/// Index a ready instance: tag meshes, bind joints and swap scenery materials.
#[allow(clippy::too_many_arguments)]
fn loaded(
    event: On<WorldInstanceReady>,
    roots: Query<&CadRoot>,
    children: Query<&Children>,
    handles: Query<&MeshMaterial3d<StandardMaterial>>,
    mesh_handles: Query<&Mesh3d>,
    names: Query<(&Name, &Transform)>,
    semantics: Query<(&bevy::gltf::GltfExtras, &Transform)>,
    config: Res<CadSceneConfig>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut commands: Commands,
    mut status: ResMut<CadSceneStatus>,
) {
    let Ok(root) = roots.get(event.entity) else {
        return;
    };
    for child in children.iter_descendants(event.entity) {
        if mesh_handles.contains(child) {
            commands.entity(child).insert(CadMesh);
        }
    }
    let Some(instance) = config.instances.get(root.0) else {
        return;
    };
    if let CadRole::Semantic {
        joints,
        target_lights,
        ..
    } = &instance.role
    {
        let mut bound = std::collections::HashSet::new();
        for child in children.iter_descendants(event.entity) {
            let Ok((extras, transform)) = semantics.get(child) else {
                continue;
            };
            let Ok(value) = serde_json::from_str::<serde_json::Value>(&extras.value) else {
                continue;
            };
            let Some(id) = value["rm"]["id"].as_str() else {
                continue;
            };
            if let Some(joint) = joints.iter().find(|j| j.id == id) {
                if !bound.insert(id.to_owned()) {
                    status.failed = Some(format!("{}: duplicate joint ID {id}", instance.file));
                    return;
                }
                commands.entity(child).insert(JointRest {
                    binding: joint.clone(),
                    rest: *transform,
                });
            }
        }
        if bound.len() != joints.len() {
            status.failed = Some(format!("{}: missing exported joint nodes", instance.file));
            return;
        }
        for light in target_lights {
            let mut found = 0;
            for node in children.iter_descendants(event.entity) {
                if !names
                    .get(node)
                    .is_ok_and(|(name, _)| name.as_str() == light.node)
                {
                    continue;
                }
                for primitive in children.iter_descendants(node) {
                    let Ok(handle) = handles.get(primitive) else {
                        continue;
                    };
                    let Some(original) = materials.get(handle.id()) else {
                        continue;
                    };
                    let actual = original.base_color.to_srgba();
                    let matches = |color: Color| {
                        let expected = color.to_srgba();
                        (actual.red - expected.red).abs() <= 0.01
                            && (actual.green - expected.green).abs() <= 0.01
                            && (actual.blue - expected.blue).abs() <= 0.01
                    };
                    if !matches(light.source_color)
                        && !light.alternate_source_color.is_some_and(matches)
                    {
                        continue;
                    }
                    // Material assets are shared by glTF instances. Clone only
                    // this optical primitive so opposing teams remain independent.
                    let mut material = original.clone();
                    material.base_color = instance.team.unwrap_or(crate::TeamColor::Red).light().0;
                    let replacement = materials.add(material);
                    commands.entity(primitive).insert((
                        MeshMaterial3d(replacement),
                        crate::targets::CadLight::new(light.target),
                    ));
                    found += 1;
                }
            }
            if found == 0 {
                status.failed = Some(format!(
                    "{}: missing source optical material on {}",
                    instance.file, light.node
                ));
                return;
            }
        }
        status.loaded += 1;
        info!(
            file = instance.file,
            joints = bound.len(),
            "semantic CAD instance ready"
        );
        return;
    }
    let mut cache = HashMap::new();
    for child in children.iter_descendants(event.entity) {
        if let Ok(handle) = handles.get(child) {
            let replacement = cache.entry(handle.id()).or_insert_with(|| {
                let original = materials.get(handle.id()).expect("loaded CAD material");
                let material = scenery_material(original, instance.team);
                materials.add(material)
            });
            commands
                .entity(child)
                .insert(MeshMaterial3d(replacement.clone()));
        }
    }
    status.loaded += 1;
    info!(
        file = instance.file,
        loaded = status.loaded,
        expected = status.expected,
        "CAD scenery instance ready"
    );
}

/// Recolour imported scenery for team paint and flatten its surface response.
// Embedded artwork carries its colour, alpha mask and PBR settings in glTF.
// Colour-only scenery keeps its source colours with a matte finish.
fn scenery_material(
    original: &StandardMaterial,
    team: Option<crate::TeamColor>,
) -> StandardMaterial {
    let mut material = original.clone();
    if material.base_color_texture.is_some() {
        return material;
    }
    if let Some(team) = team {
        let c = material.base_color.to_srgba();
        if (c.red > c.green * 1.6 && c.red > c.blue * 1.6 && c.red > 0.3)
            || (c.blue > c.red * 1.6 && c.blue > c.green * 1.3 && c.blue > 0.3)
        {
            material.base_color = match team {
                crate::TeamColor::Red => Color::srgb(0.9, 0.035, 0.035),
                crate::TeamColor::Blue => Color::srgb(0.035, 0.22, 0.95),
            };
        }
    }
    material.metallic = 0.;
    material.perceptual_roughness = 0.8;
    material.unlit = false;
    material
}

/// Record the first asset load failure, which stops further spawning.
fn check_loading(
    mut status: ResMut<CadSceneStatus>,
    server: Res<AssetServer>,
    roots: Query<(&WorldAssetRoot, &CadRoot)>,
    config: Res<CadSceneConfig>,
) {
    if status.ready() || status.failed.is_some() {
        return;
    }
    for (root, index) in &roots {
        let failure = match server.get_load_state(root.0.id()) {
            Some(LoadState::Failed(error)) => Some(error),
            _ => match server.get_recursive_dependency_load_state(root.0.id()) {
                Some(RecursiveDependencyLoadState::Failed(error)) => Some(error),
                _ => None,
            },
        };
        if let Some(error) = failure {
            let message = format!("{} failed to load: {error}", config.instances[index.0].file);
            error!("{message}");
            status.failed = Some(message);
            return;
        }
    }
}

/// Apply one joint value to the node's rest transform, clamped to its limits.
fn joint_transform(binding: &CadJoint, rest: Transform, value: f32) -> Transform {
    let value = binding.limits.map_or(value, |[lo, hi]| value.clamp(lo, hi));
    if binding.prismatic {
        rest.mul_transform(Transform::from_translation(binding.axis * value))
    } else {
        rest.mul_transform(Transform::from_rotation(Quat::from_axis_angle(
            binding.axis,
            value,
        )))
    }
}
/// Drive every bound joint from its caller-owned value.
fn sync_joints(input: Res<SceneInput>, mut joints: Query<(&JointRest, &mut Transform)>) {
    let Some(scene) = &input.0 else {
        return;
    };
    for (joint, mut pose) in &mut joints {
        let value = match &joint.binding.driver {
            Some(JointDriver::Rune { index, sign }) => scene
                .runes
                .get(*index as usize)
                .map(|r| r.angle_rad as f32 * sign),
            Some(JointDriver::Outpost { index }) => scene
                .outposts
                .get(*index as usize)
                .map(|o| o.angle_rad as f32),
            Some(JointDriver::DartTarget) => joint
                .binding
                .limits
                .map(|[low, high]| low + (high - low) * scene.dart_target_fraction),
            Some(JointDriver::BaseOpening { team }) => joint
                .binding
                .limits
                .map(|[closed, open]| closed + (open - closed) * scene.base_open_fraction[*team]),
            Some(JointDriver::DartDoor { team }) => joint.binding.limits.map(|[closed, open]| {
                if scene.dart_door_open[*team] {
                    open
                } else {
                    closed
                }
            }),
            None => Some(0.),
        };
        if let Some(value) = value {
            pose.set_if_neq(joint_transform(&joint.binding, joint.rest, value));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn equipment_paint_follows_team_without_recoloring_arena_or_neutral_materials() {
        let red = StandardMaterial {
            base_color: Color::srgb(1.0, 0.0, 0.0),
            ..default()
        };
        let blue = scenery_material(&red, Some(crate::TeamColor::Blue))
            .base_color
            .to_srgba();
        assert!(blue.blue > blue.red);
        assert_eq!(scenery_material(&red, None).base_color, red.base_color);
        let white = StandardMaterial {
            base_color: Color::WHITE,
            ..default()
        };
        assert_eq!(
            scenery_material(&white, Some(crate::TeamColor::Blue)).base_color,
            Color::WHITE
        );
    }

    use crate::sync::{OutpostAppearance, SceneState};
    #[test]
    fn textured_artwork_preserves_tint_alpha_and_pbr_settings() {
        let original = StandardMaterial {
            base_color_texture: Some(Handle::default()),
            base_color: Color::srgb(1.0, 1.0, 0.949),
            alpha_mode: AlphaMode::Mask(0.5),
            metallic: 0.2,
            perceptual_roughness: 0.6,
            double_sided: true,
            ..default()
        };
        let textured = scenery_material(&original, Some(crate::TeamColor::Blue));
        assert_eq!(textured.base_color_texture, original.base_color_texture);
        assert_eq!(textured.base_color, original.base_color);
        assert_eq!(textured.alpha_mode, original.alpha_mode);
        assert_eq!(textured.metallic, original.metallic);
        assert_eq!(textured.perceptual_roughness, original.perceptual_roughness);
        assert!(textured.double_sided);
        let untextured = StandardMaterial {
            base_color_texture: None,
            ..original
        };
        // Near-white and beige CAD paint keeps its source colour.
        assert_eq!(
            scenery_material(&untextured, None).base_color,
            Color::srgb(1.0, 1.0, 0.949)
        );
    }

    #[test]
    fn dart_target_joint_applies_caller_position_and_holds_without_updates() {
        let mut app = App::new();
        app.init_resource::<SceneInput>()
            .add_systems(Update, sync_joints);
        let target = app
            .world_mut()
            .spawn((
                Transform::IDENTITY,
                JointRest {
                    rest: Transform::IDENTITY,
                    binding: CadJoint {
                        id: "base.dart_target.slide".into(),
                        axis: Vec3::X,
                        prismatic: true,
                        limits: Some([-0.28, 0.28]),
                        driver: Some(JointDriver::DartTarget),
                    },
                },
            ))
            .id();
        for fraction in [0., 0.5, 1., 0.5, 0.] {
            app.world_mut().resource_mut::<SceneInput>().0 = Some(SceneState {
                dart_target_fraction: fraction,
                ..Default::default()
            });
            app.update();
            let pose = *app.world().get::<Transform>(target).unwrap();
            assert!((pose.translation.x - (-0.28 + 0.56 * fraction)).abs() < 1e-6);
            app.update();
            assert_eq!(*app.world().get::<Transform>(target).unwrap(), pose);
        }
    }
    #[test]
    fn mechanism_joints_follow_team_endpoints_without_advancing_time() {
        let mut app = App::new();
        app.init_resource::<SceneInput>()
            .add_systems(Update, sync_joints);
        let gate = app
            .world_mut()
            .spawn((
                Transform::IDENTITY,
                JointRest {
                    rest: Transform::IDENTITY,
                    binding: CadJoint {
                        id: "gate".into(),
                        axis: Vec3::Y,
                        prismatic: true,
                        limits: Some([-1.2, 0.]),
                        driver: Some(JointDriver::DartDoor { team: 1 }),
                    },
                },
            ))
            .id();
        let base = app
            .world_mut()
            .spawn((
                Transform::IDENTITY,
                JointRest {
                    rest: Transform::IDENTITY,
                    binding: CadJoint {
                        id: "shield".into(),
                        axis: Vec3::X,
                        prismatic: true,
                        limits: Some([0., 0.17]),
                        driver: Some(JointDriver::BaseOpening { team: 0 }),
                    },
                },
            ))
            .id();
        for open in [false, true, false] {
            app.world_mut().resource_mut::<SceneInput>().0 = Some(SceneState {
                base_open_fraction: [f32::from(u8::from(open)), f32::from(u8::from(!open))],
                dart_door_open: [!open, open],
                ..Default::default()
            });
            app.update();
            assert_eq!(
                app.world().get::<Transform>(gate).unwrap().translation.y,
                if open { 0. } else { -1.2 }
            );
            assert_eq!(
                app.world().get::<Transform>(base).unwrap().translation.x,
                if open { 0.17 } else { 0. }
            );
        }
    }
    #[test]
    fn exported_joint_pivot_moves_children_and_leaves_fixed_siblings_untouched() {
        let mut app = App::new();
        app.add_plugins(bevy::transform::TransformPlugin)
            .init_resource::<SceneInput>()
            .add_systems(Update, sync_joints);
        let pivot = Transform::from_xyz(2., 3., 4.);
        let origin = app.world_mut().spawn(pivot).id();
        let binding = CadJoint {
            id: "stable.spin".into(),
            axis: Vec3::Y,
            prismatic: false,
            limits: None,
            driver: Some(JointDriver::Outpost { index: 0 }),
        };
        let motion = app
            .world_mut()
            .spawn((
                Transform::IDENTITY,
                ChildOf(origin),
                JointRest {
                    binding,
                    rest: Transform::IDENTITY,
                },
            ))
            .id();
        let rotor = app
            .world_mut()
            .spawn((Transform::from_xyz(1., 0., 0.), ChildOf(motion)))
            .id();
        let fixed = app
            .world_mut()
            .spawn((Transform::from_xyz(0., 0., 0.2), ChildOf(origin)))
            .id();
        for angle in [0., 0.7, 2.4] {
            app.world_mut().resource_mut::<SceneInput>().0 = Some(SceneState {
                outposts: vec![OutpostAppearance {
                    disabled: false,
                    origin: crate::PoseFlu::default(),
                    angle_rad: angle,
                    armors: [crate::PoseFlu::default(); 3],
                    hit_flash: [false; 3],
                }],
                ..default()
            });
            app.update();
            let actual = app
                .world()
                .get::<GlobalTransform>(rotor)
                .unwrap()
                .translation();
            assert!(
                (actual - (pivot.translation + Quat::from_rotation_y(angle as f32) * Vec3::X))
                    .length()
                    < 1e-6
            );
            let fixed_pose = app
                .world()
                .get::<GlobalTransform>(fixed)
                .unwrap()
                .compute_transform();
            assert!((fixed_pose.translation - Vec3::new(2., 3., 4.2)).length() < 1e-6);
            assert!(fixed_pose.rotation.angle_between(Quat::IDENTITY) < 1e-6);
        }
        let slide = CadJoint {
            id: "gate".into(),
            axis: Vec3::new(0.6, 0., 0.8),
            prismatic: true,
            limits: Some([-1., 0.]),
            driver: None,
        };
        let pose = joint_transform(&slide, Transform::IDENTITY, -2.);
        assert!((pose.translation - Vec3::new(-0.6, 0., -0.8)).length() < 1e-6);
        assert_eq!(
            joint_transform(&slide, Transform::IDENTITY, 0.),
            Transform::IDENTITY
        );
    }

    #[test]
    fn status_is_monotonic_past_the_expected_instance_count() {
        let status = |loaded| CadSceneStatus {
            expected: 2,
            loaded,
            failed: None,
        };
        assert!(!status(1).ready());
        assert!(status(2).ready());
        assert!(status(3).ready());
    }
}
