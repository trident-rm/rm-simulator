// SPDX-License-Identifier: MIT OR Apache-2.0
// Copyright (c) 2026 hxyulin <hxyulin@proton.me>
//! World snapshots into the renderer's `SceneState`: the static CAD
//! instances, the rune light overlays, projectiles, hit
//! flashes and the chassis visuals. The renderer is passive; this is the
//! only place that decides what it shows.
use bevy::prelude::*;
use rm_sim_render::{
    RenderingConfig, TeamColor,
    cad::{CadInstance, CadJoint, CadRole, CadTargetLight, JointDriver},
    camera_appearance, lighting, rune,
    sync::{ProjectileAppearance, SceneInput},
};
use rm_sim_server::cad_assets::CadAssets;
use rm_sim_world::{ArmorTarget, Team};
use std::collections::HashMap;

use crate::controls::{Drive, PlayerCamera};
use crate::frames::transform_of;
pub use rm_sim_presentation::armor_optics;
use rm_sim_presentation::flashing;

use crate::session::Session;

/// Axis-aligned arena footprint in world FLU metres: the low corner then the
/// high corner. It bounds the floor and the arena-spanning scenery, and
/// `setup_stadium` sizes the venue from it.
#[derive(Resource)]
pub struct ArenaBounds(pub [[f64; 3]; 2]);

/// Rendering profile the camera, scenery and rule overlays are drawn with.
/// The app inserts the lit field profile at startup and keeps it across joins.
#[derive(Resource)]
pub struct Appearance(pub RenderingConfig);
/// Build the ordered CAD instances of a whole field: the floor and arena shell,
/// the single rune, every outpost, base and tech core, then each extra static
/// asset. Materials keep their source colours.
///
/// Assets with native RMUC 2027 bindings get a `CadRole::Semantic` role that
/// binds their joints to the rune angle, outpost rotor and base shield, and
/// their optical nodes to detector lights. Instance order is the renderer's
/// spawn order and must stay stable across joins.
pub fn cad_instances(cad: &CadAssets) -> Vec<CadInstance> {
    let instances = cad_instances_inner(cad);
    #[cfg(target_arch = "wasm32")]
    let instances = instances
        .into_iter()
        .map(|mut instance| {
            instance.file = format!("verified://{}/{}", cad.root.display(), instance.file);
            instance
        })
        .collect();
    instances
}
fn cad_instances_inner(cad: &CadAssets) -> Vec<CadInstance> {
    if cad.floor.file.is_empty() {
        return Vec::new();
    }
    let arena = transform_of(&cad.arena_pose());
    let mut instances = Vec::new();
    for asset in [
        &cad.floor,
        &cad.arena_static,
        &cad.rune,
        &cad.outpost,
        &cad.base,
        &cad.tech_core,
    ]
    .into_iter()
    .chain(&cad.static_assets)
    {
        if cad.rmul_2027.is_some() && asset.file != cad.floor.file {
            continue;
        }
        let transforms = if asset.placements.is_empty() {
            vec![arena]
        } else {
            asset.placements.iter().map(transform_of).collect()
        };
        instances.extend(transforms.into_iter().map(|transform| {
            let side =
                rm_sim_server::layout::side_team(-f64::from(transform.translation.z)).index();
            let joints = cad
                .rmuc_2027
                .as_ref()
                .map(|b| {
                    b.motions(cad, asset)
                        .iter()
                        .enumerate()
                        .map(|(mi, m)| CadJoint {
                            id: m.id.clone(),
                            axis: Vec3::from_array(m.axis.map(|v| v as f32)),
                            prismatic: m.limits.is_some(),
                            limits: m.limits.map(|v| v.map(|v| v as f32)),
                            driver: Some(if asset.file == cad.rune.file {
                                JointDriver::Rune {
                                    index: mi as u32,
                                    sign: 1.,
                                }
                            } else if m.limits.is_some() {
                                JointDriver::BaseOpening { team: side }
                            } else {
                                JointDriver::Outpost { index: side as u32 }
                            }),
                        })
                        .collect::<Vec<_>>()
                })
                .unwrap_or_default();
            let target_lights = cad
                .rmuc_2027
                .as_ref()
                .and_then(|b| {
                    if asset.file == cad.rune.file {
                        return Some(
                            b.rune_arms
                                .iter()
                                .enumerate()
                                .flat_map(|(i, arms)| {
                                    arms.iter().enumerate().map(move |(blade, node)| {
                                        CadTargetLight {
                                            node: node.clone(),
                                            target: (512 + i * 5 + blade) as u64,
                                            source_color: if i == 0 {
                                                Color::srgb(1., 0., 0.)
                                            } else {
                                                Color::srgb(0., 0., 1.)
                                            },
                                            // The released CAD uses a second red swatch
                                            // on part of each red Rune arm's light strip.
                                            alternate_source_color: (i == 0)
                                                .then_some(Color::srgb(1., 0.0271, 0.0271)),
                                        }
                                    })
                                })
                                .collect::<Vec<_>>(),
                        );
                    }
                    let (name, offset, source_color) = if asset.file == cad.base.file {
                        ("base", 0, Color::srgb(1., 0., 0.))
                    } else if asset.file == cad.outpost.file {
                        ("outpost", 128, Color::srgb(0., 1., 1.))
                    } else {
                        return None;
                    };
                    b.report.get(name).map(|report| {
                        report
                            .detector_bodies
                            .iter()
                            .enumerate()
                            .map(|(index, body)| CadTargetLight {
                                node: format!("source_body_{body}"),
                                target: offset + (side * 32 + index) as u64,
                                source_color,
                                alternate_source_color: None,
                            })
                            .collect::<Vec<_>>()
                    })
                })
                .unwrap_or_default();
            CadInstance {
                team: (!target_lights.is_empty()).then(|| team_color(Team::BOTH[side])),
                file: asset.file.clone(),
                transform,
                role: if joints.is_empty() {
                    CadRole::Static
                } else {
                    CadRole::Semantic {
                        scene: 0,
                        joints,
                        target_lights,
                    }
                },
            }
        }));
    }
    instances
}

/// Keep one camera through loading and gameplay so its render target stays stable.
pub fn setup_camera(
    mut commands: Commands,
    appearance: Res<Appearance>,
    mut images: ResMut<Assets<Image>>,
) {
    let rendering = appearance.0;
    let mut camera = commands.spawn((
        PlayerCamera,
        Camera3d::default(),
        lighting::skybox(&mut images),
        IsDefaultUiCamera,
        Projection::Perspective(PerspectiveProjection {
            fov: 70_f32.to_radians(),
            near: 0.01,
            far: 300.0,
            ..default()
        }),
        Transform::from_xyz(0.0, 1.0, 0.0),
    ));
    camera_appearance(&mut camera, rendering);
    lighting::spawn_lighting(&mut commands);
}

/// Practice floor and approximate RFID markings owned by one joined session.
#[derive(Component)]
pub(crate) struct PracticeFloor;

/// Spawn the venue stadium around the arena footprint, once. The two
/// `ArenaBounds` corners are world FLU metres and convert to Bevy's
/// right/up/back frame here, at the renderer boundary. A later join finds the
/// stadium already present and spawns nothing.
pub fn setup_stadium(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    bounds: Res<ArenaBounds>,
    stadium: Query<Entity, With<lighting::Stadium>>,
) {
    if bounds.is_changed() {
        for entity in &stadium {
            commands.entity(entity).despawn();
        }
    }
    if stadium.is_empty() || bounds.is_changed() {
        let [low, high] = bounds.0;
        lighting::spawn_stadium(
            &mut commands,
            &mut meshes,
            &mut materials,
            rm_sim_render::flu_position(low),
            rm_sim_render::flu_position(high),
        );
    }
}

/// Spawn the rune overlays, the practice floor and the HUD.
#[allow(clippy::too_many_arguments)]
pub fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    appearance: Res<Appearance>,
    config: Option<Res<crate::staging::StagingConfig>>,
    session: Res<Session>,
    cad_scene: Option<Res<rm_sim_render::cad::CadSceneConfig>>,
) {
    let rendering = appearance.0;
    let snapshot = &session.snapshot;
    let practice_competition = snapshot
        .rmul_2027
        .as_ref()
        .map(|game| {
            if game.format == rm_sim_world::gameplay::rmul_2027::Format::Infantry {
                rm_sim_server::host_args::Competition::RmulInfantry2027
            } else {
                rm_sim_server::host_args::Competition::Rmul2027
            }
        })
        .or_else(|| {
            config
                .as_ref()
                .map(|c| c.0.host.competition)
                .filter(|c| c.rmul_format().is_some())
        });
    if let Some(competition) = practice_competition
        && cad_scene.as_ref().is_none_or(|c| c.instances.is_empty())
    {
        let [_, high] = competition.practice_bounds();
        commands.spawn((
            Mesh3d(meshes.add(Cuboid::new(
                (2.0 * high[1]) as f32,
                0.04,
                (2.0 * high[0]) as f32,
            ))),
            MeshMaterial3d(materials.add(StandardMaterial {
                base_color: Color::srgb(0.24, 0.27, 0.28),
                ..default()
            })),
            Transform::from_xyz(0.0, -0.02, 0.0),
            PracticeFloor,
        ));
        for (x, y, hx, hy) in [
            (high[0], 0.0, 0.025, high[1]),
            (-high[0], 0.0, 0.025, high[1]),
            (0.0, high[1], high[0], 0.025),
            (0.0, -high[1], high[0], 0.025),
        ] {
            commands.spawn((
                Mesh3d(meshes.add(Cuboid::new((2.0 * hy) as f32, 1.0, (2.0 * hx) as f32))),
                MeshMaterial3d(materials.add(StandardMaterial {
                    base_color: Color::srgb(0.12, 0.14, 0.16),
                    ..default()
                })),
                Transform::from_translation(rm_sim_render::flu_position([x, y, 0.5])),
                PracticeFloor,
            ));
        }
        if competition == rm_sim_server::host_args::Competition::Rmul2027 {
            for (x, y, hx, hy, color) in [
                (4.75, 2.75, 1.1, 1.0, Color::srgba(0.7, 0.12, 0.12, 0.8)),
                (-4.75, -2.75, 1.1, 1.0, Color::srgba(0.12, 0.2, 0.7, 0.8)),
                (2.3, 0.8, 0.65, 0.65, Color::srgba(0.7, 0.32, 0.12, 0.8)),
                (-2.3, -0.8, 0.65, 0.65, Color::srgba(0.12, 0.5, 0.7, 0.8)),
                (0.0, 0.0, 1.3, 1.3, Color::srgba(0.65, 0.55, 0.16, 0.8)),
            ] {
                commands.spawn((
                    Mesh3d(meshes.add(Cuboid::new(2.0 * hy, 0.002, 2.0 * hx))),
                    MeshMaterial3d(materials.add(StandardMaterial {
                        base_color: color,
                        ..default()
                    })),
                    Transform::from_translation(rm_sim_render::flu_position([x, y, 0.002])),
                    PracticeFloor,
                ));
            }
        }
    }
    let runes = snapshot
        .rmuc_2027
        .as_ref()
        .map_or(0, |native| native.config.runes.len());
    for (index, team) in Team::BOTH.into_iter().take(runes).enumerate() {
        rune::spawn_rune(
            &mut commands,
            &mut meshes,
            &mut materials,
            index as u32,
            rendering,
            team_color(team),
        );
    }
    crate::hud::spawn_hud(&mut commands);
}

/// Fill the renderer's `SceneInput` from the session once a frame; the passive
/// renderer applies that caller-owned state unchanged.
///
/// The source is the session checkpoint plus locally predicted projectiles.
/// While the session is live and unpaused, rune blade,
/// outpost and base plate poses are evaluated at the time a shot
/// fired now would use, so the drawn scene matches the aim. A pending
/// screenshot or a pause uses the snapshot's own time instead.
///
/// The driven chassis uses its predicted pose while live; every other chassis
/// is sampled from the remote pose history at `remote_view_time_ns`. A pending
/// screenshot or a pause falls every chassis back to the snapshot. An HP
/// fraction from the native match overrides the default full bar, and
/// detected armor hits keep the grey strike flash for `hit_flash_ns`, an app
/// setting rather than a rule constant.
pub fn publish_scene(
    mut session: ResMut<Session>,
    drive: Option<Res<Drive>>,
    mut input: ResMut<SceneInput>,
    mut targets: ResMut<rm_sim_render::targets::TargetInput>,
    capture: Option<Res<crate::screenshot::ScreenshotRequest>>,
) {
    if capture.is_none() {
        let now = session.time.now();
        let duration_ns = session.hit_flash_ns;
        session.hit_feedback.present(now, duration_ns);
    }
    let snapshot = &session.snapshot;
    let live_presentation = capture.is_none();
    // Runes and outposts move as functions of time, so they
    // are drawn where they will be when a shot taken now leaves the gun.
    let time_ns = if live_presentation && !session.paused {
        session.fire_time_ns()
    } else {
        snapshot.time_ns
    };
    let hits: Vec<_> = if live_presentation {
        session
            .hit_feedback
            .visible(session.time.now(), session.hit_flash_ns)
            .collect()
    } else {
        flashing(snapshot, session.hit_flash_ns).collect()
    };
    let scene = input.0.get_or_insert_default();
    rm_sim_presentation::scene_state_into(snapshot, scene);
    scene.projectiles.clear();
    scene.projectiles.extend(
        session
            .visual_projectiles()
            .map(|projectile| ProjectileAppearance {
                position_m: projectile.position_m,
                radius_m: (projectile.caliber.diameter_m() / 2.0) as f32,
            }),
    );
    let own = drive.map(|drive| drive.chassis_id);
    let mut armor_flash: HashMap<u32, [bool; rm_sim_world::chassis::ARMOR_COUNT]> = HashMap::new();
    for hit in &hits {
        if let ArmorTarget::Chassis { chassis, plate } = hit.target
            && let Some(flag) = armor_flash
                .entry(chassis)
                .or_default()
                .get_mut(plate as usize)
        {
            *flag = true;
        }
    }
    scene.chassis.clear();
    scene.chassis.extend(snapshot.chassis.iter().map(|chassis| {
        let mine = Some(chassis.id) == own;
        let flash = armor_flash.get(&chassis.id).map_or(&[][..], |f| &f[..]);
        let interpolated = if !mine && live_presentation && !session.paused {
            session
                .remote_history
                .sample(chassis.id, session.remote_view_time_ns)
        } else {
            None
        };
        let robot = session
            .roster
            .iter()
            .find(|p| p.chassis == Some(chassis.id))
            .and_then(|p| p.robot)
            .or_else(|| {
                session
                    .navigation
                    .iter()
                    .any(|n| n.chassis == chassis.id)
                    .then_some(rm_sim_server::protocol::Robot::Sentry)
            });
        chassis_appearance(
            if mine && live_presentation {
                session.presented_chassis().unwrap_or(chassis)
            } else {
                interpolated.as_ref().unwrap_or(chassis)
            },
            flash,
            robot,
        )
    }));
    rm_sim_presentation::native_scene_into(
        snapshot,
        time_ns,
        session.paused,
        &hits,
        scene,
        &mut targets.0,
    );
}

fn team_color(team: Team) -> TeamColor {
    match team {
        Team::Red => TeamColor::Red,
        Team::Blue => TeamColor::Blue,
    }
}

/// Convert transport roster identity at the application boundary.
fn presentation_robot(robot: rm_sim_server::protocol::Robot) -> rm_sim_presentation::Robot {
    use rm_sim_server::protocol::Robot;
    match robot {
        Robot::Hero => rm_sim_presentation::Robot::Hero,
        Robot::Engineer => rm_sim_presentation::Robot::Engineer,
        Robot::Infantry3 => rm_sim_presentation::Robot::Infantry3,
        Robot::Infantry4 => rm_sim_presentation::Robot::Infantry4,
        Robot::Infantry5 => rm_sim_presentation::Robot::Infantry5,
        Robot::Sentry => rm_sim_presentation::Robot::Sentry,
        Robot::Drone => rm_sim_presentation::Robot::Drone,
    }
}

/// Build one visual chassis from the app roster identity.
pub(crate) fn chassis_appearance(
    chassis: &rm_sim_world::ChassisSnapshot,
    flash: &[bool],
    robot: Option<rm_sim_server::protocol::Robot>,
) -> rm_sim_render::sync::ChassisAppearance {
    rm_sim_presentation::chassis_appearance(chassis, flash, robot.map(presentation_robot))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn additional_static_assets_are_drawn_once_per_placement() {
        let asset = |file: &str, count: usize| rm_sim_server::cad_assets::CadAsset {
            collision_shapes: None,
            semantics: None,
            file: file.to_owned(),
            placements: vec![rm_sim_world::Pose::at([1.0, 2.0, 3.0]); count],
            collision: None,
            source_tessellated_collision: false,
            bake_motion_endpoints: false,
        };
        let cad = CadAssets {
            terrain_collision: None,
            rmul_2027: None,
            rmuc_2027: None,
            rest_pose_only: true,
            root: std::path::PathBuf::new(),
            floor_top_cad_m: -1.6,
            floor: asset("floor", 0),
            arena_static: asset("arena", 0),
            rune: asset("rune", 1),
            outpost: asset("outpost", 2),
            base: asset("base", 2),
            tech_core: asset("tech-core", 2),
            static_assets: vec![
                asset("centre", 1),
                asset("dart", 2),
                asset("resource", 2),
                asset("footing", 2),
            ],
        };
        let instances = cad_instances(&cad);
        assert_eq!(instances.len(), 16);
        for asset in &cad.static_assets {
            let drawn: Vec<_> = instances.iter().filter(|i| i.file == asset.file).collect();
            assert_eq!(drawn.len(), asset.placements.len());
            for (instance, placement) in drawn.iter().zip(&asset.placements) {
                assert_eq!(instance.transform, transform_of(placement));
                assert!(matches!(instance.role, CadRole::Static));
            }
        }
    }
    #[test]
    fn unbound_cad_keeps_source_color_and_binds_no_animation() {
        let mut cad = crate::session::test_cad_assets();
        cad.floor.placements.clear();
        cad.arena_static.placements.clear();
        let instances = cad_instances(&cad);
        assert_eq!(instances.len(), 6);
        assert_eq!(instances[0].transform, transform_of(&cad.arena_pose()));
        assert!(instances.iter().all(|instance| instance.team.is_none()
            && matches!(instance.role, CadRole::Static)));
    }
}
