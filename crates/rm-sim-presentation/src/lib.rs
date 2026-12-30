// SPDX-License-Identifier: MIT OR Apache-2.0
// Copyright (c) 2026 hxyulin <hxyulin@proton.me>
//! Pure RoboMaster snapshot-to-renderer adaptation, with caller-owned time and outputs.
//! No host, transport, UI, or session clock is required.
#![deny(missing_docs)]
use glam::{DMat3, DQuat, DVec3};
use rm_sim_render::{
    PoseFlu, TeamColor,
    armor::ArmorPattern,
    chassis::ArmorOptics,
    sync::{
        ArmorAppearance, ChassisAppearance, OutpostAppearance, RuneAppearance, SceneState,
        SourceTime, WheelAppearance,
    },
};
use rm_sim_world::{
    ArmorHit, ArmorTarget, ChassisSnapshot, FieldSnapshot, Pose, SMALL_ARMOR_HOUSING_HALF_M, Team,
    outpost as outpost_rules,
};
/// Caller-owned robot identity used only to choose its visual model and armor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Robot {
    /// Hero, with armor number one.
    Hero,
    /// Engineer, with number two (one for a folding Hero conversion).
    Engineer,
    /// Infantry number three.
    Infantry3,
    /// Infantry number four.
    Infantry4,
    /// Infantry number five.
    Infantry5,
    /// Sentry, with the guard artwork.
    Sentry,
    /// Drone, with number three.
    Drone,
}
/// The world's `Pose` as the renderer's `PoseFlu`, again without converting axes.
fn pose_flu(value: Pose) -> PoseFlu {
    PoseFlu {
        translation_m: value.translation_m,
        rotation_wxyz: value.rotation_wxyz,
    }
}
/// A world wxyz quaternion as Bevy's xyzw `DQuat`. The world orders the scalar
/// component first and Bevy orders it last.
fn dquat(rotation_wxyz: [f64; 4]) -> DQuat {
    let [w, x, y, z] = rotation_wxyz;
    DQuat::from_xyzw(x, y, z, w)
}
/// A Bevy `DQuat` as the world's wxyz quaternion array, the inverse of `dquat`.
fn wxyz(q: DQuat) -> [f64; 4] {
    [q.w, q.x, q.y, q.z]
}
/// The two stages of a gimbal bolted to the body, from the body pose and the
/// aim the pilot holds in the world: the yaw stage turns about the body's
/// own up axis and the pitch stage about the yaw stage's left axis, by the
/// angles that point the barrel (+x) along the aim. A two-axis mount cannot
/// roll, so on a tilted chassis the barrel rolls with the body while its
/// direction stays where the pilot points it.
fn gimbal_poses(body: PoseFlu, aim: PoseFlu) -> (PoseFlu, PoseFlu) {
    let body_rotation = dquat(body.rotation_wxyz);
    let direction = body_rotation.inverse() * (dquat(aim.rotation_wxyz) * DVec3::X);
    let yaw = direction.y.atan2(direction.x);
    let pitch = direction.z.clamp(-1.0, 1.0).asin();
    let yaw_stage = body_rotation * DQuat::from_rotation_z(yaw);
    let turret = yaw_stage * DQuat::from_rotation_y(-pitch);
    (
        PoseFlu {
            translation_m: aim.translation_m,
            rotation_wxyz: wxyz(yaw_stage.normalize()),
        },
        PoseFlu {
            translation_m: aim.translation_m,
            rotation_wxyz: wxyz(turret.normalize()),
        },
    )
}
/// Wheel visual pose: hub in the world, local +y along the axle, spun about it.
fn wheel_pose(
    chassis: &ChassisSnapshot,
    hub_m: [f64; 2],
    wheel: &rm_sim_world::WheelSnapshot,
) -> PoseFlu {
    let axle_yaw = if chassis.config.mecanum {
        0.0
    } else {
        hub_m[1].atan2(hub_m[0]) - std::f64::consts::FRAC_PI_2
    };
    let rotation = dquat(chassis.pose.rotation_wxyz)
        * DQuat::from_rotation_z(axle_yaw)
        * DQuat::from_rotation_y(-wheel.spin_rad);
    let centre = wheel.hub_m;
    PoseFlu {
        translation_m: centre,
        rotation_wxyz: wxyz(rotation.normalize()),
    }
}
/// The small armor module geometry the renderer draws on every chassis,
/// from the rules: the same module as the outpost's middle armor.
pub fn armor_optics() -> ArmorOptics {
    ArmorOptics {
        housing_half_m: SMALL_ARMOR_HOUSING_HALF_M.map(|v| v as f32),
        face_size_m: [
            outpost_rules::FACE_WIDTH_M as f32,
            outpost_rules::FACE_HEIGHT_M as f32,
        ],
        light_span_m: outpost_rules::LIGHT_SPAN_M as f32,
        light_length_m: outpost_rules::LIGHT_LENGTH_M as f32,
    }
}
/// The number painted on a chassis: the pilot's robot when the roster names
/// it, else 1 for a mecanum Hero and 3 for any other (a bot, or a chassis the
/// roster has not described yet).
fn armor_pattern(chassis: &ChassisSnapshot, robot: Option<Robot>) -> ArmorPattern {
    match robot {
        Some(Robot::Hero) => ArmorPattern::One,
        Some(Robot::Engineer) if chassis.config.folding.is_some() => ArmorPattern::One,
        Some(Robot::Engineer) => ArmorPattern::Two,
        Some(Robot::Sentry) => ArmorPattern::GuardSmall,
        Some(Robot::Drone) => ArmorPattern::Three,
        Some(Robot::Infantry3) => ArmorPattern::Three,
        Some(Robot::Infantry4) => ArmorPattern::Four,
        Some(Robot::Infantry5) => ArmorPattern::Five,
        None if chassis.config.mecanum => ArmorPattern::One,
        None => ArmorPattern::Three,
    }
}
/// One chassis for the renderer, using the actual host or predicted motor pose. `flash`
/// lists the armor plates flashing after a strike; `robot` is what the roster
/// says its pilot drives.
///
/// The inline hint preserves caller optimization of this per-frame path across
/// crate boundaries.
#[inline]
pub fn chassis_appearance(
    chassis: &ChassisSnapshot,
    flash: &[bool],
    robot: Option<Robot>,
) -> ChassisAppearance {
    let config = &chassis.config;
    let aim = pose_flu(chassis.turret);
    let (yaw_stage, turret) = gimbal_poses(pose_flu(chassis.pose), aim);
    ChassisAppearance {
        source_joints: if let Some(a) = &config.articulation {
            let q = dquat(chassis.pose.rotation_wxyz);
            let aimq = dquat(chassis.turret.rotation_wxyz);
            let d = q.inverse() * (aimq * DVec3::X);
            a.joints
                .iter()
                .zip(a.poses(
                    chassis.fold_angle_rad,
                    [d.y.atan2(d.x), d.z.clamp(-1., 1.).asin()],
                ))
                .map(|(j, p)| (j.name.clone(), pose_flu(p)))
                .collect()
        } else {
            config
                .climbing
                .as_ref()
                .map(|c| {
                    let p = c.poses(chassis.fold_angle_rad);
                    [
                        ("front", p.front),
                        ("coupler", p.coupler),
                        ("rear", p.rear),
                        ("guide", p.guide),
                        ("slider", p.slider),
                    ]
                    .into_iter()
                    .map(|(name, p)| (name.to_string(), pose_flu(p)))
                    .collect()
                })
                .unwrap_or_default()
        },
        fold_angle_rad: chassis.fold_angle_rad as f32,
        fold_collision_parts: {
            let mut parts = config.transform_collision_parts(
                chassis.pose,
                chassis.held_aim_rad,
                chassis.fold_angle_rad,
            );
            if config.climbing.is_some() {
                // Include the fixed upper proxy and rear shelf in debug/fallback drawings.
                let q = dquat(chassis.pose.rotation_wxyz);
                for (center, half) in [
                    (config.turret_center_m, config.turret_half_m),
                    ([-0.075, 0., -0.16], [0.05, 0.26, 0.006]),
                ] {
                    let p = DVec3::from_array(chassis.pose.translation_m)
                        + q * DVec3::from_array(center);
                    parts.push((
                        rm_sim_world::Pose {
                            translation_m: p.to_array(),
                            rotation_wxyz: chassis.pose.rotation_wxyz,
                        },
                        half,
                    ));
                }
            }
            parts
                .into_iter()
                .map(|(p, h)| (pose_flu(p), h.map(|v| v as f32)))
                .collect()
        },
        model: {
            use rm_sim_render::chassis::RobotModel;
            if config.articulation.is_some() {
                RobotModel::Articulated
            } else if config.climbing.is_some() {
                RobotModel::StairHeavy
            } else if config.folding.is_some() {
                RobotModel::FoldingHero
            } else if config.team_cad {
                RobotModel::TeamCad
            } else {
                match robot {
                    Some(Robot::Engineer) => RobotModel::Engineer,
                    Some(Robot::Drone) => RobotModel::Drone,
                    Some(Robot::Sentry) => RobotModel::Sentry,
                    Some(Robot::Hero) => RobotModel::Hero,
                    _ if config.balance_assist => RobotModel::Balance,
                    None if config.mecanum => RobotModel::Hero,
                    _ => RobotModel::Omni,
                }
            }
        },
        armor_pattern: armor_pattern(chassis, robot),
        mecanum: config.mecanum,
        hp_fraction: if chassis.defeated { 0.0 } else { 1.0 },
        id: chassis.id,
        team: team_color(chassis.team),
        pose: pose_flu(chassis.pose),
        body_half_m: config.body_half_m.map(|v| v as f32),
        body_shell_visible: true,
        frame_beam_step_m: config.frame_beam_step_m() as f32,
        body_outline_m: config
            .body_outline_m()
            .iter()
            .map(|p| p.map(|v| v as f32))
            .collect(),
        bumper_base_prisms: if config.omni_frame.is_some() {
            config.body_outline_m().len()
        } else {
            0
        },
        bumper_prisms_m: config
            .bumper_prisms_m()
            .iter()
            .map(|p| p.map(|p| p.map(|v| v as f32)))
            .collect(),
        wheels: chassis
            .wheels
            .iter()
            .zip(&config.wheel_hubs_m)
            .enumerate()
            .map(|(index, (wheel, hub))| WheelAppearance {
                pose: wheel_pose(chassis, *hub, wheel),
                suspension_anchor_m: {
                    let mounts = config
                        .suspension_mounts_at_m(
                            index,
                            wheel.suspension_compression_m,
                            chassis.fold_angle_rad,
                        )
                        .unwrap();
                    (DVec3::from_array(chassis.pose.translation_m)
                        + dquat(chassis.pose.rotation_wxyz) * DVec3::from_array(mounts[0]))
                    .to_array()
                },
                suspension_lower_m: {
                    let mounts = config
                        .suspension_mounts_at_m(
                            index,
                            wheel.suspension_compression_m,
                            chassis.fold_angle_rad,
                        )
                        .unwrap();
                    (DVec3::from_array(chassis.pose.translation_m)
                        + dquat(chassis.pose.rotation_wxyz) * DVec3::from_array(mounts[1]))
                    .to_array()
                },
                radius_m: config.wheel_radius_m as f32,
                width_m: config.wheel_width_m as f32,
            })
            .collect(),
        armor: config
            .armor_faces()
            .iter()
            .enumerate()
            .map(|(plate, face)| ArmorAppearance {
                optics: Some(ArmorOptics {
                    housing_half_m: config.armor_housing_half_m().map(|v| v as f32),
                    face_size_m: [
                        if config.folding.is_some() {
                            0.223
                        } else {
                            0.128
                        },
                        0.113,
                    ],
                    light_span_m: if config.folding.is_some() {
                        0.225
                    } else {
                        0.130
                    },
                    light_length_m: 0.056,
                }),
                plate_visible: true,
                bracket_prisms_m: config
                    .armor_bracket_prisms_m(plate)
                    .iter()
                    .map(|p| p.map(|p| p.map(|v| v as f32)))
                    .collect(),
                local: pose_flu(*face),
                hit_flash: flash.get(plate).copied().unwrap_or(false),
            })
            .collect(),
        yaw_stage,
        turret,
        turret_half_m: config.turret_half_m.map(|v| v as f32),
        pivot_above_body_m: (config.turret_center_m[2] - config.body_half_m[2]) as f32,
        barrel_length_m: config.muzzle_offset_m()[0] as f32,
        defeated: chassis.defeated,
    }
}

/// Detected strikes still within the flash window.
pub fn flashing(snapshot: &FieldSnapshot, hit_flash_ns: u64) -> impl Iterator<Item = &ArmorHit> {
    snapshot.hits.iter().filter(move |hit| {
        hit.detected && snapshot.time_ns.saturating_sub(hit.time_ns) < hit_flash_ns
    })
}

fn team_color(team: Team) -> TeamColor {
    match team {
        Team::Red => TeamColor::Red,
        Team::Blue => TeamColor::Blue,
    }
}

/// Reset rule appearances to the snapshot's source time and scenery at rest,
/// retaining output vector capacities. [`native_scene_into`] then applies the
/// match. Leaves projectiles and chassis untouched so the caller can fill its
/// selected predicted/interpolated appearances directly.
///
/// ```
/// use rm_sim_presentation::scene_state_into;
/// use rm_sim_render::sync::SceneState;
/// # let snapshot = rm_sim_world::Field::new(&Default::default()).unwrap().snapshot();
/// let mut scene = SceneState::default();
/// scene_state_into(&snapshot, &mut scene);
/// assert_eq!(scene.source.time_ns, snapshot.time_ns);
/// ```
pub fn scene_state_into(snapshot: &FieldSnapshot, scene: &mut SceneState) {
    let rest = rm_sim_world::referee::rest_mechanisms();
    scene.dart_target_fraction = rest.dart_target_fraction as f32;
    scene.base_open_fraction = rest.base_open_fraction.map(|v| v as f32);
    scene.dart_door_open = rest.dart_door_open;
    scene.source = SourceTime {
        tick: snapshot.tick,
        time_ns: snapshot.time_ns,
    };
    scene.runes.clear();
    scene.outposts.clear();
}

/// Apply native RMUC rules, target lights and HP overrides to caller-owned outputs.
/// `presentation_ns` is chosen by the caller; this function never reads a clock.
pub fn native_scene_into(
    snapshot: &FieldSnapshot,
    presentation_ns: u64,
    paused: bool,
    hits: &[&ArmorHit],
    scene: &mut SceneState,
    targets: &mut Vec<rm_sim_render::targets::TargetAppearance>,
) {
    let time_ns = presentation_ns;
    targets.clear();
    if let Some(state) = snapshot.rmuc_2027.as_ref() {
        let round_ns = state.game.elapsed_ns()
            + if !paused && state.game.phase == rm_sim_world::rmuc_2027::match_rules::Phase::Running
            {
                time_ns.saturating_sub(snapshot.time_ns)
            } else {
                0
            };
        scene.base_open_fraction = state.game.base_open.map(|v| if v { 1. } else { 0. });
        scene.outposts.clear();
        scene.outposts.extend(Team::BOTH.map(|side| {
            let tower = &state.config.outposts[side.index()];
            OutpostAppearance {
                disabled: state.game.outpost_hp[side.index()] == 0,
                origin: pose_flu(rm_sim_world::Pose::at(tower.pivot_m)),
                angle_rad: state.angle_at(side, round_ns),
                armors: std::array::from_fn(|i| {
                    pose_flu(state.rotated_at(side, tower.detectors[i].pose, round_ns))
                }),
                hit_flash: [false; 3],
            }
        }));
        scene.runes.clear();
        scene
            .runes
            .extend(state.config.runes.iter().enumerate().map(|(i, geometry)| {
                let r = &state.game.runes[i];
                use rm_sim_world::gameplay::rmuc_2027::rune::{Phase, Stage};
                let target = geometry.targets[0];
                let normal = dquat(target.rotation_wxyz) * DVec3::X;
                let pivot = DVec3::from_array(geometry.pivot_m);
                let offset = DVec3::from_array(target.translation_m) - pivot;
                let face_center = pivot + normal * offset.dot(normal);
                let up = (DVec3::from_array(target.translation_m) - face_center).normalize();
                let right = up.cross(normal);
                // The generated wheel has its first blade along local Bevy +Y
                // and faces local +Z. In FLU those axes are +Z and -X.
                let rotation = DQuat::from_mat3(&DMat3::from_cols(-normal, -right, up));
                let activated = r.phase == Phase::Activated;
                let big = r.stage == Stage::Big;
                RuneAppearance {
                    hub_pose: PoseFlu {
                        // The CAD disk and light strips extend 6.5 mm
                        // past the detector plane on the bound field.
                        translation_m: (face_center + normal * 0.008).to_array(),
                        rotation_wxyz: wxyz(rotation),
                    },
                    angle_rad: r.angle_at(round_ns),
                    overlay_angle_rad: Some(
                        r.angle_at(round_ns)
                            * normal.dot(DVec3::from_array(geometry.axis)).signum(),
                    ),
                    active_blades: r.targets,
                    activated_blades: r.completed_blades.map(|hit| hit && (!big || activated)),
                    progress_stages: std::array::from_fn(|n| big && n < usize::from(r.groups)),
                    fully_activated: activated,
                    hit_flash: std::array::from_fn(|blade| {
                        hits.iter().any(|h| {
                            h.target
                                == ArmorTarget::Rune {
                                    rune: i as u32,
                                    blade: blade as u32,
                                }
                        })
                    }),
                }
            }));
        for side in Team::BOTH {
            let i = side.index();
            if let Some(geometry) = state.config.runes.get(i) {
                let rim_lit = scene.runes[i].activated_blades;
                for (blade, rest) in geometry.targets.iter().enumerate() {
                    targets.push(rm_sim_render::targets::TargetAppearance {
                        id: (512 + i * 5 + blade) as u64,
                        pose: pose_flu(state.rune_pose_at(side, *rest, round_ns)),
                        size_m: [0.3; 2],
                        team: team_color(side),
                        // The live cue uses inner rings and flowing arrows.
                        // The source CAD rim belongs to the completed-arm cue.
                        disabled: !rim_lit[blade],
                        flash: hits.iter().any(|h| {
                            h.target
                                == ArmorTarget::Rune {
                                    rune: i as u32,
                                    blade: blade as u32,
                                }
                        }),
                    });
                }
            }
            let owner = match state.game.control.snapshot().outposts[i].owner {
                rm_sim_world::gameplay::Team::Red => Team::Red,
                rm_sim_world::gameplay::Team::Blue => Team::Blue,
            };
            for (index, d) in state.config.bases[i].iter().enumerate() {
                let target = ArmorTarget::Base {
                    base: i as u32,
                    plate: index as u32,
                };
                targets.push(rm_sim_render::targets::TargetAppearance {
                    id: (i * 32 + index) as u64,
                    pose: pose_flu(d.pose),
                    size_m: d.half_m.map(|v| (v * 2.) as f32),
                    team: team_color(side),
                    disabled: state.game.base_hp[i] == 0,
                    flash: hits.iter().any(|h| h.target == target),
                });
            }
            for (index, d) in state.config.outposts[i].detectors.iter().enumerate() {
                let target = ArmorTarget::Outpost {
                    outpost: i as u32,
                    face: index as u32,
                };
                targets.push(rm_sim_render::targets::TargetAppearance {
                    id: (128 + i * 32 + index) as u64,
                    pose: pose_flu(state.rotated_at(side, d.pose, round_ns)),
                    size_m: d.half_m.map(|v| (v * 2.) as f32),
                    team: team_color(owner),
                    disabled: state.game.outpost_hp[i] == 0,
                    flash: hits.iter().any(|h| h.target == target),
                });
            }
        }
        for c in &mut scene.chassis {
            if let Some(r) = state.game.robots.iter().find(|r| r.id == c.id) {
                c.defeated = r.hp == 0;
                c.hp_fraction = r.hp as f32 / r.max_hp as f32;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{DVec3, Quat, Vec3};
    use rm_sim_world::{Caliber, ChassisConfig, Field, Pose};

    fn close(a: [f64; 3], b: [f64; 3]) -> bool {
        a.iter().zip(&b).all(|(a, b)| (a - b).abs() < 1e-4)
    }
    fn rotate(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
        let [w, x, y, z] = q.map(|v| v as f32);
        let out = Quat::from_xyzw(x, y, z, w) * Vec3::new(v[0] as f32, v[1] as f32, v[2] as f32);
        [out.x as f64, out.y as f64, out.z as f64]
    }
    #[test]
    fn hit_flash_window_follows_the_setting() {
        let mut snapshot = Field::new(&Default::default()).unwrap().snapshot();
        snapshot.time_ns = 300_000_000;
        snapshot.hits.push(rm_sim_world::ArmorHit {
            time_ns: 100_000_000,
            projectile: 0,
            shooter: None,
            caliber: Caliber::Mm17,
            target: ArmorTarget::Outpost {
                outpost: 0,
                face: 0,
            },
            position_m: [0.; 3],
            local_offset_m: [0.; 2],
            normal_speed_m_s: 25.,
            detected: true,
            rejection: None,
            rune_outcome: None,
            damage: 0,
        });
        assert_eq!(flashing(&snapshot, 50_000_000).count(), 0);
        assert_eq!(flashing(&snapshot, 200_000_000).count(), 0);
        assert_eq!(flashing(&snapshot, 200_000_001).count(), 1);
        snapshot.hits[0].detected = false;
        assert_eq!(flashing(&snapshot, 200_000_001).count(), 0);
    }
    /// On a chassis rolled 20° the yaw stage stays bolted to the body and
    /// the pitch stage still points the barrel along the world aim.
    #[test]
    fn gimbal_stages_follow_the_body_and_point_the_barrel_at_the_aim() {
        let roll = DQuat::from_rotation_x(20_f64.to_radians());
        let body = PoseFlu {
            translation_m: [0.0, 0.0, 0.2],
            rotation_wxyz: wxyz(roll),
        };
        let aim_rotation = DQuat::from_rotation_z(0.7) * DQuat::from_rotation_y(-0.3);
        let aim = PoseFlu {
            translation_m: [0.0, 0.0, 0.4],
            rotation_wxyz: wxyz(aim_rotation),
        };
        let (stage, turret) = gimbal_poses(body, aim);
        let stage_up = rotate(stage.rotation_wxyz, [0.0, 0.0, 1.0]);
        let body_up = roll * DVec3::Z;
        assert!(close(stage_up, body_up.to_array()), "{stage_up:?}");
        let barrel = rotate(turret.rotation_wxyz, [1.0, 0.0, 0.0]);
        let wanted = aim_rotation * DVec3::X;
        assert!(close(barrel, wanted.to_array()), "{barrel:?} vs {wanted:?}");
        // The pitch axis is the yaw stage's left axis: the turret's left
        // stays in the stage's plane.
        let turret_left = rotate(turret.rotation_wxyz, [0.0, 1.0, 0.0]);
        let stage_left = rotate(stage.rotation_wxyz, [0.0, 1.0, 0.0]);
        assert!(
            close(turret_left, stage_left),
            "{turret_left:?} vs {stage_left:?}"
        );
    }
    #[test]
    fn wheel_visuals_put_the_axle_on_the_hub_radius_and_the_turret_above_the_body() {
        let config = ChassisConfig::default();
        let yaw = std::f64::consts::FRAC_PI_2;
        let mut field = Field::new(&rm_sim_world::FieldConfig {
            chassis: vec![rm_sim_world::ChassisPlacement {
                config: config.clone(),
                spawn: Pose::yawed([1.0, 0.0, config.rest_height_m()], yaw),
                team: Team::Blue,
                kind: rm_sim_world::RobotKind::Infantry,
                performance: None,
            }],
            ..Default::default()
        })
        .unwrap();
        field.step(1).unwrap();
        let chassis = field.snapshot().chassis.remove(0);
        for (wheel, hub) in chassis.wheels.iter().zip(&config.wheel_hubs_m) {
            let pose = wheel_pose(&chassis, *hub, wheel);
            let axle = rotate(pose.rotation_wxyz, [0.0, 1.0, 0.0]);
            // The axle is the radial direction of the hub, turned with the body.
            let radius = (hub[0].powi(2) + hub[1].powi(2)).sqrt();
            let expected = [-hub[1] / radius, hub[0] / radius, 0.0];
            assert!(close(axle, expected), "{axle:?} vs {expected:?}");
        }
        let pivot = chassis.turret.translation_m;
        assert!(
            (pivot[2] - chassis.pose.translation_m[2] - config.turret_center_m[2]).abs() < 1e-6
        );
        assert!((pivot[0] - 1.0).abs() < 1e-3 && pivot[1].abs() < 1e-3);
        // Another player's turret is drawn pointing where the world holds
        // its aim, on a gimbal that turns with the body.
        let appearance = chassis_appearance(&chassis, &[false, true], None);
        assert_eq!(appearance.turret.translation_m, pivot);
        assert_eq!(appearance.team, TeamColor::Blue);
        assert_eq!(appearance.yaw_stage.translation_m, pivot);
        let barrel = rotate(appearance.turret.rotation_wxyz, [1.0, 0.0, 0.0]);
        let aim = rotate(chassis.turret.rotation_wxyz, [1.0, 0.0, 0.0]);
        assert!(close(barrel, aim), "{barrel:?} vs {aim:?}");
        let stage_up = rotate(appearance.yaw_stage.rotation_wxyz, [0.0, 0.0, 1.0]);
        let body_up = rotate(chassis.pose.rotation_wxyz, [0.0, 0.0, 1.0]);
        assert!(close(stage_up, body_up), "{stage_up:?} vs {body_up:?}");
        assert_eq!(appearance.armor.len(), 4);
        assert!(!appearance.armor[0].hit_flash && appearance.armor[1].hit_flash);
        assert!(!appearance.defeated);
        assert!((appearance.pivot_above_body_m - 0.15).abs() < 1e-6);
    }
}

#[cfg(test)]
mod extraction_tests {
    use super::*;
    use rm_sim_render::sync::ProjectileAppearance;
    use rm_sim_world::{ChassisConfig, ChassisPlacement, Field, FieldConfig, RobotKind};

    fn chassis(config: ChassisConfig) -> ChassisSnapshot {
        let spawn = Pose::at([0., 0., config.rest_height_m()]);
        Field::new(&FieldConfig {
            chassis: vec![ChassisPlacement {
                config,
                spawn,
                team: Team::Red,
                kind: RobotKind::Infantry,
                performance: None,
            }],
            ..Default::default()
        })
        .unwrap()
        .snapshot()
        .chassis
        .remove(0)
    }

    #[test]
    fn roster_numbers_and_model_precedence_are_preserved() {
        use rm_sim_render::chassis::RobotModel;
        let chassis = chassis(ChassisConfig::default());
        for (robot, pattern, model) in [
            (Robot::Hero, ArmorPattern::One, RobotModel::Hero),
            (Robot::Engineer, ArmorPattern::Two, RobotModel::Engineer),
            (Robot::Drone, ArmorPattern::Three, RobotModel::Drone),
            (Robot::Sentry, ArmorPattern::GuardSmall, RobotModel::Sentry),
            (Robot::Infantry3, ArmorPattern::Three, RobotModel::Omni),
            (Robot::Infantry4, ArmorPattern::Four, RobotModel::Omni),
            (Robot::Infantry5, ArmorPattern::Five, RobotModel::Omni),
        ] {
            let appearance = chassis_appearance(&chassis, &[], Some(robot));
            assert_eq!(appearance.armor_pattern, pattern);
            assert_eq!(appearance.model, model);
        }
        assert_eq!(
            chassis_appearance(&chassis, &[], None).armor_pattern,
            ArmorPattern::Three
        );
        let mut hero = chassis.clone();
        hero.config = ChassisConfig::hero();
        assert_eq!(armor_pattern(&hero, None), ArmorPattern::One);
        let mut folding = chassis;
        folding.config = ChassisConfig::folding_hero();
        assert_eq!(
            armor_pattern(&folding, Some(Robot::Engineer)),
            ArmorPattern::One
        );
        assert_eq!(
            chassis_appearance(&folding, &[], Some(Robot::Engineer)).model,
            RobotModel::FoldingHero
        );
    }

    #[test]
    fn reset_preserves_selected_bodies_and_clears_rule_appearances() {
        let snapshot = Field::new(&FieldConfig::default()).unwrap().snapshot();
        let mut scene = SceneState {
            outposts: vec![OutpostAppearance {
                disabled: false,
                origin: PoseFlu::default(),
                angle_rad: 1.,
                armors: [PoseFlu::default(); 3],
                hit_flash: [true; 3],
            }],
            projectiles: vec![ProjectileAppearance {
                position_m: [1., 2., 3.],
                radius_m: 0.01,
            }],
            chassis: vec![chassis_appearance(
                &chassis(ChassisConfig::default()),
                &[],
                None,
            )],
            ..Default::default()
        };
        let selected = (scene.projectiles.clone(), scene.chassis.clone());
        let pointer = scene.outposts.as_ptr();
        scene_state_into(&snapshot, &mut scene);
        assert!(scene.runes.is_empty() && scene.outposts.is_empty());
        assert_eq!(scene.outposts.as_ptr(), pointer);
        assert_eq!((scene.projectiles, scene.chassis), selected);
    }
}
