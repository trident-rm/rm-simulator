// SPDX-License-Identifier: MIT OR Apache-2.0
// Copyright (c) 2026 hxyulin <hxyulin@proton.me>
//! Standing still on slopes: static friction, its limits and its restore behaviour.

use super::*;
use crate::{
    StepDuration,
    projectile::{TargetFrames, WorldPhysics},
};

/// A plane rising towards +x, without any chassis.
fn slope_world(slope_deg: f64, step: StepDuration) -> WorldPhysics {
    let mut world = WorldPhysics::with_step_duration(&[], -1000., step);
    let rise = slope_deg.to_radians().tan();
    let corners = [[-100., -100.], [100., -100.], [100., 100.], [-100., 100.]];
    world
        .add_static_mesh(
            corners.map(|[x, y]: [f64; 2]| [x, y, x * rise]).to_vec(),
            vec![[0, 1, 2], [0, 2, 3]],
        )
        .unwrap();
    world
}

/// Rest pose on the slope at `x_m` along world X, turned by `yaw_deg`.
fn slope_pose(config: &ChassisConfig, slope_deg: f64, yaw_deg: f64, x_m: f64) -> Pose {
    let rotation = Rotation::from_rotation_y(-slope_deg.to_radians())
        * Rotation::from_rotation_z(yaw_deg.to_radians());
    let ground = Vector::new(x_m, 0., x_m * slope_deg.to_radians().tan());
    Pose {
        translation_m: (ground + rotation * Vector::Z * config.rest_height_m()).to_array(),
        rotation_wxyz: [rotation.w, rotation.x, rotation.y, rotation.z],
    }
}

fn on_slope(config: ChassisConfig, slope_deg: f64, yaw_deg: f64) -> WorldPhysics {
    let mut world = slope_world(slope_deg, StepDuration::default());
    let pose = slope_pose(&config, slope_deg, yaw_deg, 0.);
    world.add_chassis(Team::Red, config, pose).unwrap();
    world
}

/// Advance `seconds` from `*tick` and return chassis 0.
fn advance(world: &mut WorldPhysics, tick: &mut u64, seconds: f64) -> ChassisSnapshot {
    let frames = TargetFrames::new(vec![]);
    let step_ns = world.step_duration().as_ns();
    for _ in 0..(seconds * 1e9 / step_ns as f64).round() as u64 {
        world.step(*tick * step_ns, &frames).unwrap();
        *tick += 1;
    }
    world.chassis_snapshot(0).unwrap()
}

fn distance_m(a: &ChassisSnapshot, b: &ChassisSnapshot) -> f64 {
    (vector(a.pose.translation_m) - vector(b.pose.translation_m)).length()
}

/// Drift during `seconds` after three seconds of settling.
fn drift_m(world: &mut WorldPhysics, seconds: f64) -> f64 {
    let mut tick = 0;
    let settled = advance(world, &mut tick, 3.);
    let end = advance(world, &mut tick, seconds);
    let turned = wrap_angle(yaw_of(end.pose) - yaw_of(settled.pose)).abs();
    assert!(turned < 1e-3, "turned {turned} rad");
    distance_m(&settled, &end)
}

fn assert_holds(config: &ChassisConfig, seconds: f64) {
    for slope_deg in [2.2, 5.] {
        for yaw_deg in [0., 22.5, 45., 90., 200.] {
            let drift = drift_m(&mut on_slope(config.clone(), slope_deg, yaw_deg), seconds);
            assert!(drift < 0.005, "{slope_deg} deg, yaw {yaw_deg}: {drift} m");
        }
    }
}

#[test]
fn default_infantry_holds_its_position_for_forty_seconds() {
    assert_holds(&ChassisConfig::default(), 40.);
}

#[test]
fn source_infantry_and_sentry_hold_their_position_for_forty_seconds() {
    assert_holds(&ChassisConfig::team_cad(), 40.);
}

#[test]
fn mecanum_climbing_and_balance_presets_hold_their_position() {
    for config in [
        ChassisConfig::hero(),
        ChassisConfig::folding_hero(),
        ChassisConfig::engineer(),
        ChassisConfig::stair_heavy(),
        ChassisConfig::balance(),
    ] {
        assert_holds(&config, 5.);
    }
}

#[test]
fn hold_does_not_depend_on_the_step_duration() {
    let config = ChassisConfig::team_cad();
    let mut world = slope_world(5., StepDuration::from_ns(1_000_000).unwrap());
    let pose = slope_pose(&config, 5., 22.5, 0.);
    world.add_chassis(Team::Red, config, pose).unwrap();
    let drift = drift_m(&mut world, 10.);
    assert!(drift < 0.001, "{drift} m");
}

#[test]
fn contact_forces_stay_within_friction_and_a_too_steep_slope_slides() {
    let config = ChassisConfig {
        drive_friction: 0.1,
        ..Default::default()
    };
    let mut world = on_slope(config.clone(), 10., 0.);
    let mut tick = 0;
    let start = advance(&mut world, &mut tick, 1.);
    let mut last_speed = vector(start.velocity_m_s).length();
    for _ in 0..4 {
        let state = advance(&mut world, &mut tick, 0.5);
        let speed = vector(state.velocity_m_s).length();
        assert!(speed > last_speed + 0.2, "{speed} after {last_speed} m/s");
        last_speed = speed;
        for contact in state.wheels.iter().filter_map(|wheel| wheel.contact) {
            let limit = config.drive_friction * contact.load_n;
            assert!(contact.drive_force_n.abs() <= limit * (1. + 1e-12));
        }
    }
    // The same slope is held once the tyres grip.
    assert!(drift_m(&mut on_slope(ChassisConfig::default(), 10., 0.), 5.) < 0.001);
}

#[test]
fn defeated_unpowered_and_direct_torque_chassis_gain_no_hold() {
    let cuts: [fn(&mut WorldPhysics); 4] = [
        |world| world.set_chassis_defeated(0, true),
        |world| world.set_chassis_power(0, 0., false),
        |world| world.set_chassis_power(0, 100., true),
        |world| {
            let torques = WheelTorques::new(vec![0.; 4]).unwrap();
            world.command_chassis_wheel_torques(0, torques).unwrap();
        },
    ];
    for (case, cut) in cuts.into_iter().enumerate() {
        let mut world = on_slope(ChassisConfig::default(), 5., 0.);
        let mut tick = 0;
        let held = advance(&mut world, &mut tick, 3.);
        cut(&mut world);
        let released = advance(&mut world, &mut tick, 3.);
        let moved = distance_m(&held, &released);
        assert!(moved > 1., "case {case}: {moved} m");
    }
}

#[test]
fn another_robot_can_still_push_a_holding_one() {
    let config = ChassisConfig::default();
    let mut world = on_slope(config.clone(), 2.2, 0.);
    let uphill = slope_pose(&config, 2.2, 180., 1.2);
    world.add_chassis(Team::Blue, config, uphill).unwrap();
    let mut tick = 0;
    let held = advance(&mut world, &mut tick, 3.);
    world
        .command_chassis(
            1,
            ChassisCommand {
                forward_m_s: 2.,
                ..Default::default()
            },
        )
        .unwrap();
    let pushed = advance(&mut world, &mut tick, 2.);
    let moved = distance_m(&held, &pushed);
    assert!(moved > 0.2, "{moved} m");
}

#[test]
fn restored_chassis_continues_the_same_hold() {
    let config = ChassisConfig::team_cad();
    let mut host = on_slope(config, 5., 22.5);
    let mut tick = 0;
    // Once while still settling and once at rest.
    for seconds in [0.1, 3.] {
        let saved = advance(&mut host, &mut tick, seconds);
        let mut replay = slope_world(5., StepDuration::default());
        replay.restore_chassis(&saved).unwrap();
        let mut replay_tick = tick;
        assert_eq!(
            advance(&mut replay, &mut replay_tick, 2.),
            advance(&mut host, &mut tick, 2.)
        );
    }
}
