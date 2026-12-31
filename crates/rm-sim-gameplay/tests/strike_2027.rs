// SPDX-License-Identifier: MIT OR Apache-2.0
// Copyright (c) 2026 hxyulin <hxyulin@proton.me>
//! Darts, drone impacts and the Heavy's assembly levels.
use rm_sim_gameplay::{
    Caliber, Target, Team,
    rmuc_2027::{
        Point,
        match_rules::{COUNTDOWN_NS, GroundRole, Match, Phase, ResultReason},
        strike::DartTarget,
    },
};
const S: u64 = 1_000_000_000;
fn running() -> Match {
    let mut g = Match::new(1);
    g.add_robot(1, Team::Red, GroundRole::Heavy);
    g.add_robot(2, Team::Red, GroundRole::Infantry);
    g.add_robot(3, Team::Blue, GroundRole::Heavy);
    g.add_robot(4, Team::Blue, GroundRole::Infantry);
    g.start(1);
    g.advance_ns(COUNTDOWN_NS);
    g
}
#[test]
fn one_outpost_dart_removes_the_base_protection_and_darts_ignore_it() {
    let mut g = running();
    assert_eq!(g.dart_base(Team::Red, DartTarget::Fixed), 200);
    assert!(!g.base_open[1]);
    assert_eq!(g.hit(Target::Base(Team::Blue), Some(2), Caliber::Mm17), 0);
    assert_eq!(g.dart_outpost(Team::Red, Team::Blue), 1000);
    assert_eq!(g.hit(Target::Base(Team::Blue), Some(2), Caliber::Mm17), 20);
    assert_eq!(g.attack_damage, [1220, 0]);
    // A team cannot strike an outpost it owns.
    assert_eq!(g.dart_outpost(Team::Red, Team::Red), 0);
    g.validate().unwrap();
}
#[test]
fn moving_target_darts_hurt_every_enemy_and_can_end_the_round() {
    let mut g = running();
    g.robots[3].combat.invincible_until_ns = 100 * S;
    assert_eq!(g.dart_base(Team::Red, DartTarget::EndMoving), 1250);
    assert!(g.base_open[1]);
    assert_eq!([g.robots[2].hp, g.robots[3].hp], [200, 100]);
    assert_eq!([g.robots[0].hp, g.robots[1].hp], [400, 200 + 100]);
    assert_eq!(g.attack_damage[0], 1250 + 200 + 100);
    g.validate().unwrap();
    for _ in 0..7 {
        g.dart_base(Team::Red, DartTarget::EndMoving);
    }
    assert_eq!(g.phase, Phase::Finished);
    assert_eq!(g.result.unwrap().reason, ResultReason::BaseDestroyed);
}
#[test]
fn drone_impacts_respect_protection_and_share_experience() {
    let mut g = running();
    assert_eq!(g.drone_impact(Team::Red, Target::Base(Team::Blue)), 0);
    assert_eq!(g.drone_impact(Team::Red, Target::Robot(4)), 0);
    assert_eq!(g.drone_impact(Team::Red, Target::Outpost(Team::Blue)), 200);
    assert_eq!(g.robots[1].combat.experience_tenths, 4000);
}
#[test]
fn heavy_levels_follow_assembly_and_its_early_defense_does_not_stack() {
    let mut g = running();
    // §5.7.1 gives 50 percent, and the base point's 50 percent does not add to it.
    g.observe(1, Team::Red, Point::Base, true);
    g.advance_ns(0);
    assert_eq!(g.damage_robot(1, 100, false), 50);
    g.start_assembly(Team::Red, 1).unwrap();
    g.finish_assembly(Team::Red).unwrap();
    assert_eq!([g.robots[0].hp, g.robots[0].max_hp], [400, 450]);
    assert_eq!(g.robots[0].combat.level, 5);
    g.advance_ns(60 * S);
    g.start_assembly(Team::Red, 2).unwrap();
    g.finish_assembly(Team::Red).unwrap();
    assert_eq!(g.robots[0].max_hp, 500);
    // A Heavy that joins later has its team's level.
    g.add_robot(9, Team::Red, GroundRole::Heavy);
    assert_eq!([g.robots[4].hp, g.robots[4].max_hp], [500, 500]);
    g.validate().unwrap();
    g.advance_ns(120 * S);
    assert_eq!(g.damage_robot(1, 100, false), 100);
}
