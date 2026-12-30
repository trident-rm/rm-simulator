// SPDX-License-Identifier: MIT OR Apache-2.0
// Copyright (c) 2026 hxyulin <hxyulin@proton.me>
//! Real-time reinforced areas and Table 5-5 damage integration.
use rm_sim_gameplay::{
    Caliber, Target, Team,
    rmuc_2027::{
        adaptive::{Impact, Region, Selection},
        match_rules::{COUNTDOWN_NS, GroundRole, Match},
    },
};
const S: u64 = 1_000_000_000;
fn running() -> Match {
    let mut g = Match::new(1);
    g.add_robot(1, Team::Red, GroundRole::Infantry);
    g.add_robot(2, Team::Blue, GroundRole::Infantry);
    g.start(1);
    g.advance_ns(COUNTDOWN_NS + 60 * S);
    g.adaptive.launches = [20; 2];
    g
}
fn impact(target: Target, p: [u32; 2]) -> Impact {
    Impact {
        time_ns: 0,
        attacker: None,
        victim: Team::Red,
        target,
        plate: 0,
        position_um: p,
        size_um: [90_000, 88_000],
        region: Region::Default,
    }
}
fn populate(g: &mut Match, team: Team) {
    for i in 0..10 {
        // Protected Base contacts still establish accuracy; no damage is needed.
        assert_eq!(
            g.armor_hit(
                impact(
                    Target::Base(team.other()),
                    [10_000 + i % 2 * 20_000, 20_000]
                ),
                Some(if team == Team::Red { 1 } else { 2 }),
                Caliber::Mm17
            ),
            0
        );
    }
}
fn ready() -> Match {
    let mut g = running();
    for t in Team::BOTH {
        populate(&mut g, t);
    }
    g
}
#[test]
fn prerequisites_spending_and_rejection_preserve_state() {
    let mut g = running();
    let before = g.clone();
    assert!(g.select_reinforcement(Team::Red, [45_000, 44_000]).is_err());
    assert_eq!(g, before);
    populate(&mut g, Team::Red);
    let before = g.clone();
    assert!(g.select_reinforcement(Team::Red, [45_000, 44_000]).is_err());
    assert_eq!(g, before); // Both teams need ten hits.
    populate(&mut g, Team::Blue);
    g.select_reinforcement(Team::Red, [45_000, 44_000]).unwrap();
    assert_eq!(g.adaptive.opportunities, [0, 1]);
    assert_eq!(g.adaptive.selections, [1, 0]);
    let before = g.clone();
    assert!(g.select_reinforcement(Team::Red, [0, 0]).is_err());
    assert_eq!(g, before);
    g.validate().unwrap();
    g.finish();
    assert!(g.select_reinforcement(Team::Blue, [0, 0]).is_err());
}
#[test]
fn area_follows_launches_and_hits_while_history_is_immutable() {
    let mut g = ready();
    g.select_reinforcement(Team::Red, [45_000, 44_000]).unwrap();
    let share = |g: &Match| g.adaptive.selected[0].as_ref().unwrap().area_share_ppb;
    assert_eq!(share(&g), Some(333_333_333));
    // Selecting restarted Blue's spread window, so the formula is undefined and
    // the last area holds through Blue's launches and first new hit.
    assert!(g.adaptive.area_share(Team::Red).is_err());
    let hit = |x| impact(Target::Outpost(Team::Red), [x, 44_000]);
    assert_eq!(g.armor_hit(hit(45_000), Some(2), Caliber::Mm17), 10);
    assert_eq!(share(&g), Some(333_333_333));
    let past = g.adaptive.impacts.last().unwrap().clone();
    // The second hit defines the spread: Λ is 0.5/10 mm against 0.6/20 mm. It is
    // classified with the old 29 mm radius, before the region grows.
    assert_eq!(g.armor_hit(hit(85_000), Some(2), Caliber::Mm17), 30);
    let rho = (0.5_f64 / 0.01) / (0.6 / 0.02);
    let expected = |rho: f64| Some((rho * rho / (2. + rho * rho) * 1e9).round() as u32);
    assert_eq!(share(&g), expected(rho));
    // The same distance as before, 35 mm, is now reinforced.
    assert_eq!(g.armor_hit(hit(80_000), None, Caliber::Mm17), 10);
    // Red's launches alone lower its hit rate and shrink the region at once.
    for _ in 0..20 {
        g.record_launch(1, 20.);
    }
    assert_eq!(g.adaptive.launches, [40, 20]);
    assert_eq!(share(&g), expected(rho / 2.));
    assert_eq!(
        g.adaptive.selected[0].as_ref().unwrap().center_um,
        [45_000, 44_000]
    );
    assert_eq!(g.adaptive.impacts[20], past);
    let restored: Match = serde_json::from_slice(&serde_json::to_vec(&g).unwrap()).unwrap();
    assert_eq!(restored, g);
    g.validate().unwrap();
}
#[test]
fn any_armor_change_restarts_both_teams_trigger_counts() {
    for changing in Team::BOTH {
        let mut g = ready();
        g.advance_ns(60 * S);
        g.select_reinforcement(changing, [45_000, 44_000]).unwrap();
        for team in Team::BOTH {
            assert_eq!(g.adaptive.trigger_counts(team), [0, 0]);
            assert!(g.select_reinforcement(team, [0, 0]).is_err());
        }
        for team in Team::BOTH {
            populate(&mut g, team);
        }
        g.adaptive.launches = [30, 29];
        assert!(g.select_reinforcement(changing, [0, 0]).is_err());
        g.adaptive.launches = [30, 30];
        g.select_reinforcement(changing.other(), [0, 0]).unwrap();
        g.validate().unwrap();
    }
}
#[test]
fn spread_counts_hits_since_the_opponents_change_but_hit_rate_counts_the_round() {
    let mut g = ready();
    let initial = g.adaptive.accuracy(Team::Red).unwrap();
    assert!((initial.spread_m - 0.01).abs() < 1e-12);
    // Red's own change does not restart the window over Blue's armor.
    g.select_reinforcement(Team::Red, [45_000, 44_000]).unwrap();
    assert_eq!(g.adaptive.accuracy(Team::Red).unwrap(), initial);
    assert!(g.adaptive.accuracy(Team::Blue).is_err());
    for x in [40_000, 80_000] {
        g.armor_hit(
            impact(Target::Base(Team::Red), [x, 20_000]),
            Some(2),
            Caliber::Mm17,
        );
    }
    let blue = g.adaptive.accuracy(Team::Blue).unwrap();
    assert!((blue.median_m[0] - 0.06).abs() < 1e-12);
    assert!((blue.spread_m - 0.02).abs() < 1e-12);
    assert!((blue.hit_rate - 12. / 20.).abs() < 1e-12);
}
#[test]
fn restoring_default_armor_spends_an_opportunity_without_the_trigger() {
    let mut g = ready();
    g.advance_ns(60 * S);
    let before = g.clone();
    assert!(g.restore_default_armor(Team::Red).is_err()); // Already default.
    assert_eq!(g, before);
    g.select_reinforcement(Team::Red, [45_000, 44_000]).unwrap();
    g.restore_default_armor(Team::Red).unwrap();
    assert_eq!(g.adaptive.selected, [None, None]);
    assert_eq!(g.adaptive.opportunities, [0, 2]);
    assert_eq!(g.adaptive.selections, [2, 0]);
    g.validate().unwrap();
    let hit = impact(Target::Outpost(Team::Red), [45_000, 44_000]);
    assert_eq!(g.armor_hit(hit, Some(2), Caliber::Mm17), 20);
    let restored: Match = serde_json::from_slice(&serde_json::to_vec(&g).unwrap()).unwrap();
    restored.validate().unwrap();
    assert_eq!(restored, g);
    g.adaptive.selections[0] = 1; // One spend cannot both select and restore.
    assert!(g.validate().is_err());
    let mut g = ready();
    g.select_reinforcement(Team::Red, [45_000, 44_000]).unwrap();
    assert!(g.restore_default_armor(Team::Red).is_err()); // None left.
    g.finish();
    assert!(g.restore_default_armor(Team::Red).is_err());
}
#[test]
fn circles_scale_by_detector_area_are_clipped_without_resizing_and_include_boundary() {
    let s = Selection {
        center_um: [0, 0],
        area_share_ppb: Some(333_333_333),
        selected_ns: 60 * S,
    };
    let radius = s.radius_squared_um2([100_000; 2]).unwrap().sqrt();
    assert_eq!(
        s.region([radius.floor() as u32, 0], [100_000; 2]),
        Region::Reinforced
    );
    assert_eq!(
        s.region([radius.ceil() as u32, 0], [100_000; 2]),
        Region::Unreinforced
    );
    assert_eq!(s.region([25_000, 0], [100_000; 2]), Region::Reinforced);
    assert_eq!(s.region([25_000, 0], [50_000; 2]), Region::Unreinforced);
    // A zero-area circle still contains its center, exercising exact equality.
    let point = Selection {
        area_share_ppb: Some(0),
        ..s
    };
    assert_eq!(point.region([0, 0], [100_000; 2]), Region::Reinforced);
    assert_eq!(point.region([1, 0], [100_000; 2]), Region::Unreinforced);
}
#[test]
fn regions_multiply_field_defense_and_apply_to_both_sides() {
    for team in Team::BOTH {
        let mut g = ready();
        g.select_reinforcement(team, [45_000, 44_000]).unwrap();
        let robot = if team == Team::Red { 1 } else { 2 };
        let shooter = if team == Team::Red { 2 } else { 1 };
        assert_eq!(
            g.armor_hit(
                impact(Target::Robot(robot), [45_000, 44_000]),
                Some(shooter),
                Caliber::Mm17
            ),
            10
        );
        assert_eq!(
            g.armor_hit(
                impact(Target::Robot(robot), [90_000, 88_000]),
                Some(shooter),
                Caliber::Mm17
            ),
            30
        );
        g.observe(robot, team, rm_sim_gameplay::rmuc_2027::Point::Base, true);
        g.advance_ns(0);
        assert_eq!(
            g.armor_hit(
                impact(Target::Robot(robot), [90_000, 88_000]),
                Some(shooter),
                Caliber::Mm17
            ),
            15
        );
        let last = g.adaptive.impacts.last().unwrap();
        assert_eq!(last.region, Region::Unreinforced);
        assert_eq!(last.attacker, Some(team.other()));
        assert_eq!(last.victim, team);
    }
}
#[test]
fn restore_death_respawn_round_reset_and_malformed_checkpoints() {
    let mut g = ready();
    g.select_reinforcement(Team::Red, [45_000, 44_000]).unwrap();
    g.set_robot_hp(1, 0).unwrap();
    g.set_robot_hp(1, u32::MAX).unwrap();
    let mut restored: Match = serde_json::from_slice(&serde_json::to_vec(&g).unwrap()).unwrap();
    restored.validate().unwrap();
    let hit = impact(Target::Robot(1), [45_000, 44_000]);
    assert_eq!(g.armor_hit(hit.clone(), None, Caliber::Mm17), 10);
    assert_eq!(restored.armor_hit(hit, None, Caliber::Mm17), 10);
    g.advance_ns(3 * S);
    for _ in 0..3 {
        restored.advance_ns(S);
    }
    assert_eq!(g, restored);
    restored.adaptive.selected[0]
        .as_mut()
        .unwrap()
        .area_share_ppb = Some(1_000_000_001);
    assert!(restored.validate().is_err());
    restored = g.clone();
    restored.adaptive.impacts.clear();
    assert!(restored.validate().is_err());
    restored = g.clone();
    restored.adaptive.opportunities[1] = 100;
    assert!(restored.validate().is_err());
    restored = g.clone();
    restored.adaptive.selected[0].as_mut().unwrap().selected_ns = 64 * S;
    assert!(restored.validate().is_err());
    g.start(1);
    assert_eq!(g.adaptive.selected, [None, None]);
    assert_eq!(g.adaptive.selections, [0; 2]);
    assert!(g.adaptive.impacts.is_empty());
}

#[test]
fn transferred_outpost_uses_new_owners_region_and_base_uses_its_own() {
    let mut g = ready();
    g.select_reinforcement(Team::Red, [0, 0]).unwrap();
    for team in Team::BOTH {
        populate(&mut g, team);
    }
    g.adaptive.launches = [30; 2];
    g.select_reinforcement(Team::Blue, [45_000, 44_000])
        .unwrap();
    for _ in 0..5 {
        g.observe(
            2,
            Team::Red,
            rm_sim_gameplay::rmuc_2027::Point::CentralHighland,
            true,
        );
        g.advance_ns(S);
    }
    g.set_outpost_hp(Team::Red, 0);
    assert_eq!(g.control.snapshot().outposts[0].owner, Team::Blue);
    let p = [45_000, 44_000];
    assert_eq!(
        g.armor_hit(impact(Target::Outpost(Team::Red), p), None, Caliber::Mm17),
        10
    );
    assert_eq!(g.adaptive.impacts.last().unwrap().victim, Team::Blue);
    assert_eq!(
        g.adaptive.impacts.last().unwrap().region,
        Region::Reinforced
    );
    assert_eq!(
        g.armor_hit(impact(Target::Base(Team::Red), p), None, Caliber::Mm17),
        30
    );
    assert_eq!(
        g.adaptive.impacts.last().unwrap().region,
        Region::Unreinforced
    );
    g.validate().unwrap();
}

#[test]
fn zero_spread_keeps_default_until_defined_and_missing_coordinates_do_not_invent_regions() {
    {
        let mut g = ready();
        for h in &mut g.adaptive.impacts {
            h.position_um = [20_000; 2];
        }
        g.select_reinforcement(Team::Red, [45_000, 44_000]).unwrap();
        assert_eq!(
            g.adaptive.selected[0].as_ref().unwrap().area_share_ppb,
            None
        );
        assert_eq!(
            g.armor_hit(
                impact(Target::Outpost(Team::Red), [0, 0]),
                None,
                Caliber::Mm17
            ),
            20
        );
        g.validate().unwrap();
    }
    let mut g = ready();
    g.select_reinforcement(Team::Red, [45_000, 44_000]).unwrap();
    // The legacy coordinate-free API explicitly retains default damage.
    assert_eq!(g.hit(Target::Outpost(Team::Red), None, Caliber::Mm17), 20);
    let before = g.clone();
    assert_eq!(
        g.armor_hit(
            impact(Target::Outpost(Team::Red), [90_001, 0]),
            None,
            Caliber::Mm17
        ),
        0
    );
    assert_eq!(g, before);
}

#[test]
fn rune_attack_and_defense_multiply_the_adaptive_raw_damage() {
    let mut g = ready();
    g.select_reinforcement(Team::Red, [45_000, 44_000]).unwrap();
    g.advance_ns(120 * S);
    for team in Team::BOTH {
        g.activate_rune(team).unwrap();
        for _ in 0..10 {
            let blade = g.runes[team.index()]
                .targets
                .iter()
                .position(|&v| v)
                .unwrap() as u8;
            g.hit_rune(team, blade, 5);
        }
    }
    assert_eq!(g.runes[1].buff.as_ref().unwrap().attack_pct, 150);
    assert_eq!(g.field_effects(1).defense_pct, 25);
    // Outside: 20 * 1.5 armor * 1.5 attack * 0.75 defense = 33.75 -> 34.
    assert_eq!(
        g.armor_hit(
            impact(Target::Robot(1), [90_000, 88_000]),
            Some(2),
            Caliber::Mm17
        ),
        34
    );
    assert_eq!(
        g.armor_hit(
            impact(Target::Outpost(Team::Red), [90_000, 88_000]),
            Some(2),
            Caliber::Mm17
        ),
        34
    );
    // Inside: 20 * 0.5 * 1.5 * 0.75 = 11.25 -> 11.
    assert_eq!(
        g.armor_hit(
            impact(Target::Robot(1), [45_000, 44_000]),
            Some(2),
            Caliber::Mm17
        ),
        11
    );
    g.validate().unwrap();
}
