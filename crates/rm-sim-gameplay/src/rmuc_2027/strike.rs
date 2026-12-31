// SPDX-License-Identifier: MIT OR Apache-2.0
// Copyright (c) 2026 hxyulin <hxyulin@proton.me>
//! Dart hits and drone impacts, UC §5.1.1 (Table 5-2) and §5.7.3.
//!
//! The caller decides whether a dart or drone hits. It also owns the launching station's gate, darts and detection
//! windows. Two effects stay with the caller because they need state this engine does not keep: four fixed-target
//! hits open the base armor, and a base hit suspends the base gain point for 30 s.
use super::Team;
use super::match_rules::{GroundRole, Match, Phase};
use serde::{Deserialize, Serialize};

/// UC Table 5-2: one drone impact on an outpost or base armor module, before attack and defense.
pub const DRONE_IMPACT_HP: u32 = 200;
/// UC Table 5-2: one dart on the outpost's detection module.
pub const OUTPOST_DART_HP: u32 = 1000;

/// The base target the commander chose before opening the gate, UC §5.7.3.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum DartTarget {
    /// Stays at the initial position: 200 HP.
    Fixed,
    /// Moves to a random position before the gate is open: 300 HP.
    RandomFixed,
    /// Moves when a dart is launched: 800 HP.
    RandomMoving,
    /// Moves 1.2 s after a dart is launched: 1250 HP.
    EndMoving,
}
impl DartTarget {
    /// Base HP lost, experience shared by living Infantry, and percentage of maximum HP every living enemy
    /// ground robot loses (Table 5-2, §5.7.3).
    pub const fn effect(self) -> (u32, u32, u32) {
        match self {
            Self::Fixed => (200, 200, 0),
            Self::RandomFixed => (300, 600, 0),
            Self::RandomMoving => (800, 2500, 20),
            Self::EndMoving => (1250, 2500, 50),
        }
    }
}

impl Match {
    /// A drone of `attacker` hits an armor module of an outpost or base. Attack and defense apply as for projectiles
    /// and living Infantry share the experience (Table 5-15). Returns the HP lost.
    pub fn drone_impact(&mut self, attacker: Team, target: crate::Target) -> u32 {
        if self.phase != Phase::Running || matches!(target, crate::Target::Robot(_)) {
            return 0;
        }
        self.strike_structure(attacker, target, DRONE_IMPACT_HP)
    }
    /// A dart of `attacker` hits the outpost on `side`'s half. Defense does not reduce darts (Table 5-26).
    pub fn dart_outpost(&mut self, attacker: Team, side: Team) -> u32 {
        if self.phase != Phase::Running
            || self.control.snapshot().outposts[side.index()].owner == attacker
        {
            return 0;
        }
        let applied = self.outposts().damage(side, OUTPOST_DART_HP);
        self.attack_damage[attacker.index()] += u64::from(applied);
        self.resolve();
        applied
    }
    /// A dart of `attacker` hits the other base. Darts ignore the base's protection and all defense (§5.6.4.1).
    /// Hits on moving targets also open the base armor, hurt every enemy ground robot, invincible ones included,
    /// and end the enemy's Rune and terrain gains.
    ///
    /// ```
    /// use rm_sim_gameplay::{Team, rmuc_2027::{match_rules::{Match, COUNTDOWN_NS}, strike::DartTarget}};
    /// let mut game = Match::new(1);
    /// game.start(1);
    /// game.advance_ns(COUNTDOWN_NS);
    /// assert_eq!(game.dart_base(Team::Red, DartTarget::EndMoving), 1250);
    /// assert!(game.base_open[1]);
    /// ```
    pub fn dart_base(&mut self, attacker: Team, target: DartTarget) -> u32 {
        if self.phase != Phase::Running {
            return 0;
        }
        let enemy = attacker.other();
        let (hp, experience, share) = target.effect();
        let applied = self.bases().pierce(enemy, hp);
        self.attack_damage[attacker.index()] += u64::from(applied);
        let infantry = self
            .robots
            .iter()
            .filter(|r| r.team == attacker && r.role == GroundRole::Infantry && r.hp > 0)
            .map(|r| r.id)
            .collect::<Vec<_>>();
        for &id in &infantry {
            self.grant_experience(id, u64::from(experience) * 10 / infantry.len() as u64);
        }
        if share > 0 {
            self.base_open[enemy.index()] = true;
            self.runes[enemy.index()].buff = None;
            for r in self.robots.iter_mut().filter(|r| r.team == enemy) {
                r.terrain.clear_on_death();
            }
            let hurt = self
                .robots
                .iter()
                .filter(|r| r.team == enemy && r.hp > 0)
                .map(|r| (r.id, r.max_hp * share / 100))
                .collect::<Vec<_>>();
            for (id, amount) in hurt {
                let lost = self.apply_robot_damage(id, amount, true);
                self.attack_damage[attacker.index()] += u64::from(lost);
            }
        }
        self.observe_heavy_deficits();
        if self.base_hp.contains(&0) {
            self.finish();
        }
        applied
    }
}
