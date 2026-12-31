// SPDX-License-Identifier: MIT OR Apache-2.0
// Copyright (c) 2026 hxyulin <hxyulin@proton.me>
//! Native UC 2027 V1.1.0 §§5.1, 5.3–5.5 combat lifecycle state and tables.
use super::match_rules::{GroundRole, Robot};
use crate::{InfantryChassis, InfantryLauncher, Stats};
use serde::{Deserialize, Serialize};

/// Ten-hertz cooling/healing settlement period, UC §5.1.3, in nanoseconds.
pub const SETTLEMENT_NS: u64 = 100_000_000;
/// Six-second out-of-combat and remote-delivery delay, UC Table 2-1/§5.3.
pub const SIX_SECONDS_NS: u64 = 6_000_000_000;
/// Level thresholds in tenths of XP, UC Table 5-16; shared XP rounds to 0.1.
pub const EXPERIENCE_TENTHS: [u64; 10] = [
    0, 5500, 11000, 16500, 22000, 27500, 33000, 38500, 44000, 50000,
];
/// Remote logistics already paid for; HP delivery is cancelled by death.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Delivery {
    /// Running-round delivery deadline, in nanoseconds.
    pub due_ns: u64,
    /// Rounds to deliver, or zero for a 60%-maximum-HP purchase.
    pub rounds: u32,
}
/// A normal respawn's progress; paid respawn bypasses this timer (§5.3.2).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Respawn {
    /// Original progress requirement, in ns of progress, before base logistics.
    pub original_ns: u64,
    /// Accumulated progress, at one or four progress-ns per simulation-ns.
    pub progress_ns: u64,
}
/// Heavy 42 mm damage-suppression authority, UC §5.4.2/Table 5-8. The idle and
/// speed-module causes are derived from time and connectivity instead of latched.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Suppression {
    /// Suppressed by unavailability, overfire or a third postmortem launch until
    /// the Heavy is alive with positive allowance.
    pub latched: bool,
    /// Running-round time of the last detected 42 mm launch, in ns.
    pub last_launch_ns: Option<u64>,
    /// When the Heavy last became defeated or offline, in running-round ns.
    pub unavailable_since_ns: Option<u64>,
    /// 42 mm launches since the current defeat.
    pub postmortem_launches: u8,
}
/// Delay from defeat or disconnection to 42 mm suppression, UC Table 5-8.
pub const UNAVAILABLE_SUPPRESSION_NS: u64 = 3_000_000_000;
/// Idle time without a 42 mm launch that suppresses its damage, UC Table 5-8.
pub const IDLE_SUPPRESSION_NS: u64 = 4_000_000_000;
impl Suppression {
    pub(super) fn record_launch(&mut self, now_ns: u64, defeated: bool) {
        self.last_launch_ns = Some(now_ns);
        if defeated {
            self.postmortem_launches = self.postmortem_launches.saturating_add(1);
            self.latched |= self.postmortem_launches >= 3;
        }
    }
    pub(super) fn settle(&mut self, now_ns: u64, available: bool, has_allowance: bool) {
        if !available {
            self.unavailable_since_ns.get_or_insert(now_ns);
        }
        self.latched |= self
            .unavailable_since_ns
            .is_some_and(|t| now_ns.saturating_sub(t) >= UNAVAILABLE_SUPPRESSION_NS);
        if available {
            self.unavailable_since_ns = None;
            self.postmortem_launches = 0;
            self.latched &= !has_allowance;
        }
    }
}
/// Complete per-robot combat authority, independent of physics and host time.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Combat {
    /// Referee buffer, power cut and module observations, UC §§5.1.4–5.
    pub power: super::power::Power,
    /// Sentry mode and cumulative posture authority, UC §5.7.2.
    pub sentry: super::sentry::Sentry,
    /// Infantry chassis choice; table values are native 2027, not 2026 Stats.
    pub chassis: InfantryChassis,
    /// Infantry launcher choice; other roles ignore this field.
    pub launcher: InfantryLauncher,
    /// Chassis choice has been confirmed during this running round.
    pub chassis_locked: bool,
    /// Launcher choice has been confirmed during this running round.
    pub launcher_locked: bool,
    /// Current level, 1–10; Sentry remains level one.
    pub level: u8,
    /// Accumulated experience in tenths, including distributed awards.
    pub experience_tenths: u64,
    /// Launcher heat in tenths of a heat unit.
    pub heat_tenths: u64,
    /// Heat limit exceeded; stays latched until heat reaches zero.
    pub overheated: bool,
    /// Permanent heat lock, once heat exceeds the Figure 5-1 threshold.
    pub heat_locked_for_round: bool,
    /// Temporary overspeed lock deadline, in running-round nanoseconds.
    pub overspeed_until_ns: u64,
    /// Permanent overspeed lock, independent of heat and module connectivity.
    pub overspeed_locked_for_round: bool,
    /// Speed-monitor link state; reconnection clears only this lock cause.
    pub speed_module_online: bool,
    /// Sampled localization link; missing localization alters Radar accuracy (§5.1.5).
    pub localization_module_online: bool,
    /// Remaining rounds for this robot’s caliber (§5.4.2).
    pub allowance: u32,
    /// Simulator Hero conversion has installed the Heavy launcher; reset each round.
    #[serde(default)]
    pub heavy_installed: bool,
    /// Heavy 42 mm damage suppression, UC Table 5-8; other roles leave it default.
    pub suppression: Suppression,
    /// Time of last launch or actual HP loss; None means initially out of combat.
    pub last_combat_ns: Option<u64>,
    /// Own supply RFID expiry, including detection while defeated.
    pub supply_expires_ns: Option<u64>,
    /// Own vantage RFID expiry; grants defense and ammunition exchange (§5.6.4.3).
    pub vantage_expires_ns: Option<u64>,
    /// Normal respawn progress while defeated.
    pub respawn: Option<Respawn>,
    /// Number of paid respawns before the next death.
    pub paid_respawns: u32,
    /// Weakness blocks launching and ordinary benefits.
    pub weakened: bool,
    /// Paid weakness deadline; None for normal weakness cleared by a service card.
    pub weakness_until_ns: Option<u64>,
    /// Respawn invincibility deadline, in running-round ns.
    pub invincible_until_ns: u64,
    /// Normal respawn's earliest invincibility end on service-card recovery.
    pub minimum_invincible_until_ns: u64,
    /// Paid respawn's reported doubled-power deadline; power enforcement is separate.
    pub double_power_until_ns: u64,
    /// Six-second paid ammunition/HP deliveries.
    pub deliveries: Vec<Delivery>,
    /// Sentry's last collected minute; uncollected 100-round grants accumulate.
    pub sentry_collected_minutes: u32,
    /// Fractional healing carry, in 1/200,000,000 HP, rounded cumulatively.
    pub healing_carry: i64,
    /// Half-tenth of a heat unit carried by fractional cooling; always 0 or 1.
    pub cooling_half_carry: u8,
}
impl Default for Combat {
    fn default() -> Self {
        Self {
            power: Default::default(),
            sentry: Default::default(),
            chassis: InfantryChassis::HpFocused,
            launcher: InfantryLauncher::CoolingFocused,
            chassis_locked: false,
            launcher_locked: false,
            level: 1,
            experience_tenths: 0,
            heat_tenths: 0,
            overheated: false,
            heat_locked_for_round: false,
            overspeed_until_ns: 0,
            overspeed_locked_for_round: false,
            speed_module_online: true,
            localization_module_online: true,
            allowance: 0,
            heavy_installed: false,
            suppression: Suppression::default(),
            last_combat_ns: None,
            supply_expires_ns: None,
            vantage_expires_ns: None,
            respawn: None,
            paid_respawns: 0,
            weakened: false,
            weakness_until_ns: None,
            invincible_until_ns: 0,
            minimum_invincible_until_ns: 0,
            double_power_until_ns: 0,
            deliveries: vec![],
            sentry_collected_minutes: 0,
            healing_carry: 0,
            cooling_half_carry: 0,
        }
    }
}
impl Combat {
    /// Whether six continuous seconds have passed without a launch or HP loss.
    pub fn out_of_combat(&self, now_ns: u64) -> bool {
        self.last_combat_ns
            .is_none_or(|t| now_ns.saturating_sub(t) >= SIX_SECONDS_NS)
    }
    /// Independent launcher locks, excluding phase, HP and allowance checks.
    pub fn launcher_locked(&self, now_ns: u64) -> bool {
        self.weakened
            || self.overheated
            || self.heat_locked_for_round
            || self.overspeed_locked_for_round
            || now_ns < self.overspeed_until_ns
            || !self.speed_module_online
    }
    /// Whether a Heavy's 42 mm hits deal no damage right now, UC Table 5-8. An
    /// offline speed module is total packet loss, above the table's 5% threshold.
    pub fn large_suppressed(&self, now_ns: u64) -> bool {
        self.suppression.latched
            || !self.speed_module_online
            || self
                .suppression
                .last_launch_ns
                .is_none_or(|t| now_ns.saturating_sub(t) >= IDLE_SUPPRESSION_NS)
    }
    /// Heat-induced first-person video cut; permanent launch lock alone does
    /// not extend the cut after heat cools to zero (UC §5.1.3).
    pub fn video_cut(&self) -> bool {
        self.overheated
    }
    /// Validate finite-range integer state before authoritative restore.
    pub fn validate(&self, now_ns: u64) -> bool {
        self.power.validate(now_ns)
            && self.sentry.validate(now_ns)
            && (1..=10).contains(&self.level)
            && self.cooling_half_carry <= 1
            && u64::from(self.sentry_collected_minutes) <= now_ns / 60_000_000_000
            && self.deliveries.iter().all(|d| d.rounds <= 1000)
            && self.heat_tenths <= 1_000_000
            && self.healing_carry.unsigned_abs() <= 100_000_000
            && self.last_combat_ns.is_none_or(|t| t <= now_ns)
            && self
                .suppression
                .last_launch_ns
                .into_iter()
                .chain(self.suppression.unavailable_since_ns)
                .all(|t| t <= now_ns)
            && self
                .deliveries
                .iter()
                .all(|d| d.due_ns <= now_ns.saturating_add(SIX_SECONDS_NS))
            && self
                .supply_expires_ns
                .into_iter()
                .chain(self.vantage_expires_ns)
                .all(|t| t <= now_ns.saturating_add(2_000_000_000))
    }
}
impl Robot {
    /// Native UC Tables 3-6, 5-17 and 5-18, with reported paid-respawn power.
    /// The shared Stats value is a data type; no 2026 performance tables run.
    pub fn stats(&self, now_ns: u64) -> Stats {
        let c = &self.combat;
        let i = usize::from(c.level.clamp(1, 10) - 1);
        let (hp, power) = if c.chassis == InfantryChassis::PowerFocused {
            (
                [150, 175, 200, 225, 250, 275, 300, 325, 350, 400][i],
                [60, 65, 70, 75, 80, 85, 90, 95, 100, 100][i],
            )
        } else {
            (
                [200, 225, 250, 275, 300, 325, 350, 375, 400, 400][i],
                [45, 50, 55, 60, 65, 70, 75, 80, 90, 100][i],
            )
        };
        let (limit, cooling) = if c.launcher == InfantryLauncher::BurstFocused {
            (
                [170, 180, 190, 200, 210, 220, 230, 240, 250, 260][i],
                [5, 7, 9, 11, 12, 13, 14, 16, 18, 20][i],
            )
        } else {
            (
                [40, 48, 56, 64, 72, 80, 88, 96, 104, 120][i],
                [12, 14, 16, 18, 20, 22, 24, 26, 28, 30][i],
            )
        };
        let mut stats = if self.role == GroundRole::Infantry {
            Stats {
                max_hp: hp,
                chassis_power_w: power,
                heat_limit: limit,
                cooling_per_s: cooling,
            }
        } else {
            Stats {
                max_hp: if self.role == GroundRole::Heavy {
                    // Table 5-17; the level stands for the completed assemblies.
                    match c.level {
                        _ if c.heavy_installed => 600,
                        0..=4 => 400,
                        5..=6 => 450,
                        _ => 500,
                    }
                } else {
                    200
                },
                chassis_power_w: if self.role == GroundRole::Heavy {
                    50
                } else {
                    60
                },
                heat_limit: if self.role == GroundRole::Heavy && c.heavy_installed {
                    300
                } else {
                    100
                },
                cooling_per_s: if self.role == GroundRole::Heavy && c.heavy_installed {
                    100
                } else {
                    10
                },
            }
        };
        if self.role == GroundRole::Sentry && c.sentry.mode == super::sentry::Mode::Automatic {
            stats = Stats {
                max_hp: 400,
                chassis_power_w: 100,
                heat_limit: 260,
                cooling_per_s: 30,
            };
        }
        if now_ns < c.double_power_until_ns {
            stats.chassis_power_w = (stats.chassis_power_w * 2).min(200);
        }
        stats
    }
    /// Raise a Heavy to its assembly level; a living one gains the added maximum HP.
    pub(super) fn set_heavy_level(&mut self, level: u8, now_ns: u64) {
        self.combat.level = level;
        let max_hp = self.stats(now_ns).max_hp;
        if self.hp > 0 {
            self.hp += max_hp.saturating_sub(self.max_hp);
        }
        self.max_hp = max_hp;
    }
    /// Whether this live, connected robot is currently out of combat.
    pub fn out_of_combat(&self, now_ns: u64) -> bool {
        self.hp > 0 && self.online && self.combat.out_of_combat(now_ns)
    }
    /// Whether own supply detection is still within the two-second RFID grace.
    pub fn in_supply(&self, now_ns: u64) -> bool {
        self.combat.supply_expires_ns.is_some_and(|t| t > now_ns)
    }
}
