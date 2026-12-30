// SPDX-License-Identifier: MIT OR Apache-2.0
// Copyright (c) 2026 hxyulin <hxyulin@proton.me>
//! UC 2027 V1.1.0 §5.2 adaptive armor. The center is fixed at selection; the
//! area follows both teams' accuracy in real time (Q&A #50).
//! Coordinates are quantized to micrometres for exact checkpoint equality.
use crate::{Target, Team};
use serde::{Deserialize, Serialize};

/// One detected projectile contact, including protected or invincible targets.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Impact {
    /// Round time in nanoseconds.
    pub time_ns: u64,
    /// Identified attacking team, or unknown for an unattributed projectile.
    pub attacker: Option<Team>,
    /// Physical target's owner at contact, including transferred outposts.
    pub victim: Team,
    /// Structure side or robot identity.
    pub target: Target,
    /// Detector index within the physical target.
    pub plate: u32,
    /// Bottom-left detector coordinates, horizontal right then up, in µm.
    pub position_um: [u32; 2],
    /// Detector width and height in µm, not the surrounding armor housing.
    pub size_um: [u32; 2],
    /// Classification at contact time; later selections never rewrite history.
    pub region: Region,
}
/// Damage class from UC Table 5-5, applied to raw projectile damage.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum Region {
    /// No selected finite area: ordinary raw damage.
    #[default]
    Default,
    /// Inside or on the selected circle: half raw damage.
    Reinforced,
    /// Outside a selected finite circle: one and a half raw damage.
    Unreinforced,
}
impl Region {
    /// Exact multiplier in half units: 1, 2 or 3, UC Table 5-5.
    ///
    /// ```
    /// use rm_sim_gameplay::rmuc_2027::adaptive::Region;
    /// assert_eq!(20 * Region::Reinforced.half_units() / 2, 10);
    /// assert_eq!(20 * Region::Unreinforced.half_units() / 2, 30);
    /// ```
    pub fn half_units(self) -> u32 {
        match self {
            Self::Default => 2,
            Self::Reinforced => 1,
            Self::Unreinforced => 3,
        }
    }
}
/// One team's reinforced region. The center holds until another opportunity is
/// spent; the area follows [`Adaptive::area_share`] after every launch and hit.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Selection {
    /// Shared bottom-left detector coordinates in micrometres, never normalized.
    /// Nonnegative centers may lie outside an individual smaller plate.
    pub center_um: [u32; 2],
    /// Latest defined plate-area fraction in parts per billion. It keeps its
    /// value while the formula is undefined, which always happens right after a
    /// selection because that restarts the opponent's spread window.
    /// None means no area has been defined yet, so the armor acts as default.
    pub area_share_ppb: Option<u32>,
    /// Running-round selection time in nanoseconds.
    pub selected_ns: u64,
}
impl Selection {
    /// Circle radius squared in square micrometres for this detector size.
    /// Circle portions beyond plate edges are discarded without resizing.
    pub fn radius_squared_um2(&self, size_um: [u32; 2]) -> Option<f64> {
        self.area_share_ppb.map(|share| {
            f64::from(size_um[0]) * f64::from(size_um[1]) * f64::from(share)
                / 1e9
                / std::f64::consts::PI
        })
    }
    /// Classify a point using the current area; the circle boundary is reinforced.
    ///
    /// ```
    /// use rm_sim_gameplay::rmuc_2027::adaptive::{Selection, Region};
    /// let selection = Selection {
    ///     center_um: [45_000, 44_000], area_share_ppb: Some(333_333_333),
    ///     selected_ns: 60_000_000_000,
    /// };
    /// assert_eq!(selection.region([45_000, 44_000], [90_000, 88_000]), Region::Reinforced);
    /// ```
    pub fn region(&self, position_um: [u32; 2], size_um: [u32; 2]) -> Region {
        let Some(radius2) = self.radius_squared_um2(size_um) else {
            return Region::Default;
        };
        let [x, y] =
            std::array::from_fn(|i| f64::from(position_um[i]) - f64::from(self.center_um[i]));
        if x * x + y * y <= radius2 {
            Region::Reinforced
        } else {
            Region::Unreinforced
        }
    }
}
/// Full round observations, selected regions and accumulating opportunities.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Adaptive {
    /// Successfully launched projectiles by attacking team.
    pub launches: [u32; 2],
    /// Accumulating one-minute selection opportunities (§5.2).
    pub opportunities: [u32; 2],
    /// Opportunities spent by team on selecting or restoring default armor; they
    /// never return on death or transfer.
    pub selections: [u32; 2],
    /// Selected centers and current area fractions, Red then Blue.
    pub selected: [Option<Selection>; 2],
    /// Contacts retained for exact coordinate medians and future victim/Radar views.
    pub impacts: Vec<Impact>,
    /// Both teams' `launches` when either team's armor state last changed; zero
    /// before the first change. The trigger counts launches after it (§5.2).
    pub launches_at_change: [u32; 2],
    /// Length of `impacts` when each team's own armor state last changed; zero
    /// before that team's first change.
    pub impacts_at_change: [usize; 2],
}
/// UC §5.2: launches and hits each team needs since the last armor-state change.
pub const TRIGGER_COUNT: u32 = 10;
/// A finite, defined team's accuracy and spread calculation (§5.2).
#[derive(Clone, Debug, PartialEq)]
pub struct Accuracy {
    /// Enemy armor detections divided by launches; not clamped to one.
    pub hit_rate: f64,
    /// Coordinate-wise median in metres from detector bottom-left, over hits
    /// since the opponent's armor state last changed.
    pub median_m: [f64; 2],
    /// Median distance from the coordinate-wise median, in metres.
    pub spread_m: f64,
    /// Hit rate divided by spread, in inverse metres.
    pub accuracy_per_m: f64,
}
/// An undefined accuracy formula; the last defined area stays in force.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Undefined {
    /// No launches establish an accuracy denominator.
    NoLaunches,
    /// No identified enemy hits since the opponent's last change establish medians.
    NoHits,
    /// Median spread is zero; the manual gives no finite replacement.
    ZeroSpread,
}
fn median(mut values: Vec<f64>) -> f64 {
    let n = values.len();
    let (below, &mut upper, _) = values.select_nth_unstable_by(n / 2, f64::total_cmp);
    if n.is_multiple_of(2) {
        let lower = below.iter().copied().max_by(f64::total_cmp);
        (lower.unwrap_or(upper) + upper) / 2.
    } else {
        upper
    }
}
impl Adaptive {
    /// Count only identified hits on enemy armor; unknown/friendly hits remain
    /// in the observation history but do not invent an attacking team's accuracy.
    pub fn enemy_hits(&self, team: Team) -> impl Iterator<Item = &Impact> {
        self.enemy_hits_from(team, 0)
    }
    fn enemy_hits_from(&self, team: Team, start: usize) -> impl Iterator<Item = &Impact> {
        self.impacts
            .iter()
            .skip(start)
            .filter(move |h| h.attacker == Some(team) && h.victim != team)
    }
    /// One team's launches and enemy hits since either team's armor state last
    /// changed, or since the round began (§5.2 trigger condition).
    pub fn trigger_counts(&self, team: Team) -> [u32; 2] {
        let i = team.index();
        let start = self.impacts_at_change.into_iter().max().unwrap_or(0);
        [
            self.launches[i].saturating_sub(self.launches_at_change[i]),
            self.enemy_hits_from(team, start).count() as u32,
        ]
    }
    /// Whether the team has an opportunity and **both** teams have reached
    /// [`TRIGGER_COUNT`] launches and hits. This does not require finite
    /// accuracy: an undefined first selection acts as default armor until defined.
    pub fn selection_ready(&self, team: Team) -> bool {
        self.opportunities[team.index()] > 0
            && Team::BOTH
                .into_iter()
                .all(|t| self.trigger_counts(t).iter().all(|&n| n >= TRIGGER_COUNT))
    }
    /// Evaluate defined statistics without choosing a reinforcement policy. The
    /// hit rate covers the whole round; the spread covers hits since the
    /// opponent's armor state last changed (§5.2).
    ///
    /// ```
    /// use rm_sim_gameplay::{Team, rmuc_2027::adaptive::{Adaptive, Undefined}};
    /// assert_eq!(Adaptive::default().accuracy(Team::Red), Err(Undefined::NoLaunches));
    /// ```
    pub fn accuracy(&self, team: Team) -> Result<Accuracy, Undefined> {
        let launches = self.launches[team.index()];
        if launches == 0 {
            return Err(Undefined::NoLaunches);
        }
        let hits = self
            .enemy_hits_from(team, self.impacts_at_change[team.other().index()])
            .collect::<Vec<_>>();
        if hits.is_empty() {
            return Err(Undefined::NoHits);
        }
        let center = std::array::from_fn(|i| {
            median(
                hits.iter()
                    .map(|h| h.position_um[i] as f64 * 1e-6)
                    .collect(),
            )
        });
        let spread = median(
            hits.iter()
                .map(|h| {
                    (h.position_um[0] as f64 * 1e-6 - center[0])
                        .hypot(h.position_um[1] as f64 * 1e-6 - center[1])
                })
                .collect(),
        );
        if spread == 0. {
            return Err(Undefined::ZeroSpread);
        }
        let rate = self.enemy_hits(team).count() as f64 / f64::from(launches);
        Ok(Accuracy {
            hit_rate: rate,
            median_m: center,
            spread_m: spread,
            accuracy_per_m: rate / spread,
        })
    }
    /// Current formula-defined area fraction for non-singular teams (§5.2).
    pub fn area_share(&self, team: Team) -> Result<f64, Undefined> {
        let rho = self.accuracy(team)?.accuracy_per_m / self.accuracy(team.other())?.accuracy_per_m;
        Ok(rho * rho / (2. + rho * rho))
    }
    fn area_share_ppb(&self, team: Team) -> Option<u32> {
        self.area_share(team).ok().map(|v| (v * 1e9).round() as u32)
    }
    /// Resize both selected regions from the current statistics (§5.2, Q&A #50).
    /// The match calls this after each counted launch and armor hit. An
    /// undefined formula leaves the last defined area in force.
    pub fn refresh_areas(&mut self) {
        for team in Team::BOTH {
            if self.selected[team.index()].is_none() {
                continue;
            }
            let share = self.area_share_ppb(team);
            if let (Some(selection), Some(_)) = (&mut self.selected[team.index()], share) {
                selection.area_share_ppb = share;
            }
        }
    }
    /// Spend one opportunity to select/change the common center (§5.2).
    /// The caller supplies running time. Undefined accuracy keeps the team's
    /// previous area, or default armor when it has none.
    /// No opportunity is spent when either team's trigger counts are short.
    pub fn select(
        &mut self,
        team: Team,
        center_um: [u32; 2],
        now_ns: u64,
    ) -> Result<(), &'static str> {
        if !self.selection_ready(team) {
            return Err(
                "adaptive armor needs an opportunity and ten launches and hits by both teams",
            );
        }
        // Read before `change` restarts the opponent's spread window.
        let previous = self.selected[team.index()].as_ref();
        let area_share_ppb = self
            .area_share_ppb(team)
            .or_else(|| previous.and_then(|s| s.area_share_ppb));
        self.change(
            team,
            Some(Selection {
                center_um,
                area_share_ppb,
                selected_ns: now_ns,
            }),
        );
        Ok(())
    }
    /// Spend one opportunity to restore a team's armor to the default state
    /// (§5.2). Only a selected center can be restored, and the trigger counts
    /// do not apply because the manual attaches them to choosing a center.
    ///
    /// ```
    /// use rm_sim_gameplay::{Team, rmuc_2027::adaptive::Adaptive};
    /// let mut armor = Adaptive { opportunities: [1, 0], ..Default::default() };
    /// assert!(armor.restore_default(Team::Red).is_err()); // Already default.
    /// assert_eq!(armor.opportunities, [1, 0]);
    /// ```
    pub fn restore_default(&mut self, team: Team) -> Result<(), &'static str> {
        if self.opportunities[team.index()] == 0 {
            return Err("restoring default armor needs an opportunity");
        }
        if self.selected[team.index()].is_none() {
            return Err("armor is already in its default state");
        }
        self.change(team, None);
        Ok(())
    }
    // Every spent opportunity is an armor-state change and restarts the counts.
    fn change(&mut self, team: Team, selected: Option<Selection>) {
        self.opportunities[team.index()] -= 1;
        self.selections[team.index()] += 1;
        self.selected[team.index()] = selected;
        self.launches_at_change = self.launches;
        self.impacts_at_change[team.index()] = self.impacts.len();
    }
    /// Classify the victim's current plate; ownership follows the physical target.
    pub fn region(&self, victim: Team, position_um: [u32; 2], size_um: [u32; 2]) -> Region {
        self.selected[victim.index()]
            .as_ref()
            .map_or(Region::Default, |s| s.region(position_um, size_um))
    }
    /// Reject malformed coordinates and future observations before restore.
    pub fn validate(&self, elapsed_ns: u64) -> bool {
        Team::BOTH.into_iter().all(|team| {
            let i = team.index();
            let earned = elapsed_ns / 60_000_000_000;
            let selection_valid = match &self.selected[i] {
                // Restoring default needs a selection first.
                None => self.selections[i] != 1,
                Some(s) => {
                    self.selections[i] > 0
                        && s.selected_ns <= elapsed_ns
                        && s.selected_ns >= 60_000_000_000
                        && u64::from(self.selections[i]) <= s.selected_ns / 60_000_000_000
                        && s.area_share_ppb.is_none_or(|v| v <= 1_000_000_000)
                        && Team::BOTH.into_iter().all(|t| {
                            self.impacts
                                .iter()
                                .take(self.impacts_at_change[i])
                                .filter(|h| h.attacker == Some(t) && h.victim != t)
                                .count()
                                >= TRIGGER_COUNT as usize
                        })
                }
            };
            selection_valid
                && self.launches_at_change[i] <= self.launches[i]
                && self.impacts_at_change[i] <= self.impacts.len()
                && (self.selections[i] > 0 || self.impacts_at_change[i] == 0)
                && (self.selections != [0; 2] || self.launches_at_change[i] == 0)
                && u64::from(self.opportunities[i]) + u64::from(self.selections[i]) <= earned
        }) && self.impacts.iter().all(|h| {
            h.time_ns <= elapsed_ns
                && (0..2).all(|i| h.size_um[i] > 0 && h.position_um[i] <= h.size_um[i])
        })
    }
}

impl super::match_rules::Match {
    /// Select native team reinforcement while running (§5.2). Referee/Radar
    /// authorization belongs to the host, never the deterministic engine.
    pub fn select_reinforcement(
        &mut self,
        team: Team,
        center_um: [u32; 2],
    ) -> Result<(), &'static str> {
        if self.phase != super::match_rules::Phase::Running {
            return Err("adaptive armor selection requires a running round");
        }
        self.adaptive.select(team, center_um, self.elapsed_ns())
    }
    /// Spend one opportunity to restore the team's default armor while running (§5.2).
    pub fn restore_default_armor(&mut self, team: Team) -> Result<(), &'static str> {
        if self.phase != super::match_rules::Phase::Running {
            return Err("adaptive armor selection requires a running round");
        }
        self.adaptive.restore_default(team)
    }
    /// Record one calibrated physical armor hit and apply its selected region.
    /// Target ownership, attacker, timestamp and classification are resolved here;
    /// caller-supplied observation values for those fields are overwritten.
    /// Zero-damage accepted contacts still enter the statistics (§5.2). The hit is
    /// classified with the area in force before it, then resizes the regions.
    pub fn armor_hit(
        &mut self,
        mut impact: Impact,
        shooter: Option<u32>,
        caliber: crate::Caliber,
    ) -> u32 {
        if self.phase != super::match_rules::Phase::Running
            || !(0..2).all(|i| impact.size_um[i] > 0 && impact.position_um[i] <= impact.size_um[i])
        {
            return 0;
        }
        impact.victim = match impact.target {
            Target::Base(team) => team,
            Target::Outpost(side) => self.control.snapshot().outposts[side.index()].owner,
            Target::Robot(id) => {
                let Some(robot) = self.robots.iter().find(|r| r.id == id) else {
                    return 0;
                };
                robot.team
            }
        };
        impact.attacker =
            shooter.and_then(|id| self.robots.iter().find(|r| r.id == id).map(|r| r.team));
        impact.time_ns = self.elapsed_ns();
        if caliber == crate::Caliber::Mm42 {
            return self.hit_with_region(impact.target, shooter, caliber, Region::Default);
        }
        impact.region = self
            .adaptive
            .region(impact.victim, impact.position_um, impact.size_um);
        let target = impact.target;
        let region = impact.region;
        self.adaptive.impacts.push(impact);
        self.adaptive.refresh_areas();
        self.hit_with_region(target, shooter, caliber, region)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn impact(attacker: Option<Team>, victim: Team, x: u32, y: u32) -> Impact {
        Impact {
            time_ns: 0,
            attacker,
            victim,
            target: Target::Base(victim),
            plate: 0,
            position_um: [x, y],
            size_um: [100_000; 2],
            region: Region::Default,
        }
    }
    #[test]
    fn medians_unknown_and_friendly_hits_do_not_invent_accuracy() {
        let mut a = Adaptive {
            launches: [4, 4],
            ..Default::default()
        };
        a.impacts = vec![
            impact(Some(Team::Red), Team::Blue, 10_000, 20_000),
            impact(Some(Team::Red), Team::Blue, 30_000, 20_000),
            impact(None, Team::Blue, 90_000, 90_000),
            impact(Some(Team::Red), Team::Red, 99_000, 99_000),
        ];
        let accuracy = a.accuracy(Team::Red).unwrap();
        assert!((accuracy.hit_rate - 0.5).abs() < 1e-12);
        assert!((accuracy.median_m[0] - 0.02).abs() < 1e-12);
        assert!((accuracy.spread_m - 0.01).abs() < 1e-12);
        assert_eq!(a.area_share(Team::Red), Err(Undefined::NoHits));
        a.impacts
            .push(impact(Some(Team::Blue), Team::Red, 10_000, 20_000));
        assert_eq!(a.accuracy(Team::Blue), Err(Undefined::ZeroSpread));
        a.impacts
            .push(impact(Some(Team::Blue), Team::Red, 30_000, 20_000));
        assert!((a.area_share(Team::Red).unwrap() - 1. / 3.).abs() < 1e-12);
        assert!(!a.selection_ready(Team::Red));
        assert!(a.validate(0));
        a.impacts[0].position_um[0] = 100_001;
        assert!(!a.validate(0));
    }
    #[test]
    fn trigger_needs_ten_launches_and_hits_from_both_teams() {
        let hits = |team: Team, n: u32| {
            (0..n).map(move |x| impact(Some(team), team.other(), x * 1000, x * 2000))
        };
        let ready = Adaptive {
            launches: [10; 2],
            opportunities: [1; 2],
            impacts: hits(Team::Red, 10).chain(hits(Team::Blue, 10)).collect(),
            ..Default::default()
        };
        for team in Team::BOTH {
            assert!(ready.selection_ready(team));
            for short in Team::BOTH {
                let mut a = ready.clone();
                a.launches[short.index()] = 9;
                assert!(!a.selection_ready(team));
                let mut a = ready.clone();
                a.impacts = hits(short, 9).chain(hits(short.other(), 10)).collect();
                assert!(!a.selection_ready(team));
            }
            let mut a = ready.clone();
            a.opportunities[team.index()] = 0;
            assert!(!a.selection_ready(team));
        }
        let b: Adaptive = serde_json::from_slice(&serde_json::to_vec(&ready).unwrap()).unwrap();
        assert_eq!(ready, b);
        assert!(b.validate(60_000_000_000));
    }
}
