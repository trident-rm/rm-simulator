// SPDX-License-Identifier: MIT OR Apache-2.0
// Copyright (c) 2026 hxyulin <hxyulin@proton.me>
//! RMUC 2027 V1.1.0 combat/control subset (§§5.1–5.6, 5.8).
//! Contacts are external observations; no geometry, physics or wall clock lives here.
use super::*;
/// Native continuous field effects and read-only control diagnostics.
pub mod buffs;
mod lifecycle;

/// UC §5.6.1 base HP; no virtual shield in this season.
pub const BASE_HP: u32 = 10_000;
/// UC §5.6.1 initial outpost HP.
pub const OUTPOST_HP: u32 = 1_000;
/// UC §5.6.4.1 activation expiry delay, in nanoseconds.
pub const RFID_GRACE_NS: u64 = 2_000_000_000;
/// UC §5.6.4.9 opposing Fortress occupation to open base armor.
pub const FORTRESS_NS: u64 = 10_000_000_000;
/// UC §5.6.4.9 progress retention after death/expiry, in nanoseconds.
pub const RETAIN_NS: u64 = 3_000_000_000;
/// UC §5.6.4.9 opposing Fortress unlock, also §5.6.1 rotor stop.
pub const THREE_MIN_NS: u64 = 180_000_000_000;
/// Simulator countdown before the seven-minute running phase.
pub const COUNTDOWN_NS: u64 = 5_000_000_000;

/// Precise competition and manual identity carried in checkpoints.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Ruleset {
    /// RMUC 2027 rule manual V1.1.0 (2026-12-30), native combat/control subset.
    Rmuc2027V1_1,
}
/// Live phase; countdown duration is kept separately in [`Match`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Phase {
    /// Free practice, before Start.
    Idle,
    /// Five-second simulator countdown.
    Countdown,
    /// Running seven-minute round.
    Running,
    /// Result settled; rule clocks and scoring stop.
    Finished,
}
/// Roles eligible for 2027 ground RFID, distinct from 2026 Hero/Engineer.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum GroundRole {
    /// Heavy; model support is supplied by the caller.
    Heavy,
    /// Infantry, using native 2027 experience and performance tables.
    Infantry,
    /// Automatic or semi-automatic Sentry (UC Table 3-6).
    Sentry,
}
/// One eligible robot and its restorable activation/progress state.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Robot {
    /// Never-reused chassis identity.
    pub id: u32,
    /// Team fixed at deployment.
    pub team: Team,
    /// Official 2027 ground role.
    pub role: GroundRole,
    /// Remaining HP; zero removes all RFID eligibility immediately.
    pub hp: u32,
    /// Current maximum HP from native 2027 role, level and chassis choice.
    pub max_hp: u32,
    /// Native 2027 heat, allowance, experience, healing and respawn state.
    pub combat: super::combat::Combat,
    /// Referee connectivity; an offline robot cannot activate RFID.
    pub online: bool,
    /// RFID expiry by side, then Outpost/CentralHighland/Base/Fortress.
    pub expires_ns: [Option<u64>; 8],
    /// Opponent Fortress opening progress per original field side, in ns.
    pub fortress_ns: [u64; 2],
    /// Last time each Fortress timer was active; controls the three-second hold.
    pub fortress_last_ns: [Option<u64>; 2],
    /// Raw traversal observations, pending sequences and timed terrain benefits.
    pub terrain: super::terrain::Terrain,
}
/// Immutable winning comparison, UC §5.8.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Result {
    /// Winning side, or `None` when all comparisons tie.
    pub winner: Option<Team>,
    /// First deciding comparison, or draw.
    pub reason: ResultReason,
}
/// Comparison order at base destruction or timeout.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum ResultReason {
    /// A base reached zero: compare remaining base HP.
    BaseDestroyed,
    /// Timeout: accumulated control.
    Control,
    /// Timeout: attack damage actually applied to enemy HP.
    AttackDamage,
    /// Timeout: total living robot HP.
    RobotHp,
    /// Every comparison tied.
    Draw,
}
/// Complete serializable authority. Durations are nanoseconds, never tick counts.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Match {
    /// Ruleset identity; prevents interpreting these records as an RMUL match.
    pub ruleset: Ruleset,
    /// Running/countdown/finished state.
    pub phase: Phase,
    /// Countdown time left, in nanoseconds.
    pub countdown_ns: u64,
    /// Territory authority, including mutable physical outpost ownership.
    pub control: Control,
    /// Bases in Red/Blue order.
    pub base_hp: [u32; 2],
    /// Lowest Base HP reached this round, UC §5.6.4.9; repairs never erase it.
    pub base_lowest_hp: [u32; 2],
    /// Fortress reserve units spent this round, by defending side (§5.6.4.9).
    /// Simulator policy: one persistent pool per side; re-entry does not refill it.
    pub fortress_reserve_used: [u32; 2],
    /// Outposts by original side, not current owner.
    pub outpost_hp: [u32; 2],
    /// Open base protective armor, Red/Blue.
    pub base_open: [bool; 2],
    /// First permanent rotor stop in running-round nanoseconds, by original side.
    pub rotor_stopped_ns: [Option<u64>; 2],
    /// Shared random direction, persisted so restores never reroll it.
    pub rotor_direction: i8,
    /// Damage credited to each attacking team, excluding overkill and friendly damage.
    pub attack_damage: [u64; 2],
    /// Combat economy balances, UC Table 5-6; including assembly income.
    pub gold: [u32; 2],
    /// Rounds bought for gold by team, capped at 1,000 (Table 5-7).
    pub purchased_rounds: [u32; 2],
    /// Purchased 42 mm rounds, capped at 100 per team (UC Table 5-7).
    #[serde(default)]
    pub purchased_heavy_rounds: [u32; 2],
    /// Assembly-controlled Infantry level caps; initially five (Table 5-13).
    pub level_caps: [u8; 2],
    /// Button-driven assembly attempts and permanent progression, Red then Blue.
    pub assembly: [super::assembly::Assembly; 2],
    /// Historical opponent-minus-own Base HP deficits, UC §5.7.1.
    #[serde(default)]
    pub heavy_hp_deficit: [u32; 2],
    /// Historical opponent-minus-own control deficits, UC §5.7.1.
    #[serde(default)]
    pub heavy_control_deficit: [u32; 2],
    /// Adaptive-armor observations, selection-time areas and opportunities.
    pub adaptive: super::adaptive::Adaptive,
    /// Radar marks, decoded observations and opportunity timers, UC §5.7.4.
    pub radar: super::radar::Radar,
    /// Native team Rune authority, Red then Blue, independent of the 2026 engine.
    pub runes: [super::rune::Rune; 2],
    /// Robots in ascending id order, excluding departed players.
    pub robots: Vec<Robot>,
    /// First own robot occupying each Fortress.
    pub fortress_robot: [Option<u32>; 2],
    /// Settled result, present only after finishing.
    pub result: Option<Result>,
}
impl Default for Match {
    fn default() -> Self {
        Self::new(1)
    }
}
impl Match {
    /// Create idle rules. The host supplies one random sign per round; both
    /// rotors share it (UC §5.6.1). No randomness is read in the engine.
    ///
    /// ```
    /// use rm_sim_gameplay::rmuc_2027::match_rules::{Match, Phase, COUNTDOWN_NS};
    /// let mut game = Match::new(-1);
    /// game.start(-1);
    /// game.advance_ns(COUNTDOWN_NS);
    /// assert_eq!(game.phase, Phase::Running);
    /// assert_eq!(game.elapsed_ns(), 0);
    /// ```
    pub fn new(direction: i8) -> Self {
        Self {
            ruleset: Ruleset::Rmuc2027V1_1,
            phase: Phase::Idle,
            countdown_ns: 0,
            control: Control::new(),
            base_hp: [BASE_HP; 2],
            base_lowest_hp: [BASE_HP; 2],
            fortress_reserve_used: [0; 2],
            outpost_hp: [OUTPOST_HP; 2],
            base_open: [false; 2],
            rotor_stopped_ns: [None; 2],
            rotor_direction: if direction < 0 { -1 } else { 1 },
            attack_damage: [0; 2],
            gold: [0; 2],
            purchased_rounds: [0; 2],
            purchased_heavy_rounds: [0; 2],
            level_caps: [5; 2],
            assembly: std::array::from_fn(|_| Default::default()),
            heavy_hp_deficit: [0; 2],
            heavy_control_deficit: [0; 2],
            adaptive: super::adaptive::Adaptive::default(),
            radar: Default::default(),
            runes: std::array::from_fn(|i| super::rune::Rune::new(direction, i as u64 + 1)),
            robots: vec![],
            fortress_robot: [None; 2],
            result: None,
        }
    }
    /// Running-round clock, independent of the field clock and pause duration.
    pub fn elapsed_ns(&self) -> u64 {
        self.control.snapshot().elapsed_ns
    }
    /// Register a prototype. Infantry uses HP-priority level one (200 HP,
    /// UC Table 5-18); automatic Sentry defaults to 400 HP (UC Table 3-6).
    pub fn add_robot(&mut self, id: u32, team: Team, role: GroundRole) {
        self.robots.retain(|r| r.id != id);
        self.robots.push(Robot {
            id,
            team,
            role,
            hp: if role == GroundRole::Infantry {
                200
            } else {
                400
            },
            max_hp: if role == GroundRole::Infantry {
                200
            } else {
                400
            },
            combat: super::combat::Combat {
                allowance: if role == GroundRole::Sentry { 300 } else { 0 },
                ..Default::default()
            },
            online: true,
            expires_ns: [None; 8],
            fortress_ns: [0; 2],
            fortress_last_ns: [None; 2],
            terrain: super::terrain::Terrain::default(),
        });
        if role == GroundRole::Heavy {
            let (level, now) = (self.assembly[team.index()].heavy_level(), self.elapsed_ns());
            let robot = self.robots.last_mut().expect("just added");
            robot.set_heavy_level(level, now);
        }
        self.robots.sort_by_key(|r| r.id);
        for marks in &mut self.radar.marks {
            marks.insert(
                id,
                super::radar::Mark {
                    next_wrong_ns: self.control.snapshot().elapsed_ns
                        + super::radar::INTERRUPTION_NS,
                    ..Default::default()
                },
            );
        }
    }
    /// UC §5.7.1 launcher permission. Negative calculated times unlock immediately.
    /// Historical deficits survive repairs and control catch-up until the next round.
    ///
    /// ```
    /// use rm_sim_gameplay::{Team, rmuc_2027::match_rules::{Match, COUNTDOWN_NS}};
    /// let mut game = Match::new(1);
    /// game.start(1);
    /// game.advance_ns(COUNTDOWN_NS + 300_000_000_000);
    /// assert!(game.heavy_unlocked(Team::Red));
    /// ```
    pub fn heavy_unlocked(&self, team: Team) -> bool {
        let i = team.index();
        self.phase == Phase::Running
            && (self.assembly[i].highest() >= 3
                || i128::from(self.elapsed_ns()) * 150
                    >= (45_000i128
                        - i128::from(self.heavy_hp_deficit[i]) * 3
                        - i128::from(self.heavy_control_deficit[i]) * 100)
                        * 1_000_000_000)
    }
    pub(super) fn observe_heavy_deficits(&mut self) {
        let points = self.control.snapshot().points;
        for team in Team::BOTH {
            let (i, j) = (team.index(), team.other().index());
            self.heavy_hp_deficit[i] =
                self.heavy_hp_deficit[i].max(self.base_hp[j].saturating_sub(self.base_hp[i]));
            self.heavy_control_deficit[i] =
                self.heavy_control_deficit[i].max(points[j].saturating_sub(points[i]));
        }
    }
    /// Start a new countdown; clear stale RFID, progress, damage and results.
    pub fn start(&mut self, direction: i8) {
        let rune_seeds = self.runes.each_ref().map(|r| r.seed);
        let robots = self
            .robots
            .iter()
            .map(|r| {
                (
                    r.id,
                    r.team,
                    r.role,
                    r.combat.chassis,
                    r.combat.launcher,
                    r.combat.sentry.mode,
                    r.combat.chassis_locked,
                    r.combat.launcher_locked,
                )
            })
            .collect::<Vec<_>>();
        *self = Self::new(direction);
        for (r, seed) in self.runes.iter_mut().zip(rune_seeds) {
            r.seed = seed;
        }
        for (id, team, role, chassis, launcher, mode, chassis_locked, launcher_locked) in robots {
            self.add_robot(id, team, role);
            let robot = self.robots.iter_mut().find(|r| r.id == id).unwrap();
            robot.combat.sentry.mode = mode;
            robot.combat.chassis = chassis;
            robot.combat.launcher = launcher;
            robot.combat.chassis_locked = chassis_locked;
            robot.combat.launcher_locked = launcher_locked;
            robot.max_hp = robot.stats(0).max_hp;
            robot.hp = robot.max_hp;
        }
        self.phase = Phase::Countdown;
        self.countdown_ns = COUNTDOWN_NS;
    }
    /// Validate a decoded checkpoint before using it to restore a world.
    pub fn validate(&self) -> std::result::Result<(), &'static str> {
        Control::restore(self.control.snapshot().clone())
            .map_err(|_| "invalid 2027 control state")?;
        if (self.phase == Phase::Running && self.elapsed_ns() >= ROUND_NS)
            || self.runes.iter().any(|r| !r.validate(self.elapsed_ns()))
            || !self.adaptive.validate(self.elapsed_ns())
            || !self.radar.validate(
                self.elapsed_ns(),
                &self.robots.iter().map(|r| r.id).collect::<Vec<_>>(),
            )
            || self.assembly.iter().any(|a| !a.validate(self.elapsed_ns()))
            || (self
                .assembly
                .iter()
                .all(|a| a.outcome == super::assembly::Outcome::Active)
                && self.assembly.iter().any(|a| a.difficulty == 4))
            || self.purchased_rounds.iter().any(|&v| v > 1000)
            || self.purchased_heavy_rounds.iter().any(|&v| v > 100)
            || self.heavy_hp_deficit.iter().any(|&v| v > BASE_HP)
            || Team::BOTH
                .into_iter()
                .any(|t| self.level_caps[t.index()] != self.assembly[t.index()].level_cap())
            || self.robots.iter().any(|r| {
                !r.combat.validate(self.elapsed_ns())
                    || !r.terrain.validate(self.elapsed_ns())
                    || r.combat.level > self.level_caps[r.team.index()]
                    || r.max_hp != r.stats(self.elapsed_ns()).max_hp
            })
            || self.base_hp.iter().any(|&v| v > BASE_HP)
            || self
                .base_lowest_hp
                .iter()
                .zip(self.base_hp)
                .any(|(&low, hp)| low > hp)
            || Team::BOTH
                .into_iter()
                .any(|side| self.fortress_reserve_used[side.index()] > self.fortress_capacity(side))
            || self.outpost_hp.iter().any(|&v| v > OUTPOST_HP)
            || ![-1, 1].contains(&self.rotor_direction)
            || self.countdown_ns > COUNTDOWN_NS
            || self.robots.windows(2).any(|w| w[0].id >= w[1].id)
            || self.robots.iter().any(|r| {
                r.hp > r.max_hp
                    || r.max_hp == 0
                    || (r.combat.heat_tenths
                        > u64::from(r.stats(self.elapsed_ns()).heat_limit) * 10
                        && !r.combat.overheated)
                    || (r.combat.heat_tenths
                        > u64::from(
                            r.stats(self.elapsed_ns()).heat_limit
                                + if r.role == GroundRole::Heavy {
                                    200
                                } else {
                                    100
                                },
                        ) * 10
                        && !r.combat.heat_locked_for_round)
                    || (r.hp > 0 && r.combat.respawn.is_some())
                    || r.combat
                        .respawn
                        .as_ref()
                        .is_some_and(|p| p.original_ns == 0)
                    || (r.role == GroundRole::Infantry
                        && (r.combat.experience_tenths
                            > super::combat::EXPERIENCE_TENTHS
                                [usize::from(self.level_caps[r.team.index()] - 1)]
                            || usize::from(r.combat.level)
                                != super::combat::EXPERIENCE_TENTHS
                                    .iter()
                                    .take(usize::from(self.level_caps[r.team.index()]))
                                    .filter(|&&t| t <= r.combat.experience_tenths)
                                    .count()))
                    || r.fortress_ns.iter().any(|&p| p > FORTRESS_NS)
                    || r.expires_ns
                        .iter()
                        .flatten()
                        .any(|&t| t > self.elapsed_ns() + RFID_GRACE_NS)
                    || r.fortress_last_ns
                        .iter()
                        .flatten()
                        .any(|&t| t > self.elapsed_ns())
            })
            || self
                .rotor_stopped_ns
                .iter()
                .flatten()
                .any(|&t| t > self.elapsed_ns())
            || self
                .control
                .snapshot()
                .outposts
                .iter()
                .zip(self.outpost_hp)
                .any(|(o, hp)| o.alive != (hp > 0))
            || (self.phase == Phase::Finished) != self.result.is_some()
        {
            return Err("invalid 2027 match checkpoint");
        }
        Ok(())
    }
    /// Report a physical contact at the current round time. Loss retains its
    /// previous expiry; death, disconnection and removal revoke eligibility.
    pub fn observe(&mut self, id: u32, side: Team, point: Point, present: bool) {
        let now = self.elapsed_ns();
        let index = point_index(side, point);
        if self.phase == Phase::Running
            && present
            && let Some(r) = self
                .robots
                .iter_mut()
                .find(|r| r.id == id && r.hp > 0 && r.online)
        {
            r.expires_ns[index] = Some(now + RFID_GRACE_NS);
        }
    }
    fn eligible(&self, r: &Robot, side: Team, point: Point) -> bool {
        if r.hp == 0
            || !r.online
            || r.combat.weakened
            || !r.expires_ns[point_index(side, point)].is_some_and(|t| t > self.elapsed_ns())
        {
            return false;
        }
        match point {
            Point::Fortress => {
                let controller = self.control.snapshot().territories[side.index()]
                    .control
                    .team();
                controller != side
                    && (r.team == side
                        || (self.elapsed_ns() >= THREE_MIN_NS && controller == r.team))
            }
            _ => true,
        }
    }
    pub(super) fn resolve(&mut self) -> Vec<[bool; 8]> {
        if self.phase != Phase::Running || self.elapsed_ns() >= ROUND_NS {
            return vec![[false; 8]; self.robots.len()];
        }

        let mut active = self
            .robots
            .iter()
            .map(|r| std::array::from_fn(|i| self.eligible(r, Team::BOTH[i / 4], points()[i % 4])))
            .collect::<Vec<_>>();
        for side in Team::BOTH {
            let s = side.index();
            let index = point_index(side, Point::Fortress);
            if !self.fortress_robot[s].is_some_and(|id| {
                self.robots
                    .iter()
                    .zip(&active)
                    .any(|(r, a)| r.id == id && r.team == side && a[index])
            }) {
                self.fortress_robot[s] = self
                    .robots
                    .iter()
                    .zip(&active)
                    .find(|(r, a)| r.team == side && a[index])
                    .map(|(r, _)| r.id);
            }
        }
        // Arbitration only masks eligibility; keep the same allocation.
        for (r, a) in self.robots.iter().zip(&mut active) {
            for side in Team::BOTH {
                a[point_index(side, Point::Fortress)] &=
                    r.team != side || self.fortress_robot[side.index()] == Some(r.id);
            }
        }
        for side in Team::BOTH {
            // The Fortress grants its own effects but controls no territory.
            for point in [Point::Outpost, Point::CentralHighland, Point::Base] {
                let i = point_index(side, point);
                let teams = Team::BOTH.map(|team| {
                    self.robots
                        .iter()
                        .zip(&active)
                        .any(|(r, a)| r.team == team && a[i])
                });
                self.control
                    .set_activation(side, point, teams)
                    .expect("valid constituent point");
            }
        }
        self.settle_suppression();
        active
    }
    /// Advance only explicit simulation time. Expiry boundaries split intervals
    /// so one call and any partition of it have the same rule result.
    pub fn advance_ns(&mut self, mut duration: u64) {
        if self.phase == Phase::Countdown {
            let used = duration.min(self.countdown_ns);
            self.countdown_ns -= used;
            duration -= used;
            if self.countdown_ns == 0 {
                self.phase = Phase::Running;
                self.gold = [800; 2];
                for rune in &mut self.runes {
                    rune.settle(0);
                }
            }
        }
        while duration > 0 && self.phase == Phase::Running {
            let now = self.elapsed_ns();
            self.resolve_service_recovery();
            let active = self.resolve();
            let mut dt = duration
                .min(ROUND_NS - now)
                .min(SCORE_PERIOD_NS - now % SCORE_PERIOD_NS);
            dt = dt
                .min(self.combat_boundary_ns())
                .min(self.radar_boundary_ns());
            for a in &self.assembly {
                if a.outcome == super::assembly::Outcome::Active {
                    dt = dt.min(a.deadline_ns.saturating_sub(now));
                }
            }
            for rune in &self.runes {
                dt = dt.min(rune.boundary(now));
            }
            // A capture changes Outpost/Fortress eligibility immediately, even
            // between score or combat settlements (UC Table 5-22, §5.6.4.9).
            for territory in &self.control.snapshot().territories {
                if territory.direction() == 1 {
                    dt = dt.min(CAPTURE_NS - territory.progress_ns);
                }
            }
            if now < THREE_MIN_NS {
                dt = dt.min(THREE_MIN_NS - now);
            }
            for r in &self.robots {
                if r.role == GroundRole::Sentry && r.hp > 0 && r.online {
                    dt = dt.min(r.combat.sentry.boundary());
                }
            }
            for (r, a) in self.robots.iter().zip(&active) {
                for expiry in r.expires_ns.iter().flatten().filter(|&&t| t > now) {
                    dt = dt.min(*expiry - now);
                }
                for side in Team::BOTH {
                    let s = side.index();
                    if r.team != side && a[point_index(side, Point::Fortress)] && !self.base_open[s]
                    {
                        dt = dt.min(FORTRESS_NS - r.fortress_ns[s]);
                    } else if let Some(last) = r.fortress_last_ns[s]
                        && last + RETAIN_NS > now
                    {
                        dt = dt.min(last + RETAIN_NS - now);
                    }
                }
            }
            if dt == 0 {
                break;
            }
            for (r, a) in self.robots.iter_mut().zip(&active) {
                for side in Team::BOTH {
                    let s = side.index();
                    if r.team != side && a[point_index(side, Point::Fortress)] && !self.base_open[s]
                    {
                        r.fortress_ns[s] = (r.fortress_ns[s] + dt).min(FORTRESS_NS);
                        r.fortress_last_ns[s] = Some(now + dt);
                        if r.fortress_ns[s] == FORTRESS_NS {
                            self.base_open[s] = true;
                        }
                    } else if r.fortress_last_ns[s].is_none_or(|last| now >= last + RETAIN_NS) {
                        r.fortress_ns[s] = 0;
                        r.fortress_last_ns[s] = None;
                    }
                }
            }
            for r in &mut self.robots {
                if r.role == GroundRole::Sentry && r.hp > 0 && r.online {
                    r.combat.sentry.advance(dt);
                }
            }
            let radar_before = self.elapsed_ns();
            let events = self.control.advance_ns(dt);
            self.apply_events(events);
            self.observe_heavy_deficits();
            let at = self.elapsed_ns();
            for side in Team::BOTH {
                if self.runes[side.index()].settle(at) {
                    self.rune_big_experience(side);
                }
            }
            self.settle_assembly();
            self.advance_radar(dt, radar_before);
            self.advance_combat(dt);
            self.settle_power_modules();
            if at < ROUND_NS && at.is_multiple_of(10_000_000_000) {
                for team in Team::BOTH {
                    self.gold[team.index()] = self.gold[team.index()]
                        .saturating_add(self.assembly[team.index()].income_per_10s);
                }
            }
            let now = self.elapsed_ns();
            for robot in &mut self.robots {
                robot.terrain.expire(now);
            }
            // Publish expiry at the endpoint itself, including when the caller
            // pauses or checkpoints without making another advance.
            let now = self.elapsed_ns();
            for robot in &mut self.robots {
                for side in Team::BOTH {
                    let i = side.index();
                    if robot.fortress_last_ns[i].is_some_and(|last| now >= last + RETAIN_NS) {
                        robot.fortress_ns[i] = 0;
                        robot.fortress_last_ns[i] = None;
                    }
                }
            }
            duration -= dt;
            let base_open = self.base_open;
            self.outposts().settle_rotors(base_open);
            if self.elapsed_ns() == ROUND_NS {
                self.finish();
            }
        }
        if self.phase == Phase::Running {
            self.resolve();
        }
    }
    pub(super) fn outposts(&mut self) -> super::equipment::Outposts<'_> {
        super::equipment::Outposts::new(
            &mut self.control,
            &mut self.outpost_hp,
            &mut self.rotor_stopped_ns,
        )
    }
    pub(super) fn bases(&mut self) -> super::equipment::Bases<'_> {
        super::equipment::Bases::new(&self.control, &mut self.base_hp, &mut self.base_lowest_hp)
    }
    fn apply_events(&mut self, events: Vec<Event>) {
        self.outposts().apply_events(&events);
    }
    /// Spend a native team Rune opportunity in a running round (§5.6.3).
    pub fn activate_rune(&mut self, team: Team) -> std::result::Result<(), &'static str> {
        if self.phase != Phase::Running {
            return Err("Rune activation requires a running round");
        }
        self.runes[team.index()].activate(self.elapsed_ns())
    }
    /// Resolve an eligible physical Rune strike at current running time. Benefits belong
    /// to the face's team regardless of which ground robot fired (§5.6.3).
    pub fn hit_rune(&mut self, team: Team, blade: u8, ring: u8) -> super::rune::Hit {
        if self.phase != Phase::Running {
            return super::rune::Hit::Ignored;
        }
        let before = self.runes[team.index()].big_successes;
        let result = self.runes[team.index()].hit(self.elapsed_ns(), blade, ring);
        if self.runes[team.index()].big_successes > before {
            self.rune_big_experience(team);
        }
        result
    }
    fn rune_big_experience(&mut self, team: Team) {
        let ids = self
            .robots
            .iter()
            .filter(|r| r.team == team && r.hp > 0 && r.role == GroundRole::Infantry)
            .map(|r| r.id)
            .collect::<Vec<_>>();
        if !ids.is_empty() {
            let xp = (7500 + ids.len() as u64 / 2) / ids.len() as u64;
            for id in ids {
                self.grant_experience(id, xp);
            }
        }
    }
    /// Current activation flags after eligibility and Fortress arbitration.
    pub fn activations(&mut self) -> Vec<(u32, [bool; 8])> {
        let resolved = self.resolve();
        self.robots
            .iter()
            .zip(resolved)
            .map(|(r, a)| (r.id, a))
            .collect()
    }
    /// Apply Table 5-2 structure and field-adjusted robot projectile damage. The caller
    /// supplies the target and caliber. With no coordinates this API uses default
    /// armor; physical callers use [`Match::armor_hit`] for adaptive regions.
    /// Table 5-8 suppresses 42 mm damage at the moment of the hit (§5.6.4.1).
    pub fn hit(
        &mut self,
        target: crate::Target,
        shooter: Option<u32>,
        caliber: crate::Caliber,
    ) -> u32 {
        self.hit_with_region(target, shooter, caliber, super::adaptive::Region::Default)
    }
    /// Apply a calibrated armor hit with its Table 5-5 raw-damage region.
    /// Raw damage is multiplied before attack/defense; no coordinates are inferred.
    pub fn hit_with_region(
        &mut self,
        target: crate::Target,
        shooter: Option<u32>,
        caliber: crate::Caliber,
        region: super::adaptive::Region,
    ) -> u32 {
        if self.phase != Phase::Running {
            return 0;
        }
        if caliber == crate::Caliber::Mm42 {
            self.settle_suppression();
            if !shooter.is_some_and(|id| {
                self.robots.iter().any(|r| {
                    r.id == id
                        && r.role == GroundRole::Heavy
                        && r.combat.heavy_installed
                        && !r.combat.large_suppressed(self.elapsed_ns())
                })
            }) {
                return 0;
            }
        }
        let raw = if caliber == crate::Caliber::Mm42 {
            100
        } else {
            10
        } * region.half_units();
        let attack = shooter.and_then(|id| self.robots.iter().find(|r| r.id == id).map(|r| r.team));
        let (team, applied) = match target {
            crate::Target::Robot(id) => {
                let Some(r) = self.robots.iter().find(|r| r.id == id) else {
                    return 0;
                };
                let team = r.team;
                let attack_pct = self.attack_pct(attack);
                let d = self.damage_robot(id, (raw * attack_pct + 50) / 100, false);
                (team, d)
            }
            structure => self.damage_structure(attack, structure, raw),
        };
        if let Some(attacker) = attack
            && attacker != team
        {
            self.attack_damage[attacker.index()] += u64::from(applied);
        }
        self.observe_heavy_deficits();
        self.reward_attack(target, shooter, team, applied, Some(caliber));
        // A lethal contact revokes activation in this same event, even when
        // a caller publishes or pauses before the next simulation advance.
        self.resolve();
        if self.base_hp.contains(&0) {
            self.finish();
        }
        applied
    }
    fn attack_pct(&self, attacker: Option<Team>) -> u32 {
        attacker
            .and_then(|t| self.runes[t.index()].buff.as_ref())
            .map_or(100, |b| b.attack_pct)
    }
    /// The structure's current owner and the HP it loses after attack and defense.
    fn damage_structure(
        &mut self,
        attacker: Option<Team>,
        target: crate::Target,
        raw: u32,
    ) -> (Team, u32) {
        let owner = match target {
            crate::Target::Base(team) => team,
            crate::Target::Outpost(side) => self.control.snapshot().outposts[side.index()].owner,
            crate::Target::Robot(_) => unreachable!("robots are not structures"),
        };
        let defense = self.runes[owner.index()]
            .buff
            .as_ref()
            .map_or(0, |b| b.defense_pct)
            .max(self.assembly[owner.index()].defense_pct());
        let damage = (raw * self.attack_pct(attacker) * (100 - defense) + 5000) / 10000;
        let applied = match target {
            crate::Target::Outpost(side) => self.outposts().damage(side, damage),
            _ => self.bases().damage(owner, damage),
        };
        (owner, applied)
    }
    /// Settle damage by something other than a ground robot's projectile.
    pub(super) fn strike_structure(
        &mut self,
        attacker: Team,
        target: crate::Target,
        raw: u32,
    ) -> u32 {
        let (owner, applied) = self.damage_structure(Some(attacker), target, raw);
        if owner != attacker {
            self.attack_damage[attacker.index()] += u64::from(applied);
        }
        self.observe_heavy_deficits();
        self.reward_attack(target, None, owner, applied, None);
        self.resolve();
        if self.base_hp.contains(&0) {
            self.finish();
        }
        applied
    }
    /// Set an operator HP override without crediting attack damage. A lethal
    /// outpost override still applies the ownership/destruction transition.
    pub fn set_outpost_hp(&mut self, side: Team, hp: u32) {
        self.outposts().set_hp(side, hp);
    }
    /// Set a base's HP directly; zero ends a running round, without attack credit.
    pub fn set_base_hp(&mut self, team: Team, hp: u32) {
        self.bases().set_hp(team, hp);
        if self.phase == Phase::Running {
            self.observe_heavy_deficits();
        }
        if self.phase == Phase::Running && hp == 0 {
            self.finish();
        }
    }
    /// Settle UC §5.8 in order. Surviving base HP never breaks a timeout tie.
    pub fn finish(&mut self) {
        for a in &mut self.assembly {
            if a.outcome == super::assembly::Outcome::Active {
                a.outcome = super::assembly::Outcome::Cancelled;
            }
        }
        let comparison = if self.base_hp.contains(&0) {
            vec![(self.base_hp.map(u64::from), ResultReason::BaseDestroyed)]
        } else {
            vec![
                (
                    self.control.snapshot().points.map(u64::from),
                    ResultReason::Control,
                ),
                (self.attack_damage, ResultReason::AttackDamage),
                (
                    Team::BOTH.map(|team| {
                        self.robots
                            .iter()
                            .filter(|r| r.team == team)
                            .map(|r| u64::from(r.hp))
                            .sum()
                    }),
                    ResultReason::RobotHp,
                ),
            ]
        };
        let result = comparison
            .into_iter()
            .find(|(v, _)| v[0] != v[1])
            .map(|(v, reason)| Result {
                winner: Some(if v[0] > v[1] { Team::Red } else { Team::Blue }),
                reason,
            })
            .unwrap_or(Result {
                winner: None,
                reason: ResultReason::Draw,
            });
        self.result = Some(result);
        self.phase = Phase::Finished;
    }
}
/// Point slot in one side's four activation inputs.
pub const fn points() -> [Point; 4] {
    [
        Point::Outpost,
        Point::CentralHighland,
        Point::Base,
        Point::Fortress,
    ]
}
/// Flat RFID slot by original field side, then constituent point.
pub const fn point_index(side: Team, point: Point) -> usize {
    side.index() * 4
        + match point {
            Point::Outpost => 0,
            Point::CentralHighland => 1,
            Point::Base => 2,
            Point::Fortress => 3,
        }
}

#[cfg(test)]
mod tests {
    use super::*;
    const SECOND: u64 = 1_000_000_000;
    fn running() -> Match {
        let mut g = Match::new(-1);
        g.add_robot(1, Team::Red, GroundRole::Infantry);
        g.add_robot(2, Team::Blue, GroundRole::Infantry);
        g.phase = Phase::Running;
        g
    }
    fn hold(g: &mut Match, contacts: &[(u32, Team, Point)], seconds: u64) {
        for _ in 0..seconds * 10 {
            for &(id, side, point) in contacts {
                g.observe(id, side, point, true);
            }
            g.advance_ns(SECOND / 10);
        }
    }
    #[test]
    fn countdown_and_expiry_survive_roundtrip_and_partitioning() {
        let mut a = running();
        a.start(-1);
        a.advance_ns(COUNTDOWN_NS - 1);
        assert_eq!(a.phase, Phase::Countdown);
        assert_eq!(a.elapsed_ns(), 0);
        a.advance_ns(1);
        assert_eq!(a.phase, Phase::Running);
        a.observe(1, Team::Blue, Point::Base, true);
        let mut b: Match = serde_json::from_slice(&serde_json::to_vec(&a).unwrap()).unwrap();
        a.advance_ns(3 * SECOND);
        for t in [1, 123_456_789, 1_876_543_210, SECOND] {
            b.advance_ns(t);
        }
        assert_eq!(a, b);
        a.validate().unwrap();
        assert_eq!(a.control.snapshot().territories[3].progress_ns, SECOND);
        assert_eq!(
            a.control.snapshot().territories[3].activations,
            [[false; 2]; 2]
        );
    }
    #[test]
    fn temporary_control_scores_and_transferred_outpost_rebuilds_once() {
        let mut g = running();
        hold(&mut g, &[(1, Team::Blue, Point::CentralHighland)], 5);
        assert_eq!(
            g.control.snapshot().territories[1].control,
            ControlState::Temporary(Team::Red)
        );
        assert_eq!(g.control.snapshot().points, [1, 0]);
        for _ in 0..50 {
            assert_eq!(
                g.hit(
                    crate::Target::Outpost(Team::Blue),
                    Some(1),
                    crate::Caliber::Mm17
                ),
                20
            );
        }
        assert_eq!(
            g.control.snapshot().outposts[1],
            OutpostState {
                owner: Team::Red,
                alive: true
            }
        );
        assert_eq!(g.outpost_hp, [1000, 500]);
        assert_eq!(g.rotor_stopped_ns[1], Some(5 * SECOND));
        hold(&mut g, &[(1, Team::Blue, Point::CentralHighland)], 2);
        assert_eq!(g.control.snapshot().points, [3, 0]);
        assert_eq!(g.rotor_stopped_ns[1], Some(5 * SECOND));
        g.validate().unwrap();
    }
    #[test]
    fn lethal_projectile_clears_activation_without_another_advance() {
        let mut g = running();
        g.observe(1, Team::Blue, Point::Base, true);
        g.advance_ns(1);
        assert_eq!(
            g.control.snapshot().territories[3].activations[0],
            [true, false]
        );
        g.robots.iter_mut().find(|r| r.id == 1).unwrap().hp = 20;
        assert_eq!(
            g.hit(crate::Target::Robot(1), Some(2), crate::Caliber::Mm17),
            20
        );
        assert_eq!(
            g.control.snapshot().territories[3].activations,
            [[false; 2]; 2]
        );
    }
    #[test]
    fn base_protection_needs_full_own_outpost_control_and_uses_flat_2027_damage() {
        let mut g = running();
        assert_eq!(
            g.hit(
                crate::Target::Base(Team::Blue),
                Some(1),
                crate::Caliber::Mm17
            ),
            0
        );
        hold(&mut g, &[(1, Team::Blue, Point::CentralHighland)], 5);
        assert_eq!(
            g.hit(
                crate::Target::Base(Team::Blue),
                Some(1),
                crate::Caliber::Mm17
            ),
            20
        );
        assert_eq!(g.base_hp[1], 9980);
        assert_eq!(g.attack_damage[0], 20);
        assert_eq!(
            g.hit(
                crate::Target::Base(Team::Blue),
                Some(1),
                crate::Caliber::Mm42
            ),
            0
        );
    }
    #[test]
    fn both_teams_activate_central_highland_and_contest_its_territory() {
        let mut g = running();
        g.observe(2, Team::Blue, Point::CentralHighland, true);
        g.advance_ns(1);
        g.observe(1, Team::Blue, Point::CentralHighland, true);
        let active = g.activations();
        assert!(active[0].1[5] && active[1].1[5]);
        for id in [1, 2] {
            assert_eq!(g.field_effects(id).defense_pct, 25);
        }
        g.advance_ns(SECOND);
        let territory = &g.control.snapshot().territories[1];
        assert_eq!(territory.progress_ns, 0);
        assert_eq!(territory.activations[1], [true, true]);
        g.robots[1].hp = 0;
        g.advance_ns(SECOND / 2);
        assert_eq!(g.control.snapshot().territories[1].progress_ns, SECOND / 2);
        assert!(!g.activations()[1].1.iter().any(|a| *a));
    }
    #[test]
    fn enemy_outpost_point_captures_without_granting_its_benefits() {
        let mut g = running();
        g.robots[0].combat.weakened = true;
        hold(&mut g, &[(1, Team::Blue, Point::Outpost)], 1);
        // Weak robots activate nothing, and an enemy Outpost cannot cure them.
        assert!(g.robots[0].combat.weakened);
        assert_eq!(g.control.snapshot().territories[1].progress_ns, 0);
        g.robots[0].combat.weakened = false;
        hold(&mut g, &[(1, Team::Blue, Point::Outpost)], 5);
        assert_eq!(
            g.control.snapshot().territories[1].control,
            ControlState::Temporary(Team::Red)
        );
        assert!(!g.zone_exchange_available(1)); // Needs full control.
        g.validate().unwrap();
    }
    #[test]
    fn fortress_activation_never_affects_the_base_territory() {
        let mut g = running();
        g.add_robot(3, Team::Red, GroundRole::Infantry);
        g.advance_ns(THREE_MIN_NS);
        hold(&mut g, &[(1, Team::Blue, Point::CentralHighland)], 5);
        hold(&mut g, &[(3, Team::Blue, Point::Fortress)], 10);
        assert!(g.base_open[1]);
        let base = &g.control.snapshot().territories[3];
        assert_eq!(base.control, ControlState::Full(Team::Blue));
        assert_eq!((base.progress_ns, base.activations), (0, [[false; 2]; 2]));
    }
    #[test]
    fn opposing_fortress_opens_after_ten_seconds_and_stops_rotors() {
        let mut g = running();
        g.add_robot(3, Team::Red, GroundRole::Infantry);
        g.advance_ns(THREE_MIN_NS);
        assert_eq!(g.rotor_stopped_ns, [Some(THREE_MIN_NS); 2]);
        hold(&mut g, &[(1, Team::Blue, Point::CentralHighland)], 5);
        hold(
            &mut g,
            &[
                (1, Team::Blue, Point::CentralHighland),
                (3, Team::Blue, Point::Fortress),
            ],
            9,
        );
        assert!(!g.base_open[1]);
        hold(
            &mut g,
            &[
                (1, Team::Blue, Point::CentralHighland),
                (3, Team::Blue, Point::Fortress),
            ],
            1,
        );
        assert!(g.base_open[1]);
    }
    #[test]
    fn outpost_destruction_changes_full_to_temporary_then_activation_transfers() {
        let mut g = running();
        g.set_outpost_hp(Team::Red, 0);
        assert_eq!(
            g.control.snapshot().territories[0].control,
            ControlState::Temporary(Team::Red)
        );
        assert!(!g.control.base_protected(Team::Red));
        g.advance_ns(30 * SECOND);
        assert_eq!(
            g.control.snapshot().territories[0].control,
            ControlState::Temporary(Team::Red)
        );
        hold(&mut g, &[(2, Team::Red, Point::Outpost)], 5);
        assert_eq!(
            g.control.snapshot().territories[0].control,
            ControlState::Full(Team::Blue)
        );
        assert_eq!(g.outpost_hp[0], 500);
        assert_eq!(g.rotor_stopped_ns[0], Some(0));
    }
    #[test]
    fn timeout_ignores_surviving_base_hp_and_uses_attack_then_robot_hp() {
        let mut g = running();
        g.base_hp = [100, 9999];
        g.advance_ns(ROUND_NS);
        assert_eq!(
            g.result,
            Some(Result {
                winner: None,
                reason: ResultReason::Draw
            })
        );
        let mut g = running();
        g.attack_damage = [1, 0];
        g.advance_ns(ROUND_NS);
        assert_eq!(
            g.result.as_ref().unwrap().reason,
            ResultReason::AttackDamage
        );
        let mut g = running();
        g.robots[1].hp = 199;
        g.advance_ns(ROUND_NS);
        assert_eq!(g.result.as_ref().unwrap().reason, ResultReason::RobotHp);
    }
    #[test]
    fn timeout_control_precedes_attack_damage() {
        let mut g = running();
        hold(&mut g, &[(1, Team::Blue, Point::CentralHighland)], 5);
        g.attack_damage = [0, 10_000];
        g.finish();
        assert_eq!(
            g.result,
            Some(Result {
                winner: Some(Team::Red),
                reason: ResultReason::Control
            })
        );
    }
    #[test]
    fn fortress_progress_pauses_for_three_seconds_after_death_then_resets() {
        let mut g = running();
        g.add_robot(3, Team::Red, GroundRole::Infantry);
        g.advance_ns(THREE_MIN_NS);
        hold(&mut g, &[(1, Team::Blue, Point::CentralHighland)], 5);
        hold(
            &mut g,
            &[
                (1, Team::Blue, Point::CentralHighland),
                (3, Team::Blue, Point::Fortress),
            ],
            4,
        );
        let mut expired = g.clone();
        g.robots[2].hp = 0;
        hold(&mut g, &[(1, Team::Blue, Point::CentralHighland)], 2);
        assert_eq!(g.robots[2].fortress_ns[1], 4 * SECOND);
        g.robots[2].hp = 200;
        hold(
            &mut g,
            &[
                (1, Team::Blue, Point::CentralHighland),
                (3, Team::Blue, Point::Fortress),
            ],
            6,
        );
        assert!(g.base_open[1]);
        expired.robots[2].hp = 0;
        hold(&mut expired, &[(1, Team::Blue, Point::CentralHighland)], 4);
        assert_eq!(expired.robots[2].fortress_ns[1], 0);
        expired.robots[2].hp = 200;
        hold(
            &mut expired,
            &[
                (1, Team::Blue, Point::CentralHighland),
                (3, Team::Blue, Point::Fortress),
            ],
            6,
        );
        assert!(!expired.base_open[1]);
    }
    #[test]
    fn offline_robot_loses_eligibility_without_waiting_for_grace() {
        let mut g = running();
        g.observe(1, Team::Blue, Point::Base, true);
        g.advance_ns(1);
        assert_eq!(
            g.control.snapshot().territories[3].activations[0],
            [true, false]
        );
        g.robots[0].online = false;
        g.advance_ns(1);
        assert_eq!(
            g.control.snapshot().territories[3].activations[0],
            [false, false]
        );
        g.validate().unwrap();
    }
    #[test]
    fn lethal_base_override_finishes_immediately_and_round_never_runs_past_timeout() {
        let mut g = running();
        g.set_base_hp(Team::Blue, 0);
        let result = g.result.clone();
        g.advance_ns(ROUND_NS * 2);
        assert_eq!(g.elapsed_ns(), 0);
        assert_eq!(g.result, result);
        assert_eq!(result.unwrap().winner, Some(Team::Red));
        let mut g = running();
        g.advance_ns(ROUND_NS * 2);
        assert_eq!(g.elapsed_ns(), ROUND_NS);
    }
}

#[cfg(test)]
mod heavy_proxy_tests {
    use super::*;
    #[test]
    fn unlock_uses_historical_deficits_and_inclusive_fractional_time() {
        let mut g = Match::new(1);
        g.start(1);
        g.advance_ns(COUNTDOWN_NS);
        g.base_hp[0] -= 500;
        g.observe_heavy_deficits();
        g.base_hp[0] = BASE_HP;
        assert_eq!(g.heavy_hp_deficit[0], 500);
        assert!(!g.heavy_unlocked(Team::Red));
        g.advance_ns(290_000_000_000 - 1);
        assert!(!g.heavy_unlocked(Team::Red));
        g.advance_ns(1);
        assert!(g.heavy_unlocked(Team::Red));
        assert!(!g.heavy_unlocked(Team::Blue));
        g.start(1);
        assert_eq!(g.heavy_hp_deficit, [0; 2]);
        g.advance_ns(COUNTDOWN_NS);
        g.heavy_control_deficit[0] = 451;
        assert!(g.heavy_unlocked(Team::Red)); // negative threshold: immediate policy
    }
    #[test]
    fn l3_unlock_does_not_require_time_gate() {
        let mut g = Match::new(1);
        g.start(1);
        g.advance_ns(COUNTDOWN_NS);
        g.start_assembly(Team::Red, 1).unwrap();
        g.finish_assembly(Team::Red).unwrap();
        g.advance_ns(60_000_000_000);
        g.start_assembly(Team::Red, 2).unwrap();
        g.finish_assembly(Team::Red).unwrap();
        g.advance_ns(60_000_000_000);
        g.start_assembly(Team::Red, 3).unwrap();
        g.finish_assembly(Team::Red).unwrap();
        assert!(g.heavy_unlocked(Team::Red));
        assert!(!g.heavy_unlocked(Team::Blue));
    }
}
