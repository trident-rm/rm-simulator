// SPDX-License-Identifier: MIT OR Apache-2.0
// Copyright (c) 2026 hxyulin <hxyulin@proton.me>
//! Telemetry from native 2027 snapshots in the 2027 custom-client messages.
//! This is privileged caller access; it does not broadcast opponent positions or
//! execute commands. Unsupported fields remain absent rather than mocked as live.
use super::client;
use rm_sim_world::{
    FieldSnapshot, Team,
    gameplay::{
        InfantryChassis, InfantryLauncher,
        rmuc_2027::{ControlState, ROUND_NS, Territory, combat, power, rune, sentry},
    },
    referee::game_team,
    rmuc_2027::match_rules::{GroundRole, Match, Phase, ResultReason, Robot},
};
use serde::{Deserialize, Serialize};

const SECOND_NS: u64 = 1_000_000_000;

/// Transform from arena FLU metres to protocol metres.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct PositionFrame {
    /// Arena origin expressed in protocol metres.
    pub arena_origin_protocol_m: [f64; 3],
    /// Counterclockwise rotation of arena +x in the protocol XY plane, radians.
    pub arena_yaw_protocol_rad: f64,
}
impl PositionFrame {
    /// The RMUC frame of the Table 1-21 note: origin at the fence corner by Red's
    /// supply station, x along the 28 m side toward Blue and y along the 15 m side
    /// toward Red's landing pad. Red's corner is (+14, +7.5) m in the arena, so
    /// this is a half turn. The manual defines no height; z keeps the arena floor.
    ///
    /// ```
    /// use rm_sim_server::referee_protocol::projection::PositionFrame;
    /// assert_eq!(PositionFrame::RMUC_2027.position([0., 0., 0.])?, [14., 7.5, 0.]);
    /// assert_eq!(PositionFrame::RMUC_2027.position([-14., -7.5, 0.])?, [28., 15., 0.]);
    /// # Ok::<(), &'static str>(())
    /// ```
    pub const RMUC_2027: Self = Self {
        arena_origin_protocol_m: [crate::layout::FIELD_HALF_LENGTH_M, 7.5, 0.],
        arena_yaw_protocol_rad: std::f64::consts::PI,
    };
    /// Transform arena FLU metres, rejecting nonfinite/unrepresentable float32 results.
    pub fn position(self, arena_m: [f64; 3]) -> Result<[f32; 3], &'static str> {
        if !self
            .arena_origin_protocol_m
            .into_iter()
            .chain([self.arena_yaw_protocol_rad])
            .chain(arena_m)
            .all(f64::is_finite)
        {
            return Err("position transform must be finite");
        }
        let (s, c) = self.arena_yaw_protocol_rad.sin_cos();
        let [x, y, z] = arena_m;
        let p = [
            c * x - s * y + self.arena_origin_protocol_m[0],
            s * x + c * y + self.arena_origin_protocol_m[1],
            z + self.arena_origin_protocol_m[2],
        ];
        let p = p.map(|v| v as f32);
        if p.into_iter().all(f32::is_finite) {
            Ok(p)
        } else {
            Err("protocol position exceeds float32 range")
        }
    }
}

/// Referee ID of a native robot, Appendix II: Heavy 1, Infantry 3–5, Sentry 7, with
/// 100 added for Blue. The rules do not number Infantry, so the caller does;
/// `infantry_number` is ignored for the other roles.
pub fn referee_id(robot: &Robot, infantry_number: Option<u8>) -> Option<u8> {
    let number = match robot.role {
        GroundRole::Heavy => 1,
        GroundRole::Infantry => infantry_number.filter(|n| (3..=5).contains(n))?,
        GroundRole::Sentry => 7,
    };
    Some(if robot.team == game_team(Team::Blue) {
        100 + number
    } else {
        number
    })
}

fn native(field: &FieldSnapshot) -> Result<&Match, &'static str> {
    field
        .rmuc_2027
        .as_ref()
        .map(|state| &state.game)
        .ok_or("native RMUC 2027 authority required")
}
fn whole(value: u64) -> u32 {
    u32::try_from(value).unwrap_or(u32::MAX)
}

/// Match stage, clock and settled result (§2.2.3). Remaining time rounds up and
/// elapsed time rounds down, so the two add up to the round. The simulator runs
/// single rounds; series length and scores stay absent.
pub fn game_status(
    field: &FieldSnapshot,
    paused: bool,
) -> Result<client::GameStatus, &'static str> {
    let game = native(field)?;
    let now = game.elapsed_ns();
    let remaining = |ns: u64| ns.div_ceil(SECOND_NS) as i32;
    let (stage, countdown, elapsed) = match game.phase {
        Phase::Idle => (0, None, None),
        Phase::Countdown => (3, Some(remaining(game.countdown_ns)), None),
        Phase::Running => (
            4,
            Some(remaining(ROUND_NS.saturating_sub(now))),
            Some((now / SECOND_NS) as i32),
        ),
        Phase::Finished => (5, None, None),
    };
    let result = game
        .result
        .as_ref()
        .filter(|_| game.phase == Phase::Finished);
    Ok(client::GameStatus {
        current_round: (game.phase != Phase::Idle).then_some(1),
        current_stage: Some(stage),
        stage_countdown_sec: countdown,
        stage_elapsed_sec: elapsed,
        is_paused: Some(paused),
        game_result: Some(result.map_or(255, |r| match r.winner {
            None => 0,
            Some(team) if team == game_team(Team::Red) => 1,
            Some(_) => 2,
        })),
        end_reason: Some(result.map_or(255, |r| match r.reason {
            ResultReason::BaseDestroyed => 1,
            ResultReason::Control => 2,
            ResultReason::AttackDamage => 3,
            ResultReason::RobotHp => 4,
            ResultReason::Draw => 5,
        })),
        ..Default::default()
    })
}

/// Team-wide telemetry for one side's clients.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TeamTelemetry {
    /// Source world time, in nanoseconds; not a UNIX/NTP timestamp.
    pub time_ns: u64,
    /// Bases, Outposts, robot HP, damage and control points.
    pub units: client::GlobalUnitStatus,
    /// Gold and assembly progress.
    pub logistics: client::GlobalLogisticsStatus,
    /// The team's own Rune.
    pub rune: client::RuneStatusSync,
}
/// Project the global state `team` receives. `infantry_number` maps a chassis ID to
/// its Infantry number; robots without a slot in §2.2.4 are left out, and an
/// empty slot reports zero HP.
pub fn team_status(
    field: &FieldSnapshot,
    team: Team,
    infantry_number: impl Fn(u32) -> Option<u8>,
) -> Result<TeamTelemetry, &'static str> {
    let game = native(field)?;
    let (own, enemy) = (game_team(team), game_team(team.other()));
    let control = game.control.snapshot();
    let base_status = |side| {
        if game.control.base_protected(side) {
            0
        } else {
            1 + u32::from(game.base_open[side.index()])
        }
    };
    let base_territory = |side: Team| {
        let territory = match side {
            Team::Red => Territory::RedBase,
            Team::Blue => Territory::BlueBase,
        };
        match control.territories[territory.index()].control {
            ControlState::Full(_) => 1,
            ControlState::Temporary(_) => 2,
        }
    };
    let outpost_territory =
        |territory: Territory| match control.territories[territory.index()].control {
            ControlState::Full(by) if by == own => 1,
            ControlState::Temporary(by) if by == own => 2,
            ControlState::Temporary(_) => 3,
            ControlState::Full(_) => 4,
        };
    let robot_health = [team, team.other()]
        .into_iter()
        .flat_map(|side| {
            let base = if side == Team::Blue { 100 } else { 0 };
            [1, 3, 4, 7].map(|number| base + number)
        })
        .map(|id| {
            game.robots
                .iter()
                .find(|r| referee_id(r, infantry_number(r.id)) == Some(id))
                .map_or(0, |r| r.hp)
        })
        .collect();
    let rune = &game.runes[own.index()];
    let arms = match rune.phase {
        rune::Phase::Inactive => 0,
        _ => rune.rings.len(),
    };
    let big_activating = rune.stage == rune::Stage::Big
        && matches!(rune.phase, rune::Phase::Activating | rune::Phase::Failed);
    Ok(TeamTelemetry {
        time_ns: field.time_ns,
        units: client::GlobalUnitStatus {
            base_health: Some(game.base_hp[own.index()]),
            base_status: Some(base_status(own)),
            base_shield: Some(base_territory(team)),
            outpost_r_health: Some(game.outpost_hp[0]),
            outpost_r_status: Some(outpost_territory(Territory::RedOutpost)),
            enemy_base_health: Some(game.base_hp[enemy.index()]),
            enemy_base_status: Some(base_status(enemy)),
            enemy_base_shield: Some(base_territory(team.other())),
            outpost_b_health: Some(game.outpost_hp[1]),
            outpost_b_status: Some(outpost_territory(Territory::BlueOutpost)),
            robot_health,
            robot_bullets: vec![],
            total_damage_ally: Some(whole(game.attack_damage[own.index()])),
            total_damage_enemy: Some(whole(game.attack_damage[enemy.index()])),
            total_cp_ally: Some(control.points[own.index()]),
            total_cp_enemy: Some(control.points[enemy.index()]),
        },
        logistics: client::GlobalLogisticsStatus {
            remaining_economy: Some(game.gold[own.index()]),
            tech_level: Some(u32::from(game.assembly[own.index()].highest())),
            ..Default::default()
        },
        rune: client::RuneStatusSync {
            rune_status: Some(match rune.phase {
                rune::Phase::Inactive => 1,
                rune::Phase::Activating | rune::Phase::Failed => 2,
                rune::Phase::Activated => 3,
            }),
            activated_arms: Some(arms as u32),
            average_rings: Some(if big_activating && arms > 0 {
                rune.rings.iter().map(|&r| f32::from(r)).sum::<f32>() / arms as f32
            } else {
                0.
            }),
        },
    })
}
impl TeamTelemetry {
    /// Collect the topics for a caller-owned encoder/transport.
    pub fn into_messages(self) -> Vec<client::Message> {
        vec![
            client::Message::GlobalUnitStatus(self.units),
            client::Message::GlobalLogisticsStatus(self.logistics),
            client::Message::RuneStatusSync(self.rune),
        ]
    }
}

/// Own-robot telemetry assembled at one explicit simulation instant.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct OwnTelemetry {
    /// Source world time, in nanoseconds; not a UNIX/NTP timestamp.
    pub time_ns: u64,
    /// Physical chassis identity, never a referee ID.
    pub chassis_id: u32,
    /// Caller-mapped official robot ID.
    pub referee_id: u8,
    /// Match stage/clock/result; see [`game_status`].
    pub game: client::GameStatus,
    /// Native level, limits and performance types.
    pub robot_static: client::RobotStaticStatus,
    /// Native HP, heat, allowance, experience, buffer, combat state and remote purchases.
    pub robot_dynamic: client::RobotDynamicStatus,
    /// Modeled module connections and the Heavy's launcher permission.
    pub modules: client::RobotModuleStatus,
    /// Pending respawn and its price; progress stays absent.
    pub respawn: client::RobotRespawnStatus,
    /// Infantry performance types or Sentry control mode; absent for the Heavy.
    pub performance: Option<client::RobotPerformanceSelectionSync>,
    /// Sentry posture; absent for other roles.
    pub sentry: Option<client::SentryStatusSync>,
    /// Position only when a caller supplies the frame; yaw stays absent.
    pub position: Option<client::RobotPosition>,
}
/// Price of a purchase the rules would accept with enough gold, or `None` if they
/// refuse it. The native authority decides on a copy, so no price is repeated here.
fn price(
    game: &Match,
    robot: &Robot,
    buy: impl FnOnce(&mut Match) -> Result<(), &'static str>,
) -> Option<u32> {
    let mut trial = game.clone();
    trial.gold = [u32::MAX; 2];
    buy(&mut trial).ok()?;
    Some(u32::MAX - trial.gold[robot.team.index()])
}
/// Project a single native robot without supplying a transport, scheduler or enemy truth.
///
/// `referee_id` must match the robot's Appendix II identity, see [`referee_id`];
/// internal chassis IDs are not converted. Buffer microjoules and experience
/// tenths round down to protocol whole units.
///
/// ```
/// use rm_sim_server::{workload, referee_protocol::projection::own_robot};
/// let (simulation, ids) = workload::simulation(1);
/// let snapshot = simulation.snapshot();
/// let telemetry = own_robot(&snapshot, false, ids[0], 3, None)?;
/// assert_eq!(telemetry.robot_static.robot_id, Some(3));
/// assert!(telemetry.robot_static.max_health.is_some());
/// assert!(telemetry.robot_dynamic.last_projectile_fire_rate.is_none());
/// assert!(telemetry.position.is_none());
/// # Ok::<(), &'static str>(())
/// ```
pub fn own_robot(
    field: &FieldSnapshot,
    paused: bool,
    chassis_id: u32,
    referee_id: u8,
    frame: Option<PositionFrame>,
) -> Result<OwnTelemetry, &'static str> {
    let game = native(field)?;
    let robot = game
        .robots
        .iter()
        .find(|r| r.id == chassis_id)
        .ok_or("native robot missing")?;
    let body = field
        .chassis
        .iter()
        .find(|r| r.id == chassis_id)
        .ok_or("physical robot missing")?;
    if self::referee_id(robot, Some(referee_id % 100)) != Some(referee_id) {
        return Err("referee ID does not match robot team/role");
    }
    let now = game.elapsed_ns();
    let stats = robot.stats(now);
    let combat = &robot.combat;
    let infantry = robot.role == GroundRole::Infantry;
    let shooter = infantry.then_some(match combat.launcher {
        InfantryLauncher::CoolingFocused => 1,
        InfantryLauncher::BurstFocused => 2,
    });
    let chassis = infantry.then_some(match combat.chassis {
        InfantryChassis::HpFocused => 1,
        InfantryChassis::PowerFocused => 2,
    });
    let position = frame
        .map(|frame| -> Result<client::RobotPosition, &'static str> {
            let [x, y, z] = frame.position(body.pose.translation_m)?;
            Ok(client::RobotPosition {
                x: Some(x),
                y: Some(y),
                z: Some(z),
                ..Default::default()
            })
        })
        .transpose()?;
    let affordable = |price: Option<u32>| price.is_some_and(|p| p <= game.gold[robot.team.index()]);
    let remote_unit = if robot.role == GroundRole::Heavy {
        10
    } else {
        100
    };
    let respawn_price = price(game, robot, |g| g.instant_respawn(chassis_id));
    let modules = &combat.power.modules;
    let online = |online: bool| Some(u32::from(online));
    Ok(OwnTelemetry {
        time_ns: field.time_ns,
        chassis_id,
        referee_id,
        game: game_status(field, paused)?,
        robot_static: client::RobotStaticStatus {
            connection_state: online(robot.online),
            field_state: Some(0),
            alive_state: Some(if robot.hp > 0 { 1 } else { 2 }),
            robot_id: Some(u32::from(referee_id)),
            performance_system_shooter: shooter,
            performance_system_chassis: chassis,
            level: Some(u32::from(combat.level)),
            max_health: Some(robot.max_hp),
            max_heat: Some(stats.heat_limit),
            heat_cooldown_rate: Some(stats.cooling_per_s as f32),
            max_power: Some(game.power_limit_w(chassis_id)),
            max_buffer_energy: Some(whole(power::BUFFER_UJ / 1_000_000)),
            ..Default::default()
        },
        robot_dynamic: client::RobotDynamicStatus {
            current_health: Some(robot.hp),
            current_heat: Some(combat.heat_tenths as f32 / 10.),
            current_buffer_energy: Some(whole(combat.power.buffer_uj / 1_000_000)),
            current_experience: Some(whole(combat.experience_tenths / 10)),
            // Only Infantry earns experience; the last level has no next one.
            experience_for_upgrade: combat::EXPERIENCE_TENTHS
                .get(usize::from(combat.level))
                .filter(|_| infantry)
                .map(|next| whole(next.saturating_sub(combat.experience_tenths).div_ceil(10))),
            remaining_ammo: Some(combat.allowance),
            is_out_of_combat: Some(robot.out_of_combat(now)),
            can_remote_heal: Some(affordable(price(game, robot, |g| g.buy_hp(chassis_id)))),
            // The same purchase at an exchange point is a zone exchange.
            can_remote_ammo: Some(
                !game.zone_exchange_available(chassis_id)
                    && affordable(price(game, robot, |g| g.buy_ammo(chassis_id, remote_unit))),
            ),
            ..Default::default()
        },
        modules: client::RobotModuleStatus {
            small_shooter: online(modules.speed_online).filter(|_| robot.role != GroundRole::Heavy),
            big_shooter: online(modules.speed_online).filter(|_| combat.heavy_installed),
            uwb: online(modules.localization_online),
            armor: online(modules.offline_armor == 0),
            capacitor: online(modules.supercap_online),
            main_controller: online(modules.main_online),
            modular_42mm: online(game.heavy_unlocked(robot.team))
                .filter(|_| robot.role == GroundRole::Heavy),
            ..Default::default()
        },
        respawn: client::RobotRespawnStatus {
            is_pending_respawn: Some(combat.respawn.is_some()),
            can_free_respawn: Some(game.respawn_remaining_ns(chassis_id) == Some(0)),
            gold_cost_for_respawn: respawn_price,
            can_pay_for_respawn: Some(affordable(respawn_price)),
            ..Default::default()
        },
        performance: match robot.role {
            GroundRole::Heavy => None,
            GroundRole::Infantry => Some(client::RobotPerformanceSelectionSync {
                shooter,
                chassis,
                sentry_control: None,
            }),
            GroundRole::Sentry => Some(client::RobotPerformanceSelectionSync {
                sentry_control: Some(match combat.sentry.mode {
                    sentry::Mode::Automatic => 0,
                    sentry::Mode::SemiAutomatic => 1,
                }),
                ..Default::default()
            }),
        },
        sentry: (robot.role == GroundRole::Sentry).then(|| client::SentryStatusSync {
            posture_id: Some(match combat.sentry.posture {
                sentry::Posture::Attack => 1,
                sentry::Posture::Defense => 2,
                sentry::Posture::Movement => 3,
            }),
            is_weakened: Some(combat.sentry.weakened()),
            is_powered: Some(combat.sentry.enhanced),
        }),
        position,
    })
}

impl OwnTelemetry {
    /// Collect the supported topics for a caller-owned encoder/transport.
    /// Keep [`Self::time_ns`] separately if acquisition stamping is required;
    /// these official message payloads do not all carry timestamps.
    pub fn into_messages(self) -> Vec<client::Message> {
        use client::Message;
        let mut messages = vec![
            Message::GameStatus(self.game),
            Message::RobotStaticStatus(self.robot_static),
            Message::RobotDynamicStatus(self.robot_dynamic),
            Message::RobotModuleStatus(self.modules),
            Message::RobotRespawnStatus(self.respawn),
        ];
        messages.extend(self.performance.map(Message::RobotPerformanceSelectionSync));
        messages.extend(self.sentry.map(Message::SentryStatusSync));
        messages.extend(self.position.map(Message::RobotPosition));
        messages
    }
}
