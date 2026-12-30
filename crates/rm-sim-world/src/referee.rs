// SPDX-License-Identifier: MIT OR Apache-2.0
// Copyright (c) 2026 hxyulin <hxyulin@proton.me>
//! Referee commands and shared roster identities; native rules are in `rmuc_2027`
//! and `rmul_2027`.
use rm_sim_gameplay as gp;
use serde::{Deserialize, Serialize};

/// Native simulator countdown duration, nanoseconds.
pub const COUNTDOWN_NS: u64 = gp::rmuc_2027::match_rules::COUNTDOWN_NS;
/// Native RMUC round duration, nanoseconds.
pub const ROUND_NS: u64 = gp::rmuc_2027::ROUND_NS;

pub use rm_sim_physics::Team;

/// The robot classes a chassis can be recorded as. Every chassis names its
/// class in its [`crate::ChassisPlacement`]; the class fixes the gameplay
/// robot's weapon, levelling and default performance (section 5.4.2).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum RobotKind {
    /// Hero: 42 mm gun.
    Hero,
    /// Engineer: no launcher.
    Engineer,
    /// Infantry: 17 mm gun. The default class of a placement that names none.
    #[default]
    Infantry,
    /// Sentry: 17 mm gun.
    Sentry,
    /// Aerial drone: 17 mm gun that needs air support to fire.
    Drone,
}
impl RobotKind {
    /// The gameplay engine's robot type for this class.
    pub fn gameplay(self) -> gp::RobotKind {
        match self {
            Self::Hero => gp::RobotKind::Hero,
            Self::Engineer => gp::RobotKind::Engineer,
            Self::Infantry => gp::RobotKind::Infantry,
            Self::Sentry => gp::RobotKind::Sentry,
            Self::Drone => gp::RobotKind::Drone,
        }
    }
    /// Convert a shared serialized model identity into its physical kind.
    pub fn from_gameplay(kind: gp::RobotKind) -> Self {
        match kind {
            gp::RobotKind::Hero => Self::Hero,
            gp::RobotKind::Engineer => Self::Engineer,
            gp::RobotKind::Sentry => Self::Sentry,
            gp::RobotKind::Drone => Self::Drone,
            _ => Self::Infantry,
        }
    }
}

pub use rm_sim_physics::motion::{DART_TARGET_REST, Mechanism, MechanismState, MotionFrame};

/// Prescribed scenery at rest: closed base covers, still rotors, an open dart
/// door and a centred dart target. Native rules overwrite the channels they own.
pub fn rest_mechanisms() -> MechanismState {
    MechanismState {
        dart_target_fraction: DART_TARGET_REST,
        ..Default::default()
    }
}

/// Operator and organiser inputs. `Field::referee_command` hands
/// each one to the active authority, which refuses what its rules do not have.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum RefereeCommand {
    /// Set a base's HP and shield directly; zero HP in a round ends it.
    SetBaseHp {
        /// Team whose base to edit.
        team: Team,
        /// New HP, at most 10000.
        hp: u32,
        /// Must be zero; 2027 bases have no virtual shield.
        shield_hp: u32,
    },
    /// Manual CAD mechanism override, independent of match rules.
    SetBaseOpen {
        /// Team whose base cover to move.
        team: Team,
        /// Whether the cover stands open.
        open: bool,
    },
    /// Set an outpost's HP directly. A destroyed tower is refused; rebuilding
    /// requires a control transfer.
    SetOutpostHp {
        /// Outpost index: 0 is red, 1 is blue.
        outpost: u32,
        /// New HP, at most 1000.
        hp: u32,
    },
    /// Set a team's gold.
    SetGold {
        /// Team to edit.
        team: Team,
        /// New balance.
        gold: u32,
    },
    /// Set a robot's projectile allowance, 17 mm then 42 mm.
    SetAllowance {
        /// Chassis id of the robot.
        robot: u32,
        /// New allowance in caliber order.
        allowance: [u32; 2],
    },
    /// Select performance; §5.5.2 locks each selected component for the round.
    SetPerformance {
        /// Chassis id of the robot.
        robot: u32,
        /// New performance; it must fit the robot's class.
        performance: gp::Performance,
    },
    /// Buy rounds for a robot's allowance with team gold at its own
    /// service zone (section 5.3.2, Tables 5-7 to 5-9).
    BuyAmmo {
        /// Chassis id of the robot.
        robot: u32,
        /// Caliber bought.
        caliber: crate::Caliber,
        /// Rounds to buy; 17 mm zone units are ten, native 2027 remote units 100.
        amount: u32,
    },
    /// Buy delayed HP recovery in the native RMUC 2027 ruleset (§5.3.1).
    BuyHp {
        /// Chassis id of the purchasing robot.
        robot: u32,
    },
    /// Idle -> Countdown -> Running.
    StartMatch,
    /// End a counting-down or running match now.
    FinishMatch,
    /// Back to Idle with a fresh match; robots stay on the field.
    ResetMatch,
    /// Spend one opportunity to put the team's rune into Activating.
    ActivateRune {
        /// Team whose rune to trigger.
        team: Team,
    },
    /// Spend a native 2027 Radar reinforcement opportunity; referee proxy action.
    SelectReinforcement {
        /// Team whose armor receives this center and selection-time area.
        team: Team,
        /// Common bottom-left plate coordinates, right/up, in micrometres.
        center_um: [u32; 2],
    },
    /// Start a native 2027 virtual assembly; substitutes for positioning a core.
    StartAssembly {
        /// Team attempting assembly.
        team: Team,
        /// Difficulty, 1–4 (UC Table 5-12).
        difficulty: u8,
    },
    /// Complete the team's virtual assembly before its deadline.
    FinishAssembly {
        /// Team whose active attempt succeeds.
        team: Team,
    },
    /// Abandon the team's active virtual assembly without rewards.
    CancelAssembly {
        /// Team abandoning its attempt.
        team: Team,
    },
    /// Referee penalty damage to a robot: no defense or invincibility applies.
    DamageRobot {
        /// Chassis id of the robot.
        robot: u32,
        /// HP to remove; refused for an already defeated robot.
        amount: u32,
    },
    /// Restore a robot to full HP in place, clearing its respawn timer and
    /// weakness.
    ReviveRobot {
        /// Chassis id of the robot.
        robot: u32,
    },
    /// Revive a defeated robot at once for gold (section 5.2.2).
    InstantRespawn {
        /// Chassis id of the robot.
        robot: u32,
    },
    /// Set a robot's HP, clamped to its maximum; zero defeats it.
    SetRobotHp {
        /// Chassis id of the robot.
        robot: u32,
        /// New HP.
        hp: u32,
    },
    /// Select Sentry operation mode before the simulator self-check proxy.
    SetSentryMode {
        /// Chassis identity.
        robot: u32,
        /// Automatic or semi-automatic rule identity.
        mode: gp::rmuc_2027::sentry::Mode,
    },
    /// Perform a native Sentry operation, optionally as a paid commander intervention.
    SentryAction {
        /// Chassis identity.
        robot: u32,
        /// Operation to validate and execute atomically.
        action: gp::rmuc_2027::sentry::Action,
        /// Charge the automatic-mode commander intervention fee.
        commander: bool,
    },
    /// Observe localization-module connectivity; sampled at 2 Hz with other modules.
    SetLocalizationModule {
        /// Target chassis identity.
        robot: u32,
        /// Whether the localization link is present.
        online: bool,
    },
    /// Inject a Radar planar observation; the host evaluates its actual error.
    RadarReport {
        /// Observing side, not the target side.
        team: Team,
        /// Target chassis identity.
        robot: u32,
        /// Reported planar FLU position in metres.
        position_m: [f64; 2],
    },
    /// Supply independently decoded information-wave fields for a team.
    RadarInformation {
        /// Observing side.
        team: Team,
        /// Target chassis identity.
        robot: u32,
        /// Observed fields; missing values remain unknown.
        information: gp::rmuc_2027::radar::Information,
    },
    /// Spend a native Radar double-vulnerability opportunity.
    RadarDouble {
        /// Observing side.
        team: Team,
    },
    /// Set interference faced by one Radar, a stand-in for successful key decoding.
    RadarInterference {
        /// Observing side whose receiver faces this interference.
        team: Team,
        /// Difficulty index 0..=2, representing rulebook levels 1–3.
        difficulty: u8,
    },
    /// Observe referee module connectivity; state is sampled at 2 Hz.
    SetRobotModules {
        /// Chassis identity.
        robot: u32,
        /// Main controller connection.
        main_online: bool,
        /// Speed monitor connection.
        speed_online: bool,
        /// Number of disconnected armor modules, at most four.
        offline_armor: u8,
        /// Supercapacitor management connection.
        supercap_online: bool,
    },
    /// Spend a native 2027 Radar reinforcement opportunity to return one team's
    /// armor to its default state (UC §5.2); referee proxy action.
    RestoreDefaultArmor {
        /// Team whose selected center is cleared.
        team: Team,
    },
}

/// World team to native gameplay team.
pub fn game_team(team: Team) -> gp::Team {
    match team {
        Team::Red => gp::Team::Red,
        Team::Blue => gp::Team::Blue,
    }
}
/// Physical caliber to native gameplay caliber.
pub fn game_caliber(caliber: crate::Caliber) -> gp::Caliber {
    match caliber {
        crate::Caliber::Mm17 => gp::Caliber::Mm17,
        crate::Caliber::Mm42 => gp::Caliber::Mm42,
    }
}
