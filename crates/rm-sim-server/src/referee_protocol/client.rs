// SPDX-License-Identifier: MIT OR Apache-2.0
// Copyright (c) 2026 hxyulin <hxyulin@proton.me>
//! All custom-client topics, 2027 Communication Protocol V1.0.0 §§2.1–2.2.32.
//! Optional scalars preserve absence; numeric enumerations retain unknown codes.
//! Field descriptors preserve Protobuf tags without adding a codec dependency.
//! "Own" is the client's team; R and B are the field sides at round start.
use super::Rate;
use serde::{Deserialize, Serialize};

/// One logical Protobuf field; encoding remains the caller's responsibility.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Field {
    /// Logical Rust field name; reserved words use Rust raw identifiers.
    pub name: &'static str,
    /// Protobuf field number from the numbered table.
    pub tag: u32,
    /// Scalar/message type and cardinality, using Protobuf terminology.
    pub proto_type: &'static str,
}
/// One custom-client topic from Table 2-1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Descriptor {
    /// Exact MQTT topic/message name; no broker is created here.
    pub topic: &'static str,
    /// Source section in the V1.0.0 manual.
    pub source: &'static str,
    /// Documented sending rate; every topic allows at most QoS 1.
    pub rate: Rate,
    /// Field numbers/types for a caller-provided codec.
    pub fields: &'static [Field],
}
macro_rules! messages {
    ($($name:ident, $source:literal, $rate:expr, { $( $field:ident : $ty:ty => ($tag:literal, $proto:literal, $doc:literal)),* $(,)? })*) => {
        $(#[doc = concat!("Custom-client ", stringify!($name), "; V1.0.0 §", $source, ".")]
        #[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
        pub struct $name { $(#[doc = $doc] pub $field: $ty,)* }
        impl $name {
            /// Protocol topic and field descriptor; not a wire encoder.
            pub const DESCRIPTOR: Descriptor = Descriptor { topic: stringify!($name), source: $source, rate: $rate,
                fields: &[$(Field {name: stringify!($field), tag: $tag, proto_type: $proto},)*] };
        })*
        /// Complete custom-client message/command family, including caller-originated commands.
        #[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
        pub enum Message { $(#[doc = concat!("V1.0.0 §", $source, ".")] $name($name),)* }
        impl Message {
            /// Topic, source, rate and field tags for this payload.
            pub fn descriptor(&self) -> Descriptor { match self { $(Self::$name(_) => $name::DESCRIPTOR,)* } }
            /// One synthetic template per topic, with absent optional fields.
            pub fn templates() -> Vec<Self> { vec![$(Self::$name($name::default()),)*] }
        }
        /// All top-level custom-client topic descriptors, in manual order.
        pub const CATALOG: &[Descriptor] = &[$($name::DESCRIPTOR,)*];
    };
}
/// One Radar entry in opponent 1/3/4/7 then own 1/3/4/7 order (§2.2.19).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct RadarSingleRobotInfo {
    /// Protocol-frame x in centimetres (tag 1).
    pub target_pos_x: Option<u32>,
    /// Protocol-frame y in centimetres (tag 2).
    pub target_pos_y: Option<u32>,
    /// Special mark: 0 no, 1 yes, 2 yes with an offline localization module (tag 3).
    pub is_high_light: Option<u32>,
}
messages! {
    KeyboardMouseControl, "2.2.1", Rate::Hz(75), {
        mouse_x: Option<i32> => (1, "optional int32", "Horizontal mouse movement speed; negative is left."),
        mouse_y: Option<i32> => (2, "optional int32", "Vertical mouse movement speed; negative is down."),
        mouse_z: Option<i32> => (3, "optional int32", "Wheel speed; negative is backward."),
        left_button_down: Option<bool> => (4, "optional bool", "Whether the left button is down."),
        right_button_down: Option<bool> => (5, "optional bool", "Whether the right button is down."),
        keyboard_value: Option<u32> => (6, "optional uint32", "Keys W/S/A/D/Shift/Ctrl/Q/E/R/F/G/Z/X/C/V/B in bits 0–15."),
        mid_button_down: Option<bool> => (7, "optional bool", "Whether the middle button is down."),
    }
    CustomControl, "2.2.2", Rate::Hz(75), {
        data: Option<Vec<u8>> => (1, "optional bytes", "At most 60 custom bytes, forwarded to the robot as 0x0311."),
    }
    GameStatus, "2.2.3", Rate::Hz(5), {
        current_round: Option<u32> => (1, "optional uint32", "One-based round number."),
        total_rounds: Option<u32> => (2, "optional uint32", "Rounds in the series."),
        red_score: Option<u32> => (3, "optional uint32", "Red's score."),
        blue_score: Option<u32> => (4, "optional uint32", "Blue's score."),
        current_stage: Option<u32> => (5, "optional uint32", "0 not started, 1 preparation, 2 self-check, 3 countdown, 4 in match, 5 settling."),
        stage_countdown_sec: Option<i32> => (6, "optional int32", "Seconds left in the stage."),
        stage_elapsed_sec: Option<i32> => (7, "optional int32", "Seconds elapsed in the stage."),
        is_paused: Option<bool> => (8, "optional bool", "Whether the match is paused."),
        game_result: Option<u32> => (9, "optional uint32", "Round winner while settling: 0 draw, 1 red, 2 blue; otherwise 255."),
        end_reason: Option<u32> => (10, "optional uint32", "While settling: 1 Base destroyed, 2 control, 3 attack damage, 4 robot HP, 5 draw, 6 abnormal end, 7 referee decision; otherwise 255."),
    }
    GlobalUnitStatus, "2.2.4", Rate::Hz(1), {
        base_health: Option<u32> => (1, "optional uint32", "Own Base HP."),
        base_status: Option<u32> => (2, "optional uint32", "Own Base: 0 has 100% defense, 1 does not and its armor is closed, 2 does not and its armor is open."),
        base_shield: Option<u32> => (3, "optional uint32", "Own Base territory, despite the name: 1 own full control, 2 opponent temporary control."),
        outpost_r_health: Option<u32> => (4, "optional uint32", "HP of the Outpost on Red's side."),
        outpost_r_status: Option<u32> => (5, "optional uint32", "Red-side Outpost territory: 1 own full, 2 own temporary, 3 opponent temporary, 4 opponent full."),
        enemy_base_health: Option<u32> => (6, "optional uint32", "Opponent Base HP."),
        enemy_base_status: Option<u32> => (7, "optional uint32", "Opponent Base, coded as `base_status`."),
        enemy_base_shield: Option<u32> => (8, "optional uint32", "Opponent Base territory: 1 opponent full control, 2 own temporary control."),
        outpost_b_health: Option<u32> => (9, "optional uint32", "HP of the Outpost on Blue's side."),
        outpost_b_status: Option<u32> => (10, "optional uint32", "Blue-side Outpost territory, coded as `outpost_r_status`."),
        robot_health: Vec<u32> => (11, "repeated uint32", "HP of own robots 1/3/4/7, then opponent 1/3/4/7."),
        robot_bullets: Vec<i32> => (12, "repeated int32", "Own robots' remaining accumulated allowance; the manual gives no order."),
        total_damage_ally: Option<u32> => (13, "optional uint32", "Own accumulated damage."),
        total_damage_enemy: Option<u32> => (14, "optional uint32", "Opponent accumulated damage."),
        total_cp_ally: Option<u32> => (15, "optional uint32", "Own accumulated control points."),
        total_cp_enemy: Option<u32> => (16, "optional uint32", "Opponent accumulated control points."),
    }
    GlobalLogisticsStatus, "2.2.5", Rate::Hz(1), {
        remaining_economy: Option<u32> => (1, "optional uint32", "Own remaining gold."),
        total_economy_obtained: Option<u64> => (2, "optional uint64", "Own accumulated gold."),
        tech_level: Option<u32> => (3, "optional uint32", "Highest difficulty the own Heavy has assembled."),
        encryption_level: Option<u32> => (4, "optional uint32", "Own information-wave encryption level."),
    }
    GlobalSpecialMechanism, "2.2.6", Rate::Hz(1), {
        mechanism_id: Vec<u32> => (1, "repeated uint32", "Active timers: 1 own Fortress by opponent, 2 opponent Fortress by own team, 3/4 Outpost R/B territory, 5/6 Base R/B territory."),
        mechanism_time_sec: Vec<i32> => (2, "repeated int32", "Seconds paired by index with `mechanism_id`; negative territory times favor the opponent."),
    }
    Event, "2.2.7", Rate::Triggered, {
        event_id: Option<i32> => (1, "optional int32", "Event number 1–16."),
        param: Option<String> => (2, "optional string", "Comma-separated parameters, defined per event."),
    }
    RobotInjuryStat, "2.2.8", Rate::Hz(1), {
        total_damage: Option<u32> => (1, "optional uint32", "HP lost in this life."),
        collision_damage: Option<u32> => (2, "optional uint32", "HP lost to collisions."),
        small_projectile_damage: Option<u32> => (3, "optional uint32", "HP lost to 17 mm projectiles."),
        large_projectile_damage: Option<u32> => (4, "optional uint32", "HP lost to 42 mm projectiles."),
        dart_splash_damage: Option<u32> => (5, "optional uint32", "HP lost to Dart splash."),
        module_offline_damage: Option<u32> => (6, "optional uint32", "HP lost to offline modules."),
        offline_damage: Option<u32> => (7, "optional uint32", "HP lost to an abnormal disconnection."),
        penalty_damage: Option<u32> => (8, "optional uint32", "HP lost to penalties."),
        server_kill_damage: Option<u32> => (9, "optional uint32", "HP lost to a forced defeat by the server."),
        killer_id: Option<u32> => (10, "optional uint32", "Killer's referee ID, zero if none was detected."),
    }
    RobotRespawnStatus, "2.2.9", Rate::Hz(1), {
        is_pending_respawn: Option<bool> => (1, "optional bool", "Whether the robot is waiting to respawn."),
        total_respawn_progress: Option<u32> => (2, "optional uint32", "Progress required to respawn; the manual gives no unit."),
        current_respawn_progress: Option<u32> => (3, "optional uint32", "Current respawn progress; the manual gives no unit."),
        can_free_respawn: Option<bool> => (4, "optional bool", "Whether a free respawn is available."),
        gold_cost_for_respawn: Option<u32> => (5, "optional uint32", "Gold needed for a paid respawn."),
        can_pay_for_respawn: Option<bool> => (6, "optional bool", "Whether a paid respawn is allowed."),
    }
    RobotStaticStatus, "2.2.10", Rate::Hz(1), {
        connection_state: Option<u32> => (1, "optional uint32", "0 disconnected, 1 connected."),
        field_state: Option<u32> => (2, "optional uint32", "0 fielded, 1 not fielded."),
        alive_state: Option<u32> => (3, "optional uint32", "0 unknown, 1 alive, 2 defeated."),
        robot_id: Option<u32> => (4, "optional uint32", "Referee robot ID, Appendix II."),
        robot_type: Option<u32> => (5, "optional uint32", "Robot type; the manual lists no codes."),
        performance_system_shooter: Option<u32> => (6, "optional uint32", "Launcher type: 1 cooling first, 2 burst first."),
        performance_system_chassis: Option<u32> => (7, "optional uint32", "Chassis type: 1 HP first, 2 power first."),
        level: Option<u32> => (8, "optional uint32", "Current level."),
        max_health: Option<u32> => (9, "optional uint32", "Maximum HP."),
        max_heat: Option<u32> => (10, "optional uint32", "Barrel heat limit."),
        heat_cooldown_rate: Option<f32> => (11, "optional float", "Barrel heat cooling per second."),
        max_power: Option<u32> => (12, "optional uint32", "Chassis power limit in watts."),
        max_buffer_energy: Option<u32> => (13, "optional uint32", "Maximum buffer energy in joules."),
        max_chassis_energy: Option<u32> => (14, "optional uint32", "Maximum chassis energy."),
    }
    RobotDynamicStatus, "2.2.11", Rate::Hz(10), {
        current_health: Option<u32> => (1, "optional uint32", "Current HP."),
        current_heat: Option<f32> => (2, "optional float", "Current barrel heat."),
        last_projectile_fire_rate: Option<f32> => (3, "optional float", "Speed of the last projectile, despite the name; the manual gives no unit."),
        reserved: Option<u32> => (4, "optional uint32", "Reserved."),
        current_buffer_energy: Option<u32> => (5, "optional uint32", "Current buffer energy in joules."),
        current_experience: Option<u32> => (6, "optional uint32", "Current experience."),
        experience_for_upgrade: Option<u32> => (7, "optional uint32", "Experience still needed for the next level."),
        total_projectiles_fired: Option<u32> => (8, "optional uint32", "Projectiles fired."),
        remaining_ammo: Option<u32> => (9, "optional uint32", "Remaining projectile allowance."),
        is_out_of_combat: Option<bool> => (10, "optional bool", "Whether the robot is out of combat."),
        out_of_combat_countdown: Option<u32> => (11, "optional uint32", "Out-of-combat countdown; the manual gives no unit."),
        can_remote_heal: Option<bool> => (12, "optional bool", "Whether remote HP recovery can be bought."),
        can_remote_ammo: Option<bool> => (13, "optional bool", "Whether remote allowance can be bought."),
    }
    RobotModuleStatus, "2.2.12", Rate::Hz(1), {
        power_manager: Option<u32> => (1, "optional uint32", "Power manager: 0 offline, 1 online, 2 treated as offline for bad mounting; tags 2–10 use the same codes."),
        rfid: Option<u32> => (2, "optional uint32", "RFID module."),
        light_strip: Option<u32> => (3, "optional uint32", "Light indicator module."),
        small_shooter: Option<u32> => (4, "optional uint32", "17 mm Speed Monitor."),
        big_shooter: Option<u32> => (5, "optional uint32", "42 mm Speed Monitor."),
        uwb: Option<u32> => (6, "optional uint32", "Localization module."),
        armor: Option<u32> => (7, "optional uint32", "Armor modules."),
        video_transmission: Option<u32> => (8, "optional uint32", "Video transmission module."),
        capacitor: Option<u32> => (9, "optional uint32", "Supercapacitor manager."),
        main_controller: Option<u32> => (10, "optional uint32", "Main controller."),
        modular_42mm: Option<u32> => (11, "optional uint32", "Heavy only: whether it may install the modular 42 mm launcher."),
    }
    RobotPosition, "2.2.13", Rate::Hz(1), {
        x: Option<f32> => (1, "optional float", "World x; metres in the Table 1-21 frame, by interpretation."),
        y: Option<f32> => (2, "optional float", "World y; metres in the Table 1-21 frame, by interpretation."),
        z: Option<f32> => (3, "optional float", "World z; the manual gives no height reference."),
        yaw: Option<f32> => (4, "optional float", "Speed Monitor heading in degrees, zero true north."),
        robot_id: Option<u32> => (5, "optional uint32", "Robot the position belongs to, 7/107 for the Sentry; commander's client only."),
    }
    Buff, "2.2.14", Rate::TriggeredThenHz(1), {
        robot_id: Option<u32> => (1, "optional uint32", "Referee robot ID."),
        buff_type: Option<u32> => (2, "optional uint32", "1 attack, 2 defense or vulnerability, 3 cooling, 4 chassis power, 5 recovery, 6 exchangeable allowance, 7 pending traversal."),
        buff_level: Option<i32> => (3, "optional int32", "Percent for types 1/2/4/5; added cooling per second for type 3."),
        buff_max_time: Option<u32> => (4, "optional uint32", "Full duration of the buff."),
        buff_left_time: Option<u32> => (5, "optional uint32", "Remaining duration of the buff."),
    }
    PenaltyInfo, "2.2.15", Rate::Triggered, {
        penalty_type: Option<u32> => (1, "optional uint32", "1 yellow, 2 both teams yellow, 3 red, 4 over power, 5 over heat, 6 over speed."),
        penalty_effect_sec: Option<u32> => (2, "optional uint32", "Duration of the penalty in seconds."),
        total_penalty_num: Option<u32> => (3, "optional uint32", "Number of penalties."),
    }
    RobotPathPlanInfo, "2.2.16", Rate::Triggered, {
        intention: Option<u32> => (1, "optional uint32", "Sentry intention: 1 attack, 2 defend, 3 move."),
        start_pos_x: Option<u32> => (2, "optional uint32", "Start x in decimetres."),
        start_pos_y: Option<u32> => (3, "optional uint32", "Start y in decimetres."),
        offset_x: Vec<i32> => (4, "repeated int32", "49 signed x increments in decimetres, each -128 through 127; packed."),
        offset_y: Vec<i32> => (5, "repeated int32", "49 signed y increments in decimetres, each -128 through 127; packed."),
        sender_id: Option<u32> => (6, "optional uint32", "Sender's referee ID."),
    }
    MapClickInfo, "2.2.17", Rate::Triggered, {
        is_send_all: Option<u32> => (1, "optional uint32", "0 listed clients, 1 all but the Sentry, 2 all with the Sentry."),
        robot_id: Option<Vec<u8>> => (2, "optional bytes", "Exactly seven recipient-ID bytes when present; zero pads unused entries."),
        mode: Option<u32> => (3, "optional uint32", "Marker: 1 attack, 2 defend, 3 alert, 4 custom."),
        enemy_id: Option<u32> => (4, "optional uint32", "Marked opponent's referee ID."),
        ascii: Option<u32> => (5, "optional uint32", "Custom marker letter: C–L, N, O or Q–Z."),
        r#type: Option<u32> => (6, "optional uint32", "Target: 1 map position, 2 opponent robot."),
        map_x: Option<f32> => (7, "optional float", "Map x."),
        map_y: Option<f32> => (8, "optional float", "Map y."),
    }
    MapClickCmd, "2.2.18", Rate::Triggered, {
        is_send_all: Option<u32> => (1, "optional uint32", "0 listed clients, 1 all but the Sentry, 2 all with the Sentry."),
        robot_id: Option<Vec<u8>> => (2, "optional bytes", "Exactly seven recipient-ID bytes when present; zero pads unused entries."),
        mode: Option<u32> => (3, "optional uint32", "Marker: 1 attack, 2 defend, 3 alert, 4 custom."),
        enemy_id: Option<u32> => (4, "optional uint32", "Marked opponent's referee ID."),
        ascii: Option<u32> => (5, "optional uint32", "Custom marker letter: C–L, N, O or Q–Z."),
        r#type: Option<u32> => (6, "optional uint32", "Target: 1 map position, 2 opponent robot."),
        map_x: Option<f32> => (7, "optional float", "Map x."),
        map_y: Option<f32> => (8, "optional float", "Map y."),
    }
    RadarInfoToClient, "2.2.19", Rate::Triggered, {
        radar_info: Vec<RadarSingleRobotInfo> => (1, "repeated RadarSingleRobotInfo", "Eight nested entries; the printed repeated uint32 declaration has no field number."),
    }
    CustomByteBlock, "2.2.20", Rate::Hz(50), {
        data: Option<Vec<u8>> => (1, "optional bytes", "At most 300 custom bytes, the robot's 0x0310 payload."),
    }
    AssemblyCommand, "2.2.21", Rate::AtMostHz(10), {
        operation: Option<u32> => (1, "optional uint32", "0 start, 1 confirm, 2 cancel."),
        difficulty: Option<u32> => (2, "optional uint32", "Selected assembly difficulty."),
    }
    TechCoreMotionStateSync, "2.2.22", Rate::Hz(1), {
        maximum_difficulty_level: Option<u32> => (1, "optional uint32", "Highest selectable difficulty."),
        basic_state: Option<u32> => (2, "optional uint32", "Core: 1 initial position, 2 moving, 3 in the assembly pose."),
        putin_state: Option<u32> => (3, "optional uint32", "Whether the Energy Unit is inserted."),
        move_state: Option<u32> => (4, "optional uint32", "Whether the Energy Unit is translated."),
        rotate_state: Option<u32> => (5, "optional uint32", "Whether the Energy Unit is rotated."),
        enemy_core_status: Option<u32> => (6, "optional uint32", "Opponent core while own level four is available: 0 idle, 1 assembling another level, 2 assembling level four."),
        remain_time_all: Option<u32> => (7, "optional uint32", "Remaining time of an own level-four assembly."),
        remain_time_step: Option<u32> => (8, "optional uint32", "Remaining time of the current step, in level four or the defeat grace period."),
    }
    RobotPerformanceSelectionCommand, "2.2.23", Rate::AtMostHz(10), {
        shooter: Option<u32> => (1, "optional uint32", "Launcher type, coded as in RobotStaticStatus."),
        chassis: Option<u32> => (2, "optional uint32", "Chassis type, coded as in RobotStaticStatus."),
        sentry_control: Option<u32> => (3, "optional uint32", "Sentry control: 0 automatic, 1 semi-automatic."),
    }
    RobotPerformanceSelectionSync, "2.2.24", Rate::Hz(1), {
        shooter: Option<u32> => (1, "optional uint32", "Launcher type, coded as in RobotStaticStatus."),
        chassis: Option<u32> => (2, "optional uint32", "Chassis type, coded as in RobotStaticStatus."),
        sentry_control: Option<u32> => (3, "optional uint32", "Sentry control: 0 automatic, 1 semi-automatic."),
    }
    CommonCommand, "2.2.25", Rate::AtMostHz(10), {
        cmd_type: Option<u32> => (1, "optional uint32", "1 buy 17 mm, 2 buy 42 mm, 3 confirm respawn, 4 paid respawn, 5 remote allowance, 6 remote HP."),
        param: Option<u32> => (2, "optional uint32", "Command parameter; a multiple of ten for type 1."),
    }
    RuneActivateCommand, "2.2.26", Rate::AtMostHz(10), {
        activate: Option<u32> => (1, "optional uint32", "1 starts activation."),
    }
    RuneStatusSync, "2.2.27", Rate::Hz(1), {
        rune_status: Option<u32> => (1, "optional uint32", "1 inactive, 2 activating, 3 activated."),
        activated_arms: Option<u32> => (2, "optional uint32", "Light arms activated so far."),
        average_rings: Option<f32> => (3, "optional float", "Average ring while a Big Rune is activating, otherwise zero."),
    }
    SentryStatusSync, "2.2.28", Rate::Hz(1), {
        posture_id: Option<u32> => (1, "optional uint32", "1 attack, 2 defense, 3 movement."),
        is_weakened: Option<bool> => (2, "optional bool", "Whether the posture is weakened."),
        is_powered: Option<bool> => (3, "optional bool", "Whether the posture is enhanced."),
    }
    DartCommand, "2.2.29", Rate::AtMostHz(10), {
        target_id: Option<u32> => (1, "optional uint32", "1 Outpost, 2 Base fixed, 3 random fixed, 4 random moving, 5 terminal moving target."),
        open: Option<bool> => (2, "optional bool", "Gate switch."),
        launch_confirm: Option<bool> => (3, "optional bool", "Whether to launch."),
    }
    DartSelectTargetStatusSync, "2.2.30", Rate::Hz(1), {
        target_id: Option<u32> => (1, "optional uint32", "Selected target, coded as in DartCommand."),
        open: Option<u32> => (2, "optional uint32", "Gate: 0 closed, 1 opening, 2 open."),
    }
    SentryCtrlCommand, "2.2.31", Rate::AtMostHz(10), {
        command_id: Option<u32> => (1, "optional uint32", "1 zone allowance, 3 remote allowance, 4 remote HP, 5 confirm respawn, 6 paid respawn, 7–9 attack/defense/movement, 10–12 their enhanced forms."),
    }
    SentryCtrlResult, "2.2.32", Rate::Triggered, {
        command_id: Option<u32> => (1, "optional uint32", "Command this result answers."),
        result_code: Option<u32> => (2, "optional uint32", "Zero for success, anything else for failure."),
    }
}

impl Message {
    /// Check documented bounded arrays/byte blocks and finite floating-point
    /// measurements. Unknown numeric enum values remain available for fault tests.
    /// Empty repeated fields represent unconfigured templates, not complete reports.
    pub fn validate(&self) -> Result<(), &'static str> {
        match self {
            Self::CustomControl(v) if v.data.as_ref().is_some_and(|b| b.len() > 60) => {
                Err("custom control exceeds 60 bytes")
            }
            Self::CustomByteBlock(v) if v.data.as_ref().is_some_and(|b| b.len() > 300) => {
                Err("custom byte block exceeds 300 bytes")
            }
            Self::GlobalSpecialMechanism(v)
                if v.mechanism_id.len() != v.mechanism_time_sec.len() =>
            {
                Err("mechanism IDs/times must pair")
            }
            Self::GlobalUnitStatus(v)
                if !v.robot_health.is_empty() && v.robot_health.len() != 8 =>
            {
                Err("health array requires eight entries")
            }
            Self::RadarInfoToClient(v) if !v.radar_info.is_empty() && v.radar_info.len() != 8 => {
                Err("radar array requires eight entries")
            }
            Self::RobotPathPlanInfo(v)
                if (!v.offset_x.is_empty() || !v.offset_y.is_empty())
                    && (v.offset_x.len() != 49
                        || v.offset_y.len() != 49
                        || v.offset_x
                            .iter()
                            .chain(&v.offset_y)
                            .any(|x| !(-128..=127).contains(x))) =>
            {
                Err("path requires 49 paired int8 increments")
            }
            Self::MapClickInfo(v) => validate_map(v.robot_id.as_deref(), v.map_x, v.map_y),
            Self::MapClickCmd(v) => validate_map(v.robot_id.as_deref(), v.map_x, v.map_y),
            Self::RobotPosition(v) => finite(&[v.x, v.y, v.z, v.yaw]),
            Self::RobotStaticStatus(v) => finite(&[v.heat_cooldown_rate]),
            Self::RobotDynamicStatus(v) => finite(&[v.current_heat, v.last_projectile_fire_rate]),
            Self::RuneStatusSync(v) => finite(&[v.average_rings]),
            _ => Ok(()),
        }
    }
}
fn finite(values: &[Option<f32>]) -> Result<(), &'static str> {
    if values.iter().flatten().all(|x| x.is_finite()) {
        Ok(())
    } else {
        Err("nonfinite custom-client measurement")
    }
}
fn validate_map(ids: Option<&[u8]>, x: Option<f32>, y: Option<f32>) -> Result<(), &'static str> {
    if ids.is_some_and(|ids| ids.len() != 7) {
        return Err("map recipients require seven bytes");
    }
    finite(&[x, y])
}
