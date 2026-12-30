// SPDX-License-Identifier: MIT OR Apache-2.0
// Copyright (c) 2026 hxyulin <hxyulin@proton.me>
//! Logical serial payloads, 2027 V1.0.0 Tables 1-6–1-46. Bitfields retain their
//! raw words, including reserved bits; [`bitfields`] names the documented ranges.
//! No packed layout, byte codec or CRC is implied.
use super::Rate;
use serde::{Deserialize, Serialize};

pub mod bitfields;

/// Serial framing fields, V1.0.0 Tables 1-2–1-4; CRC is caller supplied.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FrameHeader {
    /// Start byte, specified as 0xA5.
    pub sof: u8,
    /// Payload length in bytes, excluding command ID and framing.
    pub data_length: u16,
    /// Wrapping frame sequence.
    pub sequence: u8,
    /// Caller-computed header CRC8.
    pub crc8: u8,
}
impl Default for FrameHeader {
    fn default() -> Self {
        Self {
            sof: 0xa5,
            data_length: 0,
            sequence: 0,
            crc8: 0,
        }
    }
}
/// Serial command metadata from Table 1-5.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Descriptor {
    /// Top-level UART command ID.
    pub command_id: u16,
    /// Logical payload name.
    pub name: &'static str,
    /// Detailed table in the manual.
    pub source: &'static str,
    /// Payload length in bytes; the maximum for variable-length 0x0301.
    pub payload_len: usize,
    /// Documented sending rate.
    pub rate: Rate,
}
/// Size a value occupies in the official packed payload, not in Rust memory.
trait WireSize {
    fn wire_size(&self) -> usize;
}
macro_rules! primitive_wire_size {
    ($($ty:ty)*) => { $(impl WireSize for $ty { fn wire_size(&self) -> usize { size_of::<$ty>() } })* };
}
primitive_wire_size!(u8 i8 u16 i16 u32 u64 f32);
impl<T: WireSize, const N: usize> WireSize for [T; N] {
    fn wire_size(&self) -> usize {
        self.iter().map(T::wire_size).sum()
    }
}
impl<T: WireSize> WireSize for Vec<T> {
    fn wire_size(&self) -> usize {
        self.iter().map(T::wire_size).sum()
    }
}
impl WireSize for PositionCm {
    fn wire_size(&self) -> usize {
        self.x_cm.wire_size() + self.y_cm.wire_size()
    }
}
impl WireSize for WirelessBuff {
    fn wire_size(&self) -> usize {
        self.recovery_percent_per_s.wire_size()
            + self.cooling_per_s.wire_size()
            + self.defense_percent.wire_size()
            + self.vulnerability_percent.wire_size()
            + self.attack_percent.wire_size()
    }
}
impl WireSize for InteractionData {
    /// Two-byte subcontent ID plus the content.
    fn wire_size(&self) -> usize {
        2 + self.data_len()
    }
}
macro_rules! payloads {
    ($($name:ident, $id:literal, $length:literal, $rate:expr, $source:literal {
        $($field:ident: $ty:ty = $default:expr => $doc:literal),* $(,)?
    })*) => {
        $(#[doc = concat!("Logical payload for ", stringify!($id), ", V1.0.0 Table ", $source, ".")]
        #[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
        pub struct $name { $(#[doc = $doc] pub $field: $ty,)* }
        impl Default for $name { fn default() -> Self { Self { $($field: $default,)* } } }
        impl $name {
            /// Source identity, length and rate, independent of Rust memory layout.
            pub const DESCRIPTOR: Descriptor = Descriptor { command_id: $id, name: stringify!($name), source: $source,
                payload_len: $length, rate: $rate };
            /// Each field's name and packed size in bytes, in declaration order.
            pub fn layout(&self) -> Vec<(&'static str, usize)> {
                vec![$((stringify!($field), self.$field.wire_size()),)*]
            }
        })*
        /// Every top-level serial command in V1.0.0 Table 1-5.
        #[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
        pub enum Message { $(#[doc = concat!("Table ", $source, ".")] $name($name),)* }
        impl Message {
            /// Descriptor of the contained payload.
            pub fn descriptor(&self) -> Descriptor { match self { $(Self::$name(_) => $name::DESCRIPTOR,)* } }
            /// Each field's name and packed size in bytes. Declaration order is wire
            /// order, except 0x0301, whose subcontent ID precedes the sender.
            pub fn layout(&self) -> Vec<(&'static str, usize)> { match self { $(Self::$name(v) => v.layout(),)* } }
            /// Complete synthetic catalog, using zero-valued fixed-size payloads.
            pub fn templates() -> Vec<Self> { vec![$(Self::$name($name::default()),)*] }
        }
        /// Complete serial command catalog, ordered as Table 1-5.
        pub const CATALOG: &[Descriptor] = &[$($name::DESCRIPTOR,)*];
    };
}

/// One centimetre-resolution map position, Tables 1-36/1-41.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct PositionCm {
    /// Protocol x coordinate in centimetres.
    pub x_cm: u16,
    /// Protocol y coordinate in centimetres.
    pub y_cm: u16,
}
/// Buff record of the wireless report (7 bytes each), Table 1-45.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct WirelessBuff {
    /// Maximum-HP recovery percentage per second.
    pub recovery_percent_per_s: u8,
    /// Added heat cooling per second.
    pub cooling_per_s: u16,
    /// Defense buff in percent.
    pub defense_percent: u8,
    /// Vulnerability in percent.
    pub vulnerability_percent: u8,
    /// Attack buff in percent.
    pub attack_percent: u16,
}
payloads! {
    GameStatus, 0x0001, 11, Rate::Hz(1), "1-6" {
        kind_and_progress: u8 = 0 => "Competition type (1 RMUC, 4 RMUL 3v3, 5 RMUL Infantry) and phase; see [`bitfields::GAME_STATUS`].",
        stage_remain_time_s: u16 = 0 => "Remaining phase duration in seconds.",
        sync_timestamp: u64 = 0 => "UNIX time, valid once the robot reaches the referee NTP server; the manual gives no unit."
    }
    GameResult, 0x0002, 1, Rate::Triggered, "1-7" {
        winner: u8 = 0 => "Winner code: 0 draw, 1 red, 2 blue."
    }
    RobotHp, 0x0003, 24, Rate::Hz(3), "1-8" {
        ally_1_hp: u16 = 0 => "Own Heavy HP; zero when not fielded or ejected, as for every robot here.",
        reserved: u16 = 0 => "Reserved bytes 2–3.",
        ally_3_hp: u16 = 0 => "Own Infantry 3 HP.",
        ally_4_hp: u16 = 0 => "Own Infantry 4 HP.",
        damage_difference: i16 = 0 => "Own total damage minus the opponent's.",
        ally_7_hp: u16 = 0 => "Own Sentry HP.",
        outpost_r_hp: u16 = 0 => "HP of the Outpost on Red's side at round start, whoever owns it now.",
        ally_base_hp: u16 = 0 => "Own Base HP.",
        outpost_b_hp: u16 = 0 => "HP of the Outpost on Blue's side at round start, whoever owns it now.",
        enemy_base_hp: u16 = 0 => "Opponent Base HP.",
        ally_control_degree: u16 = 0 => "Own accumulated control points.",
        enemy_control_degree: u16 = 0 => "Opponent accumulated control points."
    }
    EventData, 0x0101, 8, Rate::Hz(1), "1-9" {
        flags: u32 = 0 => "Activation and Outpost-territory states; see [`bitfields::EVENT`].",
        flags_2: u32 = 0 => "Base territories, last Dart hit and RMUL control zones; see [`bitfields::EVENT_2`]."
    }
    RefereeWarning, 0x0104, 3, Rate::TriggeredThenHz(1), "1-10" {
        level: u8 = 0 => "Last penalty: 1 both teams yellow, 2 yellow, 3 red, 4 forfeit.",
        offending_robot_id: u8 = 0 => "Penalized referee robot ID; zero for a forfeit or a yellow card to both teams.",
        count: u8 = 0 => "Violations by that robot at that penalty level."
    }
    DartInfo, 0x0105, 3, Rate::Hz(1), "1-11" {
        remaining_time_s: u8 = 0 => "Own Dart launch remaining time in seconds.",
        flags: u16 = 0 => "Last hit, hit count and selected target; see [`bitfields::DART_INFO`]."
    }
    RobotStatus, 0x0201, 17, Rate::Hz(10), "1-12" {
        robot_id: u8 = 0 => "Official referee ID, not a simulator chassis ID.",
        robot_level: u8 = 0 => "Performance level.",
        current_hp: u16 = 0 => "Current HP.",
        maximum_hp: u16 = 0 => "Maximum HP.",
        shooter_barrel_cooling_per_s: u16 = 0 => "Barrel heat cooling per second.",
        shooter_barrel_heat_limit: u16 = 0 => "Barrel heat limit.",
        chassis_power_limit_w: u16 = 0 => "Chassis power limit in watts.",
        bullet_speed_limit_m_s: f32 = 0. => "Maximum projectile launching speed in m/s.",
        power_outputs: u8 = 0 => "24 V outputs; see [`bitfields::POWER_OUTPUTS`]."
    }
    PowerHeat, 0x0202, 14, Rate::Hz(10), "1-13" {
        reserved_0: u16 = 0 => "Reserved bytes 0–1.",
        reserved_2: u16 = 0 => "Reserved bytes 2–3.",
        reserved_4_bits: u32 = 0 => "Reserved bytes 4–7 as raw bits, not a fabricated power measurement.",
        buffer_energy_j: u16 = 0 => "Remaining buffer energy in joules.",
        shooter_17mm_heat: u16 = 0 => "17 mm barrel heat.",
        shooter_42mm_heat: u16 = 0 => "42 mm barrel heat."
    }
    RobotPosition, 0x0203, 12, Rate::Hz(1), "1-14" {
        x_m: f32 = 0. => "Protocol-frame x in metres.",
        y_m: f32 = 0. => "Protocol-frame y in metres.",
        angle_deg: f32 = 0. => "Speed Monitor heading in degrees, zero true north."
    }
    Buff, 0x0204, 7, Rate::Hz(3), "1-15" {
        recovery_percent_per_s: u8 = 0 => "Maximum-HP recovery percentage per second, rounded to nearest.",
        cooling_per_s: u16 = 0 => "Added heat cooling per second.",
        defense_percent: u8 = 0 => "Defense buff in percent.",
        vulnerability_percent: u8 = 0 => "Vulnerability in percent.",
        attack_percent: u16 = 0 => "Attack buff in percent; 50 means 50% more damage."
    }
    Hurt, 0x0206, 7, Rate::Triggered, "1-16" {
        armor_and_reason: u8 = 0 => "Module ID and HP-change type; see [`bitfields::HURT`].",
        hit_sequence: u16 = 0 => "Hit counter, incremented by one per hit.",
        hit_position_x_mm: i16 = 0 => "Hit x in millimetres, rightward from the lower-left corner of the detection face.",
        hit_position_y_mm: i16 = 0 => "Hit y in millimetres, upward from the lower-left corner of the detection face."
    }
    Shoot, 0x0207, 7, Rate::Triggered, "1-17" {
        projectile_type: u8 = 0 => "1 for 17 mm, 2 for 42 mm.",
        shooter_number: u8 = 0 => "Launcher ID: 1 for 17 mm, 3 for 42 mm; 2 is reserved.",
        launching_frequency_hz: u8 = 0 => "Projectile launching rate in Hz.",
        projectile_speed_m_s: f32 = 0. => "Initial projectile speed in m/s."
    }
    ProjectileAllowance, 0x0208, 8, Rate::Hz(10), "1-18" {
        rounds_17mm: u16 = 0 => "The robot's own 17 mm allowance.",
        rounds_42mm: u16 = 0 => "The 42 mm allowance.",
        remaining_gold: u16 = 0 => "Remaining team gold coins.",
        fortress_rounds: u16 = 0 => "Fortress reserve allowance, whether or not the robot activates the Fortress."
    }
    RfidStatus, 0x0209, 6, Rate::Hz(3), "1-19" {
        flags: u32 = 0 => "Detected RFID points, zero outside a round; see [`bitfields::RFID`].",
        flags_2: u16 = 0 => "Remaining tunnel points; see [`bitfields::RFID_2`]."
    }
    DartClientCommand, 0x020a, 6, Rate::Hz(3), "1-20" {
        opening_status: u8 = 0 => "Dart station gate: 0 open, 1 closed, 2 moving.",
        reserved: u8 = 0 => "Reserved byte.",
        target_change_time_s: u16 = 0 => "Remaining match seconds at the last target change, zero if none.",
        latest_launch_cmd_time_s: u16 = 0 => "Remaining match seconds at the last launch confirmation, initially zero."
    }
    GroundRobotPositions, 0x020b, 40, Rate::Hz(1), "1-21" {
        heavy_m: [f32; 2] = [0.; 2] => "Own Heavy x/y in metres.",
        reserved_8: [u32; 2] = [0; 2] => "Reserved bytes 8–15; raw bits retained.",
        infantry_3_m: [f32; 2] = [0.; 2] => "Own Infantry 3 x/y in metres.",
        infantry_4_m: [f32; 2] = [0.; 2] => "Own Infantry 4 x/y in metres.",
        reserved_32: [u32; 2] = [0; 2] => "Reserved bytes 32–39; raw bits retained."
    }
    RadarMark, 0x020c, 2, Rate::Hz(1), "1-22" {
        mark_progress: u16 = 0 => "Marked robots of both teams; see [`bitfields::RADAR_MARK`]."
    }
    SentryInfo, 0x020d, 14, Rate::Hz(1), "1-23" {
        flags: u32 = 0 => "Exchanges and respawn options; see [`bitfields::SENTRY_INFO`].",
        flags_2: u16 = 0 => "Combat state, team allowance and posture; see [`bitfields::SENTRY_INFO_2`].",
        flags_3: u64 = 0 => "Remaining posture seconds; see [`bitfields::SENTRY_INFO_3`]."
    }
    RadarInfo, 0x020e, 8, Rate::Hz(1), "1-24" {
        flags: u8 = 0 => "Double vulnerability and encryption; see [`bitfields::RADAR_INFO`].",
        flags_2: u8 = 0 => "Armor reinforcement; see [`bitfields::RADAR_INFO_2`].",
        fortify_center_x_mm: u16 = 0 => "Active reinforcement circle center x in millimetres.",
        fortify_center_y_mm: u16 = 0 => "Active reinforcement circle center y in millimetres.",
        fortify_radius_mm: u16 = 0 => "Active reinforcement circle radius in millimetres."
    }
    RobotInteraction, 0x0301, 118, Rate::AtMostHz(30), "1-25" {
        sender_id: u16 = 0 => "Official sender ID.",
        receiver_id: u16 = 0 => "Official receiver ID.",
        data: InteractionData = InteractionData::default() => "Typed interaction content, including its subcommand ID."
    }
    MapCommand, 0x0303, 12, Rate::Triggered, "1-35" {
        target_x_m: f32 = 0. => "Selected location x in metres, zero when a robot is targeted.",
        target_y_m: f32 = 0. => "Selected location y in metres, zero when a robot is targeted.",
        keyboard: u8 = 0 => "General keyboard code, zero when absent.",
        enemy_robot_id: u8 = 0 => "Selected opponent robot ID, zero for location commands.",
        source_id: u16 = 0 => "Official information-source ID."
    }
    MapRobotData, 0x0305, 48, Rate::AtMostHz(5), "1-36" {
        positions: [PositionCm; 12] = [PositionCm::default(); 12] => "Opponent Heavy, reserved, Infantry 3, Infantry 4, reserved, Sentry, then the same own slots; 0, 0 means not sent."
    }
    MapPath, 0x0307, 105, Rate::AtMostHz(1), "1-37" {
        intention: u8 = 0 => "Intention code: 1 attack, 2 defend, 3 move.",
        start_x_dm: u16 = 0 => "Path start x in decimetres from the minimap's lower-left corner.",
        start_y_dm: u16 = 0 => "Path start y in decimetres from the minimap's lower-left corner.",
        delta_x_dm: Vec<i8> = vec![0; 49] => "Exactly 49 x increments in decimetres, each from the previous point.",
        delta_y_dm: Vec<i8> = vec![0; 49] => "Exactly 49 y increments in decimetres, each from the previous point.",
        sender_id: u16 = 0 => "Official sender ID."
    }
    CustomInfo, 0x0308, 34, Rate::AtMostHz(3), "1-38" {
        sender_id: u16 = 0 => "Official robot sender ID.",
        receiver_id: u16 = 0 => "Official client receiver ID.",
        data: [u8; 30] = [0; 30] => "Thirty bytes of UTF-16 display text."
    }
    RobotCustomData2, 0x0310, 300, Rate::AtMostHz(50), "1-39" {
        data: Vec<u8> = vec![0; 300] => "Exactly 300 robot-to-custom-terminal bytes."
    }
    RobotCustomData, 0x0311, 60, Rate::AtMostHz(75), "1-40" {
        data: Vec<u8> = vec![0; 60] => "Exactly 60 custom-terminal-to-robot bytes."
    }
    WirelessPositions, 0x0a01, 24, Rate::Hz(10), "1-41" {
        positions: [PositionCm; 6] = [PositionCm::default(); 6] => "Opponent Heavy, reserved, Infantry 3, Infantry 4, reserved, Sentry in centimetres."
    }
    WirelessHp, 0x0a02, 12, Rate::Hz(10), "1-42" {
        hp: [u16; 6] = [0; 6] => "Opponent Heavy, reserved, Infantry 3, Infantry 4, reserved, Sentry HP."
    }
    WirelessAllowance, 0x0a03, 10, Rate::Hz(10), "1-43" {
        rounds: [u16; 5] = [0; 5] => "Opponent Heavy, Infantry 3, Infantry 4, reserved, Sentry allowance, Fortress reserve included."
    }
    WirelessTeamStatus, 0x0a04, 12, Rate::Hz(10), "1-44" {
        remaining_gold: u16 = 0 => "Opponent remaining gold.",
        accumulated_gold: u16 = 0 => "Opponent accumulated gold.",
        flags: u32 = 0 => "Opponent point activations; see [`bitfields::WIRELESS_TEAM`].",
        flags_2: u32 = 0 => "Opponent traversal and territory control; see [`bitfields::WIRELESS_TEAM_2`]."
    }
    WirelessBuffs, 0x0a05, 47, Rate::Hz(10), "1-45" {
        buffs: [WirelessBuff; 5] = [WirelessBuff::default(); 5] => "Opponent Heavy, reserved, Infantry 3, Infantry 4 and Sentry buffs, seven bytes per record.",
        sentry_posture: u8 = 0 => "Opponent Sentry posture: 1 attack, 2 defense, 3 movement; 4–6 the enhanced forms.",
        robot_status: [u8; 5] = [0; 5] => "Heavy, reserved, Infantry 3, Infantry 4, Sentry: 0 alive, 1 defeated, 2 invincible, 3 invincible and weakened.",
        fortify_center_x_mm: u16 = 0 => "Opponent reinforcement circle center x in millimetres, from the detection face's lower-left corner.",
        fortify_center_y_mm: u16 = 0 => "Opponent reinforcement circle center y in millimetres.",
        fortify_radius_mm: u16 = 0 => "Opponent reinforcement circle radius in millimetres, zero without information."
    }
    WirelessKey, 0x0a06, 6, Rate::Hz(10), "1-46" {
        ascii: [u8; 6] = [0; 6] => "Six ASCII letters/digits of the interference-wave key; zero template is unconfigured."
    }
}

/// One drawing figure, Table 1-27. Fields are logical values, not C bitfield layout.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Figure {
    /// Three-byte figure name.
    pub name: [u8; 3],
    /// Operation, 3 bits.
    pub operate_type: u8,
    /// Figure type, 3 bits.
    pub figure_type: u8,
    /// Layer, 4 bits.
    pub layer: u8,
    /// Color, 4 bits.
    pub color: u8,
    /// Type-dependent detail A, 9 bits.
    pub details_a: u16,
    /// Type-dependent detail B, 9 bits.
    pub details_b: u16,
    /// Line width in pixels, 10 bits.
    pub width: u16,
    /// Starting x in pixels, 11 bits.
    pub start_x: u16,
    /// Starting y in pixels, 11 bits.
    pub start_y: u16,
    /// Type-dependent detail C, 10 bits.
    pub details_c: u16,
    /// Type-dependent detail D, 11 bits.
    pub details_d: u16,
    /// Type-dependent detail E, 11 bits.
    pub details_e: u16,
}
impl Figure {
    /// Reject values that cannot fit the Table 1-27 bitfields.
    pub fn validate(&self) -> Result<(), &'static str> {
        if self.operate_type > 7
            || self.figure_type > 7
            || self.layer > 15
            || self.color > 15
            || self.details_a > 511
            || self.details_b > 511
            || self.width > 1023
            || self.start_x > 2047
            || self.start_y > 2047
            || self.details_c > 1023
            || self.details_d > 2047
            || self.details_e > 2047
        {
            Err("figure value exceeds protocol bit width")
        } else {
            Ok(())
        }
    }
}
/// Every robot-interaction subcontent family, Table 1-25 and Tables 1-26–1-34.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum InteractionData {
    /// 0x0100, Table 1-26.
    LayerDelete {
        /// Delete operation code.
        delete_type: u8,
        /// Layer to delete.
        layer: u8,
    },
    /// 0x0101, Table 1-27.
    Figure(Figure),
    /// 0x0102, Table 1-29.
    Figures2([Figure; 2]),
    /// 0x0103, Table 1-30.
    Figures5([Figure; 5]),
    /// 0x0104, Table 1-31.
    Figures7([Figure; 7]),
    /// 0x0110, Table 1-32.
    Character {
        /// Character figure parameters.
        figure: Figure,
        /// Thirty raw character bytes; encoding is caller-owned.
        data: [u8; 30],
    },
    /// 0x0120, Table 1-33.
    SentryCommand {
        /// Decision word; see [`bitfields::SENTRY_COMMAND`].
        flags: u32,
    },
    /// 0x0121, Table 1-34.
    RadarCommand {
        /// Double-vulnerability request count, incremented by one per request.
        command: u8,
        /// Key instruction: 1 updates the own key, 2 submits a decoded opponent key.
        password_command: u8,
        /// Six ASCII letters/digits of the key.
        password: [u8; 6],
        /// Armor reinforcement request count, incremented by one per request.
        armor_fortify_command: u8,
        /// Requested reinforcement circle center x in millimetres.
        fortify_center_x_mm: u16,
        /// Requested reinforcement circle center y in millimetres.
        fortify_center_y_mm: u16,
    },
    /// 0x0200–0x02ff, Table 1-25, up to 112 custom bytes.
    RobotData {
        /// Application-defined subcontent ID in 0x0200–0x02ff.
        content_id: u16,
        /// Up to 112 custom bytes, excluding the six-byte interaction header.
        data: Vec<u8>,
    },
}
impl Default for InteractionData {
    fn default() -> Self {
        Self::RobotData {
            content_id: 0x0200,
            data: vec![],
        }
    }
}
impl InteractionData {
    /// Subcontent ID for the interaction header.
    pub fn content_id(&self) -> u16 {
        match self {
            Self::LayerDelete { .. } => 0x0100,
            Self::Figure(_) => 0x0101,
            Self::Figures2(_) => 0x0102,
            Self::Figures5(_) => 0x0103,
            Self::Figures7(_) => 0x0104,
            Self::Character { .. } => 0x0110,
            Self::SentryCommand { .. } => 0x0120,
            Self::RadarCommand { .. } => 0x0121,
            Self::RobotData { content_id, .. } => *content_id,
        }
    }
    /// Content length in bytes, excluding the six-byte interaction header.
    pub fn data_len(&self) -> usize {
        match self {
            Self::LayerDelete { .. } => 2,
            Self::Figure(_) => 15,
            Self::Figures2(_) => 30,
            Self::Figures5(_) => 75,
            Self::Figures7(_) => 105,
            Self::Character { .. } => 45,
            Self::SentryCommand { .. } => 4,
            Self::RadarCommand { .. } => 13,
            Self::RobotData { data, .. } => data.len(),
        }
    }
    /// Check bounded custom data, user subcontent IDs and figure bit widths.
    pub fn validate(&self) -> Result<(), &'static str> {
        let figures: &[Figure] = match self {
            Self::Figure(f) | Self::Character { figure: f, .. } => std::slice::from_ref(f),
            Self::Figures2(f) => f,
            Self::Figures5(f) => f,
            Self::Figures7(f) => f,
            Self::RobotData { content_id, data } => {
                if !(0x0200..=0x02ff).contains(content_id) || data.len() > 112 {
                    return Err("invalid inter-robot subcontent ID or payload length");
                }
                &[]
            }
            _ => &[],
        };
        for figure in figures {
            figure.validate()?;
        }
        Ok(())
    }
    /// One synthetic template per interaction family (not all 256 application IDs).
    pub fn templates() -> Vec<Self> {
        vec![
            Self::LayerDelete {
                delete_type: 0,
                layer: 0,
            },
            Self::Figure(Figure::default()),
            Self::Figures2([Figure::default(); 2]),
            Self::Figures5([Figure::default(); 5]),
            Self::Figures7([Figure::default(); 7]),
            Self::Character {
                figure: Figure::default(),
                data: [0; 30],
            },
            Self::SentryCommand { flags: 0 },
            Self::RadarCommand {
                command: 0,
                password_command: 0,
                password: [0; 6],
                armor_fortify_command: 0,
                fortify_center_x_mm: 0,
                fortify_center_y_mm: 0,
            },
            Self::default(),
        ]
    }
}
impl Message {
    /// Check lengths, finite measurements and interaction bit widths. This is
    /// structural validation, not robot permission, ID, cadence or gameplay admission.
    pub fn validate(&self) -> Result<(), &'static str> {
        let finite: &[f32] = match self {
            Self::RobotStatus(v) => std::slice::from_ref(&v.bullet_speed_limit_m_s),
            Self::Shoot(v) => std::slice::from_ref(&v.projectile_speed_m_s),
            _ => &[],
        };
        if !finite.iter().all(|x| x.is_finite()) {
            return Err("nonfinite referee measurement");
        }
        match self {
            Self::RobotPosition(v)
                if ![v.x_m, v.y_m, v.angle_deg].into_iter().all(f32::is_finite) =>
            {
                Err("nonfinite position")
            }
            Self::GroundRobotPositions(v)
                if ![v.heavy_m, v.infantry_3_m, v.infantry_4_m]
                    .as_flattened()
                    .iter()
                    .all(|x| x.is_finite()) =>
            {
                Err("nonfinite position")
            }
            Self::MapCommand(v)
                if ![v.target_x_m, v.target_y_m].into_iter().all(f32::is_finite) =>
            {
                Err("nonfinite map command")
            }
            Self::MapPath(v) if v.delta_x_dm.len() != 49 || v.delta_y_dm.len() != 49 => {
                Err("path requires 49 paired increments")
            }
            Self::RobotCustomData2(v) if v.data.len() != 300 => Err("0x0310 requires 300 bytes"),
            Self::RobotCustomData(v) if v.data.len() != 60 => Err("0x0311 requires 60 bytes"),
            Self::RobotInteraction(v) => v.data.validate(),
            _ => Ok(()),
        }
    }
}

/// Read a raw protocol bitfield without assuming a compiler's C bitfield layout.
///
/// ```
/// use rm_sim_server::referee_protocol::serial::bits;
/// assert_eq!(bits(0x42, 4, 4)?, 4);
/// # Ok::<(), &'static str>(())
/// ```
pub fn bits(word: u64, offset: u8, width: u8) -> Result<u64, &'static str> {
    if width == 0 || width > 64 || u16::from(offset) + u16::from(width) > 64 {
        return Err("invalid bit range");
    }
    let mask = u64::MAX >> (64 - width);
    Ok((word >> offset) & mask)
}
/// Replace only the selected bits, rejecting overflow and retaining reserved bits.
pub fn with_bits(word: u64, offset: u8, width: u8, value: u64) -> Result<u64, &'static str> {
    bits(word, offset, width)?;
    let mask = u64::MAX >> (64 - width);
    if value > mask {
        return Err("bitfield value exceeds width");
    }
    Ok((word & !(mask << offset)) | (value << offset))
}
