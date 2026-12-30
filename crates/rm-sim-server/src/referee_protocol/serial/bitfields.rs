// SPDX-License-Identifier: MIT OR Apache-2.0
// Copyright (c) 2026 hxyulin <hxyulin@proton.me>
//! Documented bit ranges of the raw serial words, 2027 V1.0.0. "Own" is the
//! receiving team; R and B are the field sides at round start (Appendix II).
//! Unless noted, a point activation is 0 inactive, 1 own, 2 opponent, 3 both,
//! and 4 while the own team does not control that territory.
use super::{bits, with_bits};

/// One documented bit range of a raw word.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BitField {
    /// Meaning of the range; `reserved` for undefined bits.
    pub name: &'static str,
    /// Lowest bit.
    pub offset: u8,
    /// Number of bits.
    pub width: u8,
}
impl BitField {
    /// Read this range from its raw word.
    ///
    /// ```
    /// use rm_sim_server::referee_protocol::serial::bitfields::{HURT, find};
    /// let reason = find(HURT, "hp_change_type").unwrap();
    /// assert_eq!(reason.read(0x53), 5);
    /// ```
    pub fn read(self, word: u64) -> u64 {
        bits(word, self.offset, self.width).expect("documented ranges fit in 64 bits")
    }
    /// Replace this range in its raw word, rejecting a value that does not fit.
    pub fn write(self, word: u64, value: u64) -> Result<u64, &'static str> {
        with_bits(word, self.offset, self.width, value)
    }
}
/// Find a named range in one of the tables below.
pub fn find(table: &[BitField], name: &str) -> Option<BitField> {
    table.iter().copied().find(|field| field.name == name)
}
macro_rules! bitfields {
    ($($(#[$doc:meta])* $table:ident { $($name:literal $offset:literal $width:literal),* $(,)? })*) => {
        $($(#[$doc])* pub const $table: &[BitField] =
            &[$(BitField { name: $name, offset: $offset, width: $width },)*];)*
    };
}
bitfields! {
    /// 0x0001 byte 0, Table 1-6.
    GAME_STATUS { "competition_type" 0 4, "phase" 4 4 }
    /// 0x0101 bytes 0–3, Table 1-9. Runes: 0 inactive, 1 activated, 2 activating.
    /// Central highlands use 3, not 4, while uncontrolled. Territories: 0 own
    /// full, 1 own temporary, 2 not controlled by the own team.
    EVENT {
        "supply" 0 1, "small_rune" 1 2, "big_rune" 3 2,
        "fortress_r" 5 3, "fortress_b" 8 3, "base_r" 11 3, "base_b" 14 3,
        "vantage" 17 1, "central_highland_r" 18 2, "central_highland_b" 20 2,
        "outpost_r" 22 3, "outpost_b" 25 3,
        "outpost_r_territory" 28 2, "outpost_b_territory" 30 2,
    }
    /// 0x0101 bytes 4–7, Table 1-9. Dart targets: 1 Outpost R, 2 Base fixed,
    /// 3 random fixed, 4 random moving, 5 terminal moving, 6 Outpost B. The
    /// highland and central control zones apply to RMUL only; their control is
    /// 0 neutral, 1 own, 2 opponent. The table leaves bits 28–31 undefined.
    EVENT_2 {
        "base_r_territory" 0 2, "base_b_territory" 2 2,
        "last_dart_hit_time_s" 4 9, "last_dart_hit_target" 13 3,
        "highland_r_activation" 16 2, "highland_r_control" 18 2,
        "highland_b_activation" 20 2, "highland_b_control" 22 2,
        "center_activation" 24 2, "center_control" 26 2,
        "reserved" 28 4,
    }
    /// 0x0105 bytes 1–2, Table 1-11.
    DART_INFO { "last_hit_target" 0 3, "opponent_hit_count" 3 3, "selected_target" 6 3, "reserved" 9 7 }
    /// 0x0201 byte 16, Table 1-12: 1 while the port supplies 24 V.
    POWER_OUTPUTS { "gimbal" 0 1, "chassis" 1 1, "shooter" 2 1, "reserved" 3 5 }
    /// 0x0206 byte 0, Table 1-16: 0 projectile, 1 armor offline, 2 supercapacitor
    /// manager offline, 5 armor collision.
    HURT { "module_id" 0 4, "hp_change_type" 4 4 }
    /// 0x0209 bytes 0–3, Table 1-19: 1 while the card is detected.
    RFID {
        "own_supply" 0 1, "own_assembly" 1 1, "base_r" 2 1, "base_b" 3 1,
        "fortress_r" 4 1, "fortress_b" 5 1, "central_highland_r" 6 1, "central_highland_b" 7 1,
        "outpost_r" 8 1, "outpost_b" 9 1, "own_vantage" 10 1,
        "rmul_highland_r" 11 1, "rmul_highland_b" 12 1, "rmul_center" 13 1,
        "own_highland_low" 14 1, "own_highland_high" 15 1,
        "enemy_highland_low" 16 1, "enemy_highland_high" 17 1,
        "own_road_low" 18 1, "own_road_high" 19 1, "enemy_road_low" 20 1, "enemy_road_high" 21 1,
        "own_tunnel_road_low" 22 1, "own_tunnel_road_middle" 23 1, "own_tunnel_road_high" 24 1,
        "own_tunnel_center_low" 25 1, "own_tunnel_center_middle" 26 1, "own_tunnel_center_high" 27 1,
        "own_tunnel_outer_far" 28 1, "own_tunnel_outer_middle" 29 1, "own_tunnel_outer_near" 30 1,
        "reserved" 31 1,
    }
    /// 0x0209 bytes 4–5, Table 1-19.
    RFID_2 {
        "enemy_tunnel_road_low" 0 1, "enemy_tunnel_road_middle" 1 1, "enemy_tunnel_road_high" 2 1,
        "enemy_tunnel_center_low" 3 1, "enemy_tunnel_center_middle" 4 1, "enemy_tunnel_center_high" 5 1,
        "enemy_tunnel_outer_far" 6 1, "enemy_tunnel_outer_middle" 7 1, "enemy_tunnel_outer_near" 8 1,
        "reserved" 9 7,
    }
    /// 0x020C, Table 1-22: opponents are set at mark progress 100, own robots at 50.
    RADAR_MARK {
        "enemy_1" 0 1, "reserved" 1 1, "enemy_3" 2 1, "enemy_4" 3 1, "reserved" 4 1, "enemy_7" 5 1,
        "own_1" 6 1, "reserved" 7 1, "own_3" 8 1, "own_4" 9 1, "reserved" 10 1, "own_7" 11 1,
        "reserved" 12 4,
    }
    /// 0x020D bytes 0–3, Table 1-23.
    SENTRY_INFO {
        "exchanged_rounds" 0 11, "remote_ammo_exchanges" 11 4, "remote_hp_exchanges" 15 4,
        "can_free_respawn" 19 1, "can_paid_respawn" 20 1, "paid_respawn_cost_gold" 21 10,
        "reserved" 31 1,
    }
    /// 0x020D bytes 4–5, Table 1-23. Posture: 1 attack, 2 defense, 3 movement.
    SENTRY_INFO_2 {
        "out_of_combat" 0 1, "team_17mm_exchangeable" 1 11, "posture" 12 2,
        "rune_activatable" 14 1, "posture_enhanced" 15 1,
    }
    /// 0x020D bytes 6–13, Table 1-23: seconds left before weakening and in each
    /// enhanced posture.
    SENTRY_INFO_3 {
        "attack_s" 0 8, "defense_s" 8 8, "movement_s" 16 8, "reserved" 24 8,
        "enhanced_attack_s" 32 8, "enhanced_defense_s" 40 8, "enhanced_movement_s" 48 8,
        "reserved" 56 8,
    }
    /// 0x020E byte 0, Table 1-24. The table leaves bits 6–7 undefined.
    RADAR_INFO {
        "double_vulnerability_chances" 0 2, "double_vulnerability_active" 2 1,
        "encryption_level" 3 2, "can_change_key" 5 1, "reserved" 6 2,
    }
    /// 0x020E byte 1, Table 1-24. The table leaves bits 4–7 undefined.
    RADAR_INFO_2 { "reinforcement_active" 0 1, "reinforcement_chances" 1 3, "reserved" 4 4 }
    /// 0x0101 subcontent bytes 3–6, Table 1-27.
    FIGURE_1 { "operate_type" 0 3, "figure_type" 3 3, "layer" 6 4, "color" 10 4, "details_a" 14 9, "details_b" 23 9 }
    /// 0x0101 subcontent bytes 7–10, Table 1-27.
    FIGURE_2 { "width" 0 10, "start_x" 10 11, "start_y" 21 11 }
    /// 0x0101 subcontent bytes 11–14, Table 1-27.
    FIGURE_3 { "details_c" 0 10, "details_d" 10 11, "details_e" 21 11 }
    /// 0x0120, Table 1-33. Posture: 1 attack, 2 defense, 3 movement; 4–6 the
    /// enhanced forms.
    SENTRY_COMMAND {
        "confirm_respawn" 0 1, "confirm_paid_respawn" 1 1, "exchange_rounds" 2 11,
        "remote_ammo_requests" 13 4, "remote_hp_requests" 17 4, "posture" 21 3,
        "activate_rune" 24 1, "reserved" 25 7,
    }
    /// 0x0A04 bytes 4–7, Table 1-44. Here 1 is the opponent and 2 the own team.
    /// The table leaves bits 24–31 undefined.
    WIRELESS_TEAM {
        "supply" 0 1, "fortress_r" 1 3, "fortress_b" 4 3, "base_r" 7 3, "base_b" 10 3,
        "vantage" 13 1, "central_highland_r" 14 2, "central_highland_b" 16 2,
        "outpost_r" 18 3, "outpost_b" 21 3, "reserved" 24 8,
    }
    /// 0x0A04 bytes 8–11, Table 1-44: points where an opponent is detected, then
    /// territories as 0 opponent full, 1 opponent temporary, 2 not controlled by
    /// the opponent. The table leaves bits 30–31 undefined.
    WIRELESS_TEAM_2 {
        "enemy_highland_high" 0 1, "own_highland_high" 1 1, "enemy_road_high" 2 1, "own_road_high" 3 1,
        "enemy_tunnel_road_low" 4 1, "enemy_tunnel_road_middle" 5 1, "enemy_tunnel_road_high" 6 1,
        "enemy_tunnel_center_low" 7 1, "enemy_tunnel_center_middle" 8 1, "enemy_tunnel_center_high" 9 1,
        "enemy_tunnel_outer_far" 10 1, "enemy_tunnel_outer_middle" 11 1, "enemy_tunnel_outer_near" 12 1,
        "own_tunnel_road_low" 13 1, "own_tunnel_road_middle" 14 1, "own_tunnel_road_high" 15 1,
        "own_tunnel_center_low" 16 1, "own_tunnel_center_middle" 17 1, "own_tunnel_center_high" 18 1,
        "own_tunnel_outer_far" 19 1, "own_tunnel_outer_middle" 20 1, "own_tunnel_outer_near" 21 1,
        "outpost_r_territory" 22 2, "outpost_b_territory" 24 2,
        "base_r_territory" 26 2, "base_b_territory" 28 2, "reserved" 30 2,
    }
}
