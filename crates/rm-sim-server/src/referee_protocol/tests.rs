// SPDX-License-Identifier: MIT OR Apache-2.0
// Copyright (c) 2026 hxyulin <hxyulin@proton.me>
use super::*;
use serial::bitfields as bf;
use std::collections::BTreeSet;

/// Table 1-5: command ID, payload length, rate; then the size column of that
/// command's own table (Tables 1-6–1-46), with adjacent elements of one Rust
/// array added together.
#[rustfmt::skip]
const SERIAL: &[(u16, usize, Rate, &[usize])] = &[
    (0x0001, 11, Rate::Hz(1), &[1, 2, 8]),
    (0x0002, 1, Rate::Triggered, &[1]),
    (0x0003, 24, Rate::Hz(3), &[2; 12]),
    (0x0101, 8, Rate::Hz(1), &[4, 4]),
    (0x0104, 3, Rate::TriggeredThenHz(1), &[1, 1, 1]),
    (0x0105, 3, Rate::Hz(1), &[1, 2]),
    (0x0201, 17, Rate::Hz(10), &[1, 1, 2, 2, 2, 2, 2, 4, 1]),
    (0x0202, 14, Rate::Hz(10), &[2, 2, 4, 2, 2, 2]),
    (0x0203, 12, Rate::Hz(1), &[4, 4, 4]),
    (0x0204, 7, Rate::Hz(3), &[1, 2, 1, 1, 2]),
    (0x0206, 7, Rate::Triggered, &[1, 2, 2, 2]),
    (0x0207, 7, Rate::Triggered, &[1, 1, 1, 4]),
    (0x0208, 8, Rate::Hz(10), &[2, 2, 2, 2]),
    (0x0209, 6, Rate::Hz(3), &[4, 2]),
    (0x020a, 6, Rate::Hz(3), &[1, 1, 2, 2]),
    (0x020b, 40, Rate::Hz(1), &[8, 8, 8, 8, 8]),
    (0x020c, 2, Rate::Hz(1), &[2]),
    (0x020d, 14, Rate::Hz(1), &[4, 2, 8]),
    (0x020e, 8, Rate::Hz(1), &[1, 1, 2, 2, 2]),
    // Maximum 118: content ID, sender and receiver, then up to 112 bytes.
    (0x0301, 118, Rate::AtMostHz(30), &[2, 2, 2]),
    (0x0303, 12, Rate::Triggered, &[4, 4, 1, 1, 2]),
    (0x0305, 48, Rate::AtMostHz(5), &[48]),
    (0x0307, 105, Rate::AtMostHz(1), &[1, 2, 2, 49, 49, 2]),
    (0x0308, 34, Rate::AtMostHz(3), &[2, 2, 30]),
    (0x0310, 300, Rate::AtMostHz(50), &[300]),
    (0x0311, 60, Rate::AtMostHz(75), &[60]),
    (0x0a01, 24, Rate::Hz(10), &[24]),
    (0x0a02, 12, Rate::Hz(10), &[12]),
    (0x0a03, 10, Rate::Hz(10), &[10]),
    (0x0a04, 12, Rate::Hz(10), &[2, 2, 4, 4]),
    (0x0a05, 47, Rate::Hz(10), &[35, 1, 5, 2, 2, 2]),
    (0x0a06, 6, Rate::Hz(10), &[6]),
];

/// Table 2-1 rate and the §2.2 Protobuf types, in field-number order from 1.
#[rustfmt::skip]
const CLIENT: &[(&str, Rate, &str)] = &[
    ("KeyboardMouseControl", Rate::Hz(75), "int32 int32 int32 bool bool uint32 bool"),
    ("CustomControl", Rate::Hz(75), "bytes"),
    ("GameStatus", Rate::Hz(5), "uint32 uint32 uint32 uint32 uint32 int32 int32 bool uint32 uint32"),
    ("GlobalUnitStatus", Rate::Hz(1), "uint32 uint32 uint32 uint32 uint32 uint32 uint32 uint32 uint32 uint32 *uint32 *int32 uint32 uint32 uint32 uint32"),
    ("GlobalLogisticsStatus", Rate::Hz(1), "uint32 uint64 uint32 uint32"),
    ("GlobalSpecialMechanism", Rate::Hz(1), "*uint32 *int32"),
    ("Event", Rate::Triggered, "int32 string"),
    ("RobotInjuryStat", Rate::Hz(1), "uint32 uint32 uint32 uint32 uint32 uint32 uint32 uint32 uint32 uint32"),
    ("RobotRespawnStatus", Rate::Hz(1), "bool uint32 uint32 bool uint32 bool"),
    ("RobotStaticStatus", Rate::Hz(1), "uint32 uint32 uint32 uint32 uint32 uint32 uint32 uint32 uint32 uint32 float uint32 uint32 uint32"),
    ("RobotDynamicStatus", Rate::Hz(10), "uint32 float float uint32 uint32 uint32 uint32 uint32 uint32 bool uint32 bool bool"),
    ("RobotModuleStatus", Rate::Hz(1), "uint32 uint32 uint32 uint32 uint32 uint32 uint32 uint32 uint32 uint32 uint32"),
    ("RobotPosition", Rate::Hz(1), "float float float float uint32"),
    ("Buff", Rate::TriggeredThenHz(1), "uint32 uint32 int32 uint32 uint32"),
    ("PenaltyInfo", Rate::Triggered, "uint32 uint32 uint32"),
    ("RobotPathPlanInfo", Rate::Triggered, "uint32 uint32 uint32 *int32 *int32 uint32"),
    ("MapClickInfo", Rate::Triggered, "uint32 bytes uint32 uint32 uint32 uint32 float float"),
    ("MapClickCmd", Rate::Triggered, "uint32 bytes uint32 uint32 uint32 uint32 float float"),
    ("RadarInfoToClient", Rate::Triggered, "*RadarSingleRobotInfo"),
    ("CustomByteBlock", Rate::Hz(50), "bytes"),
    ("AssemblyCommand", Rate::AtMostHz(10), "uint32 uint32"),
    ("TechCoreMotionStateSync", Rate::Hz(1), "uint32 uint32 uint32 uint32 uint32 uint32 uint32 uint32"),
    ("RobotPerformanceSelectionCommand", Rate::AtMostHz(10), "uint32 uint32 uint32"),
    ("RobotPerformanceSelectionSync", Rate::Hz(1), "uint32 uint32 uint32"),
    ("CommonCommand", Rate::AtMostHz(10), "uint32 uint32"),
    ("RuneActivateCommand", Rate::AtMostHz(10), "uint32"),
    ("RuneStatusSync", Rate::Hz(1), "uint32 uint32 float"),
    ("SentryStatusSync", Rate::Hz(1), "uint32 bool bool"),
    ("DartCommand", Rate::AtMostHz(10), "uint32 bool bool"),
    ("DartSelectTargetStatusSync", Rate::Hz(1), "uint32 uint32"),
    ("SentryCtrlCommand", Rate::AtMostHz(10), "uint32"),
    ("SentryCtrlResult", Rate::Triggered, "uint32 uint32"),
];

#[test]
fn serial_commands_match_the_lengths_and_offsets_of_the_manual() {
    assert_eq!(serial::CATALOG.len(), SERIAL.len());
    let templates = serial::Message::templates();
    for ((message, descriptor), &(id, length, rate, sizes)) in
        templates.iter().zip(serial::CATALOG).zip(SERIAL)
    {
        assert_eq!(message.descriptor(), *descriptor);
        assert_eq!(descriptor.command_id, id);
        assert_eq!(descriptor.payload_len, length, "{id:#06x}");
        assert_eq!(descriptor.rate, rate, "{id:#06x}");
        let layout: Vec<_> = message.layout().into_iter().map(|(_, size)| size).collect();
        assert_eq!(layout, sizes, "{id:#06x}");
        if id != 0x0301 {
            assert_eq!(layout.iter().sum::<usize>(), length, "{id:#06x}");
        }
    }
    // Tables 1-6–1-46 skip the interaction subcontents and figure details.
    let tables: Vec<_> = serial::CATALOG.iter().map(|d| d.source).collect();
    let expected: Vec<_> = (6..=25).chain(35..=46).map(|n| format!("1-{n}")).collect();
    assert_eq!(tables, expected);
    let largest = serial::RobotInteraction {
        data: serial::InteractionData::RobotData {
            content_id: 0x02ff,
            data: vec![0; 112],
        },
        ..Default::default()
    };
    assert_eq!(largest.layout().iter().map(|f| f.1).sum::<usize>(), 118);
    // 2026 IDs without a 2027 definition.
    for removed in [0x0302, 0x0304, 0x0306, 0x0309] {
        assert!(serial::CATALOG.iter().all(|d| d.command_id != removed));
    }
}

#[test]
fn interaction_subcontents_match_table_1_25() {
    let actual: Vec<_> = serial::InteractionData::templates()
        .iter()
        .map(|d| (d.content_id(), d.data_len()))
        .collect();
    assert_eq!(
        actual,
        [
            (0x0100, 2),
            (0x0101, 15),
            (0x0102, 30),
            (0x0103, 75),
            (0x0104, 105),
            (0x0110, 45),
            (0x0120, 4),
            (0x0121, 13),
            (0x0200, 0),
        ]
    );
}

#[test]
fn bitfields_match_the_widths_of_the_manual_and_fill_their_words() {
    // Widths in bit order, transcribed from the tables. Undefined upper bits are
    // the final reserved range.
    let tables: &[(&[bf::BitField], usize, &[u8])] = &[
        (bf::GAME_STATUS, 8, &[4, 4]),
        (bf::EVENT, 32, &[1, 2, 2, 3, 3, 3, 3, 1, 2, 2, 3, 3, 2, 2]),
        (bf::EVENT_2, 32, &[2, 2, 9, 3, 2, 2, 2, 2, 2, 2, 4]),
        (bf::DART_INFO, 16, &[3, 3, 3, 7]),
        (bf::POWER_OUTPUTS, 8, &[1, 1, 1, 5]),
        (bf::HURT, 8, &[4, 4]),
        (bf::RFID, 32, &[1; 32]),
        (bf::RFID_2, 16, &[1, 1, 1, 1, 1, 1, 1, 1, 1, 7]),
        (bf::RADAR_MARK, 16, &[1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 4]),
        (bf::SENTRY_INFO, 32, &[11, 4, 4, 1, 1, 10, 1]),
        (bf::SENTRY_INFO_2, 16, &[1, 11, 2, 1, 1]),
        (bf::SENTRY_INFO_3, 64, &[8; 8]),
        (bf::RADAR_INFO, 8, &[2, 1, 2, 1, 2]),
        (bf::RADAR_INFO_2, 8, &[1, 3, 4]),
        (bf::FIGURE_1, 32, &[3, 3, 4, 4, 9, 9]),
        (bf::FIGURE_2, 32, &[10, 11, 11]),
        (bf::FIGURE_3, 32, &[10, 11, 11]),
        (bf::SENTRY_COMMAND, 32, &[1, 1, 11, 4, 4, 3, 1, 7]),
        (bf::WIRELESS_TEAM, 32, &[1, 3, 3, 3, 3, 1, 2, 2, 3, 3, 8]),
        (
            bf::WIRELESS_TEAM_2,
            32,
            &[
                1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2, 2, 2, 2, 2,
            ],
        ),
    ];
    for (fields, word_bits, widths) in tables {
        let actual: Vec<_> = fields.iter().map(|f| f.width).collect();
        assert_eq!(actual, *widths, "{}", fields[0].name);
        let mut next = 0;
        for field in *fields {
            assert_eq!(usize::from(field.offset), next, "{}", field.name);
            next += usize::from(field.width);
        }
        assert_eq!(next, *word_bits, "{}", fields[0].name);
    }
    // Anchor individual offsets that the running sum alone would not name.
    for (table, name, offset) in [
        (bf::EVENT, "outpost_r_territory", 28),
        (bf::EVENT_2, "last_dart_hit_target", 13),
        (bf::RFID, "own_tunnel_outer_near", 30),
        (bf::RADAR_MARK, "own_7", 11),
        (bf::SENTRY_INFO, "paid_respawn_cost_gold", 21),
        (bf::SENTRY_COMMAND, "activate_rune", 24),
        (bf::RADAR_INFO, "can_change_key", 5),
        (bf::WIRELESS_TEAM_2, "base_b_territory", 28),
    ] {
        assert_eq!(bf::find(table, name).unwrap().offset, offset, "{name}");
    }
    let posture = bf::find(bf::SENTRY_COMMAND, "posture").unwrap();
    let word = posture.write(u64::from(u32::MAX), 6).unwrap();
    assert_eq!(posture.read(word), 6);
    assert_eq!(word | 7 << 21, u64::from(u32::MAX));
    assert!(posture.write(0, 8).is_err());
}

#[test]
fn client_topics_match_the_tags_types_and_rates_of_the_manual() {
    assert_eq!(client::CATALOG.len(), CLIENT.len());
    for (index, (descriptor, &(topic, rate, types))) in
        client::CATALOG.iter().zip(CLIENT).enumerate()
    {
        assert_eq!(descriptor.topic, topic);
        assert_eq!(descriptor.source, format!("2.2.{}", index + 1));
        assert_eq!(descriptor.rate, rate, "{topic}");
        let expected: Vec<_> = types
            .split(' ')
            .zip(1..)
            .map(|(ty, tag)| match ty.strip_prefix('*') {
                Some(ty) => (tag, format!("repeated {ty}")),
                None => (tag, format!("optional {ty}")),
            })
            .collect();
        let actual: Vec<_> = descriptor
            .fields
            .iter()
            .map(|f| (f.tag, f.proto_type.to_owned()))
            .collect();
        assert_eq!(actual, expected, "{topic}");
        let names: BTreeSet<_> = descriptor.fields.iter().map(|f| f.name).collect();
        assert_eq!(names.len(), descriptor.fields.len());
    }
    for removed in [
        "HeroDeployModeEventCommand",
        "DeployModeStatusSync",
        "AirSupportCommand",
        "AirSupportStatusSync",
    ] {
        assert!(client::CATALOG.iter().all(|d| d.topic != removed));
    }
}

#[test]
fn templates_are_valid_and_roundtrip_through_json() {
    let mock = MockData::default();
    mock.validate().unwrap();
    assert_eq!(mock.serial.len(), 32);
    assert_eq!(mock.client.len(), 32);
    assert_eq!(mock.interaction.len(), 9);
    let json = serde_json::to_vec(&mock).unwrap();
    assert_eq!(serde_json::from_slice::<MockData>(&json).unwrap(), mock);
}

#[test]
fn absent_zero_and_unknown_codes_remain_distinct_without_claiming_wire_layout() {
    let none = client::Message::GameStatus(client::GameStatus::default());
    let zero = client::Message::GameStatus(client::GameStatus {
        current_stage: Some(0),
        ..Default::default()
    });
    assert_ne!(none, zero);
    let unknown = client::Message::SentryCtrlResult(client::SentryCtrlResult {
        command_id: Some(65535),
        result_code: Some(999),
    });
    unknown.validate().unwrap();
    let bytes = serde_json::to_vec(&unknown).unwrap();
    assert_eq!(
        serde_json::from_slice::<client::Message>(&bytes).unwrap(),
        unknown
    );
    let word = 0xfedc_ba98_7654_3210;
    let changed = serial::with_bits(word, 20, 3, 5).unwrap();
    assert_eq!(serial::bits(changed, 20, 3).unwrap(), 5);
    assert_eq!(changed & !(7 << 20), word & !(7 << 20));
    assert_eq!(serial::with_bits(word, 0, 64, u64::MAX).unwrap(), u64::MAX);
    assert!(serial::with_bits(word, 63, 2, 0).is_err());
    assert!(serial::with_bits(word, 0, 3, 8).is_err());
    assert!(serial::bits(word, 0, 0).is_err());
}

#[test]
fn reject_malformed_lengths_nonfinite_data_and_unencodable_figures() {
    let mut path = serial::MapPath::default();
    path.delta_y_dm.pop();
    assert!(serial::Message::MapPath(path).validate().is_err());
    let mut data = serial::RobotCustomData2::default();
    data.data.push(0);
    assert!(serial::Message::RobotCustomData2(data).validate().is_err());
    let data = serial::RobotCustomData { data: vec![0; 30] };
    assert!(serial::Message::RobotCustomData(data).validate().is_err());
    let positions = serial::GroundRobotPositions {
        infantry_4_m: [0., f32::INFINITY],
        ..Default::default()
    };
    assert!(
        serial::Message::GroundRobotPositions(positions)
            .validate()
            .is_err()
    );
    let figure = serial::Figure {
        start_x: 2048,
        ..Default::default()
    };
    assert!(serial::InteractionData::Figure(figure).validate().is_err());
    for (content_id, len) in [(0x0120, 4), (0x0200, 113)] {
        assert!(
            serial::InteractionData::RobotData {
                content_id,
                data: vec![0; len]
            }
            .validate()
            .is_err()
        );
    }
    let invalid = [
        client::Message::CustomControl(client::CustomControl {
            data: Some(vec![0; 61]),
        }),
        client::Message::CustomByteBlock(client::CustomByteBlock {
            data: Some(vec![0; 301]),
        }),
        client::Message::GlobalUnitStatus(client::GlobalUnitStatus {
            robot_health: vec![0; 10],
            ..Default::default()
        }),
        client::Message::RadarInfoToClient(client::RadarInfoToClient {
            radar_info: vec![Default::default(); 12],
        }),
        client::Message::MapClickCmd(client::MapClickCmd {
            robot_id: Some(vec![1; 8]),
            ..Default::default()
        }),
        client::Message::RobotPosition(client::RobotPosition {
            x: Some(f32::NAN),
            ..Default::default()
        }),
        client::Message::RobotPathPlanInfo(client::RobotPathPlanInfo {
            offset_x: vec![128; 49],
            offset_y: vec![0; 49],
            ..Default::default()
        }),
        client::Message::GlobalSpecialMechanism(client::GlobalSpecialMechanism {
            mechanism_id: vec![1],
            mechanism_time_sec: vec![],
        }),
    ];
    for message in invalid {
        assert!(message.validate().is_err(), "{message:?}");
    }
}

#[test]
fn own_projection_follows_native_state_and_requires_explicit_identity_and_frame() {
    use rm_sim_world::{RefereeCommand, Team};
    let (mut simulation, ids) = crate::workload::simulation(2);
    let red = ids[0];
    let blue = ids[1];
    let before = simulation.snapshot();
    let own = projection::own_robot(&before, false, red, 3, None).unwrap();
    assert!(own.position.is_none());
    assert_eq!(own.robot_static.robot_type, None);
    assert_eq!(own.robot_static.max_chassis_energy, None);
    assert_eq!(own.robot_static.max_buffer_energy, Some(60));
    assert_eq!(own.robot_static.performance_system_shooter, Some(1));
    assert_eq!(own.robot_static.performance_system_chassis, Some(1));
    assert_eq!(own.robot_dynamic.total_projectiles_fired, None);
    assert_eq!(own.robot_dynamic.can_remote_heal, Some(false));
    assert_eq!(own.modules.uwb, Some(1));
    assert_eq!(own.modules.modular_42mm, None);
    assert!(own.sentry.is_none());
    assert_eq!(own.game.game_result, Some(255));
    // Wrong team, wrong role, reserved 2 and out of range.
    for id in [103, 7, 1, 2, 6, 203] {
        assert!(projection::own_robot(&before, false, red, id, None).is_err());
    }
    assert!(projection::own_robot(&before, false, blue, 103, None).is_ok());
    let frame = projection::PositionFrame {
        arena_origin_protocol_m: [10., 20., 0.],
        arena_yaw_protocol_rad: std::f64::consts::FRAC_PI_2,
    };
    assert_eq!(frame.position([1., 2., 3.]).unwrap(), [8., 21., 3.]);
    assert!(frame.position([f64::MAX, 0., 0.]).is_err());
    let data = projection::own_robot(&before, true, red, 3, Some(frame)).unwrap();
    assert_eq!(data.game.is_paused, Some(true));
    assert!(data.position.unwrap().yaw.is_none());
    simulation
        .apply(&crate::protocol::Command::Referee(
            RefereeCommand::StartMatch,
        ))
        .unwrap();
    simulation.step(640).unwrap();
    simulation
        .apply(&crate::protocol::Command::Referee(
            RefereeCommand::SetRobotHp { robot: red, hp: 0 },
        ))
        .unwrap();
    let snapshot = simulation.snapshot();
    let data = projection::own_robot(&snapshot, false, red, 3, None).unwrap();
    assert_eq!(data.game.current_stage, Some(4));
    assert_eq!(
        data.game.stage_countdown_sec.unwrap() + data.game.stage_elapsed_sec.unwrap(),
        420
    );
    assert_eq!(data.robot_dynamic.current_health, Some(0));
    assert_eq!(data.robot_static.alive_state, Some(2));
    assert_eq!(data.respawn.is_pending_respawn, Some(true));
    assert_eq!(data.respawn.can_free_respawn, Some(false));
    assert!(data.respawn.gold_cost_for_respawn.is_some());
    assert_eq!(data.time_ns, snapshot.time_ns);
    assert_eq!(
        snapshot.chassis.iter().find(|b| b.id == red).unwrap().team,
        Team::Red
    );
}

#[test]
fn projections_translate_each_native_role_territory_and_result() {
    use rm_sim_world::Team;
    use rm_sim_world::gameplay::rmuc_2027::{Point, match_rules::GroundRole, rune, sentry};
    let (simulation, ids) = crate::workload::simulation(2);
    let mut snapshot = simulation.snapshot();
    let state = snapshot.rmuc_2027.as_mut().unwrap();
    let game = &mut state.game;
    game.start(1);
    game.advance_ns(rm_sim_world::rmuc_2027::match_rules::COUNTDOWN_NS);
    // Blue captures the Red-side Outpost territory for six seconds.
    for _ in 0..6 {
        game.observe(
            ids[1],
            rm_sim_world::gameplay::Team::Red,
            Point::CentralHighland,
            true,
        );
        game.advance_ns(1_000_000_000);
    }
    game.gold = [500, 7];
    game.base_open = [true, false];
    let rune = &mut game.runes[0];
    rune.stage = rune::Stage::Big;
    rune.phase = rune::Phase::Activating;
    rune.rings = vec![9, 10, 7];
    let numbers = |id| Some(if id == ids[0] { 3 } else { 4 });
    let red = projection::team_status(&snapshot, Team::Red, numbers).unwrap();
    let blue = projection::team_status(&snapshot, Team::Blue, numbers).unwrap();
    // Losing full control removes the Base's 100% defense.
    assert_eq!(red.units.base_status, Some(2));
    assert_eq!(red.units.outpost_r_status, Some(3));
    assert_eq!(red.units.outpost_b_status, Some(4));
    assert_eq!(blue.units.enemy_base_status, Some(2));
    assert_eq!(blue.units.base_status, Some(0));
    assert_eq!(blue.units.outpost_r_status, Some(2));
    assert_eq!(blue.units.outpost_b_status, Some(1));
    assert_eq!(red.units.base_shield, Some(1));
    assert_eq!(red.units.robot_health, [0, 200, 0, 0, 0, 0, 200, 0]);
    assert_eq!(blue.units.robot_health, [0, 0, 200, 0, 0, 200, 0, 0]);
    assert_eq!(red.units.total_cp_enemy, blue.units.total_cp_ally);
    assert_eq!(red.logistics.remaining_economy, Some(500));
    assert_eq!(red.rune.rune_status, Some(2));
    assert_eq!(red.rune.activated_arms, Some(3));
    assert_eq!(red.rune.average_rings, Some(26. / 3.));
    assert_eq!(blue.rune.rune_status, Some(1));
    for message in red.into_messages() {
        message.validate().unwrap();
    }

    // Heavy is 1 in 2027; 2 is reserved. Remote HP needs gold and quiet.
    let game = &mut snapshot.rmuc_2027.as_mut().unwrap().game;
    game.robots[0].role = GroundRole::Heavy;
    assert!(projection::own_robot(&snapshot, false, ids[0], 2, None).is_err());
    let heavy = projection::own_robot(&snapshot, false, ids[0], 1, None).unwrap();
    assert_eq!(heavy.modules.modular_42mm, Some(0));
    assert_eq!(heavy.modules.small_shooter, None);
    assert_eq!(heavy.robot_dynamic.experience_for_upgrade, None);
    assert_eq!(heavy.robot_dynamic.can_remote_heal, Some(true));
    assert_eq!(heavy.performance, None);

    let game = &mut snapshot.rmuc_2027.as_mut().unwrap().game;
    game.robots[1].role = GroundRole::Sentry;
    game.robots[1].combat.sentry.posture = sentry::Posture::Defense;
    game.gold = [0; 2];
    game.finish();
    let sentry = projection::own_robot(&snapshot, false, ids[1], 107, None).unwrap();
    assert_eq!(sentry.sentry.unwrap().posture_id, Some(2));
    assert_eq!(sentry.performance.unwrap().sentry_control, Some(0));
    assert_eq!(sentry.robot_dynamic.can_remote_heal, Some(false));
    assert_eq!(sentry.game.current_stage, Some(5));
    // Equal damage and control compare next by robot HP, or draw.
    let result = &snapshot
        .rmuc_2027
        .as_ref()
        .unwrap()
        .game
        .result
        .clone()
        .unwrap();
    assert_eq!(
        sentry.game.game_result.unwrap() == 0,
        result.winner.is_none()
    );
    assert_eq!(
        sentry.game.end_reason.unwrap() == 5,
        result.winner.is_none()
    );
}
