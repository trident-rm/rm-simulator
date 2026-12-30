// SPDX-License-Identifier: MIT OR Apache-2.0
// Copyright (c) 2026 hxyulin <hxyulin@proton.me>
//! Opt-in referee link: an embedded MQTT broker that serves the official
//! RoboMaster custom-client protocol for the robot this app pilots, so a real
//! custom client can be tested against the simulation.
//!
//! Messages follow the 2027 University Series Communication Protocol V1.0.0
//! (2026-10-29) §2. The server's `referee_protocol::projection` maps native 2027
//! state to them; this module only adds the wire encoding and the schedule.
//!
//! Enabled by the `referee-link` Cargo feature and `--referee-link`. A custom
//! client connects to the broker as it would to the referee system and
//! receives the state topics below, built from the session's newest host
//! snapshot at the protocol's rates. Payloads are raw Protobuf, one topic per
//! message name. Fields the simulation does not model, or whose meaning the
//! document leaves open, are left absent, never sent as zero.
//!
//! | Topic | Rate | Source |
//! |---|---|---|
//! | `GameStatus` | 5 Hz | native phase, single-round clock and result |
//! | `GlobalUnitStatus` | 1 Hz | Base/Outpost HP and territories; robot HP by number |
//! | `RobotStaticStatus` | 1 Hz | own robot id, performance types, level and limits |
//! | `RobotDynamicStatus` | 10 Hz | own robot HP, heat, allowance, buffer, experience, remote purchases |
//! | `RobotPosition` | 1 Hz | own chassis position |
//! | `RadarInfoToClient` | 1 Hz | every numbered robot's position and special mark |
//!
//! Radar positions are sent for every robot at 1 Hz, which is more than a
//! real client receives; this is a test harness.
//!
//! The link subscribes to `KeyboardMouseControl` and plays it as local
//! keyboard and mouse input, so the client drives the piloted robot through
//! the ordinary controls.
use std::net::SocketAddr;
use std::time::{Duration, Instant};

use bevy::input::mouse::AccumulatedMouseMotion;
use bevy::prelude::*;
use rm_sim_server::protocol::PlayerInfo;
use rm_sim_server::referee_protocol::{
    client,
    projection::{self, PositionFrame},
};
use rm_sim_world::referee::game_team;
use rm_sim_world::{FieldSnapshot, Team};

use crate::loading::Screen;
use crate::session::Session;

/// Robot numbers in `RadarInfoToClient.radar_info`, per side (§2.2.19).
const RADAR_NUMBERS: [u8; 4] = [1, 3, 4, 7];

/// Protobuf messages of the custom-client protocol, with the field numbers of
/// the 2027 V1.0.0 document. Only the fields the link sends or reads are defined.
pub mod wire {
    use rm_sim_server::referee_protocol::client;

    /// Copy the fields a message sends from the transport-independent message.
    macro_rules! from_client {
        ($name:ident { $($field:ident),* $(,)? }) => {
            impl From<client::$name> for $name {
                fn from(message: client::$name) -> Self {
                    Self { $($field: message.$field),* }
                }
            }
        };
    }

    /// Match round, stage, clock and result, §2.2.3.
    #[derive(Clone, PartialEq, prost::Message)]
    pub struct GameStatus {
        /// One-based current round.
        #[prost(uint32, optional, tag = "1")]
        pub current_round: Option<u32>,
        /// 0 not started, 1 preparation, 2 self-check, 3 countdown, 4 in match, 5 settling.
        #[prost(uint32, optional, tag = "5")]
        pub current_stage: Option<u32>,
        /// Seconds left in the current stage.
        #[prost(int32, optional, tag = "6")]
        pub stage_countdown_sec: Option<i32>,
        /// Seconds elapsed in the current stage.
        #[prost(int32, optional, tag = "7")]
        pub stage_elapsed_sec: Option<i32>,
        /// Whether the match is paused.
        #[prost(bool, optional, tag = "8")]
        pub is_paused: Option<bool>,
        /// 0 draw, 1 red, 2 blue; 255 unless settling.
        #[prost(uint32, optional, tag = "9")]
        pub game_result: Option<u32>,
        /// Deciding comparison, 1-5; 255 unless settling.
        #[prost(uint32, optional, tag = "10")]
        pub end_reason: Option<u32>,
    }
    from_client!(GameStatus {
        current_round,
        current_stage,
        stage_countdown_sec,
        stage_elapsed_sec,
        is_paused,
        game_result,
        end_reason
    });

    /// Bases, Outposts, robot HP, damage and control of both sides, §2.2.4.
    #[derive(Clone, PartialEq, prost::Message)]
    pub struct GlobalUnitStatus {
        /// Own Base HP.
        #[prost(uint32, optional, tag = "1")]
        pub base_health: Option<u32>,
        /// 0 has 100% defense, 1 has not and is closed, 2 has not and is open.
        #[prost(uint32, optional, tag = "2")]
        pub base_status: Option<u32>,
        /// Own Base territory: 1 own, 2 opponent temporary.
        #[prost(uint32, optional, tag = "3")]
        pub base_shield: Option<u32>,
        /// Red-side Outpost HP.
        #[prost(uint32, optional, tag = "4")]
        pub outpost_r_health: Option<u32>,
        /// 1 own full, 2 own temporary, 3 opponent temporary, 4 opponent full.
        #[prost(uint32, optional, tag = "5")]
        pub outpost_r_status: Option<u32>,
        /// Opponent Base HP.
        #[prost(uint32, optional, tag = "6")]
        pub enemy_base_health: Option<u32>,
        /// Opponent Base, coded as `base_status`.
        #[prost(uint32, optional, tag = "7")]
        pub enemy_base_status: Option<u32>,
        /// Opponent Base territory: 1 opponent, 2 own temporary.
        #[prost(uint32, optional, tag = "8")]
        pub enemy_base_shield: Option<u32>,
        /// Blue-side Outpost HP.
        #[prost(uint32, optional, tag = "9")]
        pub outpost_b_health: Option<u32>,
        /// Coded as `outpost_r_status`.
        #[prost(uint32, optional, tag = "10")]
        pub outpost_b_status: Option<u32>,
        /// HP of own robots 1, 3, 4, 7, then the opponent's.
        #[prost(uint32, repeated, tag = "11")]
        pub robot_health: Vec<u32>,
        /// Own total damage dealt.
        #[prost(uint32, optional, tag = "13")]
        pub total_damage_ally: Option<u32>,
        /// Opponent total damage dealt.
        #[prost(uint32, optional, tag = "14")]
        pub total_damage_enemy: Option<u32>,
        /// Own accumulated control points.
        #[prost(uint32, optional, tag = "15")]
        pub total_cp_ally: Option<u32>,
        /// Opponent accumulated control points.
        #[prost(uint32, optional, tag = "16")]
        pub total_cp_enemy: Option<u32>,
    }
    from_client!(GlobalUnitStatus {
        base_health,
        base_status,
        base_shield,
        outpost_r_health,
        outpost_r_status,
        enemy_base_health,
        enemy_base_status,
        enemy_base_shield,
        outpost_b_health,
        outpost_b_status,
        robot_health,
        total_damage_ally,
        total_damage_enemy,
        total_cp_ally,
        total_cp_enemy
    });

    /// The connected robot's identity and limits, §2.2.10.
    #[derive(Clone, PartialEq, prost::Message)]
    pub struct RobotStaticStatus {
        /// 0 not connected, 1 connected.
        #[prost(uint32, optional, tag = "1")]
        pub connection_state: Option<u32>,
        /// 0 fielded, 1 not fielded.
        #[prost(uint32, optional, tag = "2")]
        pub field_state: Option<u32>,
        /// 0 unknown, 1 alive, 2 defeated.
        #[prost(uint32, optional, tag = "3")]
        pub alive_state: Option<u32>,
        /// Referee robot id, Appendix II.
        #[prost(uint32, optional, tag = "4")]
        pub robot_id: Option<u32>,
        /// 1 cooling first, 2 burst first.
        #[prost(uint32, optional, tag = "6")]
        pub performance_system_shooter: Option<u32>,
        /// 1 HP first, 2 power first.
        #[prost(uint32, optional, tag = "7")]
        pub performance_system_chassis: Option<u32>,
        /// Current level.
        #[prost(uint32, optional, tag = "8")]
        pub level: Option<u32>,
        /// Maximum HP.
        #[prost(uint32, optional, tag = "9")]
        pub max_health: Option<u32>,
        /// Barrel heat limit.
        #[prost(uint32, optional, tag = "10")]
        pub max_heat: Option<u32>,
        /// Barrel heat cooling per second.
        #[prost(float, optional, tag = "11")]
        pub heat_cooldown_rate: Option<f32>,
        /// Chassis power limit, watts.
        #[prost(uint32, optional, tag = "12")]
        pub max_power: Option<u32>,
        /// Maximum buffer energy, joules.
        #[prost(uint32, optional, tag = "13")]
        pub max_buffer_energy: Option<u32>,
    }
    from_client!(RobotStaticStatus {
        connection_state,
        field_state,
        alive_state,
        robot_id,
        performance_system_shooter,
        performance_system_chassis,
        level,
        max_health,
        max_heat,
        heat_cooldown_rate,
        max_power,
        max_buffer_energy
    });

    /// The connected robot's live state, §2.2.11.
    #[derive(Clone, PartialEq, prost::Message)]
    pub struct RobotDynamicStatus {
        /// Current HP.
        #[prost(uint32, optional, tag = "1")]
        pub current_health: Option<u32>,
        /// Current barrel heat.
        #[prost(float, optional, tag = "2")]
        pub current_heat: Option<f32>,
        /// Current buffer energy, joules.
        #[prost(uint32, optional, tag = "5")]
        pub current_buffer_energy: Option<u32>,
        /// Current experience.
        #[prost(uint32, optional, tag = "6")]
        pub current_experience: Option<u32>,
        /// Experience still needed for the next level.
        #[prost(uint32, optional, tag = "7")]
        pub experience_for_upgrade: Option<u32>,
        /// Remaining projectile allowance.
        #[prost(uint32, optional, tag = "9")]
        pub remaining_ammo: Option<u32>,
        /// Whether the robot is out of combat.
        #[prost(bool, optional, tag = "10")]
        pub is_out_of_combat: Option<bool>,
        /// Whether remote HP can be bought.
        #[prost(bool, optional, tag = "12")]
        pub can_remote_heal: Option<bool>,
        /// Whether remote allowance can be bought.
        #[prost(bool, optional, tag = "13")]
        pub can_remote_ammo: Option<bool>,
    }
    from_client!(RobotDynamicStatus {
        current_health,
        current_heat,
        current_buffer_energy,
        current_experience,
        experience_for_upgrade,
        remaining_ammo,
        is_out_of_combat,
        can_remote_heal,
        can_remote_ammo
    });

    /// The connected robot's position, §2.2.13.
    #[derive(Clone, PartialEq, prost::Message)]
    pub struct RobotPosition {
        /// World x, metres.
        #[prost(float, optional, tag = "1")]
        pub x: Option<f32>,
        /// World y, metres.
        #[prost(float, optional, tag = "2")]
        pub y: Option<f32>,
    }
    from_client!(RobotPosition { x, y });

    /// Robot positions, opponent 1, 3, 4, 7 then own, §2.2.19. The document omits
    /// the field's number and type in its declaration; the table gives number 1
    /// and the nested structure.
    #[derive(Clone, PartialEq, prost::Message)]
    pub struct RadarInfoToClient {
        /// One entry per robot number; 0, 0 when unknown.
        #[prost(message, repeated, tag = "1")]
        pub radar_info: Vec<RadarSingleRobotInfo>,
    }

    /// One robot's position, centimetres.
    #[derive(Clone, PartialEq, prost::Message)]
    pub struct RadarSingleRobotInfo {
        /// World x, centimetres.
        #[prost(uint32, optional, tag = "1")]
        pub target_pos_x: Option<u32>,
        /// World y, centimetres.
        #[prost(uint32, optional, tag = "2")]
        pub target_pos_y: Option<u32>,
        /// Special mark: 0 no, 1 yes, 2 yes with an offline localization module.
        #[prost(uint32, optional, tag = "3")]
        pub is_high_light: Option<u32>,
    }

    /// The client's keyboard and mouse, sent at 75 Hz, §2.2.1.
    #[derive(Clone, PartialEq, prost::Message)]
    pub struct KeyboardMouseControl {
        /// Mouse motion since the last message; negative is left.
        #[prost(int32, optional, tag = "1")]
        pub mouse_x: Option<i32>,
        /// Mouse motion since the last message; negative is down.
        #[prost(int32, optional, tag = "2")]
        pub mouse_y: Option<i32>,
        /// Wheel motion; negative is backward.
        #[prost(int32, optional, tag = "3")]
        pub mouse_z: Option<i32>,
        /// Left button held.
        #[prost(bool, optional, tag = "4")]
        pub left_button_down: Option<bool>,
        /// Right button held.
        #[prost(bool, optional, tag = "5")]
        pub right_button_down: Option<bool>,
        /// Held keys, one bit each in the order of `CONTROL_KEYS`.
        #[prost(uint32, optional, tag = "6")]
        pub keyboard_value: Option<u32>,
        /// Middle button held.
        #[prost(bool, optional, tag = "7")]
        pub mid_button_down: Option<bool>,
    }
}

/// What the messages are built from: the session's newest host state.
pub struct View<'a> {
    /// Newest authoritative field.
    pub field: &'a FieldSnapshot,
    /// The side this app plays for.
    pub team: Team,
    /// The chassis this app pilots, if any.
    pub chassis: Option<u32>,
    /// Everyone on the field.
    pub roster: &'a [PlayerInfo],
    /// Whether the host is paused.
    pub paused: bool,
}

/// The Infantry number the roster gives a chassis.
fn infantry_number(roster: &[PlayerInfo], chassis: u32) -> Option<u8> {
    roster
        .iter()
        .find(|player| player.chassis == Some(chassis))
        .and_then(|player| player.robot)
        .map(|robot| robot.number())
}

/// `GameStatus` from the native phase, clock and result.
pub fn game_status(view: &View) -> Option<client::GameStatus> {
    projection::game_status(view.field, view.paused).ok()
}

/// `GlobalUnitStatus` for this app's side.
pub fn global_units(view: &View) -> Option<client::GlobalUnitStatus> {
    projection::team_status(view.field, view.team, |id| infantry_number(view.roster, id))
        .ok()
        .map(|team| team.units)
}

/// Telemetry of the piloted chassis. An Infantry without a roster number has no
/// referee ID, so nothing is sent for it.
pub fn own_robot(view: &View) -> Option<projection::OwnTelemetry> {
    let chassis = view.chassis?;
    let game = &view.field.rmuc_2027.as_ref()?.game;
    let robot = game.robots.iter().find(|robot| robot.id == chassis)?;
    let id = projection::referee_id(robot, infantry_number(view.roster, chassis))?;
    projection::own_robot(
        view.field,
        view.paused,
        chassis,
        id,
        Some(PositionFrame::RMUC_2027),
    )
    .ok()
}

/// `RadarInfoToClient`: opponent then own robots by number.
pub fn radar(view: &View) -> Option<wire::RadarInfoToClient> {
    let game = &view.field.rmuc_2027.as_ref()?.game;
    let entry = |team: Team, number: u8| {
        let id = if team == Team::Blue { 100 } else { 0 } + number;
        let robot = game.robots.iter().find(|robot| {
            projection::referee_id(robot, infantry_number(view.roster, robot.id)) == Some(id)
        })?;
        let chassis = view
            .field
            .chassis
            .iter()
            .find(|chassis| chassis.id == robot.id)?;
        let [x, y, _] = PositionFrame::RMUC_2027
            .position(chassis.pose.translation_m)
            .ok()?;
        let centimetres = |metres: f32| (metres * 100.0).round().max(0.0) as u32;
        let marked = game.radar.marks[game_team(view.team).index()]
            .get(&robot.id)
            .is_some_and(|mark| mark.localized(team == view.team));
        Some(wire::RadarSingleRobotInfo {
            target_pos_x: Some(centimetres(x)),
            target_pos_y: Some(centimetres(y)),
            is_high_light: Some(match (marked, robot.combat.localization_module_online) {
                (false, _) => 0,
                (true, true) => 1,
                (true, false) => 2,
            }),
        })
    };
    let radar_info = [view.team.other(), view.team]
        .into_iter()
        .flat_map(|team| RADAR_NUMBERS.map(|number| entry(team, number)))
        .map(|entry| {
            entry.unwrap_or(wire::RadarSingleRobotInfo {
                target_pos_x: Some(0),
                target_pos_y: Some(0),
                is_high_light: None,
            })
        })
        .collect();
    Some(wire::RadarInfoToClient { radar_info })
}

/// Keys of `KeyboardMouseControl.keyboard_value`, bit 0 first.
const CONTROL_KEYS: [KeyCode; 16] = [
    KeyCode::KeyW,
    KeyCode::KeyS,
    KeyCode::KeyA,
    KeyCode::KeyD,
    KeyCode::ShiftLeft,
    KeyCode::ControlLeft,
    KeyCode::KeyQ,
    KeyCode::KeyE,
    KeyCode::KeyR,
    KeyCode::KeyF,
    KeyCode::KeyG,
    KeyCode::KeyZ,
    KeyCode::KeyX,
    KeyCode::KeyC,
    KeyCode::KeyV,
    KeyCode::KeyB,
];
/// Mouse buttons in the order of `Held::buttons` bits.
const CONTROL_BUTTONS: [MouseButton; 3] =
    [MouseButton::Left, MouseButton::Right, MouseButton::Middle];
/// The client stops controlling when no message arrives for this long,
/// 15 periods of its 75 Hz stream.
const CONTROL_TIMEOUT: Duration = Duration::from_millis(200);

/// Keys and buttons one `KeyboardMouseControl` holds, as bit sets.
#[derive(Clone, Copy, Default, PartialEq, Eq, Debug)]
struct Held {
    keys: u32,
    buttons: u8,
}

impl Held {
    fn of(control: &wire::KeyboardMouseControl) -> Self {
        let button = |down: Option<bool>, bit: u8| u8::from(down.unwrap_or(false)) << bit;
        Self {
            keys: control.keyboard_value.unwrap_or(0) & 0xffff,
            buttons: button(control.left_button_down, 0)
                | button(control.right_button_down, 1)
                | button(control.mid_button_down, 2),
        }
    }
    fn keys(self) -> impl Iterator<Item = KeyCode> {
        (0..CONTROL_KEYS.len())
            .filter(move |bit| self.keys & 1 << bit != 0)
            .map(|bit| CONTROL_KEYS[bit])
    }
    fn buttons(self) -> impl Iterator<Item = MouseButton> {
        (0..CONTROL_BUTTONS.len())
            .filter(move |bit| self.buttons & 1 << bit != 0)
            .map(|bit| CONTROL_BUTTONS[bit])
    }
}

/// Mouse motion in window pixels, y down: the protocol's y is up.
fn mouse_motion(control: &wire::KeyboardMouseControl) -> Vec2 {
    Vec2::new(
        control.mouse_x.unwrap_or(0) as f32,
        -(control.mouse_y.unwrap_or(0) as f32),
    )
}

/// The running broker's local link, the publication schedule and the
/// client's control input.
#[derive(Resource)]
pub struct RefereeLink {
    tx: rumqttd::local::LinkTx,
    rx: rumqttd::local::LinkRx,
    fast: Schedule,
    status: Schedule,
    slow: Schedule,
    /// What the client holds and when it last sent it, while it controls.
    control: Option<(Held, Instant)>,
    /// `KeyboardMouseControl` messages received since start.
    controls_received: u64,
}

impl RefereeLink {
    /// Status for the app console's `state` reply.
    pub fn status(&self) -> serde_json::Value {
        let held = self.control.map(|(held, _)| held);
        serde_json::json!({
            "controlling": held.is_some(),
            "controls_received": self.controls_received,
            "keys": held.map(|held| held.keys().map(|key| format!("{key:?}")).collect::<Vec<_>>()),
            "buttons": held.map(|held| held.buttons().map(|button| format!("{button:?}")).collect::<Vec<_>>()),
        })
    }
}

/// A fixed publication rate that skips missed periods instead of bursting.
struct Schedule {
    period: Duration,
    next: Instant,
}

impl Schedule {
    fn hz(rate: u32) -> Self {
        Self {
            period: Duration::from_secs(1) / rate,
            next: Instant::now(),
        }
    }
    fn due(&mut self, now: Instant) -> bool {
        if now < self.next {
            return false;
        }
        self.next = now + self.period;
        true
    }
}

/// Starts the broker on `address` on its own thread.
pub fn start(address: SocketAddr) -> anyhow::Result<RefereeLink> {
    // The broker binds on its own thread and only logs a failure there, so
    // check the address here to fail at launch instead.
    drop(std::net::TcpListener::bind(address)?);

    let connections = rumqttd::ConnectionSettings {
        connection_timeout_ms: 5_000,
        max_payload_size: 64 * 1024,
        max_inflight_count: 100,
        auth: None,
        external_auth: None,
        dynamic_filters: true,
    };
    let server = rumqttd::ServerSettings {
        name: "referee-link".into(),
        listen: address,
        tls: None,
        next_connection_delay_ms: 1,
        connections,
    };
    let config = rumqttd::Config {
        router: rumqttd::RouterConfig {
            max_connections: 16,
            max_outgoing_packet_count: 200,
            max_segment_size: 1024 * 1024,
            max_segment_count: 4,
            custom_segment: None,
            initialized_filters: None,
            shared_subscriptions_strategy: Default::default(),
        },
        v4: Some([("referee-link".to_owned(), server)].into()),
        ..Default::default()
    };
    let mut broker = rumqttd::Broker::new(config);
    let (mut tx, rx) = broker.link("rm-simulator-referee")?;
    tx.subscribe("KeyboardMouseControl")?;
    std::thread::Builder::new()
        .name("referee-link".into())
        .spawn(move || {
            if let Err(error) = broker.start() {
                eprintln!("referee link stopped: {error}");
            }
        })?;
    println!("referee link: MQTT broker on {address}");
    Ok(RefereeLink {
        tx,
        rx,
        fast: Schedule::hz(10),
        status: Schedule::hz(5),
        slow: Schedule::hz(1),
        control: None,
        controls_received: 0,
    })
}

/// Publishes the state topics while a match is loaded, and applies the
/// client's `KeyboardMouseControl` as local input.
pub struct RefereeLinkPlugin;

impl Plugin for RefereeLinkPlugin {
    fn build(&self, app: &mut App) {
        // Input capture shares the console's automation flag, which keeps an
        // unfocused window from blocking gameplay input.
        app.init_resource::<crate::console::ConsoleInputs>()
            .add_systems(
                PreUpdate,
                control
                    .after(bevy::input::InputSystems)
                    .before(bevy::picking::PickingSystems::ProcessInput),
            )
            .add_systems(Update, publish.run_if(in_state(Screen::InMatch)));
    }
}

/// Applies the client's newest `KeyboardMouseControl` as held keys and
/// buttons, the way the console injects input, so every action goes through
/// the ordinary controls and becomes a protocol command. Mouse motion from
/// every message this frame is summed. While the stream is live the mouse is
/// captured for aiming; when it stops for `CONTROL_TIMEOUT` or the match ends,
/// everything is released.
fn control(world: &mut World) {
    let now = Instant::now();
    let in_match = crate::loading::in_match(world);
    let mut link = world.resource_mut::<RefereeLink>();
    let mut latest = None;
    let mut motion = Vec2::ZERO;
    while let Ok(Some(notification)) = link.rx.recv_deadline(now) {
        use prost::Message as _;
        if let rumqttd::Notification::Forward(forward) = notification
            && let Ok(control) = wire::KeyboardMouseControl::decode(forward.publish.payload)
        {
            link.controls_received += 1;
            motion += mouse_motion(&control);
            latest = Some(Held::of(&control));
        }
    }
    let before = link.control.map(|(held, _)| held);
    link.control = match latest {
        Some(held) => Some((held, now)),
        None => link
            .control
            .filter(|(_, seen)| now.duration_since(*seen) < CONTROL_TIMEOUT),
    }
    .filter(|_| in_match);
    let after = link.control.map(|(held, _)| held);

    let released = before.unwrap_or_default();
    let held = after.unwrap_or_default();
    let mut keys = world.resource_mut::<ButtonInput<KeyCode>>();
    for key in released
        .keys()
        .filter(|key| !held.keys().any(|k| k == *key))
    {
        keys.release(key);
    }
    // Held keys are pressed again every frame, as focus changes may clear them.
    for key in held.keys() {
        keys.press(key);
        if released.keys().any(|k| k == key) {
            keys.clear_just_pressed(key);
        }
    }
    let mut buttons = world.resource_mut::<ButtonInput<MouseButton>>();
    for button in released
        .buttons()
        .filter(|button| !held.buttons().any(|b| b == *button))
    {
        buttons.release(button);
    }
    for button in held.buttons() {
        buttons.press(button);
        if released.buttons().any(|b| b == button) {
            buttons.clear_just_pressed(button);
        }
    }
    if before.is_some() != after.is_some() {
        crate::console::set_capture(world, after.is_some());
    }
    if after.is_some() {
        world.resource_mut::<AccumulatedMouseMotion>().delta += motion;
        // Hold capture while live: a console disconnect releases its own
        // capture, which is the same flag. Open panels still block aiming.
        world
            .resource_mut::<crate::console::ConsoleInputs>()
            .captured = true;
        if let Some(mut player) = world.get_resource_mut::<crate::controls::Player>() {
            player.captured = true;
        }
    }
}

fn publish(mut link: ResMut<RefereeLink>, session: Res<Session>) {
    let view = View {
        field: &session.snapshot,
        team: session.team,
        chassis: session.chassis_id,
        roster: &session.roster,
        paused: session.paused,
    };
    let now = Instant::now();
    let RefereeLink {
        tx,
        fast,
        status,
        slow,
        ..
    } = &mut *link;
    let mut send = |topic: &str, payload: Option<Vec<u8>>| {
        if let Some(payload) = payload
            && let Err(error) = tx.publish(topic.to_owned(), payload)
        {
            warn_once!("referee link cannot publish {topic}: {error:?}");
        }
    };
    let (fast, status, slow) = (fast.due(now), status.due(now), slow.due(now));
    let own = (fast || slow).then(|| own_robot(&view)).flatten();
    if fast {
        send(
            "RobotDynamicStatus",
            own.as_ref()
                .map(|own| encode::<wire::RobotDynamicStatus>(own.robot_dynamic.clone())),
        );
    }
    if status {
        send(
            "GameStatus",
            game_status(&view).map(encode::<wire::GameStatus>),
        );
    }
    if slow {
        send(
            "GlobalUnitStatus",
            global_units(&view).map(encode::<wire::GlobalUnitStatus>),
        );
        if let Some(own) = own {
            send(
                "RobotStaticStatus",
                Some(encode::<wire::RobotStaticStatus>(own.robot_static)),
            );
            send(
                "RobotPosition",
                own.position.map(encode::<wire::RobotPosition>),
            );
        }
        send(
            "RadarInfoToClient",
            radar(&view).map(encode::<wire::RadarInfoToClient>),
        );
    }
}

/// Protobuf bytes of a message, by way of its wire type.
fn encode<W: prost::Message>(message: impl Into<W>) -> Vec<u8> {
    message.into().encode_to_vec()
}

#[cfg(test)]
mod tests {
    use super::*;
    use rm_sim_server::protocol::{Robot, Role};
    use rm_sim_server::workload;

    fn pilot(chassis: u32, team: Team, robot: Robot) -> PlayerInfo {
        PlayerInfo {
            client_id: chassis,
            name: format!("pilot {chassis}"),
            team: Some(team),
            role: Role::Pilot,
            chassis: Some(chassis),
            robot: Some(robot),
        }
    }

    /// A red and a blue chassis on the no-CAD measurement field, with the
    /// roster naming them red Infantry 3 and blue Infantry 4.
    fn fixture() -> (FieldSnapshot, Vec<PlayerInfo>, [u32; 2]) {
        let (simulation, chassis) = workload::simulation(2);
        let roster = vec![
            pilot(chassis[0], Team::Red, Robot::Infantry3),
            pilot(chassis[1], Team::Blue, Robot::Infantry4),
        ];
        (simulation.state().field, roster, [chassis[0], chassis[1]])
    }

    #[test]
    fn own_robot_messages_use_the_roster_number() {
        let (field, roster, [red, _]) = fixture();
        let mut view = View {
            field: &field,
            team: Team::Red,
            chassis: Some(red),
            roster: &roster,
            paused: false,
        };
        let own = own_robot(&view).expect("the red pilot has a robot record");
        assert_eq!(own.robot_static.robot_id, Some(3));
        assert!(own.robot_static.max_health.is_some_and(|hp| hp > 0));
        assert_eq!(
            own.robot_dynamic.current_health,
            own.robot_static.max_health
        );
        // Origin at Red's corner, x towards Blue.
        let [x, y, _] = field
            .chassis
            .iter()
            .find(|chassis| chassis.id == red)
            .unwrap()
            .pose
            .translation_m;
        let position = own.position.unwrap();
        assert!((position.x.unwrap() - (14.0 - x) as f32).abs() < 1e-5);
        assert!((position.y.unwrap() - (7.5 - y) as f32).abs() < 1e-5);
        view.roster = &[];
        assert!(own_robot(&view).is_none());
    }

    #[test]
    fn unit_and_radar_lists_put_each_side_in_its_slot() {
        let (mut field, roster, [red, blue]) = fixture();
        let game = &mut field.rmuc_2027.as_mut().unwrap().game;
        game.radar.marks[1].get_mut(&red).unwrap().progress_tenths = 1000;
        // Own robots are special from 50, opponents from 100.
        game.radar.marks[1].get_mut(&blue).unwrap().progress_tenths = 500;
        let index = game.robots.iter().position(|r| r.id == blue).unwrap();
        game.robots[index].combat.localization_module_online = false;
        let view = View {
            field: &field,
            team: Team::Blue,
            chassis: Some(blue),
            roster: &roster,
            paused: true,
        };
        let units = global_units(&view).expect("the field has a referee");
        // Own (blue) Infantry 4 is the third own slot; red Infantry 3 the
        // second opponent slot.
        let present: Vec<bool> = units.robot_health.iter().map(|hp| *hp > 0).collect();
        assert_eq!(
            present,
            [false, false, true, false, false, true, false, false]
        );

        let radar = radar(&view).expect("the field has a referee");
        let marks: Vec<_> = radar.radar_info.iter().map(|r| r.is_high_light).collect();
        // Red 3 first, then own blue 4.
        assert_eq!(
            marks,
            [None, Some(1), None, None, None, None, Some(2), None]
        );
        assert!(
            radar
                .radar_info
                .iter()
                .all(|r| r.is_high_light.is_some() || r.target_pos_x == Some(0))
        );

        let status = game_status(&view).expect("the field has a referee");
        assert_eq!(status.current_stage, Some(0));
        assert_eq!(status.is_paused, Some(true));
        assert_eq!(status.total_rounds, None);
    }

    /// Top-level field numbers and wire types present in an encoded message.
    fn encoded_tags(mut bytes: &[u8]) -> Vec<(u32, prost::encoding::WireType)> {
        let mut tags = vec![];
        while !bytes.is_empty() {
            let (tag, wire_type) = prost::encoding::decode_key(&mut bytes).unwrap();
            prost::encoding::skip_field(wire_type, tag, &mut bytes, Default::default()).unwrap();
            tags.push((tag, wire_type));
        }
        tags
    }

    #[test]
    fn wire_tags_and_types_match_the_protocol_descriptors() {
        use prost::encoding::WireType::{LengthDelimited, ThirtyTwoBit, Varint};
        fn check(topic: client::Descriptor, bytes: Vec<u8>, expected: &[u32]) {
            let tags = encoded_tags(&bytes);
            assert_eq!(
                tags.iter().map(|t| t.0).collect::<Vec<_>>(),
                expected,
                "{}",
                topic.topic
            );
            for (tag, wire_type) in tags {
                let field = topic.fields.iter().find(|f| f.tag == tag).unwrap();
                let expected = match field.proto_type.split_once(' ').unwrap() {
                    ("repeated", _) => LengthDelimited,
                    (_, "float") => ThirtyTwoBit,
                    _ => Varint,
                };
                assert_eq!(wire_type, expected, "{} {tag}", topic.topic);
            }
        }
        let (field, roster, [red, _]) = fixture();
        let view = View {
            field: &field,
            team: Team::Red,
            chassis: Some(red),
            roster: &roster,
            paused: false,
        };
        let own = own_robot(&view).unwrap();
        let mut status = game_status(&view).unwrap();
        (status.current_round, status.stage_countdown_sec) = (Some(1), Some(2));
        status.stage_elapsed_sec = Some(3);
        check(
            client::GameStatus::DESCRIPTOR,
            encode::<wire::GameStatus>(status),
            &[1, 5, 6, 7, 8, 9, 10],
        );
        check(
            client::GlobalUnitStatus::DESCRIPTOR,
            encode::<wire::GlobalUnitStatus>(global_units(&view).unwrap()),
            &[1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 14, 15, 16],
        );
        check(
            client::RobotStaticStatus::DESCRIPTOR,
            encode::<wire::RobotStaticStatus>(own.robot_static),
            &[1, 2, 3, 4, 6, 7, 8, 9, 10, 11, 12, 13],
        );
        check(
            client::RobotDynamicStatus::DESCRIPTOR,
            encode::<wire::RobotDynamicStatus>(own.robot_dynamic),
            &[1, 2, 5, 6, 7, 9, 10, 12, 13],
        );
        check(
            client::RobotPosition::DESCRIPTOR,
            encode::<wire::RobotPosition>(own.position.unwrap()),
            &[1, 2],
        );
        check(
            client::RadarInfoToClient::DESCRIPTOR,
            encode::<wire::RadarInfoToClient>(radar(&view).unwrap()),
            &[1; 8],
        );
        check(
            client::KeyboardMouseControl::DESCRIPTOR,
            encode::<wire::KeyboardMouseControl>(wire::KeyboardMouseControl {
                mouse_x: Some(1),
                mouse_y: Some(2),
                mouse_z: Some(3),
                left_button_down: Some(true),
                right_button_down: Some(true),
                keyboard_value: Some(4),
                mid_button_down: Some(true),
            }),
            &[1, 2, 3, 4, 5, 6, 7],
        );
    }

    #[test]
    fn control_bits_map_to_keys_buttons_and_window_motion() {
        let control = wire::KeyboardMouseControl {
            // W, Ctrl, R and B, plus bits beyond the sixteen keys.
            keyboard_value: Some(1 | 1 << 5 | 1 << 8 | 1 << 15 | 1 << 20),
            left_button_down: Some(true),
            mid_button_down: Some(true),
            mouse_x: Some(-4),
            mouse_y: Some(3),
            ..Default::default()
        };
        let held = Held::of(&control);
        assert_eq!(
            held.keys().collect::<Vec<_>>(),
            [
                KeyCode::KeyW,
                KeyCode::ControlLeft,
                KeyCode::KeyR,
                KeyCode::KeyB
            ]
        );
        assert_eq!(
            held.buttons().collect::<Vec<_>>(),
            [MouseButton::Left, MouseButton::Middle]
        );
        // Protocol y is up; window y is down.
        assert_eq!(mouse_motion(&control), Vec2::new(-4.0, -3.0));
        assert_eq!(
            Held::of(&wire::KeyboardMouseControl::default()),
            Held::default()
        );
    }
}
