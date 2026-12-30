<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
<!-- Copyright (c) 2026 hxyulin <hxyulin@proton.me> -->
# Referee data and client link

## Transport-independent Rust data

`rm_sim_server::referee_protocol` models the official **2027 University Series
Communication Protocol V1.0.0 (2026-10-29)**. The document covers RMUC and RMUL;
fields marked RMUL-only are included. The 2026 schema is not kept.

The module provides ordinary, documented Rust structs with serde support:

| API | Coverage |
|---|---|
| `serial` | All **32** top-level command IDs from Table 1-5: standard, VTM and Radar wireless links. |
| `serial::bitfields` | Name, offset and width of every documented bit range, for reading and writing the raw words. |
| `serial::InteractionData` | All **9** Table 1-25 subcontent families: layer deletion, 1/2/5/7 figures, character figures, Sentry and Radar decisions, and application IDs 0x0200–0x02ff. |
| `client` | All **32** §2.2 topics/commands, plus the nested Radar record, with source sections and field-number/type descriptors. |
| `Rate` | The documented sending rate of every command and topic. |
| `serial::FrameHeader`, `VideoHeader` | Logical UART header and §2 HEVC fragment header fields. |
| `MockData` | Complete, mutable synthetic templates, with structural validation. |
| `projection` | Native 2027 own-robot, team and match telemetry at one snapshot instant. |

Payloads cover both directions, including controller commands. Constructing one
never executes it. The library adds no UART/MQTT/ROS transport, byte decoder,
CRC implementation, Protobuf codec, emission schedule or simulated packet loss.
**Rust memory layout and serde JSON are not the official wire format.** There is
no `repr(packed)`, transmute or unsafe access. Your adapter owns field-by-field
encoding, endianness, framing, visibility, rates, queues and transport.

Serial bitfields retain raw unsigned words, including reserved bits; `bits` and
`with_bits` read/write bounded bit ranges, and `bitfields` names the documented
ones. `layout()` reports each field's packed byte size. Figures use separate logical fields
with checks against the documented bit widths. Fixed protocol blocks above 32
elements use length-checked vectors; their defaults have the required lengths.
Other fixed arrays remain arrays. Reserved 4-byte values retain raw bits rather
than inventing a physical measurement or losing NaN payloads through JSON.

Custom-client optional scalars use `Option<T>` so **absent** differs from a
reported zero. Repeated fields use vectors; raw numeric enum/status values permit
unknown codes for compatibility and fault tests. Unknown fields in an incoming
Protobuf stream cannot be preserved by these DTOs alone; that belongs to the
caller's codec. Validation checks bounded bytes, paired arrays and finite
measurements, not command authority or every semantic enum restriction. Empty
repeated fields and zero IDs are unconfigured mock templates, not complete
operational messages.

### Configure synthetic data

```rust
use rm_sim_server::referee_protocol::{MockData, client, serial};

let mut mock = MockData::default();
for message in &mut mock.serial {
    if let serial::Message::RobotStatus(status) = message {
        status.robot_id = 3;
        status.current_hp = 200;
        status.maximum_hp = 200;
    }
}
for message in &mut mock.client {
    if let client::Message::RobotDynamicStatus(status) = message {
        status.current_health = Some(200);
    }
}
mock.validate()?;
// Your adapter selects messages, encodes them and sends at its chosen schedule.
# Ok::<(), &'static str>(())
```

Every serial message exposes `descriptor()` with command ID, source table,
payload length and rate. `client::Message::descriptor()` gives
topic, source section, rate and field tags/types. `CATALOG` enumerates each family.
Templates include custom commands and wireless reports; they are deliberately
synthetic and do not assert that every mechanism or sensor is simulated.

### Use native values

```rust
use rm_sim_server::{workload, referee_protocol::projection};

let (simulation, ids) = workload::simulation(1); // No-CAD example only.
let snapshot = simulation.snapshot(); // A live adapter can use HostHandle::state().
let telemetry = projection::own_robot(&snapshot, false, ids[0], 3, None)?;
let time_ns = telemetry.time_ns;
for payload in telemetry.into_messages() {
    let topic = payload.descriptor().topic;
    // Your encoder/transport consumes (time_ns, topic, payload).
}
# Ok::<(), &'static str>(())
```

The projections read one immutable snapshot and never advance time. In a running
game obtain `state = host.state()?` and pass `&state.field` and `state.paused`.
`game_status` and `team_status` provide the match and team topics. Synthetic
templates are never mixed into live reports.

| Topic | Filled from native state | Absent |
|---|---|---|
| `GameStatus` | round 1, stage, clock, pause, winner, end reason | series length, scores |
| `GlobalUnitStatus` | Base/Outpost HP, status and territory, robot HP, damage, control points | `robot_bullets` |
| `GlobalLogisticsStatus` | gold, highest assembled difficulty | accumulated gold, encryption level |
| `RuneStatusSync` | all fields | — |
| `RobotStaticStatus` | connection, fielded, alive, ID, Infantry performance types, level, HP, heat, power and buffer limits | robot type, maximum chassis energy |
| `RobotDynamicStatus` | HP, heat, buffer, experience, allowance, combat state, remote purchases | last projectile speed, projectiles fired, combat countdown |
| `RobotModuleStatus` | Speed Monitor, localization, armor, supercapacitor, main controller, Heavy launcher permission | power manager, RFID, light strip, VTM |
| `RobotRespawnStatus` | pending, free respawn, price, paid respawn | total and current progress |
| `RobotPerformanceSelectionSync` | Infantry performance types, Sentry control mode | — |
| `SentryStatusSync` | all fields | — |
| `RobotPosition` | position, with a caller-supplied frame | yaw, robot ID |

Remote-purchase and paid-respawn answers come from trying the purchase on a copy
of the native rules, so no price is repeated here. Whole experience and buffer
joules round down.

Nothing is projected for these messages:

- `Event`, `PenaltyInfo`, `RobotInjuryStat`: snapshots keep no such history.
- `Buff`: the rules expose combined effects, not one entry per buff with its duration.
- `GlobalSpecialMechanism`, `TechCoreMotionStateSync`: native timers and Core state
  do not match the documented meaning one to one.
- `DartSelectTargetStatusSync`: Darts are not simulated.
- `RobotPathPlanInfo`, `MapClickInfo`: the host keeps these outside the snapshot.
- Serial messages: only the custom-client messages have a live projection.

Supply an official referee ID explicitly, distinct from the simulator chassis
ID. `projection::referee_id` gives the Appendix II number: Heavy 1, Infantry
3/4/5, Sentry 7, with +100 for Blue. ID 2 is reserved. Opponent positions are not
projected, so privileged snapshots cannot leak them.

`PositionFrame::RMUC_2027` is the documented field frame; see
[Coordinates](#coordinates). The resulting position is a **chassis-origin truth
proxy**, not a noisy/calibrated localization measurement. Speed Monitor heading
remains absent because the field's true north is unknown. Simulation time is
separate from the serial synchronization UNIX/NTP field; the adapter must provide
any required absolute clock mapping.

### Source and open points

The source is the official Chinese PDF, *RoboMaster 2027 机甲大师高校系列赛通信协议
V1.0.0* (2026-10-29), SHA-256
`109a5e2a82afd3f253a5ac15aef7bb5e0aa354c6b41e3a6ceca7fed889e619e1`. Table 1-5 and
the detailed tables agree on every payload length.

| Location | Document | Model policy |
|---|---|---|
| §2.2.19 `RadarInfoToClient` | Declared `repeated uint32 RadarSingleRobotInfo;` without a field number; the table gives number 1 and a nested structure | Repeated nested records at field 1 |
| §2.2.4 fields 3 and 8 | Named `base_shield`, described as Base territory control | Keep the name, use the described meaning |
| §2.2.4 field 12 | No order or length for `robot_bullets` | Not projected |
| §2.2.10 field 5 | No robot type codes | Not projected |
| §§2.2.9, 2.2.11 | No unit for respawn progress or the combat countdown | Not projected |
| §2.2.11 field 3 | Named as a rate, described as projectile speed, no unit | Not projected |
| §2.2.13 | No unit or origin for world x/y/z | x and y in metres in the Table 1-21 frame, as in 0x0203; the link omits z |
| Encryption level | 0x020E equates own encryption with the opponent's interference difficulty, Table 1-34 with the own difficulty | Not projected |
| §2.2.14 type 2 | One value for both defense and vulnerability; the sign is not stated | Not projected |
| Table 1-16 | Hit x/y sizes only; the C structure declares them signed | Signed 16-bit |
| Table 1-6 | UNIX time without a unit | Raw value |
| Tables 1-9, 1-24, 1-44 | Upper bits not mentioned | Named `reserved` |

Run `cargo test -p rm-sim-server referee_protocol --locked` to check every ID,
length, byte size, bit range, field number and rate against the document's tables.

## MQTT custom-client link

The referee link lets a RoboMaster custom client run against the simulator
instead of the referee system. The app embeds an MQTT broker and publishes the
custom-client state topics of the 2027 protocol above for the robot it pilots, as
raw Protobuf, one topic per message name. It drives that robot from the client's
`KeyboardMouseControl`, and with `--referee-video` sends the pilot's view as the
client's video stream. A client built for the 2026 protocol reads several fields
wrongly, because field numbers now carry other meanings.

It is opt-in twice: build with the `referee-link` feature (`just run-referee`
does), then pass `--referee-link`.

~~~sh
just run-referee --play --robot infantry-3 --referee-link --referee-video
# The custom client connects as it would to the referee system:
./build/rm-client --broker tcp://127.0.0.1:3333 --client-id 3
~~~

`--referee-link` listens on `127.0.0.1:3333`. Pass an address, for example
`--referee-link 0.0.0.0:3333`, to accept a client on another machine; the
broker has no authentication. `--client-id` on the client must be this robot's
referee ID so it shows the right side: Heavy 1, Infantry 3–5, Sentry 7, with +100
for Blue.

## Topics

| Topic | Rate | Content |
|---|---|---|
| `GameStatus` | 5 Hz | Stage, stage clock, round, pause, and the result while settling |
| `GlobalUnitStatus` | 1 Hz | Base and Outpost HP, status and territory; HP of robots 1, 3, 4, 7 of both sides; damage; control points |
| `RobotStaticStatus` | 1 Hz | Referee ID, performance types, level, maximum HP, heat limit and cooling, chassis power, buffer |
| `RobotDynamicStatus` | 10 Hz | HP, heat, allowance, buffer energy, experience, out of combat, remote purchases |
| `RobotPosition` | 1 Hz | Own chassis x and y |
| `RadarInfoToClient` | 1 Hz | Position and special mark of robots 1, 3, 4, 7, opponent first |

Fields the simulation does not model, or the document leaves open, stay absent
rather than zero; the tables above list them. The document sends
`RadarInfoToClient` when the Radar triggers it. The link sends true positions of
every robot at 1 Hz instead, which is more than a real client receives.

Infantry numbers come from the roster. A pilot without one has no referee ID, and
the link then sends no own-robot topics. Robot numbers with no robot on the field
report 0 HP and radar position 0, 0.

## Control

The link subscribes to `KeyboardMouseControl` and plays each message as local
input, the way the [app console](console.md) injects keys: the sixteen protocol
keys (W, S, A, D, Shift, Ctrl, Q, E, R, F, G, Z, X, C, V, B) are held as the
same keyboard keys, the three buttons as the mouse buttons, and mouse motion
aims (protocol y is up). The app's own bindings then apply, so W drives, Ctrl
is fast, R toggles spin and the left button fires unless they were rebound in
the settings. The wheel is ignored.

While messages arrive the link holds mouse capture, so the app aims and fires
even when its window is not focused; an open panel still blocks input. When no
message arrives for 200 ms, or the match ends, every held key and button is
released and capture ends. A client in menu mode sends neutral input, which
keeps capture but moves nothing.

The console's `state` reply shows the link under `referee_link`:
`controlling`, `controls_received` and the held `keys` and `buttons`.

## Video

`--referee-video` sends the pilot's view to `127.0.0.1:3334`, the custom
client's video port, or to the address given. A second camera follows the
gameplay camera without the HUD, including third person if selected, and
renders 1280 x 720 at 30 frames per second while a match runs. Frames are read
back from the GPU and encoded by an `ffmpeg` child process with libx265
(ultrafast, zero latency, 3 Mbit/s, a keyframe every second); `ffmpeg` must be
on `PATH`. The rendering costs a second view of the scene.

Each access unit is one UDP frame: an 8-byte big-endian
header (frame number, fragment index, access unit size) and at most 1400
payload bytes per packet. This differs from the 2027 document, which specifies
1920 x 1080 at 60 frames per second and limits the whole packet, header included,
to 1400 bytes; a client with a 1400-byte buffer would truncate the largest
packets. Access units are split at the encoder's delimiters,
so a frame leaves once the next one is encoded, adding one frame of latency.
Frames are dropped, not queued, while the encoder is behind.

## Coordinates

The note to Table 1-21 defines the field frame. Its origin is the fence corner by
Red's supply station, x runs along the long side towards Blue, and y runs along
the short side towards Red's landing pad. In the simulator that corner is at
(+14, +7.5) m, so `PositionFrame::RMUC_2027` turns positions a half turn about
the field centre. Both teams use this one frame. `RobotPosition` is in metres and
Radar positions are in centimetres.
