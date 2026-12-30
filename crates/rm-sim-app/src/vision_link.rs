// SPDX-License-Identifier: MIT OR Apache-2.0
// Copyright (c) 2026 hxyulin <hxyulin@proton.me>
//! Opt-in gimbal board emulator for an external vision program.
//!
//! Enabled by the `vision-loopback` Cargo feature and `--vision-link`. It speaks
//! vision-2027's `vision-link` protocol 4.3 over `DIR/link.sock`, each packet
//! behind one length byte in place of a USB transfer. The board clock counts
//! microseconds since the emulator started. Wire pitch is positive down and is
//! negated here; body quaternions need no conversion.
//!
//! Accepted aim replaces the pilot's commanded aim and reaches the host as
//! ordinary input. Fire requests are counted and never acted on.
//!
//! Packet layouts are copied from vision-2027's `crates/vision-link`
//! (MIT OR Apache-2.0), commit c1b5345.
use std::collections::VecDeque;
use std::io::{BufReader, BufWriter, Read, Write};
use std::os::unix::net::{UnixListener, UnixStream};
use std::path::Path;
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, Instant};

use bevy::math::{DQuat, DVec3};
use bevy::prelude::*;
use rm_sim_render::sync::SceneInput;
use rm_sim_world::Team;

use crate::controls::{Player, pitch_range};
use crate::frames::{dquat, wxyz};
use crate::session::Session;
use crate::vision_export::{drawn_gimbal, unix_ns};

/// IMU and gimbal messages leave at this spacing on the board clock.
const SAMPLE_PERIOD: Duration = Duration::from_millis(1);
/// Samples interpolate drawn poses, so they trail the newest one. Longer than
/// one 60 FPS frame.
const SAMPLE_DELAY: Duration = Duration::from_millis(20);
/// Samples this late are abandoned after a stall instead of sent in a burst.
const MAX_BACKLOG: Duration = Duration::from_millis(50);
const ROBOT_PERIOD: Duration = Duration::from_millis(20);
const INFO_PERIOD: Duration = Duration::from_millis(500);
/// An older aim no longer steers; vision-2027 stops resending one at this age.
const AIM_TIMEOUT: Duration = Duration::from_millis(50);
/// A reader that blocks writes this long is gone.
const WRITE_TIMEOUT: Duration = Duration::from_millis(100);
const HISTORY: Duration = Duration::from_millis(200);

const SYNC_REQUEST: u8 = 0x80;
const SYNC_RESPONSE: u8 = 0x01;
const BOARD_INFO: u8 = 0x02;
const IMU: u8 = 0x10;
const GIMBAL: u8 = 0x11;
const ROBOT: u8 = 0x12;
const AIM: u8 = 0x90;
const FIRE_COMMAND: u8 = 0x91;
const AIM_FOUND: u8 = 1 << 0;
const AIM_CONTROL: u8 = 1 << 1;
const AIM_SHOOT: u8 = 1 << 2;
/// Referee team and bullet speed. No launcher capability is advertised.
const CAPABILITIES: u16 = 0b11;
const MODE_AUTO_AIM: u8 = 1;
/// Board controller field for its PID position loop.
const CONTROLLER_PID: u8 = 1;

/// Sweep before auto-aim, as (amplitude in rad, period in s) for yaw and pitch.
const SWEEP: [(f32, f32); 2] = [(0.21, 4.0), (0.07, 2.6)];

/// The gimbal as drawn in one app frame.
#[derive(Clone, Copy, Debug)]
struct Pose {
    at: Instant,
    /// Gimbal body axes (forward, left, up) to world FLU.
    attitude: DQuat,
    /// Yaw and positive-up pitch relative to the chassis.
    relative_rad: [f64; 2],
}

/// One board tick between two drawn poses.
#[derive(Clone, Copy, Debug)]
struct Sample {
    attitude: DQuat,
    /// Body-axis rate in rad/s; positive Y tilts the barrel down.
    gyro_rad_s: DVec3,
    relative_rad: [f64; 2],
    relative_rad_s: [f64; 2],
}

/// Drawn poses in time order.
#[derive(Default)]
struct Motion(VecDeque<Pose>);

impl Motion {
    fn push(&mut self, pose: Pose) {
        self.0.push_back(pose);
        while self
            .0
            .front()
            .is_some_and(|first| pose.at.duration_since(first.at) > HISTORY)
        {
            self.0.pop_front();
        }
    }

    /// The motion at `at`, or `None` outside the recorded span. Never extrapolates.
    fn sample(&self, at: Instant) -> Option<Sample> {
        let after = self.0.partition_point(|pose| pose.at < at).max(1);
        let (from, to) = (self.0.get(after - 1)?, self.0.get(after)?);
        let elapsed = at.checked_duration_since(from.at)?.as_secs_f64();
        let span = to.at.duration_since(from.at).as_secs_f64();
        if span <= 0.0 {
            return None;
        }
        let fraction = elapsed / span;
        let mut turn = from.attitude.inverse() * to.attitude;
        if turn.w < 0.0 {
            turn = -turn;
        }
        let relative_rad_s = [0, 1].map(|axis| {
            let turn = to.relative_rad[axis] - from.relative_rad[axis];
            turn.sin().atan2(turn.cos()) / span
        });
        Some(Sample {
            attitude: from.attitude.slerp(to.attitude, fraction).normalize(),
            gyro_rad_s: turn.to_scaled_axis() / span,
            relative_rad: [0, 1]
                .map(|axis| from.relative_rad[axis] + relative_rad_s[axis] * elapsed),
            relative_rad_s,
        })
    }
}

/// Robot status the board reports beside its samples.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Robot {
    bullet_speed_mm_s: u16,
    shots: u8,
    blue: bool,
    auto_aim: bool,
}

/// A world direction the vision program asked for, pitch positive up.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Aim {
    yaw_rad: f64,
    pitch_rad: f64,
}

#[derive(Default)]
struct State {
    motion: Motion,
    robot: Robot,
    /// The newest aim and when it arrived; `None` once vision releases control.
    aim: Option<(Instant, Aim)>,
    aims: u64,
    fire_requests: u64,
    connected_at: Option<Instant>,
}

impl State {
    fn fresh_aim(&self, now: Instant) -> Option<Aim> {
        let (at, aim) = self.aim?;
        (now.saturating_duration_since(at) < AIM_TIMEOUT).then_some(aim)
    }

    fn receive(&mut self, message: FromPc, now: Instant) {
        match message {
            FromPc::Sync(_) => {}
            FromPc::Aim { aim, fire } => {
                self.aims += u64::from(aim.is_some());
                self.fire_requests += u64::from(fire);
                self.aim = aim.map(|aim| (now, aim));
            }
            FromPc::Fire { hold } => self.fire_requests += u64::from(!hold),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum FromPc {
    /// Clock sync with its echoed id.
    Sync(u8),
    /// `aim` is `None` when vision releases control or sends a non-finite angle.
    Aim {
        aim: Option<Aim>,
        fire: bool,
    },
    Fire {
        hold: bool,
    },
}

impl FromPc {
    /// `None` for an unknown kind or a wrong length.
    fn decode(packet: &[u8]) -> Option<Self> {
        let (&kind, body) = packet.split_first()?;
        match (kind, body.len()) {
            (SYNC_REQUEST, 1) => Some(Self::Sync(body[0])),
            (AIM, 33) => {
                let angle = |at: usize| {
                    let bytes = body[at..at + 4].try_into().expect("four bytes");
                    f64::from(f32::from_le_bytes(bytes))
                };
                let flags = body[24];
                let aim = Aim {
                    yaw_rad: angle(12),
                    pitch_rad: -angle(0),
                };
                let wanted = flags & (AIM_FOUND | AIM_CONTROL) == AIM_FOUND | AIM_CONTROL;
                Some(Self::Aim {
                    aim: (wanted && aim.yaw_rad.is_finite() && aim.pitch_rad.is_finite())
                        .then_some(aim),
                    fire: flags & AIM_SHOOT != 0,
                })
            }
            (FIRE_COMMAND, 14) => Some(Self::Fire { hold: body[0] == 0 }),
            _ => None,
        }
    }
}

/// Appends one packet behind its length byte.
fn packet(out: &mut Vec<u8>, kind: u8, fields: &[&[u8]]) {
    let start = out.len();
    out.extend_from_slice(&[0, kind]);
    for field in fields {
        out.extend_from_slice(field);
    }
    out[start] = (out.len() - start - 1) as u8;
}

fn floats<const N: usize>(values: [f64; N]) -> Vec<u8> {
    values
        .into_iter()
        .flat_map(|value| (value as f32).to_le_bytes())
        .collect()
}

/// Gimbal then IMU, because vision joins an IMU sample to the newest gimbal one.
fn encode_sample(out: &mut Vec<u8>, time_us: u64, sample: &Sample) {
    let time = time_us.to_le_bytes();
    let [yaw, pitch] = sample.relative_rad;
    let [yaw_rate, pitch_rate] = sample.relative_rad_s;
    let gravity = sample.attitude.inverse() * (DVec3::Z * rm_sim_world::projectile::GRAVITY_M_S2);
    packet(
        out,
        GIMBAL,
        &[
            &time,
            &floats([yaw, -pitch, yaw_rate, -pitch_rate, 0.0, 0.0]),
            &[CONTROLLER_PID],
        ],
    );
    packet(
        out,
        IMU,
        &[
            &time,
            &floats(wxyz(sample.attitude)),
            &floats(sample.gyro_rad_s.to_array()),
            &floats(gravity.to_array()),
        ],
    );
}

fn encode_robot(out: &mut Vec<u8>, robot: Robot) {
    let mode = if robot.auto_aim { MODE_AUTO_AIM } else { 0 };
    packet(
        out,
        ROBOT,
        &[
            &robot.bullet_speed_mm_s.to_le_bytes(),
            &[robot.shots, u8::from(robot.blue) | mode << 1],
        ],
    );
}

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Microseconds on the board clock.
fn board_us(epoch: Instant, at: Instant) -> u64 {
    at.saturating_duration_since(epoch).as_micros() as u64
}

fn serve(listener: &UnixListener, epoch: Instant, state: &Arc<Mutex<State>>) {
    for stream in listener.incoming().flatten() {
        lock(state).connected_at = Some(Instant::now());
        if let Err(error) = converse(stream, epoch, state) {
            eprintln!("vision link closed: {error}");
        }
        let mut state = lock(state);
        state.connected_at = None;
        state.aim = None;
    }
}

/// Replies on this thread; samples leave from another until either side fails.
fn converse(stream: UnixStream, epoch: Instant, state: &Arc<Mutex<State>>) -> std::io::Result<()> {
    stream.set_write_timeout(Some(WRITE_TIMEOUT))?;
    let writer = Arc::new(Mutex::new(stream.try_clone()?));
    let samples = (writer.clone(), state.clone());
    let sender = std::thread::Builder::new()
        .name("vision-link-tx".into())
        .spawn(move || {
            let (writer, state) = samples;
            send_samples(&writer, epoch, &state);
            // Wakes the blocked reader when only the writer failed.
            let _ = lock(&writer).shutdown(std::net::Shutdown::Both);
        })?;
    let result = receive(&stream, &writer, epoch, state);
    let _ = stream.shutdown(std::net::Shutdown::Both);
    let _ = sender.join();
    result
}

fn receive(
    stream: &UnixStream,
    writer: &Mutex<UnixStream>,
    epoch: Instant,
    state: &Mutex<State>,
) -> std::io::Result<()> {
    let mut reader = BufReader::new(stream);
    let mut bytes = [0; u8::MAX as usize];
    loop {
        let mut length = [0];
        reader.read_exact(&mut length)?;
        let bytes = &mut bytes[..length[0] as usize];
        reader.read_exact(bytes)?;
        let now = Instant::now();
        let Some(message) = FromPc::decode(bytes) else {
            continue;
        };
        if let FromPc::Sync(id) = message {
            let mut reply = Vec::with_capacity(20);
            let mut writer = lock(writer);
            let [received, sent] =
                [now, Instant::now()].map(|at| board_us(epoch, at).to_le_bytes());
            packet(&mut reply, SYNC_RESPONSE, &[&[id], &received, &sent]);
            writer.write_all(&reply)?;
        }
        lock(state).receive(message, now);
    }
}

fn send_samples(writer: &Mutex<UnixStream>, epoch: Instant, state: &Mutex<State>) {
    let start = Instant::now();
    let (mut next_sample, mut next_robot, mut next_info) = (start, start, start);
    let mut out = Vec::new();
    loop {
        let now = Instant::now();
        let due = now.checked_sub(SAMPLE_DELAY).unwrap_or(now);
        out.clear();
        if now >= next_info {
            next_info = now + INFO_PERIOD;
            packet(
                &mut out,
                BOARD_INFO,
                &[&CAPABILITIES.to_le_bytes(), &[0, 0]],
            );
        }
        {
            let state = lock(state);
            if now >= next_robot {
                next_robot = now + ROBOT_PERIOD;
                encode_robot(&mut out, state.robot);
            }
            if due.saturating_duration_since(next_sample) > MAX_BACKLOG {
                next_sample = due;
            }
            while next_sample <= due {
                let Some(sample) = state.motion.sample(next_sample) else {
                    break;
                };
                encode_sample(&mut out, board_us(epoch, next_sample), &sample);
                next_sample += SAMPLE_PERIOD;
            }
        }
        if !out.is_empty() && lock(writer).write_all(&out).is_err() {
            return;
        }
        std::thread::sleep(SAMPLE_PERIOD);
    }
}

/// The emulated board and its scripted sweep.
#[derive(Resource)]
pub struct VisionLink {
    state: Arc<Mutex<State>>,
    sweep: Duration,
    /// Commanded aim when the sweep began.
    sweep_from_rad: Option<[f32; 2]>,
    truth: Option<BufWriter<std::fs::File>>,
}

/// Opens `DIR/link.sock`. The gimbal sweeps in idle mode for `sweep` after the
/// vision program connects, then the board asks for auto-aim. `truth` receives
/// evaluation records and is never sent to the vision program.
pub fn start(
    directory: &Path,
    sweep: Duration,
    truth: Option<&Path>,
) -> anyhow::Result<VisionLink> {
    let truth = truth
        .map(|path| std::fs::File::create(path).map(BufWriter::new))
        .transpose()?;
    let listener = crate::vision_export::bind(&directory.join("link.sock"))?;
    let state = Arc::new(Mutex::new(State::default()));
    let served = state.clone();
    std::thread::Builder::new()
        .name("vision-link-rx".into())
        .spawn(move || serve(&listener, Instant::now(), &served))?;
    Ok(VisionLink {
        state,
        sweep,
        sweep_from_rad: None,
        truth,
    })
}

/// Steers from accepted aim and records what each frame drew.
pub struct VisionLinkPlugin;

impl Plugin for VisionLinkPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(
            Update,
            (
                steer
                    .after(crate::auto_aim::update)
                    .before(crate::controls::drive_chassis)
                    .run_if(resource_exists::<crate::controls::Drive>),
                record
                    .after(crate::scene::publish_scene)
                    .before(crate::vision_export::PoseExport),
            )
                .run_if(in_state(crate::loading::Screen::InMatch)),
        );
    }
}

/// Commanded aim `elapsed` into the sweep around `from_rad`.
fn sweep_aim(from_rad: [f32; 2], elapsed: Duration) -> [f32; 2] {
    std::array::from_fn(|axis| {
        let (amplitude_rad, period_s) = SWEEP[axis];
        let phase = std::f32::consts::TAU * elapsed.as_secs_f32() / period_s;
        from_rad[axis] + amplitude_rad * phase.sin()
    })
}

/// Replaces the pilot's commanded aim, as the built-in assist does.
/// `drive_chassis` then sends it as input for the pilot's own chassis.
fn steer(mut link: ResMut<VisionLink>, session: Res<Session>, mut player: ResMut<Player>) {
    let link = &mut *link;
    let Some(own) = session.presented_chassis() else {
        return;
    };
    let now = Instant::now();
    let mut state = lock(&link.state);
    let connected = state
        .connected_at
        .map(|at| now.saturating_duration_since(at));
    let sweeping = connected.filter(|elapsed| *elapsed < link.sweep);
    // An unfocused or headless window still steers; its pilot is elsewhere.
    let steerable = !session.paused && !own.defeated;
    state.robot = Robot {
        bullet_speed_mm_s: (session.weapon.shot.speed_m_s * 1000.0) as u16,
        shots: session.snapshot.shots_fired as u8,
        blue: own.team == Team::Blue,
        auto_aim: steerable && connected.is_some() && sweeping.is_none(),
    };
    let aim = state.robot.auto_aim.then(|| state.fresh_aim(now)).flatten();
    drop(state);
    if !steerable {
        return;
    }
    let (yaw_rad, pitch_rad) = if let Some(elapsed) = sweeping {
        let from = *link
            .sweep_from_rad
            .get_or_insert([player.yaw_rad, player.pitch_rad]);
        let [yaw_rad, pitch_rad] = sweep_aim(from, elapsed);
        (yaw_rad, pitch_rad)
    } else {
        link.sweep_from_rad = None;
        // Without a fresh aim the gimbal holds its last command.
        let Some(aim) = aim else { return };
        (aim.yaw_rad as f32, aim.pitch_rad as f32)
    };
    let (lowest, highest) = pitch_range(&own.config);
    player.yaw_rad = yaw_rad;
    player.pitch_rad = pitch_rad.clamp(lowest, highest);
}

/// Feeds the drawn gimbal pose to the board and writes one truth record.
fn record(mut link: ResMut<VisionLink>, session: Res<Session>, scene: Res<SceneInput>) {
    let Some(own) = session.presented_chassis() else {
        return;
    };
    let link = &mut *link;
    let now = Instant::now();
    let posed_unix_ns = unix_ns();
    let gimbal = drawn_gimbal(own);
    let attitude = dquat(gimbal.rotation_wxyz);
    let relative = dquat(own.pose.rotation_wxyz).inverse() * attitude * DVec3::X;
    let mut state = lock(&link.state);
    state.motion.push(Pose {
        at: now,
        attitude,
        relative_rad: [
            relative.y.atan2(relative.x),
            relative.z.clamp(-1.0, 1.0).asin(),
        ],
    });
    let status = serde_json::json!({
        "connected": state.connected_at.is_some(),
        "auto_aim": state.robot.auto_aim,
        "steering": state.robot.auto_aim && state.fresh_aim(now).is_some(),
        "aims": state.aims,
        "fire_requests": state.fire_requests,
    });
    drop(state);
    let (Some(truth), Some(scene)) = (&mut link.truth, &scene.0) else {
        return;
    };
    let robots: Vec<_> = scene
        .chassis
        .iter()
        .filter(|robot| robot.id != own.id)
        .map(|robot| {
            let body = DVec3::from_array(robot.pose.translation_m);
            let turn = dquat(robot.pose.rotation_wxyz);
            // World centre and outward normal of every plate.
            let plates = robot.armor.iter().map(|plate| {
                let centre = body + turn * DVec3::from_array(plate.local.translation_m);
                let normal = turn * dquat(plate.local.rotation_wxyz) * DVec3::X;
                (centre.to_array(), normal.to_array())
            });
            serde_json::json!({
                "id": robot.id,
                "position_m": robot.pose.translation_m,
                "plates": plates.collect::<Vec<_>>(),
            })
        })
        .collect();
    let record = serde_json::json!({
        "unix_ns": posed_unix_ns,
        "sim_time_ns": session.presentation_time_ns(),
        "link": status,
        "shots_fired": session.snapshot.shots_fired,
        "gimbal": (gimbal.translation_m, gimbal.rotation_wxyz),
        "robots": robots,
    });
    if let Err(error) = writeln!(truth, "{record}") {
        error!("vision truth log stopped: {error}");
        link.truth = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn aim_packet(pitch_down: f32, yaw: f32, flags: u8) -> Vec<u8> {
        let mut bytes = vec![AIM];
        for value in [pitch_down, 0.5, 1.0, yaw, 2.0, 4.0] {
            bytes.extend_from_slice(&value.to_le_bytes());
        }
        bytes.push(flags);
        bytes.extend_from_slice(&[0; 8]);
        bytes
    }

    fn attitude(yaw: f64, pitch_up: f64) -> DQuat {
        DQuat::from_rotation_z(yaw) * DQuat::from_rotation_y(-pitch_up)
    }

    #[test]
    fn packets_match_the_protocol_golden_vectors() {
        // Bytes from vision-link's golden_wire_vectors_match_byte_for_byte.
        let mut out = Vec::new();
        packet(&mut out, BOARD_INFO, &[&0x0d_u16.to_le_bytes(), &[0, 0]]);
        assert_eq!(out, [5, 0x02, 0x0d, 0, 0, 0]);
        out.clear();
        let robot = Robot {
            bullet_speed_mm_s: 23_000,
            shots: 255,
            blue: true,
            auto_aim: true,
        };
        encode_robot(&mut out, robot);
        assert_eq!(out, [5, 0x12, 0xd8, 0x59, 0xff, 0x03]);
        // The vector's Aim lacks CONTROL, so it must not steer.
        let golden = [
            0x90, 0x00, 0x00, 0x80, 0x3e, 0x00, 0x00, 0x00, 0x3f, 0x00, 0x00, 0x80, 0x3f, 0x00,
            0x00, 0x00, 0xbf, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x80, 0x40, 0x09, 0x08, 0x07,
            0x06, 0x05, 0x04, 0x03, 0x02, 0x01,
        ];
        let released = FromPc::Aim {
            aim: None,
            fire: false,
        };
        assert_eq!(FromPc::decode(&golden), Some(released));
        let mut controlled = golden;
        controlled[25] |= AIM_CONTROL;
        let aim = Some(Aim {
            yaw_rad: -0.5,
            pitch_rad: -0.25,
        });
        let steered = FromPc::Aim { aim, fire: false };
        assert_eq!(FromPc::decode(&controlled), Some(steered));
        assert_eq!(FromPc::decode(&golden[..33]), None);
        assert_eq!(FromPc::decode(&[0x80, 0x2a]), Some(FromPc::Sync(0x2a)));
    }

    #[test]
    fn samples_carry_wire_pitch_down_and_world_attitude() {
        let sample = Sample {
            attitude: attitude(0.4, 0.2),
            gyro_rad_s: DVec3::new(0.0, -1.0, 0.0),
            relative_rad: [0.5, 0.5],
            relative_rad_s: [3.0, -0.25],
        };
        let mut out = Vec::new();
        encode_sample(&mut out, 5, &sample);
        // vision-link's Gimbal vector, apart from torque and controller.
        let gimbal = [
            34, 0x11, 5, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x3f, 0, 0, 0, 0xbf, 0, 0, 0x40, 0x40, 0, 0,
            0x80, 0x3e,
        ];
        assert_eq!(out[..gimbal.len()], gimbal);
        let imu = &out[35..];
        assert_eq!((imu.len(), imu[0], imu[1]), (50, 49, IMU));
        let float = |index: usize| {
            let at = 10 + index * 4;
            f64::from(f32::from_le_bytes(imu[at..at + 4].try_into().unwrap()))
        };
        // Decoded as the vision program does: the barrel elevates.
        let forward = dquat([float(0), float(1), float(2), float(3)]) * DVec3::X;
        assert!((forward.y.atan2(forward.x) - 0.4).abs() < 1e-6);
        assert!((forward.z.asin() - 0.2).abs() < 1e-6);
        // Gravity reaction leans forward on a raised barrel.
        assert!(float(7) > 1.9 && float(9) > 9.5);
    }

    #[test]
    fn motion_interpolates_drawn_poses_and_never_extrapolates() {
        let start = Instant::now();
        let ms = |ms: u64| start + Duration::from_millis(ms);
        let mut motion = Motion::default();
        for (at, yaw, pitch) in [(0, 0.0, 0.0), (10, 0.02, 0.01), (30, 0.02, 0.01)] {
            motion.push(Pose {
                at: ms(at),
                attitude: attitude(yaw, pitch),
                relative_rad: [yaw, pitch],
            });
        }
        // A frame's own instant returns exactly its drawn pose.
        let drawn = motion.sample(ms(10)).unwrap();
        assert!(drawn.attitude.angle_between(attitude(0.02, 0.01)) < 1e-7);
        let half = motion.sample(ms(5)).unwrap();
        assert!((half.relative_rad[0] - 0.01).abs() < 1e-9);
        // Turning left is +Z and raising the barrel is -Y.
        assert!((half.gyro_rad_s.z - 2.0).abs() < 0.02, "{half:?}");
        assert!((half.gyro_rad_s.y + 1.0).abs() < 0.02, "{half:?}");
        assert!(motion.sample(ms(20)).unwrap().gyro_rad_s.length() < 1e-9);
        assert!(motion.sample(ms(31)).is_none());
    }

    #[test]
    fn stale_or_released_aim_stops_steering_and_fire_is_only_counted() {
        let start = Instant::now();
        let mut state = State::default();
        let flags = AIM_FOUND | AIM_CONTROL | AIM_SHOOT;
        state.receive(
            FromPc::decode(&aim_packet(-0.1, 0.3, flags)).unwrap(),
            start,
        );
        let aim = state.fresh_aim(start + Duration::from_millis(49)).unwrap();
        assert!((aim.pitch_rad - 0.1).abs() < 1e-6);
        assert_eq!(state.fresh_aim(start + AIM_TIMEOUT), None);
        assert_eq!(state.fire_requests, 1);
        state.receive(FromPc::decode(&aim_packet(0.0, 0.0, 0)).unwrap(), start);
        assert_eq!(state.fresh_aim(start), None);
        let nan = aim_packet(f32::NAN, 0.0, flags);
        state.receive(FromPc::decode(&nan).unwrap(), start);
        assert_eq!(state.fresh_aim(start), None);
    }

    #[test]
    fn accepted_aim_replaces_commanded_aim_without_a_shot() {
        let mut app = App::new();
        let state = Arc::new(Mutex::new(State {
            connected_at: Some(Instant::now()),
            ..default()
        }));
        let flags = AIM_FOUND | AIM_CONTROL | AIM_SHOOT;
        lock(&state).receive(
            FromPc::decode(&aim_packet(-0.1, 0.3, flags)).unwrap(),
            Instant::now(),
        );
        app.insert_resource(crate::session::test_session(false))
            .insert_resource(Player::at(Vec3::ZERO, 1.0, 0.0))
            .init_resource::<crate::auto_aim::AutoAim>()
            .insert_resource(VisionLink {
                state: state.clone(),
                sweep: Duration::ZERO,
                sweep_from_rad: None,
                truth: None,
            })
            .add_systems(Update, steer);
        app.update();
        let player = app.world().resource::<Player>();
        assert!((player.yaw_rad - 0.3).abs() < 1e-6);
        assert!((player.pitch_rad - 0.1).abs() < 1e-6);
        assert!(
            !app.world()
                .resource::<crate::auto_aim::AutoAim>()
                .fire_ready
        );
        let session = app.world().resource::<Session>();
        assert_eq!(session.shot_intents(), 0);
        // An expired aim leaves the pilot's command alone.
        lock(&state).aim.as_mut().unwrap().0 -= AIM_TIMEOUT;
        app.world_mut().resource_mut::<Player>().yaw_rad = 2.0;
        app.update();
        assert_eq!(app.world().resource::<Player>().yaw_rad, 2.0);
    }

    #[test]
    fn a_client_gets_clock_sync_and_evenly_stamped_samples() {
        let directory = std::env::temp_dir().join(format!("rmvl-{}", std::process::id()));
        std::fs::create_dir_all(&directory).unwrap();
        let link = start(&directory, Duration::ZERO, None).unwrap();
        let mut stream = UnixStream::connect(directory.join("link.sock")).unwrap();
        stream
            .set_read_timeout(Some(Duration::from_secs(5)))
            .unwrap();
        stream.write_all(&[2, SYNC_REQUEST, 7]).unwrap();
        let (mut synced, mut stamps) = (false, Vec::new());
        while !synced || stamps.len() < 20 {
            lock(&link.state).motion.push(Pose {
                at: Instant::now(),
                attitude: DQuat::IDENTITY,
                relative_rad: [0.0; 2],
            });
            let mut length = [0];
            stream.read_exact(&mut length).unwrap();
            let mut bytes = vec![0; length[0] as usize];
            stream.read_exact(&mut bytes).unwrap();
            match bytes[0] {
                SYNC_RESPONSE => synced = bytes[1] == 7,
                IMU => stamps.push(u64::from_le_bytes(bytes[1..9].try_into().unwrap())),
                _ => {}
            }
        }
        assert!(stamps.windows(2).all(|pair| pair[1] > pair[0]));
        std::fs::remove_dir_all(directory).unwrap();
    }
}
