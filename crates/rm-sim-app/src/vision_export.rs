// SPDX-License-Identifier: MIT OR Apache-2.0
// Copyright (c) 2026 hxyulin <hxyulin@proton.me>
//! Opt-in gimbal camera export for an external vision program.
//!
//! Enabled by the `vision-loopback` Cargo feature and `--vision-export DIR`. A
//! camera on the driven robot's pitch stage renders 1440 x 1080 without the HUD.
//! `DIR/frames.sock` streams each frame as a [`FrameHeader`] and packed BGR8
//! pixels. The header carries the gimbal pose the frame was drawn with and the
//! moment it was posed. `DIR/intrinsics.json` and `DIR/extrinsics.json` describe
//! the ideal pinhole camera and its mount.
//!
//! One reader connects at a time, and nothing renders without one. Rendering
//! never waits: a frame is skipped while [`IN_FLIGHT`] readbacks are pending, and
//! a finished frame replaces one the socket writer has not started.
use std::io::Write;
use std::os::unix::fs::{FileTypeExt, PermissionsExt};
use std::os::unix::net::UnixListener;
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex, PoisonError};
use std::time::{SystemTime, UNIX_EPOCH};

use bevy::camera::{Exposure, RenderTarget};
use bevy::post_process::bloom::Bloom;
use bevy::prelude::*;
use bevy::render::gpu_readback::{ReadbackComplete, ReadbackOnce};
use bevy::render::render_resource::{TextureFormat, TextureUsages};
use rm_sim_render::{PoseFlu, apply_pose};

use crate::controls::{PlayerCamera, camera_offset};
use crate::session::Session;

/// Image size of the team's MV-CA016-10UC camera in pixels.
pub const WIDTH: u32 = 1440;
/// Image height in pixels.
pub const HEIGHT: u32 = 1080;
/// Focal length in pixels, the value vision-2027's own simulator uses for that
/// camera and its 6 mm lens.
const FOCAL_PX: f64 = 1774.0;
const PIXEL_BYTES: usize = 4;
/// Copies pad each row to `wgpu::COPY_BYTES_PER_ROW_ALIGNMENT`.
const ROW_ALIGNMENT: usize = 256;
/// GPU readbacks allowed at once before frames are skipped.
const IN_FLIGHT: usize = 4;

/// What one frame shows and when. Written little-endian in field order.
#[derive(Component, Clone, Copy, Debug, PartialEq)]
pub struct FrameHeader {
    /// Counts posed frames; a gap means the exporter dropped frames.
    pub sequence: u64,
    /// Wall clock when the scene was posed, in ns since the Unix epoch.
    pub posed_unix_ns: u64,
    /// Estimated simulation time presented by the frame, in ns.
    pub sim_time_ns: u64,
    /// The gimbal pitch stage in world FLU, as drawn.
    pub gimbal: PoseFlu,
}

impl FrameHeader {
    /// Encoded size, including the magic and image size.
    pub const BYTES: usize = 96;

    fn encode(&self) -> Vec<u8> {
        let mut bytes = Vec::with_capacity(Self::BYTES);
        bytes.extend_from_slice(b"RMVF");
        for value in [1, WIDTH, HEIGHT] {
            bytes.extend_from_slice(&value.to_le_bytes());
        }
        for value in [self.sequence, self.posed_unix_ns, self.sim_time_ns] {
            bytes.extend_from_slice(&value.to_le_bytes());
        }
        let PoseFlu {
            translation_m,
            rotation_wxyz,
        } = self.gimbal;
        for value in translation_m.into_iter().chain(rotation_wxyz) {
            bytes.extend_from_slice(&value.to_le_bytes());
        }
        bytes
    }
}

/// The wall clock in ns since the Unix epoch, shared with other local processes.
pub fn unix_ns() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |elapsed| elapsed.as_nanos() as u64)
}

/// The gimbal pitch stage of `chassis`, exactly as the renderer draws it.
pub fn drawn_gimbal(chassis: &rm_sim_world::ChassisSnapshot) -> PoseFlu {
    use crate::frames::{gimbal_poses, pose_flu};
    gimbal_poses(pose_flu(chassis.pose), pose_flu(chassis.turret)).1
}

/// OpenCV camera matrix. Pixel centres have integer coordinates, so the optical
/// axis meets the middle of the image half a pixel before `size / 2`.
fn camera_matrix() -> [[f64; 3]; 3] {
    [
        [FOCAL_PX, 0.0, (f64::from(WIDTH) - 1.0) / 2.0],
        [0.0, FOCAL_PX, (f64::from(HEIGHT) - 1.0) / 2.0],
        [0.0, 0.0, 1.0],
    ]
}

fn vertical_fov_rad() -> f32 {
    (2.0 * (f64::from(HEIGHT) / (2.0 * FOCAL_PX)).atan()) as f32
}

/// Binds a private Unix socket at `path`, replacing only a socket left there.
pub fn bind(path: &Path) -> anyhow::Result<UnixListener> {
    if let Ok(existing) = std::fs::symlink_metadata(path) {
        anyhow::ensure!(
            existing.file_type().is_socket(),
            "{} exists and is not a socket",
            path.display()
        );
        std::fs::remove_file(path)?;
    }
    let listener = UnixListener::bind(path)
        .map_err(|error| anyhow::anyhow!("cannot bind {}: {error}", path.display()))?;
    std::fs::set_permissions(path, std::fs::Permissions::from_mode(0o600))?;
    Ok(listener)
}

/// A frame read back from the GPU, still RGBA with padded rows.
struct Frame {
    header: FrameHeader,
    padded_rgba: Vec<u8>,
}

/// Holds only the newest finished frame for the writer.
#[derive(Default)]
struct Latest {
    slot: Mutex<Option<Frame>>,
    ready: Condvar,
    connected: AtomicBool,
}

impl Latest {
    /// Replaces an unsent frame, so a slow reader sees fewer frames, not old ones.
    fn publish(&self, frame: Frame) {
        *self.slot.lock().unwrap_or_else(PoisonError::into_inner) = Some(frame);
        self.ready.notify_one();
    }

    /// Forgets a frame rendered for an earlier reader.
    fn clear(&self) {
        *self.slot.lock().unwrap_or_else(PoisonError::into_inner) = None;
    }

    fn take(&self) -> Frame {
        let mut slot = self.slot.lock().unwrap_or_else(PoisonError::into_inner);
        loop {
            if let Some(frame) = slot.take() {
                return frame;
            }
            slot = self
                .ready
                .wait(slot)
                .unwrap_or_else(PoisonError::into_inner);
        }
    }
}

/// Drops the row padding and alpha and swaps red and blue.
fn pack_bgr(padded_rgba: &[u8], width: usize, bgr: &mut Vec<u8>) {
    bgr.clear();
    let stride = (width * PIXEL_BYTES).next_multiple_of(ROW_ALIGNMENT);
    for row in padded_rgba.chunks_exact(stride) {
        let pixels = row[..width * PIXEL_BYTES].as_chunks::<PIXEL_BYTES>().0;
        bgr.extend(pixels.iter().flat_map(|&[r, g, b, _]| [b, g, r]));
    }
}

fn serve(listener: &UnixListener, latest: &Latest) {
    let mut bgr = Vec::with_capacity((WIDTH * HEIGHT * 3) as usize);
    for stream in listener.incoming() {
        let Ok(mut stream) = stream else { continue };
        latest.clear();
        latest.connected.store(true, Ordering::Relaxed);
        loop {
            let frame = latest.take();
            pack_bgr(&frame.padded_rgba, WIDTH as usize, &mut bgr);
            if stream
                .write_all(&frame.header.encode())
                .and_then(|()| stream.write_all(&bgr))
                .is_err()
            {
                break;
            }
        }
        latest.connected.store(false, Ordering::Relaxed);
    }
}

/// The exporter's hand-off to its socket writer.
#[derive(Resource)]
pub struct VisionExport {
    latest: Arc<Latest>,
    directory: std::path::PathBuf,
    sequence: u64,
    calibrated: bool,
}

/// Creates `directory`, its calibration and its frame socket.
pub fn start(directory: &Path) -> anyhow::Result<VisionExport> {
    std::fs::create_dir_all(directory)?;
    let intrinsics = serde_json::json!({
        "width": WIDTH,
        "height": HEIGHT,
        "camera_matrix": camera_matrix(),
        "distortion": [0.0, 0.0, 0.0, 0.0, 0.0],
    });
    std::fs::write(
        directory.join("intrinsics.json"),
        serde_json::to_vec_pretty(&intrinsics)?,
    )?;
    let listener = bind(&directory.join("frames.sock"))?;
    let latest = Arc::new(Latest::default());
    let writer = latest.clone();
    std::thread::Builder::new()
        .name("vision-frames".into())
        .spawn(move || serve(&listener, &writer))?;
    println!("vision export: {}", directory.display());
    Ok(VisionExport {
        latest,
        directory: directory.to_owned(),
        sequence: 0,
        calibrated: false,
    })
}

/// Camera-to-gimbal calibration in vision-2027's form: OpenCV camera axes
/// (right, down, forward) into the gimbal's forward, left, up.
fn extrinsics(lens_offset: Vec3) -> serde_json::Value {
    serde_json::json!({
        "camera_to_imu": [[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]],
        "camera_in_imu_m": rm_sim_render::flu_vector(lens_offset),
    })
}

#[derive(Component)]
struct ExportCamera(Handle<Image>);

/// Adds the export camera and reads its frames back while a match runs.
pub struct VisionExportPlugin;

/// Poses the export camera; the scene for the frame is already final.
#[derive(SystemSet, Clone, Debug, PartialEq, Eq, Hash)]
pub struct PoseExport;

impl Plugin for VisionExportPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(Startup, setup.after(crate::scene::setup_camera))
            .add_systems(
                Update,
                pose_frame
                    .in_set(PoseExport)
                    .after(crate::scene::publish_scene)
                    .run_if(resource_exists::<Session>),
            )
            .add_systems(PostUpdate, copy_look);
    }
}

fn setup(
    mut commands: Commands,
    appearance: Res<crate::scene::Appearance>,
    mut images: ResMut<Assets<Image>>,
) {
    let mut image = Image::new_target_texture(WIDTH, HEIGHT, TextureFormat::Rgba8UnormSrgb, None);
    image.texture_descriptor.usage |= TextureUsages::COPY_SRC;
    let image = images.add(image);
    let mut camera = commands.spawn((
        ExportCamera(image.clone()),
        Camera3d::default(),
        Camera {
            is_active: false,
            order: -2,
            ..default()
        },
        RenderTarget::Image(image.into()),
        rm_sim_render::lighting::skybox(&mut images),
        Projection::Perspective(PerspectiveProjection {
            fov: vertical_fov_rad(),
            near: 0.01,
            far: 300.0,
            ..default()
        }),
        Transform::IDENTITY,
    ));
    rm_sim_render::camera_appearance(&mut camera, appearance.0);
}

/// Keeps exposure, antialiasing and bloom equal to the gameplay camera's.
#[allow(clippy::type_complexity)]
fn copy_look(
    mut commands: Commands,
    player: Single<
        (&Exposure, &Msaa, Option<&Bloom>),
        (
            With<PlayerCamera>,
            Or<(Changed<Exposure>, Changed<Msaa>, Changed<Bloom>)>,
        ),
    >,
    camera: Single<Entity, With<ExportCamera>>,
) {
    let (exposure, msaa, bloom) = *player;
    let mut camera = commands.entity(*camera);
    camera.insert((*exposure, *msaa));
    if let Some(bloom) = bloom {
        camera.insert(bloom.clone());
    } else {
        camera.remove::<Bloom>();
    }
}

/// Renders one frame from the drawn gimbal pose and requests its readback. The
/// header travels on the readback's own entity, so frames cannot swap poses.
fn pose_frame(
    mut commands: Commands,
    mut export: ResMut<VisionExport>,
    session: Res<Session>,
    screen: Res<State<crate::loading::Screen>>,
    camera: Single<(&mut Camera, &mut Transform, &ExportCamera)>,
    pending: Query<(), With<FrameHeader>>,
) {
    let (mut camera, mut transform, ExportCamera(image)) = camera.into_inner();
    let chassis = session
        .presented_chassis()
        .filter(|_| *screen.get() == crate::loading::Screen::InMatch);
    let Some(chassis) = chassis else {
        camera.is_active = false;
        return;
    };
    let lens = camera_offset(&chassis.config);
    if !export.calibrated {
        let path = export.directory.join("extrinsics.json");
        if let Err(error) = std::fs::write(&path, extrinsics(lens).to_string()) {
            error!("cannot write {}: {error}", path.display());
        }
        export.calibrated = true;
    }
    if !export.latest.connected.load(Ordering::Relaxed) {
        camera.is_active = false;
        return;
    }
    let sequence = export.sequence;
    export.sequence += 1;
    camera.is_active = pending.iter().len() < IN_FLIGHT;
    if !camera.is_active {
        return;
    }
    let gimbal = drawn_gimbal(chassis);
    apply_pose(&mut transform, gimbal);
    *transform = transform.mul_transform(Transform::from_translation(lens));
    commands
        .spawn((
            FrameHeader {
                sequence,
                posed_unix_ns: unix_ns(),
                sim_time_ns: session.presentation_time_ns(),
                gimbal,
            },
            ReadbackOnce::texture(image.clone()),
        ))
        .observe(forward);
}

fn forward(
    mut frame: On<ReadbackComplete>,
    mut commands: Commands,
    headers: Query<&FrameHeader>,
    export: Res<VisionExport>,
) {
    let entity = frame.entity;
    if let Ok(header) = headers.get(entity) {
        export.latest.publish(Frame {
            header: *header,
            padded_rgba: std::mem::take(&mut frame.data),
        });
    }
    commands.entity(entity).despawn();
}

#[cfg(test)]
mod tests {
    use super::*;
    use bevy::camera::CameraProjection;

    fn header(sequence: u64) -> FrameHeader {
        FrameHeader {
            sequence,
            posed_unix_ns: sequence + 1,
            sim_time_ns: sequence + 2,
            gimbal: PoseFlu {
                translation_m: [sequence as f64, 0.0, 0.5],
                ..default()
            },
        }
    }

    #[test]
    fn intrinsics_and_extrinsics_match_the_rendered_projection() {
        let mut projection = PerspectiveProjection {
            fov: vertical_fov_rad(),
            near: 0.01,
            far: 300.0,
            ..default()
        };
        projection.update(WIDTH as f32, HEIGHT as f32);
        let clip_from_view = projection.get_clip_from_view();
        let lens = Vec3::new(0.01, 0.09, -0.05);
        let calibration = extrinsics(lens);
        let entry = |i: usize, j: usize| calibration["camera_to_imu"][i][j].as_f64().unwrap();
        let k = camera_matrix();
        // A point ahead, left and above the pivot, seen both ways.
        let point_flu = [4.0, 0.7, 0.5];
        let from_lens: [f64; 3] = std::array::from_fn(|i| {
            point_flu[i] - calibration["camera_in_imu_m"][i].as_f64().unwrap()
        });
        let camera: [f64; 3] =
            std::array::from_fn(|j| (0..3).map(|i| entry(i, j) * from_lens[i]).sum());
        let u = k[0][0] * camera[0] / camera[2] + k[0][2];
        let v = k[1][1] * camera[1] / camera[2] + k[1][2];
        assert!(u < f64::from(WIDTH) / 2.0 && v < f64::from(HEIGHT) / 2.0);

        let view = rm_sim_render::flu_position(point_flu) - lens;
        let ndc = clip_from_view.project_point3(view);
        let edge_u = (f64::from(ndc.x) + 1.0) / 2.0 * f64::from(WIDTH);
        let edge_v = (1.0 - f64::from(ndc.y)) / 2.0 * f64::from(HEIGHT);
        assert!((u - (edge_u - 0.5)).abs() < 1e-2, "{u} {edge_u}");
        assert!((v - (edge_v - 0.5)).abs() < 1e-2, "{v} {edge_v}");
    }

    #[test]
    fn header_layout_is_fixed() {
        let bytes = header(7).encode();
        assert_eq!(bytes.len(), FrameHeader::BYTES);
        assert_eq!(&bytes[..4], b"RMVF");
        assert_eq!(bytes[8..12], WIDTH.to_le_bytes());
        assert_eq!(bytes[16..24], 7_u64.to_le_bytes());
        assert_eq!(bytes[40..48], 7.0_f64.to_le_bytes());
        assert_eq!(bytes[64..72], 1.0_f64.to_le_bytes());
    }

    #[test]
    fn packing_strips_row_padding_and_swaps_channels() {
        // Three pixels per row pad to 256 bytes.
        let mut padded = vec![0xee; 512];
        for row in 0..2 {
            for x in 0..3 {
                let at = row * 256 + x * 4;
                padded[at..at + 4].copy_from_slice(&[1, 2, (10 * row + x) as u8, 255]);
            }
        }
        let mut bgr = vec![9; 5];
        pack_bgr(&padded, 3, &mut bgr);
        let expected = [0, 2, 1, 1, 2, 1, 2, 2, 1, 10, 2, 1, 11, 2, 1, 12, 2, 1];
        assert_eq!(bgr, expected);
    }

    #[test]
    fn out_of_order_readbacks_keep_their_own_pose_and_only_the_newest_waits() {
        let mut world = World::new();
        let latest = Arc::new(Latest::default());
        world.insert_resource(VisionExport {
            latest: latest.clone(),
            directory: default(),
            sequence: 0,
            calibrated: true,
        });
        let [first, second] =
            [1, 2].map(|sequence| world.spawn(header(sequence)).observe(forward).id());
        world.trigger(ReadbackComplete {
            entity: second,
            data: vec![2],
        });
        world.flush();
        let frame = latest.take();
        assert_eq!((frame.header, frame.padded_rgba), (header(2), vec![2]));
        world.trigger(ReadbackComplete {
            entity: first,
            data: vec![1],
        });
        latest.publish(Frame {
            header: header(3),
            padded_rgba: vec![3],
        });
        assert_eq!(latest.take().header, header(3));
        assert!(latest.slot.lock().unwrap().is_none());
        world.flush();
        assert!(world.get_entity(first).is_err());
    }
}
