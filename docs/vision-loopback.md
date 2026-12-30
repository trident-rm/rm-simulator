<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
<!-- Copyright (c) 2026 hxyulin <hxyulin@proton.me> -->
# Vision loopback

The optional `vision-loopback` Cargo feature connects the app to an external
vision program on the same Unix machine. Nothing changes without its flags, and
only Unix sockets readable by the current user are opened.

```sh
cargo run --release -p rm-sim-app --features vision-loopback -- \
  --play --window-mode headless --headless-fps 120 --vision-export /tmp/vision
```

## Camera frames

`--vision-export DIR` draws a second view of the match from a camera fixed to
your gimbal and writes three files:

| File | Contents |
|---|---|
| `intrinsics.json` | 1440 x 1080 pinhole matrix with a 1774 px focal length and zero distortion |
| `extrinsics.json` | Camera-to-gimbal rotation and lens position in the gimbal frame, in metres |
| `frames.sock` | Unix stream socket carrying frames to one reader |

The view has no HUD or overlays. The camera renders only during a match while a
reader is connected.

Each frame is a 96-byte little-endian header followed by packed 8-bit BGR rows:

| Offset | Type | Field |
|---|---|---|
| 0 | 4 bytes | `RMVF` |
| 4 | `u32` | Format version, 1 |
| 8 | 2 x `u32` | Width and height |
| 16 | `u64` | Sequence, counting every camera pose |
| 24 | `u64` | Unix time in ns when the camera was posed |
| 32 | `u64` | Drawn simulation time in ns |
| 40 | 3 x `f64` | Gimbal pivot in world FLU metres |
| 64 | 4 x `f64` | Gimbal rotation to world FLU, wxyz |

The pose is the one that drew that frame. A gap in the sequence is a dropped
frame. At most four GPU readbacks are in flight and one finished frame waits for
the socket, so a slow reader loses frames instead of slowing the app.

`scripts/vision-export-probe.py DIR` measures rate, drops and latency, and
`--png FILE` saves the last frame.

One-minute release runs on an Apple Silicon Mac, with one enemy in view:

| Frame limit | Rate | Dropped | Pose to receipt p50 / p95 / max |
|---|---|---|---|
| `--headless-fps 120` | 96.0 FPS | 0 | 27.3 / 29.4 / 32.3 ms |
| `--headless-fps 0` | 130.9 FPS | 50% | 21.4 / 22.6 / 31.0 ms |

The image has no exposure time, motion blur, sensor noise or lens distortion.
It uses the game's exposure, tone mapping and bloom.

## Gimbal board

`--vision-link` adds `link.sock`, which emulates the gimbal board of the
vision-2027 program. It speaks that program's link protocol 4.3 to one client at
a time. Each packet follows one length byte.

- IMU and gimbal samples carry exact 1 ms stamps on the board clock. They
  interpolate the drawn poses and leave about 20 ms late, so they never
  extrapolate. Keep the frame rate above 60 FPS.
- Robot status reports your team, the weapon's muzzle speed and the mode.
- Accepted aim replaces the pilot's aim and reaches the host as ordinary input,
  so the host still checks ownership and limits. The gimbal holds its last aim
  once a command is 50 ms old.
- Fire requests are counted and ignored.

`--vision-sweep-s S` sweeps the gimbal for S seconds in idle mode after the
vision program connects, then asks it to aim. `--vision-truth FILE` writes
simulator truth for scoring. The vision program never receives it.

vision-2027 needs its `--external DIR` option, which replaces the camera and the
USB board with these sockets. Start the simulator and wait for the match to
load. Copy the program's `config/example.toml` into the export directory, then
set `capture_latency_ms = 0.0` and `muzzle_offset_m = [0.35, 0.0, 0.0]`, and
make the model paths absolute.

```sh
rm-simulator --play --window-mode headless --headless-fps 120 --no-referee \
  --vision-export /tmp/vision --vision-link --vision-sweep-s 20
vision /tmp/vision/robot.toml --external /tmp/vision \
  --detector yolo_0526 --tracker ekf
```

Differences from a real robot:

- Frames arrive about 27 ms after their pose. A real camera takes about 5 ms.
- IMU samples have no noise, bias or clock drift. Motor torque is always zero.
- The simulator draws the two light bars of a small plate 130 mm apart, and
  vision-2027 assumes 135 mm. It therefore overestimates range by about 3%.
- Other robots are drawn slightly in the past, so moving targets lag.
