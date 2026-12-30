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
