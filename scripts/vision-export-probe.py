#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
# Copyright (c) 2026 hxyulin <hxyulin@proton.me>
"""Measure `--vision-export` frame rate, pose-to-receipt latency and drops."""

import argparse
import json
import socket
import struct
import time
import zlib
from pathlib import Path

HEADER = struct.Struct("<4s3I3Q7d")


def percentile(values, fraction):
    ordered = sorted(values)
    return ordered[min(int(len(ordered) * fraction), len(ordered) - 1)]


def spread(values):
    return {
        "p50": round(percentile(values, 0.5), 2),
        "p95": round(percentile(values, 0.95), 2),
        "p99": round(percentile(values, 0.99), 2),
        "max": round(max(values), 2),
    }


def receive(stream, view):
    while len(view):
        count = stream.recv_into(view)
        if not count:
            raise EOFError("the simulator closed the stream")
        view = view[count:]


def write_png(path, width, height, bgr):
    rows = bytearray()
    for y in range(height):
        row = bytearray(bgr[y * width * 3 : (y + 1) * width * 3])
        row[0::3], row[2::3] = row[2::3], row[0::3]
        rows += b"\0" + row

    def chunk(kind, body):
        crc = zlib.crc32(kind + body)
        return struct.pack(">I", len(body)) + kind + body + struct.pack(">I", crc)

    shape = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    data = chunk(b"IHDR", shape) + chunk(b"IDAT", zlib.compress(bytes(rows), 6))
    path.write_bytes(b"\x89PNG\r\n\x1a\n" + data + chunk(b"IEND", b""))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, help="the --vision-export directory")
    parser.add_argument("--seconds", type=float, default=60.0)
    parser.add_argument("--warmup", type=float, default=2.0)
    parser.add_argument("--png", type=Path, help="save the last frame here")
    args = parser.parse_args()

    stream = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    stream.connect(str(args.directory / "frames.sock"))
    header = bytearray(HEADER.size)
    pixels = bytearray()
    first = last = None
    received = 0
    latencies, gaps, sim_steps = [], [], []
    start = time.monotonic() + args.warmup
    while time.monotonic() < start + args.seconds:
        receive(stream, memoryview(header))
        magic, version, width, height, sequence, posed_ns, sim_ns, *_ = HEADER.unpack(
            header
        )
        if magic != b"RMVF" or version != 1:
            raise ValueError("not a version 1 vision export stream")
        if len(pixels) != width * height * 3:
            pixels = bytearray(width * height * 3)
        receive(stream, memoryview(pixels))
        now_ns = time.time_ns()
        if time.monotonic() < start:
            continue
        latencies.append((now_ns - posed_ns) / 1e6)
        if last is not None:
            gaps.append((posed_ns - last[1]) / 1e6)
            sim_steps.append((sim_ns - last[2]) / 1e6)
        first = first or (sequence, posed_ns)
        last = (sequence, posed_ns, sim_ns)
        received += 1
    if received < 2:
        raise SystemExit("fewer than two frames arrived")
    offered = last[0] - first[0] + 1
    seconds = (last[1] - first[1]) / 1e9
    print(
        json.dumps(
            {
                "seconds": round(seconds, 2),
                "frames": received,
                "fps": round((received - 1) / seconds, 2),
                "dropped": offered - received,
                "dropped_percent": round(100 * (offered - received) / offered, 2),
                "pose_to_receipt_ms": spread(latencies),
                "frame_interval_ms": spread(gaps),
                "sim_time_step_ms": spread(sim_steps),
            }
        )
    )
    if args.png:
        write_png(args.png, width, height, pixels)


if __name__ == "__main__":
    main()
