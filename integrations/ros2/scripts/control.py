#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
# Copyright (c) 2026 hxyulin <hxyulin@proton.me>
"""Bridge stamped ROS velocity commands into an existing game's operator HTTP API.

This low-rate prototype owns no world. One pending command is retained, and each
ROS message is submitted once; timers never renew a stale command's lease.
"""
import argparse
import json
import math
import time
import urllib.error
import urllib.request

from control_io import ClockWorker, CommandWorker
from gimbal_frame import GimbalFrame


def motion(mode, x, y, yaw_rate):
    """Convert ROS planar components into the server's explicit motion modes."""
    if not all(math.isfinite(v) for v in (x, y, yaw_rate)):
        raise ValueError("nonfinite velocity")
    if math.hypot(x, y) > 6 or abs(yaw_rate) > 4:
        raise ValueError("velocity exceeds adapter limits")
    if mode == "heading" and yaw_rate != 0:
        raise ValueError("heading mode derives yaw rate; angular.z must be zero")
    if mode == "heading" and (x != 0 or y != 0):
        return {
            "HeadingVector": {"direction_world": [x, y], "speed_m_s": math.hypot(x, y)}
        }
    kind = "BodyVelocity" if mode == "body" else "WorldVelocity"
    return {kind: {"velocity_m_s": [x, y], "yaw_rate_rad_s": yaw_rate}}


def stamp_ns(msg):
    """A stamped message's time in nanoseconds."""
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


def request(base, path, payload=None):
    """One bounded HTTP operation; do not blindly retry rejected motion."""
    data = None if payload is None else json.dumps(payload, allow_nan=False).encode()
    req = urllib.request.Request(
        base + path, data=data, headers={"Content-Type": "application/json"}
    )
    try:
        with urllib.request.urlopen(req, timeout=0.2) as response:
            return json.load(response)
    except urllib.error.HTTPError as error:
        raise OSError(
            f"HTTP {error.code}: {error.read().decode('utf-8', errors='replace')}"
        ) from error


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="http://127.0.0.1:7780")
    parser.add_argument("--chassis", type=int, required=True)
    parser.add_argument(
        "--lease-id",
        type=int,
        default=time.time_ns(),
        help="Must exceed previous lease for this chassis",
    )
    parser.add_argument(
        "--mode", choices=["body", "world", "heading", "gimbal"], default="heading"
    )
    parser.add_argument(
        "--heading-topic",
        default="/gimbal/heading",
        help="Gimbal mode: the sensor bridge's gimbal headings",
    )
    parser.add_argument(
        "--stamp-offset-ns",
        type=int,
        default=0,
        help="Gimbal mode: published stamps minus simulation time, as in the sensor bridge",
    )
    parser.add_argument("--topic", default="/sentry/cmd_vel")
    parser.add_argument(
        "--frame-id", help="Expected body or world frame; default base_link or map"
    )
    parser.add_argument(
        "--publish-clock",
        action="store_true",
        help="Become the single match /clock publisher",
    )
    args = parser.parse_args()
    if not 0 < args.lease_id < 2**64 or args.chassis < 0:
        parser.error(
            "chassis must be nonnegative and lease-id must be a nonzero uint64"
        )
    if args.mode == "gimbal" and args.publish_clock:
        parser.error("gimbal mode does not publish /clock")
    frame_id = args.frame_id or ("base_link" if args.mode in ("body", "gimbal") else "map")

    import rclpy
    from geometry_msgs.msg import QuaternionStamped, TwistStamped
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock

    initial = request(args.host, f"/api/control/{args.chassis}")
    body = initial["chassis"]
    if initial["paused"] or body["defeated"]:
        raise RuntimeError("select a live chassis in an unpaused match")
    rclpy.init(args=[])
    node = rclpy.create_node("rm_simulator_control")
    clock = (
        node.create_publisher(Clock, "/clock", qos_profile_sensor_data)
        if args.publish_clock
        else None
    )
    epoch = initial["input_epoch"]
    revision = body["placement_revision"]
    pending = None
    sequence = 0
    armed = True
    gimbal = GimbalFrame(args.stamp_offset_ns) if args.mode == "gimbal" else None
    commands = CommandWorker(
        lambda command: request(args.host, "/api/command", command)
    )
    clocks = (
        ClockWorker(lambda: request(args.host, "/api/clock"))
        if clock is not None
        else None
    )
    reported_clock_error = None

    def receive(msg):
        nonlocal pending, sequence
        if not armed:
            return
        try:
            if msg.header.frame_id != frame_id:
                raise ValueError(f"expected command frame {frame_id!r}")
            if any(
                v != 0
                for v in (msg.twist.linear.z, msg.twist.angular.x, msg.twist.angular.y)
            ):
                raise ValueError(
                    "only planar x/y velocity and z yaw rate are supported"
                )
            velocity = msg.twist.linear.x, msg.twist.linear.y
            sampled_ns = stamp_ns(msg)
            if gimbal is not None:
                velocity, sampled_ns = gimbal.command(sampled_ns, *velocity)
            command = motion(args.mode, *velocity, msg.twist.angular.z)
            sequence += 1
            pending = {
                "ExternalDrive": {
                    "chassis": args.chassis,
                    "input": {
                        "lease_id": args.lease_id,
                        "sequence": sequence,
                        "sampled_time_ns": sampled_ns,
                        "input_epoch": epoch,
                        "placement_revision": revision,
                        "motion": command,
                    },
                }
            }
        except ValueError as error:
            node.get_logger().warning(str(error), throttle_duration_sec=2.0)

    def turned(msg):
        q = msg.quaternion
        gimbal.heading(stamp_ns(msg), 2 * math.atan2(q.z, q.w))

    def pump():
        nonlocal pending, armed, reported_clock_error
        error = commands.take_error()
        if error is not None:
            armed = False
            pending = None
            node.get_logger().error(
                f"Control disarmed: {error}; restart with a newer lease after checking the game"
            )
        if clocks is not None:
            status, error = clocks.take()
            if error is not None and error != reported_clock_error:
                node.get_logger().warning(f"Clock polling failed: {error}")
                reported_clock_error = error
            if status is not None:
                reported_clock_error = None
                msg = Clock()
                msg.clock.sec, msg.clock.nanosec = divmod(
                    status["time_ns"], 1_000_000_000
                )
                clock.publish(msg)
        if armed and pending is not None:
            command, pending = pending, None
            commands.submit(command)

    node.create_subscription(TwistStamped, args.topic, receive, qos_profile_sensor_data)
    if gimbal is not None:
        node.create_subscription(
            QuaternionStamped, args.heading_topic, turned, qos_profile_sensor_data
        )
    # Navigation that models the chassis' delay needs its commands sent soon.
    node.create_timer(0.05 if gimbal is None else 0.01, pump)
    node.get_logger().info(
        f"{args.mode} control: chassis {args.chassis}, lease {args.lease_id}, frame {frame_id}"
    )
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Finish any in-flight drive before issuing release. No callbacks run here.
        commands.close()
        if clocks is not None:
            clocks.close()
        try:
            request(
                args.host,
                "/api/command",
                {
                    "ReleaseExternalDrive": {
                        "chassis": args.chassis,
                        "lease_id": args.lease_id,
                    }
                },
            )
        except (OSError, ValueError):
            pass  # Host timeout remains authoritative if release cannot be delivered.
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
