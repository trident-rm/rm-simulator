#!/usr/bin/env python3
# SPDX-License-Identifier: MIT OR Apache-2.0
# Copyright (c) 2026 hxyulin <hxyulin@proton.me>
"""Let nav-2027 drive a Sentry in a headless RMUC 2027 match, and judge it by the host's truth.

scripts/with-nav.sh /path/to/nav-2027 python scripts/nav2027_drive.py [--gimbal-deg 90] [--team Blue]

Three goals on flat ground, 30 s of rest at the last, then a drive during which /cmd_vel falls silent. Starts and ends its
own host and nav-2027, on loopback and a ROS domain of its own. Nav never sees the truth. This is
a real-time test: run it on a quiet machine.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import threading
import time

from control import request, stamp_ns

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE.parents[1]
# In nav's map, where our own side is at negative x for either colour. That is the arena's own
# frame for blue, and turned by half a turn for red.
START = -10.25, 0.0
GOALS = (-9.3, 2.0), (-5.8, 1.6), (-9.3, -2.0)
CUT_GOAL = -5.8, 1.6
TOLERANCE = 0.25  # m
GOAL_TIMEOUT = 40.0  # s
MAX_SILENCE = 0.3  # s without /chassis/odometry
MAX_COMMAND = 0.25  # s from the last /cmd_vel to the end of the drive command
STILL, MOVING = 0.05, 0.7  # m/s
STAND_NS = 500_000_000  # it stands when it was still for this long
SETTLE = 3.0  # s for that once nav says that it arrived
REST, MAX_DRIFT = 30.0, 0.05  # s and m, resting at a goal on the 2.2 degree floor


class Truth:
    """The host's own state of the Sentry, polled on a thread."""

    def __init__(self, host, robot):
        self.host, self.robot, self.period = host, robot, 0.05
        self.samples, self.offset_ns, self.stop = [], None, threading.Event()
        self.error = None
        self.poll()
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def poll(self):
        state = request(self.host, "/api/state")
        wall = time.time_ns()
        body = next(c for c in state["field"]["chassis"] if c["id"] == self.robot)
        now = state["field"]["time_ns"]
        offset = wall - now
        self.offset_ns = offset if self.offset_ns is None else min(offset, self.offset_ns)
        command = body["command"]
        self.samples.append({
            "ns": now, "wall_ns": wall, "at": body["pose"]["translation_m"], "aim": body["held_aim_rad"],
            "speed": math.hypot(*body["velocity_m_s"][:2]), "yaw": yaw_of(body["pose"]["rotation_wxyz"]),
            "driven": any(command[k] != 0 for k in ("forward_m_s", "left_m_s", "yaw_rate_rad_s")),
        })

    def run(self):
        while not self.stop.wait(self.period):
            try:
                self.poll()
            except (OSError, ValueError, StopIteration) as error:
                self.error = str(error)

    @property
    def last(self):
        return self.samples[-1]


def yaw_of(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def descendants(pid):
    """Process ID and command of everything that `pid` started."""
    rows = [line.split(None, 2) for line in subprocess.run(
        ["ps", "-axo", "pid=,ppid=,command="], capture_output=True, text=True, check=True).stdout.splitlines()]
    found, parents = [], {pid}
    while True:
        new = [(int(p), c) for p, parent, c in rows if int(parent) in parents and int(p) not in {q for q, _ in found}]
        if not new:
            return found
        found += new
        parents = {p for p, _ in new}


def end(process, children=()):
    """SIGINT, as Ctrl-C, then SIGKILL for whatever is left."""
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(15)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
    for pid, _ in children:
        try:
            os.kill(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--gimbal-deg", type=float, default=0.0, help="gimbal yaw relative to the chassis")
    parser.add_argument("--team", choices=["Red", "Blue"], default="Red")
    parser.add_argument("--server-bin", type=Path, default=ROOT / "target/nix/release/rm-sim-server")
    parser.add_argument("--bridge", type=Path, default=ROOT / "target/ros2/release/rm-sim-ros2")
    parser.add_argument("--domain-id", type=int, default=87)
    parser.add_argument("--log-dir", type=Path, help="keep the logs of the host and of nav-2027 here")
    parser.add_argument("--truth-period", type=float, default=0.05, help="s between two polls of the host's state")
    args = parser.parse_args()
    os.environ["ROS_DOMAIN_ID"] = str(args.domain_id)

    import rclpy
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from nav_msgs.msg import Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    from std_msgs.msg import Bool

    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        address = f"127.0.0.1:{sock.getsockname()[1]}"
    host = "http://" + address
    logs = args.log_dir or Path(tempfile.mkdtemp(prefix="nav2027_drive_"))
    logs.mkdir(parents=True, exist_ok=True)
    turn = -1 if args.team == "Red" else 1
    results, failures = {"team": args.team, "gimbal_deg": args.gimbal_deg, "load": [os.getloadavg()[0]]}, []

    def check(name, passed, **values):
        results[name] = {"pass": bool(passed), **values}
        if not passed:
            failures.append(name)

    server = nav = node = truth = None
    imu, odometry, commands = [], [], []
    server_log, nav_log = open(logs / "host.log", "w+"), open(logs / "nav.log", "w+")
    try:
        server = subprocess.Popen(
            [str(args.server_bin.resolve()), "--cad-assets", str(ROOT / "field-2027"), "--no-lobby",
             "--listen", "127.0.0.1:0", "--http", address], cwd=ROOT, stdout=server_log, stderr=subprocess.STDOUT)
        deadline = time.monotonic() + 60
        while True:
            try:
                request(host, "/api/clock")
                break
            except OSError:
                if server.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError("the host did not start") from None
                time.sleep(0.2)

        def command(payload):
            request(host, "/api/command", payload)

        heading = 0.0 if turn == 1 else math.pi
        command({"SpawnSentry": {"team": args.team, "position_m": [turn * START[0], turn * START[1], 1.0],
                                 "yaw_deg": math.degrees(heading)}})
        time.sleep(0.2)
        robot = max(c["id"] for c in request(host, "/api/state")["field"]["chassis"])
        command({"SetSentryAutoAim": {"chassis": robot, "enabled": False}})
        aim = math.remainder(heading + math.radians(args.gimbal_deg), math.tau)
        command({"Chassis": {"chassis": robot, "command": {
            "forward_m_s": 0.0, "left_m_s": 0.0, "yaw_rate_rad_s": 0.0, "aim_yaw_rad": aim, "aim_pitch_rad": 0.0}}})
        command({"Referee": "StartMatch"})
        time.sleep(6.5)     # the countdown takes 5 s
        truth = Truth(host, robot)
        truth.period = args.truth_period

        rclpy.init(args=[])
        node = rclpy.create_node("nav2027_drive")
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        seen = {"known": False, "arrived": False, "left": True}

        def on_arrived(message):
            seen["arrived"] = message.data
            seen["left"] |= not message.data

        node.create_subscription(Bool, "/nav/place_known", lambda m: seen.update(known=m.data), latched)
        node.create_subscription(Bool, "/nav/arrived", on_arrived, latched)
        node.create_subscription(Imu, "/livox/imu", lambda m: imu.append(stamp_ns(m)), 1000)
        node.create_subscription(Odometry, "/chassis/odometry", lambda m: odometry.append((time.time_ns(), stamp_ns(m))),
                                 QoSProfile(depth=200))
        node.create_subscription(TwistStamped, "/cmd_vel", lambda m: commands.append(
            (time.time_ns(), stamp_ns(m), math.hypot(m.twist.linear.x, m.twist.linear.y),
             m.twist.linear.x, m.twist.linear.y)), qos_profile_sensor_data)
        goal_pub = node.create_publisher(PoseStamped, "/goal_pose", 1)

        nav = subprocess.Popen(["ros2", "launch", str(HERE / "launch/nav2027.launch.py"), f"robot:={robot}",
                                f"host:={address}", f"bridge:={args.bridge.resolve()}"], stdout=nav_log, stderr=subprocess.STDOUT, start_new_session=True)

        def spin(seconds, until=lambda: False):
            finish = time.monotonic() + seconds
            while time.monotonic() < finish and not until():
                rclpy.spin_once(node, timeout_sec=0.01)
                if nav.poll() is not None:
                    raise RuntimeError("nav-2027 or a bridge ended")
                if server.poll() is not None:
                    raise RuntimeError("the host ended")
            return until()

        def send(goal):
            # Nav only says so when it changes: it cannot leave a goal that it is not at.
            seen.update(left=not seen["arrived"], arrived=False)
            message = PoseStamped()
            message.header.frame_id = "map"
            message.header.stamp = node.get_clock().now().to_msg()
            message.pose.position.x, message.pose.position.y = goal
            message.pose.orientation.w = 1.0
            goal_pub.publish(message)

        def away(goal):
            x, y, _ = truth.last["at"]
            return math.hypot(turn * x - goal[0], turn * y - goal[1])

        begin = time.monotonic()
        if not spin(60, lambda: seen["known"] and odometry and commands):
            raise RuntimeError("nav-2027 did not find its place within 60 s")
        results["place_known_s"] = round(time.monotonic() - begin, 1)
        spin(1.0)
        yaw = math.degrees(math.remainder(truth.last["aim"][0] - truth.last["yaw"], math.tau))
        check("gimbal", abs(math.remainder(yaw - args.gimbal_deg, 360)) < 2 and abs(truth.last["aim"][1]) < 1e-3,
              relative_yaw_deg=round(yaw, 2), pitch_rad=truth.last["aim"][1])

        for number, goal in enumerate(GOALS, 1):
            before = away(goal)
            send(goal)
            begin = time.monotonic()
            arrived = spin(GOAL_TIMEOUT, lambda: seen["arrived"] and seen["left"])
            seconds = time.monotonic() - begin
            # Nav says that it arrived, and then steers for up to 2 s until it stands at the goal.
            told = truth.last["ns"]

            def stands():
                latest = truth.last["ns"]
                recent = [s["speed"] for s in truth.samples[-60:] if s["ns"] >= latest - STAND_NS]
                return latest - told >= STAND_NS and max(recent) < STILL

            stood = spin(SETTLE, stands)
            check(f"goal_{number}", arrived and stood and away(goal) <= TOLERANCE, goal=goal,
                  from_m=round(before, 2), seconds=round(seconds, 1), stood_after_s=round((truth.last["ns"] - told) * 1e-9, 2),
                  error_m=round(away(goal), 3), speed_m_s=round(truth.last["speed"], 3))
        yaw = math.degrees(math.remainder(truth.last["aim"][0] - truth.last["yaw"], math.tau))
        results["gimbal"]["relative_yaw_after_deg"] = round(yaw, 2)

        begin, rest = truth.last["at"], len(truth.samples)
        spin(REST)
        rested = truth.samples[rest:]
        drift = max(math.dist(s["at"][:2], begin[:2]) for s in rested)
        check("rest", drift <= MAX_DRIFT, seconds=REST, drift_m=round(drift, 4),
              end_error_m=round(away(GOALS[-1]), 3), driven_share=round(sum(s["driven"] for s in rested) / len(rested), 2))

        send(CUT_GOAL)
        if not spin(15, lambda: truth.last["speed"] > MOVING):
            raise RuntimeError("the robot did not set off for the cut")
        planner = [pid for pid, name in descendants(nav.pid) if "/nav_planner/nav_planner" in name.split()[0]]
        if len(planner) != 1:
            raise RuntimeError(f"found {len(planner)} planners to silence")
        truth.period = 0.01
        os.kill(planner[0], signal.SIGSTOP)
        cut = time.time_ns()
        spin(2.5)
        last_ns, last_stamp, last_speed = commands[-1][:3]
        after = [s for s in truth.samples if s["wall_ns"] >= cut]
        ended = next((s for s in after if not s["driven"]), None)
        still = next((s for s in after if s["speed"] < STILL), None)
        silence = (ended["ns"] + truth.offset_ns - last_ns) * 1e-9 if ended else math.inf
        crept = max(s["speed"] for s in after if s["ns"] > still["ns"] + 300_000_000) if still else math.inf
        check("cut", ended and still and last_speed > 0 and silence <= MAX_COMMAND and crept < STILL
              and not any(s["driven"] for s in after if s["ns"] >= ended["ns"]),
              command_ended_s=round(silence, 3), after_its_stamp_s=round(silence + (last_ns - last_stamp) * 1e-9, 3),
              still_s=round((still["ns"] + truth.offset_ns - last_ns) * 1e-9, 3) if still else None,
              speed_before_m_s=round(after[0]["speed"], 2),
              braked_over_m=round(math.dist(after[0]["at"][:2], after[-1]["at"][:2]), 2))

        gaps = [b - a for a, b in zip(imu, imu[1:])]
        text = (logs / "nav.log").read_text(errors="replace")
        complaints = [line for line in text.splitlines() if "Sensor dropped" in line or "Sensor packet" in line]
        check("sensors", len(gaps) > 1000 and set(gaps) == {5_000_000} and not complaints, imu_samples=len(imu),
              wrong_gaps=sum(g != 5_000_000 for g in gaps), complaints=complaints[:5])
        pauses = [(b[0] - a[0]) * 1e-9 for a, b in zip(odometry, odometry[1:])]
        stamps = [(b[1] - a[1]) * 1e-9 for a, b in zip(odometry, odometry[1:])]
        check("odometry", pauses and max(pauses) <= MAX_SILENCE and max(stamps) <= MAX_SILENCE, messages=len(odometry),
              longest_pause_s=round(max(pauses), 3), longest_stamp_gap_s=round(max(stamps), 3))
        delays = sorted((received - stamp) * 1e-6 for received, stamp in odometry)
        results["odometry"]["delay_ms"] = {"median": round(delays[len(delays) // 2], 1), "max": round(delays[-1], 1)}
        first, last = truth.samples[0], truth.last
        results["real_time_factor"] = round((last["ns"] - first["ns"]) / (last["wall_ns"] - first["wall_ns"]), 4)
        if truth.error:
            results["truth_error"] = truth.error
    except (RuntimeError, OSError) as error:
        failures.append(str(error))
    finally:
        results["load"].append(os.getloadavg()[0])
        if truth is not None:
            truth.stop.set()
            truth.thread.join()
            (logs / "truth.jsonl").write_text("".join(json.dumps(s) + "\n" for s in truth.samples))
            (logs / "commands.jsonl").write_text("".join(json.dumps(c) + "\n" for c in commands))
        if nav is not None:
            children = descendants(nav.pid)
            for pid, _ in children:     # a stopped planner cannot end
                try:
                    os.kill(pid, signal.SIGCONT)
                except ProcessLookupError:
                    pass
            end(nav, children)
        if server is not None:
            end(server)
        if node is not None:
            node.destroy_node()
            rclpy.try_shutdown()
    print(json.dumps(results, indent=1))
    print(f"logs: {logs}")
    print("FAIL: " + ", ".join(failures) if failures else "PASS")
    raise SystemExit(bool(failures))


if __name__ == "__main__":
    main()
