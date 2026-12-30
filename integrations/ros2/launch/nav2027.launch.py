# SPDX-License-Identifier: MIT OR Apache-2.0
# Copyright (c) 2026 hxyulin <hxyulin@proton.me>
"""The real nav-2027 nodes on a Sentry of a running RMUC 2027 host.

scripts/with-nav.sh /path/to/nav-2027 ros2 launch launch/nav2027.launch.py robot:=0

The sensor bridge stands in for the Livox driver and the gimbal board's readings,
and control.py for the board's velocity commands. Everything else is what
robot.launch.py runs in match mode on a known field, and nothing gets the true pose.
Nav's stamps are wall time, so both bridges share one offset from simulation time.
"""
import json
import os
from pathlib import Path
import tempfile
import time
import urllib.request

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav_bringup.launch_parts import (Field, foxglove, map_server, nav_planner, place_finder, ROOT, trilio,
                                      trilio_config)

HERE = Path(__file__).resolve().parents[1]


def stamp_offset_ns(host):
    """Wall minus simulation time. The quickest of some replies has the least delay in it."""
    offsets = []
    for _ in range(25):
        with urllib.request.urlopen(f'http://{host}/api/clock', timeout=2) as reply:
            clock = json.load(reply)
        if clock['paused']:
            raise RuntimeError('the match is paused: nav-2027 runs on wall time and needs it running')
        offsets.append(time.time_ns() - clock['time_ns'])
        time.sleep(0.02)
    return min(offsets)


def start(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    host, robot = value('host'), int(value('robot'))
    bridge = Path(value('bridge'))
    if not bridge.is_file():
        raise RuntimeError(f'no sensor bridge {bridge}: run `pixi run build` in integrations/ros2')
    sensors = json.loads(Path(value('sensors')).read_text())
    with tempfile.NamedTemporaryFile('w', prefix='nav2027_sensors_', suffix='.json', delete=False) as config:
        json.dump({**sensors, 'robot': robot}, config)
    field = Field('rmuc2027')
    offset = str(stamp_offset_ns(host))
    libraries = f'{os.environ["CONDA_PREFIX"]}/lib'
    # Without either of these two nav-2027 would drive on nothing, so everything ends with them.
    return [
        ExecuteProcess(
            cmd=[str(bridge), '--host', host, '--sensor-config', config.name, '--frames', '0', '--reliable',
                 '--imu-unit', 'g', '--imu-frame-id', 'livox_frame', '--joint-topic', '/gimbal/joint_states',
                 '--stamp-offset-ns', offset],
            additional_env={name: f'{libraries}:{os.environ.get(name, "")}'.rstrip(':')
                            for name in ('LD_LIBRARY_PATH', 'DYLD_FALLBACK_LIBRARY_PATH')},
            name='sensor_bridge', output='screen', on_exit=Shutdown(reason='the sensor bridge ended')),
        ExecuteProcess(
            cmd=['python', str(HERE / 'scripts/control.py'), '--host', f'http://{host}', '--chassis', str(robot),
                 '--mode', 'gimbal', '--topic', '/cmd_vel', '--stamp-offset-ns', offset],
            name='control', output='screen', on_exit=Shutdown(reason='the control bridge ended')),
        trilio(trilio_config(ROOT / 'localization/match.toml', field), keep=True),
        Node(package='sentry_link', executable='chassis_odometry', output='screen',
             parameters=[str(Path(get_package_share_directory('sentry_link')) / 'config/sentry_link.yaml')]),
        map_server(field.map),
        place_finder(field.yaml, field.zone),
        nav_planner(field.yaml, max_speed=value('max_speed')),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', description="the Sentry's chassis ID on the host"),
        DeclareLaunchArgument('host', default_value='127.0.0.1:7780', description="the host's operator HTTP address"),
        DeclareLaunchArgument('bridge', default_value=str(HERE / '../../target/ros2/release/rm-sim-ros2')),
        DeclareLaunchArgument('sensors', default_value=str(HERE / 'config/nav2027-sensors.json'),
                              description='sensor configuration, whose robot is replaced'),
        DeclareLaunchArgument('max_speed', default_value='', description="m/s, for the planner. Empty is its own"),
        OpaqueFunction(function=start),
        *foxglove(),
    ])
