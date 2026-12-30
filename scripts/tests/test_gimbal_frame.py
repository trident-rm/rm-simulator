# SPDX-License-Identifier: MIT OR Apache-2.0
# Copyright (c) 2026 hxyulin <hxyulin@proton.me>
"""ROS-free checks of the navigation velocity's frame and stamp."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "integrations/ros2/scripts"))
from control import motion  # noqa: E402
from gimbal_frame import GimbalFrame  # noqa: E402

MS = 1_000_000
OFFSET = 1_800_000_000_000_000_000


class GimbalFrameTest(unittest.TestCase):
    def near(self, seen, wanted):
        for a, b in zip(seen, wanted, strict=True):
            self.assertAlmostEqual(a, b)

    def frame(self, *samples):
        frame = GimbalFrame(OFFSET)
        for ms, heading in samples:
            frame.heading(OFFSET + ms * MS, heading)
        return frame

    def test_velocity_follows_the_gimbal_and_stamps_return_to_simulation_time(self):
        frame = self.frame((1000, math.pi / 2), (1010, math.pi / 2))
        velocity, sim_ns = frame.command(OFFSET + 1005 * MS, 1.0, 0.5)
        self.near(velocity, (-0.5, 1.0))
        self.assertEqual(sim_ns, 1005 * MS)
        self.assertEqual(
            motion("gimbal", 1.0, 0.0, 0.0),
            {"WorldVelocity": {"velocity_m_s": [1.0, 0.0], "yaw_rate_rad_s": 0.0}},
        )

    def test_the_heading_is_the_one_at_the_stamp_across_pi(self):
        frame = self.frame((1000, math.pi - 0.1), (1010, -math.pi + 0.1), (1020, 0.0))
        velocity, _ = frame.command(OFFSET + 1005 * MS, 1.0, 0.0)
        self.near(velocity, (-1.0, 0.0))

    def test_an_unknown_heading_refuses_motion_but_never_a_stop(self):
        with self.assertRaises(ValueError):
            GimbalFrame().command(1, 0.0, 0.0)
        frame = self.frame((1000, 0.3), (1010, 0.3))
        for ms in (999, 1031):
            with self.assertRaises(ValueError):
                frame.command(OFFSET + ms * MS, 1.0, 0.0)
        # The host refuses samples from its future.
        self.assertEqual(frame.command(OFFSET + 1100 * MS, 0.0, 0.0), ((0.0, 0.0), 1010 * MS))
        self.assertEqual(frame.command(OFFSET + 1025 * MS, 1.0, 0.0)[1], 1010 * MS)
        with self.assertRaises(ValueError):
            frame.command(1010 * MS, 0.0, 0.0)

    def test_late_and_repeated_headings_are_ignored(self):
        frame = self.frame((1000, 0.1), (1010, 0.2), (1010, 9.0), (1005, 9.0))
        self.assertAlmostEqual(frame.at(OFFSET + 1010 * MS), 0.2)


if __name__ == "__main__":
    unittest.main()
