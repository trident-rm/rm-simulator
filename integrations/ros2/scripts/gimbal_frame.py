# SPDX-License-Identifier: MIT OR Apache-2.0
# Copyright (c) 2026 hxyulin <hxyulin@proton.me>
"""What the gimbal board does with a navigation velocity. No ROS, HTTP or clock here.

The planner's velocity is in base_link, whose x axis points where the gimbal does,
not where the chassis does. The board turns it into the world with the heading that
the gimbal had at the command's stamp. Stamps are integer nanoseconds.
"""
from collections import deque
import math

HISTORY_NS = 1_000_000_000
AHEAD_NS = 20_000_000  # past the newest heading that still reads as the newest, as on the board


def rotate(angle, x, y):
    """Turn a planar vector counterclockwise by `angle` radians."""
    c, s = math.cos(angle), math.sin(angle)
    return c * x - s * y, s * x + c * y


class GimbalFrame:
    """Recent gimbal headings, and velocities turned with them."""

    def __init__(self, stamp_offset_ns=0):
        self._offset_ns = stamp_offset_ns
        self._headings = deque()

    def heading(self, stamp_ns, heading_rad):
        """Add a heading. One that is not newer than the last is ignored."""
        if self._headings and stamp_ns <= self._headings[-1][0]:
            return
        self._headings.append((stamp_ns, heading_rad))
        while self._headings[0][0] < stamp_ns - HISTORY_NS:
            self._headings.popleft()

    def at(self, stamp_ns):
        """The heading at a stamp, the short way round between samples, or None outside the history."""
        if not self._headings:
            return None
        after = self._headings[-1]
        if stamp_ns >= after[0]:
            return after[1] if stamp_ns - after[0] <= AHEAD_NS else None
        for sample in reversed(self._headings):
            if stamp_ns >= sample[0]:
                turn = math.remainder(after[1] - sample[1], math.tau)
                return sample[1] + turn * (stamp_ns - sample[0]) / (after[0] - sample[0])
            after = sample
        return None

    def command(self, stamp_ns, x, y):
        """Arena velocity and simulation time of a base_link velocity.

        A stop needs no heading. Its time is never after the newest heading, because the host
        refuses samples from its future, and an older time only ends the lease sooner.
        """
        if not self._headings:
            raise ValueError("no gimbal heading yet")
        velocity = (0.0, 0.0)
        if x or y:
            heading = self.at(stamp_ns)
            if heading is None:
                raise ValueError("no gimbal heading at the command's stamp")
            velocity = rotate(heading, x, y)
        sim_ns = min(stamp_ns, self._headings[-1][0]) - self._offset_ns
        if sim_ns < 0:
            raise ValueError("command stamp precedes the simulation")
        return velocity, sim_ns
