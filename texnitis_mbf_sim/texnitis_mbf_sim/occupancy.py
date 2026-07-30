# Copyright 2026 Nyanziba
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.


"""Minimal occupancy grid wrapper used for collision detection in the sim.

We do not depend on `nav_msgs/OccupancyGrid` here so the file stays unit
testable without a ROS install. The `flat_world_sim_node` adapts a live
OccupancyGrid into this struct in O(1) (zero-copy by reference to the
underlying buffer).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence


@dataclass
class OccupancyMap:
    """Occupancy grid in map frame (origin at lower-left, +x right, +y up).

    `data` is row-major with row 0 = world y == origin_y. Cell values follow
    the ROS convention: -1 unknown, 0 free, 100 lethal. We treat anything
    `>= occupied_threshold` (default 65) as a collision.
    """

    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
    data: Sequence[int]
    occupied_threshold: int = 65

    def world_to_map(self, world_x: float, world_y: float) -> tuple[int, int]:
        col = int(math.floor((world_x - self.origin_x) / self.resolution))
        row = int(math.floor((world_y - self.origin_y) / self.resolution))
        return col, row

    def in_bounds(self, col: int, row: int) -> bool:
        return 0 <= col < self.width and 0 <= row < self.height

    def is_occupied(self, world_x: float, world_y: float) -> bool:
        """Return True if (world_x, world_y) lies in a lethal cell.

        Out-of-bounds is treated as occupied: it stops the robot from
        running off the map in CI.
        """
        col, row = self.world_to_map(world_x, world_y)
        if not self.in_bounds(col, row):
            return True
        value = self.data[row * self.width + col]
        return value >= self.occupied_threshold
