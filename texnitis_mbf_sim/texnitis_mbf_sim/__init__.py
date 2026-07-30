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


"""Lightweight ROS-free 2D simulation primitives for the mbf E2E demo.

The actual ROS node lives in `scripts/flat_world_sim_node.py` and imports
from this module. Keeping the kinematics integrator and the occupancy
collision check pure Python (no rclpy in this module) lets us unit-test
them with plain pytest, including in environments without ROS installed.
"""

from texnitis_mbf_sim.kinematics import HolonomicState, integrate_holonomic
from texnitis_mbf_sim.occupancy import OccupancyMap

__all__ = [
    "HolonomicState",
    "integrate_holonomic",
    "OccupancyMap",
]
