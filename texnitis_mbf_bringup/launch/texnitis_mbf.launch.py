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


"""Launch the move_base_flex (simple_nav) stack with texnitis adapters.

Loads the YAML at config/texnitis_mbf.yaml and starts a single
mbf_simple_nav node that picks up our planner / controller plugins via
pluginlib. Map publication and TF are expected to come from a sibling
launch (line_map_publisher.launch.xml in the legacy bringup, or any
custom equivalent).
"""

from __future__ import annotations

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    """Build the launch description."""
    pkg_share = FindPackageShare("texnitis_mbf_bringup")
    default_params = PathJoinSubstitution([pkg_share, "config", "texnitis_mbf.yaml"])

    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use /clock if true.",
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params,
                description="Override path to the bringup YAML.",
            ),
            Node(
                package="mbf_simple_nav",
                executable="mbf_simple_nav_node",
                name="move_base_flex",
                output="screen",
                parameters=[
                    params_file,
                    {"use_sim_time": use_sim_time},
                ],
                # mbf publishes velocity commands on its private `~/cmd_vel`
                # (= /move_base_flex/cmd_vel by default). Remap to the global
                # /cmd_vel that wheel drivers and our flat_world_sim listen on.
                # Absolute form works regardless of node-name overrides.
                remappings=[("/move_base_flex/cmd_vel", "/cmd_vel")],
            ),
        ]
    )
