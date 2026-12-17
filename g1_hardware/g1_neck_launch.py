# Copyright 2026 The g1_ros contributors
#
# Use of this source code is governed by a BSD-style
# license that can be found in the LICENSE file or at
# https://developers.google.com/open-source/licenses/bsd

"""Shared launch settings for the manual G1 neck."""

from ament_index_python.packages import get_package_share_path
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def neck_arguments():
    """Select one calibration and one clock for the entire launch."""
    return [
        DeclareLaunchArgument(
            "neck_config",
            default_value=str(
                get_package_share_path("g1_hardware") / "config/neck.yaml"
            ),
            description="Absolute path to the manual neck calibration and initial pitch",
        ),
        DeclareLaunchArgument(
            "use_sim_time", default_value="false", choices=["true", "false"]
        ),
        SetParameter(name="use_sim_time", value=LaunchConfiguration("use_sim_time")),
    ]


def neck_publisher(*, standalone=False):
    """Start once alongside robot_state_publisher."""
    return Node(
        package="g1_hardware",
        executable="g1_neck_model.py",
        parameters=[LaunchConfiguration("neck_config"), {"standalone": standalone}],
    )
