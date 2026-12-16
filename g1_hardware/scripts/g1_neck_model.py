#!/usr/bin/env python3
# Copyright 2026 The g1_ros contributors
#
# Use of this source code is governed by a BSD-style
# license that can be found in the LICENSE file or at
# https://developers.google.com/open-source/licenses/bsd

"""Report an operator-set passive angle without commanding any hardware."""

import math

from rcl_interfaces.msg import (
    FloatingPointRange,
    ParameterDescriptor,
    SetParametersResult,
)
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState


def validate(parameters):
    """Reject invalid pitch overrides at startup and on live updates."""
    for param in parameters:
        if param.name == "neck_pitch" and not (
            param.type_ == Parameter.Type.DOUBLE
            and math.isfinite(param.value)
            and abs(param.value) <= math.pi / 4
        ):
            return SetParametersResult(
                successful=False, reason="Expected a finite double within +/- pi/4 rad"
            )
    return SetParametersResult(successful=True)


def main():
    """Publish only the manual joint, using ROS time for both timer and stamp."""
    rclpy.init()
    node = rclpy.create_node("g1_neck_model")
    node.add_on_set_parameters_callback(validate)
    node.declare_parameter(
        "neck_pitch",
        0.0,
        ParameterDescriptor(
            description="Manual pitch in rad, positive down. Model bounds only.",
            floating_point_range=[
                FloatingPointRange(from_value=-math.pi / 4, to_value=math.pi / 4)
            ],
        ),
    )
    publisher = node.create_publisher(JointState, "joint_states", 1)
    state = JointState(name=["neck_pitch_joint"])

    def publish():
        state.header.stamp = node.get_clock().now().to_msg()
        state.position = [node.get_parameter("neck_pitch").value]
        publisher.publish(state)

    node.create_timer(0.05, publish)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
