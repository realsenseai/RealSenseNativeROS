#!/usr/bin/env python3
# Copyright 2026 RealSense
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Relay native D555 depth and calibration data to Reliable ROS subscribers."""

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data,
)
from sensor_msgs.msg import CameraInfo, Image
from tf2_msgs.msg import TFMessage


class D555QosRelay(Node):
    def __init__(self):
        super().__init__('d555_qos_relay')
        endpoints = [
            (Image, 'depth'),
            (CameraInfo, 'depth_info'),
        ]
        if self.declare_parameter('relay_color_info', False).value:
            endpoints.append((CameraInfo, 'color_info'))

        for msg_type, name in endpoints:
            pub = self.create_publisher(msg_type, f'~/{name}_out', 5)
            # Some firmware pads CameraInfo frame IDs on the wire. Republish
            # typed calibration messages so tf2 receives ordinary ROS strings.
            self.create_subscription(
                msg_type, f'~/{name}_in', pub.publish, qos_profile_sensor_data,
                raw=msg_type is Image)

        if self.declare_parameter('relay_tf', False).value:
            output_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            input_qos = QoSProfile(
                depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                reliability=ReliabilityPolicy.BEST_EFFORT)
            pub = self.create_publisher(TFMessage, '~/tf_out', output_qos)
            self.create_subscription(TFMessage, '~/tf_in', pub.publish, input_qos)


def main(args=None):
    rclpy.init(args=args)
    node = D555QosRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
