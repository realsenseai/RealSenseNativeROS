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
"""Relay native D555 depth, calibration, and static TF data to the host ROS graph."""

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data,
)
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer


class D555QosRelay(Node):
    def __init__(self):
        super().__init__('d555_qos_relay')
        self._camera_frame = self.declare_parameter('camera_frame', 'camera_link').value

        endpoints = []
        if self.declare_parameter('relay_depth', True).value:
            endpoints += [(Image, 'depth'), (CameraInfo, 'depth_info')]
        if self.declare_parameter('relay_color_info', False).value:
            endpoints.append((CameraInfo, 'color_info'))

        for msg_type, name in endpoints:
            pub = self.create_publisher(msg_type, f'~/{name}_out', 5)
            # Some firmware pads CameraInfo frame IDs on the wire. Republish
            # typed calibration messages so tf2 receives ordinary ROS strings.
            # Images stay serialized; Publisher.publish() forwards bytes as-is.
            self.create_subscription(
                msg_type, f'~/{name}_in', pub.publish, qos_profile_sensor_data,
                raw=msg_type is Image)

        # The device publishes static TF once with Transient Local durability.
        # Older firmware uses Best Effort, which a Best Effort reader also matches
        # on current Reliable firmware. Republish it as Reliable for tf2 users.
        self._tf_in_qos = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.BEST_EFFORT)
        tf_out_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._tf_pub = self.create_publisher(TFMessage, '~/tf_out', tf_out_qos)
        self._tf_in = self.resolve_topic_name('~/tf_in')
        self._tf_timer = self.create_timer(0.1, self._subscribe_tf)

    def _subscribe_tf(self):
        # A reader created before the device writer is discovered can miss the
        # stored sample, so subscribe only after discovery.
        if self.count_publishers(self._tf_in) == 0:
            return
        self.destroy_timer(self._tf_timer)
        self.create_subscription(TFMessage, self._tf_in, self._relay_tf, self._tf_in_qos)

    def _relay_tf(self, msg):
        # The native tree is rooted at an optical frame and has no body frame.
        # Attach camera_frame at the depth origin with REP-103 body axes so the
        # mounting transform reaches every native frame.
        parents = {t.header.frame_id for t in msg.transforms}
        children = {t.child_frame_id for t in msg.transforms}
        roots = parents - children
        if len(roots) != 1:
            self.get_logger().error(f'Expected one native TF root, got {sorted(roots)}')
            return

        # Device.Camera_Name determines the optical frame IDs independently
        # of the host namespace, even when depth streaming is disabled.
        depth_frames = [f for f in parents | children if f.endswith('_depth_optical_frame')]
        if len(depth_frames) != 1:
            self.get_logger().error(f'Expected one native depth optical frame, got {depth_frames}')
            return

        buffer = Buffer()
        for transform in msg.transforms:
            buffer.set_transform_static(transform, 'd555')
        body = TransformStamped()
        body.header.frame_id = depth_frames[0]
        body.child_frame_id = self._camera_frame
        # Pose of the body frame in the optical frame: inverse of RPY(-pi/2, 0, -pi/2).
        body.transform.rotation.x = 0.5
        body.transform.rotation.y = -0.5
        body.transform.rotation.z = 0.5
        body.transform.rotation.w = 0.5
        buffer.set_transform_static(body, 'd555')

        root = roots.pop()
        mount = buffer.lookup_transform(self._camera_frame, root, Time())
        mount.header.stamp = msg.transforms[0].header.stamp
        self._tf_pub.publish(TFMessage(transforms=[*msg.transforms, mount]))
        self.get_logger().info(
            f'Published native static TF with {self._camera_frame} -> {root}', once=True)


def main(args=None):
    # Keep the context valid until callbacks stop; Ctrl-C raises KeyboardInterrupt.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = D555QosRelay()
    try:
        # Return to Python regularly so Ctrl-C is handled while no messages arrive.
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
