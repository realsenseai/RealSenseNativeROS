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
"""
D555 Bringup Launch File

Launches host-side companion nodes for the RealSense D555 camera:
  1. static_transform_publisher — base_link → camera_link mounting TF
  2. d555_color_relay — YUV422/NV12 → RGB8 color conversion
  3. d555_qos_relay — native static TF on /tf_static, depth relay when needed
  4. register_node (optional) — host-side depth-to-color alignment
  5. point_cloud_xyzrgb_node (optional) — PointCloud2 generation

The D555 camera itself boots autonomously and publishes ROS2 topics over
DDS/Ethernet. This launch file does NOT start the camera — it only starts
host-side processing nodes.

Usage:
  ros2 launch d555_bringup d555_bringup.launch.py serial:=343122300393
  ros2 launch d555_bringup d555_bringup.launch.py serial:=343122300393 \\
      cam_x:=0.30 cam_z:=0.15 cam_pitch:=0.2618
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _make_pc_node(camera_name, depth_topic, camera_info_topic,
                  pc_type='xyzrgb'):
    """Create a point_cloud node (xyzrgb or xyz)."""
    executable = f'point_cloud_{pc_type}_node'
    if pc_type == 'xyzrgb':
        remappings = [
            ('depth_registered/image_rect', depth_topic),
            ('rgb/image_rect_color', f'/{camera_name}/color/image_raw'),
            ('rgb/camera_info', camera_info_topic),
            ('points', f'/{camera_name}/points2'),
        ]
    else:
        remappings = [
            ('image_rect', depth_topic),
            ('camera_info', camera_info_topic),
            ('points', f'/{camera_name}/points2'),
        ]
    return Node(
        package='depth_image_proc',
        executable=executable,
        name=f'point_cloud_{pc_type}',
        namespace=camera_name,
        remappings=remappings,
    )


def _launch_setup(context):
    # Resolve all arguments
    serial = LaunchConfiguration('serial').perform(context)
    camera_name = LaunchConfiguration('camera_name').perform(context)
    base_frame = LaunchConfiguration('base_frame').perform(context)
    camera_frame = LaunchConfiguration('camera_frame').perform(context)
    cam_x = LaunchConfiguration('cam_x').perform(context)
    cam_y = LaunchConfiguration('cam_y').perform(context)
    cam_z = LaunchConfiguration('cam_z').perform(context)
    cam_roll = LaunchConfiguration('cam_roll').perform(context)
    cam_pitch = LaunchConfiguration('cam_pitch').perform(context)
    cam_yaw = LaunchConfiguration('cam_yaw').perform(context)
    use_device_align = LaunchConfiguration('use_device_align').perform(context).lower() == 'true'
    enable_pointcloud = LaunchConfiguration('enable_pointcloud').perform(context).lower() == 'true'
    enable_depth_align = (
        LaunchConfiguration('enable_depth_align').perform(context).lower() == 'true')
    host_align = enable_depth_align and not use_device_align
    enable_color_relay = LaunchConfiguration('enable_color_relay').perform(context)
    pointcloud_type = LaunchConfiguration('pointcloud_type').perform(context)

    if enable_pointcloud and pointcloud_type == 'xyzrgb' and not (host_align or use_device_align):
        raise ValueError('XYZRGB requires enable_depth_align:=true or use_device_align:=true')

    # Device topic prefix: /realsense/D555_<serial>
    device_prefix = f'/realsense/D555_{serial}'

    nodes = []

    # ── 1. Static TF: base_link → camera_link ──
    tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name=f'{camera_name}_tf_publisher',
        arguments=[
            '--x', cam_x,
            '--y', cam_y,
            '--z', cam_z,
            '--roll', cam_roll,
            '--pitch', cam_pitch,
            '--yaw', cam_yaw,
            '--frame-id', base_frame,
            '--child-frame-id', camera_frame,
        ],
    )
    nodes.append(tf_node)

    # ── 2. Color Relay: YUV → RGB8 ──
    if enable_color_relay.lower() == 'true':
        color_relay = Node(
            package='d555_bringup',
            executable='d555_color_relay',
            name='d555_color_relay',
            namespace=camera_name,
            remappings=[
                ('~/image_raw_yuv', f'{device_prefix}_Color'),
                ('~/image_raw', f'/{camera_name}/color/image_raw'),
            ],
            parameters=[{
                'qos_reliability': 'best_effort',
            }],
        )
        nodes.append(color_relay)

    color_info = f'/{camera_name}/color/camera_info'
    aligned_depth = f'/{camera_name}/aligned_depth/image_raw'
    aligned_info = f'/{camera_name}/aligned_depth/camera_info'
    native_depth = f'/{camera_name}/native_depth'
    relay_depth = host_align or use_device_align or enable_pointcloud
    xyzrgb = enable_pointcloud and pointcloud_type == 'xyzrgb'
    if use_device_align:
        depth_source = f'{device_prefix}_Aligned_Depth_To_Color'
        depth_topic, depth_info = aligned_depth, aligned_info
    else:
        depth_source = f'{device_prefix}_Depth'
        depth_topic = f'{native_depth}/image_raw'
        depth_info = f'{native_depth}/camera_info'

    # ── 3. QoS relay: native static TF, plus depth and calibration when needed ──
    # Humble's depth_image_proc requires Reliable for several inputs.
    nodes.append(Node(
        package='d555_bringup',
        executable='d555_qos_relay',
        namespace=camera_name,
        remappings=[
            ('~/depth_in', depth_source),
            ('~/depth_info_in', f'{depth_source}/camera_info'),
            ('~/depth_out', depth_topic),
            ('~/depth_info_out', depth_info),
            ('~/color_info_in', f'{device_prefix}_Color/camera_info'),
            ('~/color_info_out', color_info),
            ('~/tf_in', f'{device_prefix}/tf_static'),
            ('~/tf_out', '/tf_static'),
        ],
        parameters=[{
            'camera_frame': camera_frame,
            'depth_frame': f'{camera_name}_depth_optical_frame',
            'relay_depth': relay_depth,
            'relay_color_info': host_align or xyzrgb,
        }],
    ))

    # ── 4. Depth alignment + point cloud ──
    if host_align:
        nodes.append(Node(
            package='depth_image_proc',
            executable='register_node',
            name='register_node',
            namespace=camera_name,
            remappings=[
                ('depth/image_rect', depth_topic),
                ('depth/camera_info', depth_info),
                ('rgb/camera_info', color_info),
                ('depth_registered/image_rect', aligned_depth),
                ('depth_registered/camera_info', aligned_info),
            ],
        ))
        depth_topic, depth_info = aligned_depth, aligned_info

    if enable_pointcloud:
        # XYZRGB projects registered depth with the RGB calibration.
        pc_info = color_info if xyzrgb else depth_info
        nodes.append(_make_pc_node(camera_name, depth_topic, pc_info, pointcloud_type))

    return nodes


def generate_launch_description():
    return LaunchDescription([
        # Required
        DeclareLaunchArgument(
            'serial', description='D555 camera serial number'),

        # Camera naming
        DeclareLaunchArgument(
            'camera_name', default_value='camera',
            description='Camera namespace and TF prefix'),

        # TF mounting transform
        DeclareLaunchArgument(
            'base_frame', default_value='base_link',
            description='Parent frame for the camera'),
        DeclareLaunchArgument(
            'camera_frame', default_value='camera_link',
            description='Camera body frame at the depth origin (REP-103 axes)'),
        DeclareLaunchArgument(
            'cam_x', default_value='0.0',
            description='Mounting X translation (meters)'),
        DeclareLaunchArgument(
            'cam_y', default_value='0.0',
            description='Mounting Y translation (meters)'),
        DeclareLaunchArgument(
            'cam_z', default_value='0.0',
            description='Mounting Z translation (meters)'),
        DeclareLaunchArgument(
            'cam_roll', default_value='0.0',
            description='Mounting roll (radians)'),
        DeclareLaunchArgument(
            'cam_pitch', default_value='0.0',
            description='Mounting pitch (radians)'),
        DeclareLaunchArgument(
            'cam_yaw', default_value='0.0',
            description='Mounting yaw (radians)'),

        # Feature toggles
        DeclareLaunchArgument(
            'use_device_align', default_value='false',
            description='Use on-device aligned depth (skip host register_node)'),
        DeclareLaunchArgument(
            'enable_pointcloud', default_value='true',
            description='Launch point cloud generation node'),
        DeclareLaunchArgument(
            'enable_depth_align', default_value='true',
            description='Launch host-side depth-to-color alignment (Mode A)'),
        DeclareLaunchArgument(
            'enable_color_relay', default_value='true',
            description='Launch YUV→RGB8 color relay node'),
        DeclareLaunchArgument(
            'pointcloud_type', default_value='xyzrgb', choices=['xyzrgb', 'xyz'],
            description='Point cloud type: xyzrgb (colored) or xyz (depth only)'),

        OpaqueFunction(function=_launch_setup),
    ])
