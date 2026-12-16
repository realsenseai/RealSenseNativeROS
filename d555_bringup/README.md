# D555_bringup

Host-side ROS 2 launch package for the **RealSense D555** camera.

The D555 camera boots autonomously and publishes ROS 2 topics over DDS/Ethernet.
You can subscribe to native topics and use the camera's services directly.
This optional package connects the camera frames to the robot's TF tree and
adapts the camera's Best Effort streams for host processing with
`depth_image_proc` on Humble. It also provides color conversion, depth
alignment, and point cloud generation.

## Prerequisites

- **ROS 2 Humble** (Ubuntu 22.04) or **ROS 2 Jazzy** (Ubuntu 24.04)
- **D555 camera** connected via Ethernet (default IP `192.168.11.55`)
- **Firmware** 7.58.38448.10612 or later for on-device alignment and 7.58.40209.12058 or later for native XYZRGB
- `ROS_DOMAIN_ID` matching the device (factory default `0`; examples elsewhere use `2`)
- A ROS 2 middleware and firmware combination listed under Prerequisites in the [main README](../README.md)

Install the dependencies for your ROS 2 distribution.

```bash
distro=humble  # Use jazzy on Ubuntu 24.04
sudo apt install ros-${distro}-tf2-ros ros-${distro}-tf2-ros-py \
                 ros-${distro}-depth-image-proc ros-${distro}-cv-bridge \
                 ros-${distro}-image-transport ros-${distro}-image-transport-plugins \
                 python3-opencv python3-numpy
```

## Build

```bash
cd ~/code/RealSenseNativeROS
distro=humble  # Use jazzy on Ubuntu 24.04
source "/opt/ros/$distro/setup.bash"
colcon build --packages-select d555_bringup --symlink-install
source install/setup.bash
```

## Usage

```bash
# Basic — mounting TF, camera TF relay, color relay, host alignment, and XYZRGB point cloud
ros2 launch d555_bringup d555_bringup.launch.py serial:=343122300393

# Custom mounting pose (30 cm forward, 15 cm up, 15° pitch down;
# positive pitch tilts the camera down in REP-103 axes)
ros2 launch d555_bringup d555_bringup.launch.py serial:=343122300393 \
    cam_x:=0.30 cam_z:=0.15 cam_pitch:=0.2618

# Mounting TF and color relay only
ros2 launch d555_bringup d555_bringup.launch.py serial:=343122300393 \
    enable_pointcloud:=false enable_depth_align:=false

# Depth-only point cloud (no color needed)
ros2 launch d555_bringup d555_bringup.launch.py serial:=343122300393 \
    pointcloud_type:=xyz enable_depth_align:=false enable_color_relay:=false

# Use on-device aligned depth instead of host-side alignment
ros2 param set /D555_343122300393 Depth.option.Align_Depth 1
ros2 launch d555_bringup d555_bringup.launch.py serial:=343122300393 \
    use_device_align:=true
```

Enable `Depth.option.Align_Depth` on the camera before launching with
`use_device_align:=true`. Use matching color and aligned-depth resolutions for XYZRGB. For metric XYZ/XYZRGB
output from 16-bit images, set `Depth.option.Depth_Units` to `0.001` meters,
the scale assumed by `depth_image_proc`.

## Nodes

| Node | Package | Description |
|------|---------|-------------|
| `static_transform_publisher` | `tf2_ros` | Publishes `base_link` → `camera_link` static TF with configurable 6-DOF pose |
| `d555_color_relay` | `d555_bringup` | Converts YUV422/NV12 color images to RGB8 (saves Ethernet bandwidth — 2 bytes/pixel vs 3) |
| `d555_qos_relay` | `d555_bringup` | Republishes the camera's static TF on `/tf_static` with `camera_link` attached, and forwards Best Effort depth and calibration to the Reliable inputs of `depth_image_proc` |
| `register_node` | `depth_image_proc` | Host-side depth-to-color alignment (Mode A only) |
| `point_cloud_xyzrgb_node` / `point_cloud_xyz_node` | `depth_image_proc` | Generates `PointCloud2` from aligned depth + RGB, or from depth only |

## Launch Arguments

| Argument | Default | Description |
|----------|---------|-------------|
| `serial` | *(required)* | D555 camera serial number |
| `camera_name` | `camera` | Host ROS namespace. The relay reads the depth optical frame from the device's static TF tree, so this can differ from `Device.Camera_Name` |
| `base_frame` | `base_link` | Parent TF frame |
| `camera_frame` | `camera_link` | Camera body frame, attached at the depth origin with ROS body axes |
| `cam_x` / `cam_y` / `cam_z` | `0.0` | Mounting translation in meters |
| `cam_roll` / `cam_pitch` / `cam_yaw` | `0.0` | Mounting rotation in radians |
| `enable_color_relay` | `true` | Launch the YUV → RGB8 color relay |
| `enable_pointcloud` | `true` | Launch the point cloud node |
| `enable_depth_align` | `true` | Launch host-side depth alignment (Mode A only) |
| `pointcloud_type` | `xyzrgb` | Point cloud type: `xyzrgb` (colored) or `xyz` (depth only) |
| `use_device_align` | `false` | Use on-device aligned depth (skip host `register_node`) |

## Depth Alignment Modes

### Mode A — Host-side alignment (default)

```
D555 Depth ──► register_node ──► aligned_depth ──► point_cloud_xyzrgb ──► /camera/points2
D555 Color ──► d555_color_relay ──► /camera/color/image_raw ──┘
```

The host runs `depth_image_proc/register_node` to align the raw depth image
to the color camera's coordinate frame using its intrinsics and the camera's
static transforms.

### Mode B — Device-side alignment (`use_device_align:=true`)

```
D555 Aligned_Depth_To_Color ──► point_cloud_xyzrgb ──► /camera/points2
D555 Color ──► d555_color_relay ──► /camera/color/image_raw ──┘
```

The D555 performs depth-to-color alignment on-device. Bringup relays the
aligned depth and its calibration to the host topics shown below.

Before using this mode:

```bash
ros2 param set /D555_343122300393 Depth.option.Align_Depth 1
```

The launch file does not enable the firmware parameter automatically.

### Native PointCloud2 Publisher

Firmware 7.58.40209.12058 and later support native XYZRGB on `/realsense/D555_<serial>_Depth_Color_Points` after:

```bash
ros2 param set /D555_343122300393 Depth.option.Enable_PointCloud 2
```

This is separate from the host `/camera/points2` output generated by
`depth_image_proc`. On tested 7.58 firmware, the native publisher
produced `sensor_msgs/msg/PointCloud2` samples with `x,y,z,rgb` fields. Keep one
long-lived PointCloud subscriber and keep Depth + Color readers active for the
most stable XYZRGB path. The host `/camera/points2` topic remains available when
you want a realsense-ros-compatible topic generated on the host.

## Topic Mapping

| Host Topic | Source Device Topic |
|------------|---------------------|
| `/camera/color/image_raw` (rgb8) | `/realsense/D555_<serial>_Color` (yuv422) |
| `/camera/aligned_depth/image_raw` | Computed by `register_node` or `/realsense/D555_<serial>_Aligned_Depth_To_Color` when `use_device_align:=true` |
| `/camera/color/camera_info` | `/realsense/D555_<serial>_Color/camera_info`, used by `register_node` and XYZRGB |
| `/camera/aligned_depth/camera_info` | Calibration for the aligned depth image |
| `/camera/points2` | Computed by `point_cloud_xyzrgb_node` or `point_cloud_xyz_node` on the host |
| `/realsense/D555_<serial>_Depth_Color_Points` | Native firmware publisher, gated by `Depth.option.Enable_PointCloud` |
| `/tf_static` | `base_link` → `camera_link` from launch args, `camera_link` → camera root frame, and the camera's frames from `/realsense/D555_<serial>/tf_static` |

## License

Apache-2.0 — see [LICENSE](../LICENSE).
