# Azure Kinect ROS2 Driver

This project is a ROS2 node which publishes sensor data from the [Azure Kinect Developer Kit](https://azure.microsoft.com/en-us/services/kinect-dk/) to the [Robot Operating System (ROS)](https://docs.ros.org/). Developers working with ROS2 can use this node to connect an Azure Kinect Developer Kit to an existing ROS2 installation.

This repository uses the [Azure Kinect Sensor SDK](https://github.com/microsoft/Azure-Kinect-Sensor-SDK) to communicate with the Azure Kinect DK. It supports Linux installations of ROS2.

This is a port of the ROS1 drivers:

- [github.com/matlabbe/Azure_Kinect_ROS_Driver](https://github.com/matlabbe/Azure_Kinect_ROS_Driver)
- [github.com/microsoft/Azure_Kinect_ROS_Driver](https://github.com/microsoft/Azure_Kinect_ROS_Driver)

## Features

This ROS node outputs a variety of sensor data, including:

- A PointCloud2, optionally colored using the color camera
- A zlib-compressed PointCloud2 on `k4a/points2/compressed` (see [Compressed point cloud](#compressed-point-cloud))
- Raw color, depth and infrared Images, including CameraInfo messages containing calibration information
- Rectified depth Images in the color camera resolution
- Rectified color Images in the depth camera resolution
- The IMU sensor stream
- The 7-channel microphone array audio stream
- A TF2 model representing the extrinsic calibration of the camera

The camera is fully configurable using a variety of options which can be specified in ROS2 launch files or on the command line.

However, this node does ***not*** expose all the sensor data from the Azure Kinect Developer Kit hardware. It does not provide access to:

- Body tracking

## Status

This is a basic port to ROS2 and not thoroughly tested at this point. Limited testing has been performed with 
ROS2 Humble on Ubuntu 22.04.

Community additions and fixes are welcome.

## Building

### Azure Kinect Sensor SDK

Follow the [installation instructions](https://github.com/microsoft/Azure-Kinect-Sensor-SDK/blob/develop/docs/usage.md#Installation) in the Azure Kinect Sensor SDK repo to install the sensor SDK for your platform.

### Compiling

Clone the repo into the `src` directory of your [ROS2 workspace](https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Creating-A-Workspace/Creating-A-Workspace.html).

`
colcon build --symlink-install --packages-select azure_kinect_ros2_driver
`

## Running
Source your workspace: `source <ROS2 ws>/install/setup.bash`

`ros2 run azure_kinect_ros2_driver azure_kinect_node`

or from a file recorded via `k4arecorder`:

`ros2 run azure_kinect_ros2_driver azure_kinect_node --ros-args -p recording_file:=/path/to/myrecording.mkv`

### Audio

The microphone array is published on `k4a/audio/raw` using the message `azure_kinect_ros2_driver/msg/K4aAudio`.
Samples are interleaved by channel and stored as `int32` values. Timestamps are generated when each buffer is read.

The `k4a/audio` topic uses `audio_common_msgs/msg/AudioStamped`, which is **not** in the ROS apt repositories:
build [mgonzs13/audio_common](https://github.com/mgonzs13/audio_common) (audio_common_msgs 4.0.x) into the same
workspace as this driver.

If enabled, the driver also publishes:

- `k4a/audio` as `audio_common_msgs/msg/AudioStamped` for compatibility with `audio_common` (ROS 2).
- `k4a/audio/array` as `std_msgs/msg/Float32MultiArray` with `layout.dim = ["channels", "frames"]`, where
  data is deinterleaved to channel-major order and scaled to `[-1.0, 1.0)` (float32). This topic has no header;
  use `k4a/audio` for timestamps if needed.

Audio is only supported for live devices (not playback).

### Compressed point cloud

Setting `point_cloud_compression:=zlib` additionally publishes
`k4a/points2/compressed` as `azure_kinect_ros2_driver/msg/K4aPointCloudCompressed`:
the PointCloud2 `data` field compressed with zlib, with invalid (NaN) points
dropped before compression. This is the main bandwidth saving on constrained
links (Wi-Fi, embedded boards).

Convert back to a standard PointCloud2 with the bundled node:

`ros2 run azure_kinect_ros2_driver points2_decompressor.py`

which republishes on `k4a/points2_decoded` (configurable via the `input_topic`
and `output_topic` parameters).

Point cloud parameters:

- `point_cloud_compression` (string, default: "") — `""` or `zlib`
- `point_cloud_compression_level` (int, default: 1) — zlib level 0-9
- `point_cloud_decimation` (int, default: 1) — keep one pixel every N in x and y
- `point_cloud_reliable` (bool, default: false) — use RELIABLE QoS on the point cloud topics

### arm64

The driver and the SDK build natively on aarch64 (Raspberry Pi 4/5, NVIDIA
Jetson Orin/Thor). Build the SDK from the `arm64` branch of the
[Azure-Kinect-Sensor-SDK](https://github.com/microsoft/Azure-Kinect-Sensor-SDK)
repo using its `scripts/arm64/build-arm64.sh`, which produces `libk4a1.4`,
`libk4a1.4-dev` and `k4a-tools` .deb packages, then build this driver normally
with `colcon build`. On JetPack 6 (Ubuntu 22.04 / ROS 2 Humble), build the SDK
with `scripts/arm64/Dockerfile.jammy` so the binaries only require glibc 2.35.

The depth engine is a closed-source binary: copy an arm64
`libdepthengine.so.2.0` to `/usr/lib/aarch64-linux-gnu/libk4a1.4/` and add that
directory to `/etc/ld.so.conf.d/` (see the SDK `scripts/arm64/README.md`).

Parameters:

- `audio_enabled` (bool, default: false)
- `audio_device` (string, default: "") ALSA device name. If empty, the driver attempts to auto-detect a Kinect device.
- `audio_sample_rate` (int, default: 48000)
- `audio_channels` (int, default: 7)
- `audio_frames_per_buffer` (int, default: 480)
- `audio_format` (string, default: "s32") Options: `s32`, `s16`
- `audio_frame_id` (string, default: "camera_base")
- `audio_common_enabled` (bool, default: true)
- `audio_multiarray_enabled` (bool, default: false)

A simple Python-based subscriber is included to visualize some of the data being published. An `image_proc` node is used
to undistort the images. Install via `sudo apt install ros-<$ROS2_DISTRO>-image-pipeline`

Launch the nodes:

`ros2 launch azure_kinect_ros2_driver k4a_test_record_launch.py`

## License

[MIT License](LICENSE)
