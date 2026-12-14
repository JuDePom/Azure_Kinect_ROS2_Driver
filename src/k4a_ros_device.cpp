// Copyright (c) Microsoft Corporation. All rights reserved.
// Licensed under the MIT License.

// Associated header
//
#include "azure_kinect_ros2_driver/k4a_ros_device.h"


// System headers
//
#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cstring>
#include <thread>

// Library headers
//
#include <angles/angles.h>
#include <cv_bridge/cv_bridge.hpp>
#include <k4a/k4a.hpp>

#include <sensor_msgs/distortion_models.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>


// Project headers
//
#include "azure_kinect_ros2_driver/k4a_ros_types.h"

namespace
{
constexpr int kAudioCommonFormatFloat32 = 1;
constexpr int kAudioCommonFormatInt32 = 2;
constexpr int kAudioCommonFormatInt16 = 8;
constexpr float kAudioS16Scale = 1.0f / 32768.0f;
constexpr float kAudioS32Scale = 1.0f / 2147483648.0f;

std::string ToLower(const std::string& input)
{
  std::string output = input;
  std::transform(output.begin(), output.end(), output.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return output;
}

bool ContainsIgnoreCase(const std::string& haystack, const std::string& needle)
{
  if (needle.empty())
  {
    return true;
  }
  return ToLower(haystack).find(ToLower(needle)) != std::string::npos;
}

bool DeviceSupportsCapture(K4AROS2Device* device, const std::string& name)
{
  snd_pcm_t* pcm = nullptr;
  if (snd_pcm_open(&pcm, name.c_str(), SND_PCM_STREAM_CAPTURE, SND_PCM_NONBLOCK) < 0)
  {
    return false;
  }

  bool supported = false;
  snd_pcm_hw_params_t* hw_params = nullptr;
  snd_pcm_hw_params_alloca(&hw_params);
  if (snd_pcm_hw_params_any(pcm, hw_params) == 0)
  {
    int rate_param = device->get_parameter("audio_sample_rate").as_int();
    unsigned int rate = static_cast<unsigned int>(rate_param > 0 ? rate_param : 48000);
    int channels_param = device->get_parameter("audio_channels").as_int();
    unsigned int channels = static_cast<unsigned int>(channels_param > 0 ? channels_param : 7);
    snd_pcm_format_t format = SND_PCM_FORMAT_S32_LE;
    if (device->get_parameter("audio_format").as_string() == "s16")
    {
      format = SND_PCM_FORMAT_S16_LE;
    }
    int dir = 0;
    supported = snd_pcm_hw_params_test_format(pcm, hw_params, format) == 0 &&
                snd_pcm_hw_params_test_channels(pcm, hw_params, channels) == 0 &&
                snd_pcm_hw_params_test_rate(pcm, hw_params, rate, dir) == 0;
  }

  snd_pcm_close(pcm);
  return supported;
}

std::string FindKinectAudioDevice(K4AROS2Device* device)
{
  void** hints = nullptr;
  if (snd_device_name_hint(-1, "pcm", &hints) < 0 || hints == nullptr)
  {
    return "";
  }

  std::string match;
  for (void** hint = hints; *hint != nullptr; ++hint)
  {
    char* name = snd_device_name_get_hint(*hint, "NAME");
    char* desc = snd_device_name_get_hint(*hint, "DESC");
    char* ioid = snd_device_name_get_hint(*hint, "IOID");

    RCLCPP_INFO_STREAM(device->get_logger(), "Found: " << name << " " << desc << " " << ioid);

    bool is_input = (ioid == nullptr) || (std::strcmp(ioid, "Input") == 0);
    if (is_input)
    {
      std::string name_str = name ? name : "";
      std::string desc_str = desc ? desc : "";
      if (ContainsIgnoreCase(name_str, "Azure") ||
          ContainsIgnoreCase(name_str, "Kinect") ||
          ContainsIgnoreCase(desc_str, "Azure Kinect") ||
          ContainsIgnoreCase(desc_str, "Kinect") ||
          ContainsIgnoreCase(desc_str, "Microphone Array"))
      {
        if (DeviceSupportsCapture(device, name_str))
        {
          match = name_str;
        }
        else
        {
          RCLCPP_WARN_STREAM(device->get_logger(),
                             "Device '" << name_str
                                        << "' matches but does not support the requested capture format, skipping");
        }
      }
    }

    free(name);
    free(desc);
    free(ioid);

    if (!match.empty())
    {
      break;
    }
  }

  snd_device_name_free_hint(hints);
  return match;
}
}  // namespace



using namespace sensor_msgs;
using namespace image_transport;
using namespace std;


K4AROS2Device::K4AROS2Device()
    : Node("k4a_ros2_node"),
      last_capture_time_usec_(0),
      video_qos_(1),
      audio_qos_(1),
      last_imu_time_usec_(0),
      process_cloud_(false),
      imu_stream_end_of_file_(false)
{

  RCLCPP_INFO_STREAM(this->get_logger(), "Initializing " << this->get_name() << "...");

  // Collect ROS parameters from the param server or from the command line

  calibration_data_ = std::make_unique<K4ACalibrationTransformData>(this);


  // Declare the params
  std::string pSensorSn = this->declare_parameter<std::string>("sensor_sn", "");

  this->declare_parameter<bool>("depth_enabled", true);
  this->declare_parameter<std::string>("depth_mode", "NFOV_UNBINNED");
  this->declare_parameter<bool>("color_enabled", true);
  std::string pColorFormat = this->declare_parameter<std::string>("color_format", "bgra");
  this->declare_parameter<std::string>("color_resolution", "1536P");
  this->declare_parameter<int>("fps", 30);
  this->declare_parameter<bool>("point_cloud", false);
  this->declare_parameter<bool>("rgb_point_cloud", false);
  this->declare_parameter<bool>("point_cloud_in_depth_frame", true);
  this->declare_parameter<int>("point_cloud_decimation", 1);
  this->declare_parameter<std::string>("point_cloud_compression", "");
  this->declare_parameter<int>("point_cloud_compression_level", 1);
  this->declare_parameter<bool>("point_cloud_reliable", false);

  this->declare_parameter<std::string>("tf_prefix", std::string());
  std::string pRecordingFile = this->declare_parameter<std::string>("recording_file", "");
  this->declare_parameter<bool>("recording_loop_enabled", false);

  this->declare_parameter<bool>("body_tracking_enabled", false);

  this->declare_parameter<int>("imu_rate_target", 100);
  this->declare_parameter<bool>("rescale_ir_to_mono8", false);
  this->declare_parameter<float>("ir_mono8_scaling_factor", 1.0f);

  this->declare_parameter<int>("wired_sync_mode", 0);
  this->declare_parameter<int>("subordinate_delay_off_master_usec", 0);

  this->declare_parameter<bool>("audio_enabled", false);
  this->declare_parameter<bool>("audio_common_enabled", true);
  this->declare_parameter<bool>("audio_multiarray_enabled", false);

  this->declare_parameter<std::string>("audio_device", "");
  this->declare_parameter<int>("audio_sample_rate", 48000);
  this->declare_parameter<int>("audio_channels", 7);
  this->declare_parameter<int>("audio_frames_per_buffer", 480);
  this->declare_parameter<std::string>("audio_format", "s32");
  this->declare_parameter<std::string>("audio_frame_id", "camera_base");

  // 1: RELIABLE, 2: BEST_EFFORT / 1: VOLATILE, 2: TRANSIENT_LOCAL
  int pQosReliability = this->declare_parameter<int>("qos_reliability", 1);
  int pQosDurability = this->declare_parameter<int>("qos_durability", 1);

  if (pRecordingFile != "")
  {
    // Replace the first "~"
    std::string home_dir = getenv("HOME");
    std::size_t pos = pRecordingFile.find("~");
    if (pos != std::string::npos)
    {
      pRecordingFile.replace(pos, 1, home_dir);
    }

    RCLCPP_INFO(this->get_logger(), "Node is started in playback mode");
    RCLCPP_INFO_STREAM(this->get_logger(), "Try to open recording file " << pRecordingFile);

    // Open recording file and print its length
    k4a_playback_handle_ = k4a::playback::open(pRecordingFile.c_str());
    auto recording_length = k4a_playback_handle_.get_recording_length();
    RCLCPP_INFO_STREAM(this->get_logger(), "Successfully opened recording file. Recording is " << recording_length.count() / 1000000
                                                                         << " seconds long");

    // Get the recordings configuration to overwrite node parameters
    k4a_record_configuration_t record_config = k4a_playback_handle_.get_record_configuration();

    // Overwrite fps param with recording configuration for a correct loop rate in the frame publisher thread
    switch (record_config.camera_fps)
    {
      case K4A_FRAMES_PER_SECOND_5:
        this->set_parameter(rclcpp::Parameter("fps", 5));
        break;
      case K4A_FRAMES_PER_SECOND_15:
        this->set_parameter(rclcpp::Parameter("fps", 15));
        break;
      case K4A_FRAMES_PER_SECOND_30:
        this->set_parameter(rclcpp::Parameter("fps", 30));
        break;
      default:
        break;
    };

    // Disable color if the recording has no color track
    //if (params_.color_enabled && !record_config.color_track_enabled)
    if (this->get_parameter("color_enabled").as_bool() && !record_config.color_track_enabled)
    {
      RCLCPP_WARN(this->get_logger(), "Disabling color and rgb_point_cloud because recording has no color track");
      this->set_parameter(rclcpp::Parameter("color_enabled", false));
      this->set_parameter(rclcpp::Parameter("point_cloud", false));
    }
    // This is necessary because at the moment there are only checks in place which use BgraPixel size
    else if (this->get_parameter("color_enabled").as_bool() && record_config.color_track_enabled)
    {
      if (pColorFormat == "jpeg" && record_config.color_format != K4A_IMAGE_FORMAT_COLOR_MJPG)
      {
        RCLCPP_FATAL(this->get_logger(), "Converting color images to K4A_IMAGE_FORMAT_COLOR_MJPG is not supported.");
        rclcpp::shutdown();
        return;
      }
      if (pColorFormat == "bgra" && record_config.color_format != K4A_IMAGE_FORMAT_COLOR_BGRA32)
      {
        k4a_playback_handle_.set_color_conversion(K4A_IMAGE_FORMAT_COLOR_BGRA32);
      }
    }

    // Disable depth if the recording has neither ir track nor depth track
    if (!record_config.ir_track_enabled && !record_config.depth_track_enabled)
    {
      if (this->get_parameter("depth_enabled").as_bool())
      {
        RCLCPP_WARN(this->get_logger(), "Disabling depth because recording has neither ir track nor depth track");
        this->set_parameter(rclcpp::Parameter("depth_enabled", false));
      }
    }

    // Disable depth if the recording has no depth track
    if (!record_config.depth_track_enabled)
    {
      RCLCPP_WARN(this->get_logger(), "No depth track in recording");
      if (this->get_parameter("point_cloud").as_bool())
      {
        RCLCPP_WARN(this->get_logger(), "Disabling point cloud because recording has no depth track");
        this->set_parameter(rclcpp::Parameter("point_cloud", false));
      }
      if (this->get_parameter("rgb_point_cloud").as_bool())
      {
        RCLCPP_WARN(this->get_logger(), "Disabling rgb point cloud because recording has no depth track");
        this->set_parameter(rclcpp::Parameter("rgb_point_cloud", false));
      }
    }
    RCLCPP_INFO(this->get_logger(), "Recording has depth track");

  }
  else
  {
    // Print all parameters
    RCLCPP_INFO(this->get_logger(), "K4A Parameters:");

    std::vector<std::string> param_names = {
      // Sensor serial number
      "sensor_sn",

      // Camera
      "depth_enabled", "depth_mode",
      "color_enabled", "color_format", "color_resolution", "fps",
      "point_cloud", "rgb_point_cloud", "point_cloud_in_depth_frame",
      
      // TF & IMU
      "tf_prefix",
      "recording_file", "recording_loop_enabled",
      "imu_rate_target",
      
      // Sync
      "wired_sync_mode", "subordinate_delay_off_master_usec",

      // Microphone Array
      "audio_enabled", "audio_common_enabled", "audio_multiarray_enabled",
      "audio_device", "audio_sample_rate", "audio_channels",
      "audio_frames_per_buffer", "audio_format", "audio_frame_id"
    };

    std::vector<rclcpp::Parameter> params = this->get_parameters(param_names);
    for (auto &param : params)
    {
      RCLCPP_INFO(this->get_logger(), "param name: %s, value: %s",
        param.get_name().c_str(), param.value_to_string().c_str()
      );
    }


    // Setup the K4A device
    uint32_t k4a_device_count = k4a::device::get_installed_count();

    RCLCPP_INFO_STREAM(this->get_logger(), "Found " << k4a_device_count << " sensors");

    if (pSensorSn != "")
    {
      RCLCPP_INFO_STREAM(this->get_logger(), "Searching for sensor with serial number: " << pSensorSn);
    }
    else
    {
      RCLCPP_INFO(this->get_logger(), "No serial number provided: picking first sensor");
      RCLCPP_WARN_EXPRESSION(this->get_logger(), k4a_device_count > 1, "Multiple sensors connected! Picking first sensor.");
    }

    for (uint32_t i = 0; i < k4a_device_count; i++)
    {
      k4a::device device;
      try
      {
        device = k4a::device::open(i);
      }
      catch (...)
      {
        RCLCPP_ERROR_STREAM(this->get_logger(), "Failed to open K4A device at index " << i);
        continue;
      }

      RCLCPP_INFO_STREAM(this->get_logger(), "K4A[" << i << "] : " << device.get_serialnum());

      // Try to match serial number
      if (pSensorSn!= "")
      {
        if (device.get_serialnum() == pSensorSn)
        {
          k4a_device_ = std::move(device);
          break;
        }
      }
      // Pick the first device
      else if (i == 0)
      {
        k4a_device_ = std::move(device);
        break;
      }
    }

    if (!k4a_device_)
    {
      RCLCPP_FATAL(this->get_logger(), "Failed to open a K4A device. Cannot continue.");
      rclcpp::shutdown();
      return;
    }

    RCLCPP_INFO_STREAM(this->get_logger(), "K4A Serial Number: " << k4a_device_.get_serialnum());

    k4a_hardware_version_t version_info = k4a_device_.get_version();

    RCLCPP_INFO(this->get_logger(), "RGB Version: %d.%d.%d",
      version_info.rgb.major, version_info.rgb.minor, version_info.rgb.iteration
    );

    RCLCPP_INFO(this->get_logger(), "Depth Version: %d.%d.%d",
      version_info.depth.major, version_info.depth.minor, version_info.depth.iteration
    );

    RCLCPP_INFO(this->get_logger(), "Audio Version: %d.%d.%d",
      version_info.audio.major, version_info.audio.minor, version_info.audio.iteration
    );

    RCLCPP_INFO(this->get_logger(), "Depth Sensor Version: %d.%d.%d",
      version_info.depth_sensor.major, version_info.depth_sensor.minor, version_info.depth_sensor.iteration
    );
  }


  // TODO: QoS Params
  rmw_qos_reliability_policy_t reliability_policy =
      (pQosReliability == 2) ? RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT
                             : RMW_QOS_POLICY_RELIABILITY_RELIABLE;
  rmw_qos_durability_policy_t durability_policy =
      (pQosDurability == 2) ? RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL
                            : RMW_QOS_POLICY_DURABILITY_VOLATILE;

  video_qos_.history(RMW_QOS_POLICY_HISTORY_KEEP_LAST);
  video_qos_.reliability(reliability_policy);
  video_qos_.durability(durability_policy);

  audio_qos_.history(RMW_QOS_POLICY_HISTORY_KEEP_LAST);
  audio_qos_.reliability(reliability_policy);
  audio_qos_.durability(durability_policy);

  std::string topic_prefix = "k4a/";


  // Register our topics
  if (pColorFormat == "jpeg")
  {
    // JPEG images are directly published on 'rgb/image_raw/compressed' so that
    // others can subscribe to 'rgb/image_raw' with compressed_image_transport.
    // This technique is described in:
    // http://wiki.ros.org/compressed_image_transport#Publishing_compressed_images_directly

    // I guess CompressedImage cannot use CameraPublisher. It needs its own separate publishers for the image
    // and the camera_info. https://answers.ros.org/question/385599/how-to-publish-a-compressedimage-in-ros2-foxy/
    rgb_jpeg_publisher_ = this->create_publisher<sensor_msgs::msg::CompressedImage>("rgb/image_raw/compressed", video_qos_);
    rgb_cam_info_jpeg_publisher_ = this->create_publisher<sensor_msgs::msg::CameraInfo>("rgb/camera_info", video_qos_);

    RCLCPP_INFO_STREAM(this->get_logger(), "Advertised on topic: " << rgb_jpeg_publisher_->get_topic_name());
  }
  else if (pColorFormat == "bgra")
  {
    rgb_raw_publisher_ = image_transport::create_camera_publisher(this, topic_prefix + "rgb/image_raw", video_qos_.get_rmw_qos_profile());

    RCLCPP_INFO_STREAM(this->get_logger(), "Advertised on topic: " << rgb_raw_publisher_.getTopic());
  }

  depth_raw_publisher_ = image_transport::create_camera_publisher(this, topic_prefix + "depth/image_raw", video_qos_.get_rmw_qos_profile());
  depth_rect_publisher_ = image_transport::create_camera_publisher(this,topic_prefix + "depth_to_rgb/image_raw", video_qos_.get_rmw_qos_profile());
  rgb_rect_publisher_ = image_transport::create_camera_publisher(this,  topic_prefix + "rgb_to_depth/image_raw", video_qos_.get_rmw_qos_profile());
  ir_raw_publisher_ = image_transport::create_camera_publisher(this, topic_prefix + "ir/image_raw", video_qos_.get_rmw_qos_profile());
  imu_orientation_publisher_ = create_publisher<sensor_msgs::msg::Imu>(topic_prefix + "imu", video_qos_);
  
  RCLCPP_INFO_STREAM(this->get_logger(), "Advertised on topic: " << depth_raw_publisher_.getTopic());
  RCLCPP_INFO_STREAM(this->get_logger(), "Advertised on topic: " << depth_rect_publisher_.getTopic());
  RCLCPP_INFO_STREAM(this->get_logger(), "Advertised on topic: " << rgb_rect_publisher_.getTopic());
  RCLCPP_INFO_STREAM(this->get_logger(), "Advertised on topic: " << ir_raw_publisher_.getTopic());
  RCLCPP_INFO_STREAM(this->get_logger(), "Advertised on topic: " << imu_orientation_publisher_->get_topic_name());


  if (this->get_parameter("point_cloud").as_bool() || this->get_parameter("rgb_point_cloud").as_bool()) {
    process_cloud_ = true;
    rclcpp::QoS cloud_qos = video_qos_;
    if (this->get_parameter("point_cloud_reliable").as_bool())
    {
      // Fragmented clouds survive poorly in BEST_EFFORT; RELIABLE + KeepLast(2)
      // allows retransmission without accumulating latency.
      cloud_qos = rclcpp::QoS(rclcpp::KeepLast(2)).reliability(RMW_QOS_POLICY_RELIABILITY_RELIABLE);
    }
    pointcloud_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(topic_prefix + "points2", cloud_qos);
    RCLCPP_INFO_STREAM(this->get_logger(), "Advertised on topic: " << pointcloud_publisher_->get_topic_name());

    const std::string compression = this->get_parameter("point_cloud_compression").as_string();
    if (!compression.empty() && compression != "zlib")
    {
      RCLCPP_WARN(this->get_logger(),
                  "point_cloud_compression='%s' not recognized (only 'zlib' is supported), compression disabled",
                  compression.c_str());
    }
    else if (!compression.empty())
    {
      pointcloud_compressed_publisher_ =
          create_publisher<azure_kinect_ros2_driver::msg::K4aPointCloudCompressed>(topic_prefix + "points2/compressed",
                                                                                   cloud_qos);
      RCLCPP_INFO_STREAM(this->get_logger(),
                         "Advertised on topic: " << pointcloud_compressed_publisher_->get_topic_name());
    }
  }


  if (this->get_parameter("audio_enabled").as_bool() && !k4a_playback_handle_)
  {
    audio_publisher_ = create_publisher<azure_kinect_ros2_driver::msg::K4aAudio>(topic_prefix + "audio/raw", audio_qos_);
    RCLCPP_INFO_STREAM(get_logger(),
                       "Advertised on topic: " << audio_publisher_->get_topic_name());

    if (this->get_parameter("audio_common_enabled").as_bool())
    {
      audio_common_publisher_ = create_publisher<audio_common_msgs::msg::AudioStamped>(topic_prefix + "audio", audio_qos_);
      RCLCPP_INFO_STREAM(get_logger(),
                         "Advertised on topic: " << audio_common_publisher_->get_topic_name());
    }
    if (this->get_parameter("audio_multiarray_enabled").as_bool())
    {
      audio_multiarray_publisher_ = create_publisher<std_msgs::msg::Float32MultiArray>(topic_prefix + "audio/array", audio_qos_);
      RCLCPP_INFO_STREAM(get_logger(),
                         "Advertised on topic: " << audio_multiarray_publisher_->get_topic_name());
    }
  }



}

K4AROS2Device::~K4AROS2Device()
{
  // Start tearing down the publisher threads
  running_ = false;

  if (frame_publisher_thread_.joinable())
  {
    RCLCPP_INFO(this->get_logger(), "Joining camera publisher thread");
    frame_publisher_thread_.join();
    RCLCPP_INFO(this->get_logger(), "Camera publisher thread joined");
  }

  if (imu_publisher_thread_.joinable())
  {
    RCLCPP_INFO(this->get_logger(), "Joining IMU publisher thread");
    imu_publisher_thread_.join();
    RCLCPP_INFO(this->get_logger(), "IMU publisher thread joined");
  }

  if (audio_publisher_thread_.joinable())
  {
    RCLCPP_INFO(this->get_logger(), "Joining audio publisher thread");
    audio_publisher_thread_.join();
    RCLCPP_INFO(this->get_logger(), "Audio publisher thread joined");
  }

  stopCameras();
  stopImu();
  stopAudio();

  if (k4a_playback_handle_)
  {
    k4a_playback_handle_.close();
  }
}

k4a_result_t K4AROS2Device::startCameras()
{
  if (!k4a_device_ && !k4a_playback_handle_)
  {
    return K4A_RESULT_FAILED;
  }

  k4a_device_configuration_t k4a_configuration = K4A_DEVICE_CONFIG_INIT_DISABLE_ALL;
  k4a_result_t result = K4AROSDeviceParams::GetDeviceConfig(&k4a_configuration, this);

  if (k4a_device_)
  {
    if (result != K4A_RESULT_SUCCEEDED)
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to generate a device configuration. Not starting camera!");
      return result;
    }

    // Now that we have a proposed camera configuration, we can
    // initialize the class which will take care of device calibration information
    calibration_data_->initialize(k4a_device_, k4a_configuration.depth_mode, k4a_configuration.color_resolution);
  }
  else if (k4a_playback_handle_)
  {
    // initialize the class which will take care of device calibration information from the playback_handle
    calibration_data_->initialize(k4a_playback_handle_);
  }


  if (k4a_device_)
  {
    RCLCPP_INFO_STREAM(this->get_logger(), "STARTING CAMERAS");
    k4a_device_.start_cameras(&k4a_configuration);
  }

  // Cannot assume the device timestamp begins increasing upon starting the cameras.
  // If we set the time base here, depending on the machine performance, the new timestamp
  // would lag the value of ros::Time::now() by at least 0.5 secs which is much larger than
  // the real transmission delay as can be observed using the rqt_plot tool.
  // start_time_ = ros::Time::now();

  // Prevent the worker thread from exiting immediately
  running_ = true;

  // Start the thread that will poll the cameras and publish frames
  frame_publisher_thread_ = thread(&K4AROS2Device::framePublisherThread, this);

  return K4A_RESULT_SUCCEEDED;
}

k4a_result_t K4AROS2Device::startImu()
{
  if (k4a_device_)
  {
    RCLCPP_INFO_STREAM(this->get_logger(), "STARTING IMU");
    k4a_device_.start_imu();
  }

  RCLCPP_DEBUG(this->get_logger(), "IMU started. Kicking off IMU publisher thread.");

  // Start the IMU publisher thread
  imu_publisher_thread_ = thread(&K4AROS2Device::imuPublisherThread, this);


  return K4A_RESULT_SUCCEEDED;
}

k4a_result_t K4AROS2Device::startAudio()
{
  audio_enabled_ = this->get_parameter("audio_enabled").as_bool();
  if (!audio_enabled_)
  {
    return K4A_RESULT_SUCCEEDED;
  }

  audio_common_enabled_ = this->get_parameter("audio_common_enabled").as_bool();
  audio_multiarray_enabled_ = this->get_parameter("audio_multiarray_enabled").as_bool();

  if (k4a_playback_handle_)
  {
    RCLCPP_WARN(this->get_logger(), "Audio capture is not supported in playback mode.");
    return K4A_RESULT_SUCCEEDED;
  }

  audio_device_ = this->get_parameter("audio_device").as_string();
  if (audio_device_.empty())
  {
    audio_device_ = FindKinectAudioDevice(this);
  }

  if (audio_device_.empty())
  {
    RCLCPP_ERROR(this->get_logger(),
                 "Audio enabled but no ALSA device was specified or auto-detected. Set audio_device. "
                 "List capture devices with 'arecord -l'.");
    return K4A_RESULT_FAILED;
  }

  int sample_rate_param = this->get_parameter("audio_sample_rate").as_int();
  int channels_param = this->get_parameter("audio_channels").as_int();
  int frames_per_buffer_param = this->get_parameter("audio_frames_per_buffer").as_int();

  audio_sample_rate_ = static_cast<unsigned int>(sample_rate_param > 0 ? sample_rate_param : 48000);
  audio_channels_ = static_cast<unsigned int>(channels_param > 0 ? channels_param : 7);
  audio_frames_per_buffer_ = static_cast<snd_pcm_uframes_t>(frames_per_buffer_param > 0 ? frames_per_buffer_param : 480);

  audio_frame_id_ = this->get_parameter("audio_frame_id").as_string();
  if (audio_frame_id_.empty())
  {
    audio_frame_id_ = calibration_data_->camera_base_frame_;
  }

  std::string format = this->get_parameter("audio_format").as_string();
  if (format == "s16")
  {
    audio_format_ = SND_PCM_FORMAT_S16_LE;
    audio_common_format_ = kAudioCommonFormatInt16;
  }
  else if (format == "s32")
  {
    audio_format_ = SND_PCM_FORMAT_S32_LE;
    audio_common_format_ = kAudioCommonFormatInt32;
  }
  else
  {
    RCLCPP_WARN_STREAM(this->get_logger(), "Unsupported audio_format '" << format << "'. Using s32.");
    audio_format_ = SND_PCM_FORMAT_S32_LE;
    audio_common_format_ = kAudioCommonFormatInt32;
  }

  int rc = snd_pcm_open(&audio_pcm_handle_, audio_device_.c_str(), SND_PCM_STREAM_CAPTURE, SND_PCM_NONBLOCK);
  if (rc < 0)
  {
    RCLCPP_ERROR_STREAM(this->get_logger(), "Failed to open ALSA device '" << audio_device_ << "': "
                                                                           << snd_strerror(rc));
    audio_pcm_handle_ = nullptr;
    return K4A_RESULT_FAILED;
  }

  snd_pcm_hw_params_t* hw_params = nullptr;
  snd_pcm_hw_params_alloca(&hw_params);

  rc = snd_pcm_hw_params_any(audio_pcm_handle_, hw_params);
  if (rc < 0)
  {
    RCLCPP_ERROR_STREAM(this->get_logger(), "ALSA hw_params_any failed: " << snd_strerror(rc));
    stopAudio();
    return K4A_RESULT_FAILED;
  }

  rc = snd_pcm_hw_params_set_access(audio_pcm_handle_, hw_params, SND_PCM_ACCESS_RW_INTERLEAVED);
  if (rc < 0)
  {
    RCLCPP_ERROR_STREAM(this->get_logger(), "ALSA set_access failed: " << snd_strerror(rc));
    stopAudio();
    return K4A_RESULT_FAILED;
  }

  if (snd_pcm_hw_params_test_format(audio_pcm_handle_, hw_params, audio_format_) < 0)
  {
    RCLCPP_ERROR_STREAM(this->get_logger(), "Audio device '" << audio_device_ << "' does not support format "
                        << snd_pcm_format_name(audio_format_) << ". Check supported formats with "
                        << "'arecord --dump-hw-params -D " << audio_device_ << "'");
    stopAudio();
    return K4A_RESULT_FAILED;
  }

  if (snd_pcm_hw_params_test_channels(audio_pcm_handle_, hw_params, audio_channels_) < 0)
  {
    RCLCPP_ERROR_STREAM(this->get_logger(), "Audio device '" << audio_device_ << "' does not support "
                        << audio_channels_ << " channels. Check supported channel counts with "
                        << "'arecord --dump-hw-params -D " << audio_device_ << "'");
    stopAudio();
    return K4A_RESULT_FAILED;
  }

  rc = snd_pcm_hw_params_set_format(audio_pcm_handle_, hw_params, audio_format_);
  if (rc < 0)
  {
    RCLCPP_ERROR_STREAM(this->get_logger(), "ALSA set_format failed: " << snd_strerror(rc));
    stopAudio();
    return K4A_RESULT_FAILED;
  }

  rc = snd_pcm_hw_params_set_channels(audio_pcm_handle_, hw_params, audio_channels_);
  if (rc < 0)
  {
    RCLCPP_ERROR_STREAM(this->get_logger(), "ALSA set_channels failed: " << snd_strerror(rc));
    stopAudio();
    return K4A_RESULT_FAILED;
  }

  unsigned int rate = audio_sample_rate_;
  int dir = 0;
  rc = snd_pcm_hw_params_set_rate_near(audio_pcm_handle_, hw_params, &rate, &dir);
  if (rc < 0)
  {
    RCLCPP_ERROR_STREAM(this->get_logger(), "ALSA set_rate failed: " << snd_strerror(rc));
    stopAudio();
    return K4A_RESULT_FAILED;
  }
  if (rate != audio_sample_rate_)
  {
    RCLCPP_WARN_STREAM(this->get_logger(), "Audio sample rate adjusted to " << rate << " Hz");
    audio_sample_rate_ = rate;
  }

  snd_pcm_uframes_t period_frames = audio_frames_per_buffer_;
  rc = snd_pcm_hw_params_set_period_size_near(audio_pcm_handle_, hw_params, &period_frames, &dir);
  if (rc < 0)
  {
    RCLCPP_WARN_STREAM(this->get_logger(), "ALSA set_period_size failed: " << snd_strerror(rc));
  }
  else
  {
    audio_frames_per_buffer_ = period_frames;
  }

  rc = snd_pcm_hw_params(audio_pcm_handle_, hw_params);
  if (rc < 0)
  {
    RCLCPP_ERROR_STREAM(this->get_logger(), "ALSA hw_params failed: " << snd_strerror(rc));
    stopAudio();
    return K4A_RESULT_FAILED;
  }

  rc = snd_pcm_prepare(audio_pcm_handle_);
  if (rc < 0)
  {
    RCLCPP_ERROR_STREAM(this->get_logger(), "ALSA prepare failed: " << snd_strerror(rc));
    stopAudio();
    return K4A_RESULT_FAILED;
  }

  rc = snd_pcm_start(audio_pcm_handle_);
  if (rc < 0) {
    RCLCPP_ERROR_STREAM(this->get_logger(),
                        "ALSA start failed: " << snd_strerror(rc));
    stopAudio();
    return K4A_RESULT_FAILED;
  }

  RCLCPP_INFO_STREAM(this->get_logger(), "Audio capture configured: device=" << audio_device_
                                                                             << " rate=" << audio_sample_rate_
                                                                             << " channels=" << audio_channels_
                                                                             << " frames_per_buffer="
                                                                             << audio_frames_per_buffer_);

  audio_publisher_thread_ = thread(&K4AROS2Device::audioPublisherThread, this);

  return K4A_RESULT_SUCCEEDED;
}

void K4AROS2Device::stopCameras()
{
  if (k4a_device_)
  {
    // Stop the K4A SDK
    RCLCPP_INFO(this->get_logger(), "Stopping K4A device");
    k4a_device_.stop_cameras();
    RCLCPP_INFO(this->get_logger(), "K4A device stopped");
  }
}

void K4AROS2Device::stopImu()
{
  if (k4a_device_)
  {
    k4a_device_.stop_imu();
  }
}

void K4AROS2Device::stopAudio()
{
  if (audio_pcm_handle_)
  {
    snd_pcm_drop(audio_pcm_handle_);
    snd_pcm_close(audio_pcm_handle_);
    audio_pcm_handle_ = nullptr;
  }
}

k4a_result_t K4AROS2Device::getDepthFrame(const k4a::capture& capture, std::shared_ptr<sensor_msgs::msg::Image>& depth_image,
                                         bool rectified = false)
{
  k4a::image k4a_depth_frame = capture.get_depth_image();

  if (!k4a_depth_frame)
  {
    RCLCPP_ERROR(this->get_logger(), "Cannot render depth frame: no frame");
    return K4A_RESULT_FAILED;
  }

  if (rectified)
  {
    calibration_data_->k4a_transformation_.depth_image_to_color_camera(k4a_depth_frame,
                                                                      &calibration_data_->transformed_depth_image_);

    return renderDepthToROS(depth_image, calibration_data_->transformed_depth_image_);
  }

  return renderDepthToROS(depth_image, k4a_depth_frame);
}

k4a_result_t K4AROS2Device::renderDepthToROS(std::shared_ptr<sensor_msgs::msg::Image>& depth_image, k4a::image& k4a_depth_frame)
{
  cv::Mat depth_frame_buffer_mat(k4a_depth_frame.get_height_pixels(), k4a_depth_frame.get_width_pixels(), CV_16UC1,
                                 k4a_depth_frame.get_buffer());
  cv::Mat new_image(k4a_depth_frame.get_height_pixels(), k4a_depth_frame.get_width_pixels(), CV_32FC1);

  depth_frame_buffer_mat.convertTo(new_image, CV_32FC1, 1.0 / 1000.0f);

  depth_image =
      cv_bridge::CvImage(std_msgs::msg::Header(), sensor_msgs::image_encodings::TYPE_32FC1, new_image).toImageMsg();

  return K4A_RESULT_SUCCEEDED;
}

k4a_result_t K4AROS2Device::getIrFrame(const k4a::capture& capture, std::shared_ptr<sensor_msgs::msg::Image>& ir_image)
{
  k4a::image k4a_ir_frame = capture.get_ir_image();

  if (!k4a_ir_frame)
  {
    RCLCPP_ERROR(this->get_logger(), "Cannot render IR frame: no frame");
    return K4A_RESULT_FAILED;
  }

  return renderIrToROS(ir_image, k4a_ir_frame);
}

k4a_result_t K4AROS2Device::renderIrToROS(std::shared_ptr<sensor_msgs::msg::Image>& ir_image, k4a::image& k4a_ir_frame)
{
  cv::Mat ir_buffer_mat(k4a_ir_frame.get_height_pixels(), k4a_ir_frame.get_width_pixels(), CV_16UC1,
                        k4a_ir_frame.get_buffer());

  // Rescale the image to mono8 for visualization and usage for visual(-inertial) odometry.
  if (this->get_parameter("rescale_ir_to_mono8").as_bool())
  {
    cv::Mat new_image(k4a_ir_frame.get_height_pixels(), k4a_ir_frame.get_width_pixels(), CV_8UC1);
    // Use a scaling factor to re-scale the image. If using the illuminators, a value of 1 is appropriate.
    // If using PASSIVE_IR, then a value of 10 is more appropriate; k4aviewer does a similar conversion.
    ir_buffer_mat.convertTo(new_image, CV_8UC1, this->get_parameter("ir_mono8_scaling_factor").as_double());
    ir_image = cv_bridge::CvImage(std_msgs::msg::Header(), sensor_msgs::image_encodings::MONO8, new_image).toImageMsg();
  }
  else
  {
    ir_image = cv_bridge::CvImage(std_msgs::msg::Header(), sensor_msgs::image_encodings::MONO16, ir_buffer_mat).toImageMsg();
  }

  return K4A_RESULT_SUCCEEDED;
}

k4a_result_t K4AROS2Device::getJpegRgbFrame(const k4a::capture& capture, std::shared_ptr<sensor_msgs::msg::CompressedImage> jpeg_image)
{
  k4a::image k4a_jpeg_frame = capture.get_color_image();

  if (!k4a_jpeg_frame)
  {
    RCLCPP_ERROR(this->get_logger(), "Cannot render Jpeg frame: no frame");
    return K4A_RESULT_FAILED;
  }

  const uint8_t* jpeg_frame_buffer = k4a_jpeg_frame.get_buffer();
  jpeg_image->format = "bgra8; jpeg compressed bgr8";
  jpeg_image->data.assign(jpeg_frame_buffer, jpeg_frame_buffer + k4a_jpeg_frame.get_size());
  return K4A_RESULT_SUCCEEDED;
}

k4a_result_t K4AROS2Device::getRbgFrame(const k4a::capture& capture, std::shared_ptr<sensor_msgs::msg::Image>& rgb_image,
                                       bool rectified = false)
{
  k4a::image k4a_bgra_frame = capture.get_color_image();

  if (!k4a_bgra_frame)
  {
    RCLCPP_ERROR(this->get_logger(), "Cannot render BGRA frame: no frame");
    return K4A_RESULT_FAILED;
  }

  size_t color_image_size =
      static_cast<size_t>(k4a_bgra_frame.get_width_pixels() * k4a_bgra_frame.get_height_pixels()) * sizeof(BgraPixel);

  if (k4a_bgra_frame.get_size() != color_image_size)
  {
    RCLCPP_WARN(this->get_logger(), "Invalid k4a_bgra_frame returned from K4A");
    return K4A_RESULT_FAILED;
  }

  if (rectified)
  {
    k4a::image k4a_depth_frame = capture.get_depth_image();

    calibration_data_->k4a_transformation_.color_image_to_depth_camera(k4a_depth_frame, k4a_bgra_frame,
                                                                      &calibration_data_->transformed_rgb_image_);


    return renderBGRA32ToROS(rgb_image, calibration_data_->transformed_rgb_image_);
  }

  return renderBGRA32ToROS(rgb_image, k4a_bgra_frame);
}

// Helper function that renders any BGRA K4A frame to a ROS ImagePtr. Useful for rendering intermediary frames
// during debugging of image processing functions
k4a_result_t K4AROS2Device::renderBGRA32ToROS(std::shared_ptr<sensor_msgs::msg::Image>& rgb_image, k4a::image& k4a_bgra_frame)
{
  cv::Mat rgb_buffer_mat(k4a_bgra_frame.get_height_pixels(), k4a_bgra_frame.get_width_pixels(), CV_8UC4,
                         k4a_bgra_frame.get_buffer());

  rgb_image = cv_bridge::CvImage(std_msgs::msg::Header(), sensor_msgs::image_encodings::BGRA8, rgb_buffer_mat).toImageMsg();

  return K4A_RESULT_SUCCEEDED;
}

k4a_result_t K4AROS2Device::getRgbPointCloudInDepthFrame(const k4a::capture& capture,
                                                         std::shared_ptr<sensor_msgs::msg::PointCloud2> point_cloud)
{
  const k4a::image k4a_depth_frame = capture.get_depth_image();
  if (!k4a_depth_frame)
  {
    RCLCPP_ERROR(this->get_logger(), "Cannot render RGB point cloud: no depth frame");
    return K4A_RESULT_FAILED;
  }

  const k4a::image k4a_bgra_frame = capture.get_color_image();
  if (!k4a_bgra_frame)
  {
    RCLCPP_ERROR(this->get_logger(), "Cannot render RGB point cloud: no BGRA frame");
    return K4A_RESULT_FAILED;
  }

  // Transform color image into the depth camera frame:
  calibration_data_->k4a_transformation_.color_image_to_depth_camera(k4a_depth_frame, k4a_bgra_frame,
                                                                    &calibration_data_->transformed_rgb_image_);

  // Tranform depth image to point cloud
  calibration_data_->k4a_transformation_.depth_image_to_point_cloud(k4a_depth_frame, K4A_CALIBRATION_TYPE_DEPTH,
                                                                   &calibration_data_->point_cloud_image_);

  point_cloud->header.frame_id = calibration_data_->tf_prefix_ + calibration_data_->depth_camera_frame_;
  point_cloud->header.stamp = timestampToROS(k4a_depth_frame.get_device_timestamp());
  this->printTimestampDebugMessage("RGB point cloud", point_cloud->header.stamp);

  return fillColorPointCloud(calibration_data_->point_cloud_image_, calibration_data_->transformed_rgb_image_,
                             point_cloud);
}

k4a_result_t K4AROS2Device::getRgbPointCloudInRgbFrame(const k4a::capture& capture,
                                                       std::shared_ptr<sensor_msgs::msg::PointCloud2>  point_cloud)
{
  k4a::image k4a_depth_frame = capture.get_depth_image();
  if (!k4a_depth_frame)
  {
    RCLCPP_ERROR(this->get_logger(), "Cannot render RGB point cloud: no depth frame");
    return K4A_RESULT_FAILED;
  }

  k4a::image k4a_bgra_frame = capture.get_color_image();
  if (!k4a_bgra_frame)
  {
    RCLCPP_ERROR(this->get_logger(), "Cannot render RGB point cloud: no BGRA frame");
    return K4A_RESULT_FAILED;
  }

  // transform depth image into color camera geometry
  calibration_data_->k4a_transformation_.depth_image_to_color_camera(k4a_depth_frame,
                                                                    &calibration_data_->transformed_depth_image_);

  // Tranform depth image to point cloud (note that this is now from the perspective of the color camera)
  calibration_data_->k4a_transformation_.depth_image_to_point_cloud(
      calibration_data_->transformed_depth_image_, K4A_CALIBRATION_TYPE_COLOR, &calibration_data_->point_cloud_image_);

  point_cloud->header.frame_id = calibration_data_->tf_prefix_ + calibration_data_->rgb_camera_frame_;
  point_cloud->header.stamp = timestampToROS(k4a_bgra_frame.get_device_timestamp());
  this->printTimestampDebugMessage("RGB point cloud", point_cloud->header.stamp);

  return fillColorPointCloud(calibration_data_->point_cloud_image_, k4a_bgra_frame, point_cloud);
}

k4a_result_t K4AROS2Device::getPointCloud(const k4a::capture& capture, std::shared_ptr<sensor_msgs::msg::PointCloud2>  point_cloud)
{
  k4a::image k4a_depth_frame = capture.get_depth_image();

  if (!k4a_depth_frame)
  {
    RCLCPP_ERROR(this->get_logger(), "Cannot render point cloud: no depth frame");
    return K4A_RESULT_FAILED;
  }

  point_cloud->header.frame_id = calibration_data_->tf_prefix_ + calibration_data_->depth_camera_frame_;
  point_cloud->header.stamp = timestampToROS(k4a_depth_frame.get_device_timestamp());
  this->printTimestampDebugMessage("Point cloud", point_cloud->header.stamp);

  // Tranform depth image to point cloud
  calibration_data_->k4a_transformation_.depth_image_to_point_cloud(k4a_depth_frame, K4A_CALIBRATION_TYPE_DEPTH,
                                                                   &calibration_data_->point_cloud_image_);

  return fillPointCloud(calibration_data_->point_cloud_image_, point_cloud);
}

static std::vector<sensor_msgs::msg::PointField> makePointCloud2Fields(bool with_rgb)
{
  std::vector<sensor_msgs::msg::PointField> fields;
  const char* names[4] = { "x", "y", "z", "rgb" };
  const uint32_t count = with_rgb ? 4u : 3u;
  for (uint32_t k = 0; k < count; k++)
  {
    sensor_msgs::msg::PointField f;
    f.name = names[k];
    f.offset = 4 * k;
    f.datatype = sensor_msgs::msg::PointField::FLOAT32;
    f.count = 1;
    fields.push_back(f);
  }
  return fields;
}

// Packed layout written by hand instead of PointCloud2Modifier/Iterator:
// x:FLOAT32@0, y:FLOAT32@4, z:FLOAT32@8, rgb:FLOAT32@12 -> point_step = 16 bytes
// (32 with setPointCloud2FieldsByString("xyz","rgb")). rgb packs (r<<16|g<<8|b).
k4a_result_t K4AROS2Device::fillColorPointCloud(const k4a::image& pointcloud_image, const k4a::image& color_image,
                                                std::shared_ptr<sensor_msgs::msg::PointCloud2>&  point_cloud)
{
  const uint32_t src_width = pointcloud_image.get_width_pixels();
  const uint32_t src_height = pointcloud_image.get_height_pixels();

  const size_t point_count = src_height * src_width;
  const size_t pixel_count = color_image.get_size() / sizeof(BgraPixel);
  if (point_count != pixel_count)
  {
    RCLCPP_WARN(this->get_logger(), "Color and depth image sizes do not match!");
    return K4A_RESULT_FAILED;
  }

  const uint32_t dec = static_cast<uint32_t>(
      std::max<int>(1, static_cast<int>(this->get_parameter("point_cloud_decimation").as_int())));
  const uint32_t out_width = (src_width + dec - 1) / dec;
  const uint32_t out_height = (src_height + dec - 1) / dec;

  point_cloud->height = out_height;
  point_cloud->width = out_width;
  point_cloud->is_dense = false;
  point_cloud->is_bigendian = false;
  point_cloud->point_step = 16;
  point_cloud->row_step = 16 * out_width;
  point_cloud->fields = makePointCloud2Fields(true);
  point_cloud->data.resize(static_cast<size_t>(point_cloud->row_step) * out_height);

  const int16_t* point_cloud_buffer = reinterpret_cast<const int16_t*>(pointcloud_image.get_buffer());
  const uint8_t* color_buffer = color_image.get_buffer();
  float* out = reinterpret_cast<float*>(point_cloud->data.data());

  constexpr float kMillimeterToMeter = 1.0 / 1000.0f;
  const float nan32 = std::numeric_limits<float>::quiet_NaN();

  for (uint32_t oy = 0; oy < out_height; oy++)
  {
    const size_t row0 = static_cast<size_t>(oy * dec) * src_width;
    for (uint32_t ox = 0; ox < out_width; ox++, out += 4)
    {
      const size_t i = row0 + static_cast<size_t>(ox) * dec;
      // Z in image frame:
      const float z = static_cast<float>(point_cloud_buffer[3 * i + 2]);
      // Alpha value:
      const uint8_t a = color_buffer[4 * i + 3];
      if (z <= 0.0f || a == 0)
      {
        out[0] = out[1] = out[2] = nan32;
        out[3] = 0.f;
      }
      else
      {
        out[0] = kMillimeterToMeter * static_cast<float>(point_cloud_buffer[3 * i + 0]);
        out[1] = kMillimeterToMeter * static_cast<float>(point_cloud_buffer[3 * i + 1]);
        out[2] = kMillimeterToMeter * z;
        uint32_t packed = (static_cast<uint32_t>(color_buffer[4 * i + 2]) << 16) |
                          (static_cast<uint32_t>(color_buffer[4 * i + 1]) << 8) |
                          static_cast<uint32_t>(color_buffer[4 * i + 0]);
        std::memcpy(&out[3], &packed, sizeof(float));
      }
    }
  }

  return K4A_RESULT_SUCCEEDED;
}

k4a_result_t K4AROS2Device::fillPointCloud(const k4a::image& pointcloud_image,
                                           std::shared_ptr<sensor_msgs::msg::PointCloud2> point_cloud)
{
  const uint32_t src_width = pointcloud_image.get_width_pixels();
  const uint32_t src_height = pointcloud_image.get_height_pixels();

  const uint32_t dec = static_cast<uint32_t>(
      std::max<int>(1, static_cast<int>(this->get_parameter("point_cloud_decimation").as_int())));
  const uint32_t out_width = (src_width + dec - 1) / dec;
  const uint32_t out_height = (src_height + dec - 1) / dec;

  point_cloud->height = out_height;
  point_cloud->width = out_width;
  point_cloud->is_dense = false;
  point_cloud->is_bigendian = false;
  point_cloud->point_step = 12;
  point_cloud->row_step = 12 * out_width;
  point_cloud->fields = makePointCloud2Fields(false);
  point_cloud->data.resize(static_cast<size_t>(point_cloud->row_step) * out_height);

  const int16_t* point_cloud_buffer = reinterpret_cast<const int16_t*>(pointcloud_image.get_buffer());
  float* out = reinterpret_cast<float*>(point_cloud->data.data());

  constexpr float kMillimeterToMeter = 1.0 / 1000.0f;
  const float nan32 = std::numeric_limits<float>::quiet_NaN();

  for (uint32_t oy = 0; oy < out_height; oy++)
  {
    const size_t row0 = static_cast<size_t>(oy * dec) * src_width;
    for (uint32_t ox = 0; ox < out_width; ox++, out += 3)
    {
      const size_t i = row0 + static_cast<size_t>(ox) * dec;
      const float z = static_cast<float>(point_cloud_buffer[3 * i + 2]);
      if (z <= 0.0f)
      {
        out[0] = out[1] = out[2] = nan32;
      }
      else
      {
        out[0] = kMillimeterToMeter * static_cast<float>(point_cloud_buffer[3 * i + 0]);
        out[1] = kMillimeterToMeter * static_cast<float>(point_cloud_buffer[3 * i + 1]);
        out[2] = kMillimeterToMeter * z;
      }
    }
  }

  return K4A_RESULT_SUCCEEDED;
}

// zlib-compresses the cloud data field and publishes on k4a/points2/compressed.
// The layout is serialized in `fields` as "name:datatype@offset,...", enough for
// points2_decompressor.py to rebuild the PointCloud2.
void K4AROS2Device::publishCompressedPointCloud(const sensor_msgs::msg::PointCloud2& point_cloud)
{
  if (!pointcloud_compressed_publisher_ || pointcloud_compressed_publisher_->get_subscription_count() == 0)
  {
    return;
  }

  azure_kinect_ros2_driver::msg::K4aPointCloudCompressed msg;
  msg.header = point_cloud.header;
  msg.compression = "zlib";
  msg.width = point_cloud.width;
  msg.height = point_cloud.height;
  msg.point_step = point_cloud.point_step;
  msg.row_step = point_cloud.row_step;
  msg.is_dense = point_cloud.is_dense;

  std::string layout;
  for (const auto& f : point_cloud.fields)
  {
    if (!layout.empty())
    {
      layout += ",";
    }
    layout += f.name + ":" + std::to_string(f.datatype) + "@" + std::to_string(f.offset);
  }
  msg.fields = layout;
  msg.original_size = static_cast<uint32_t>(point_cloud.data.size());

  int level = static_cast<int>(this->get_parameter("point_cloud_compression_level").as_int());
  level = std::min(9, std::max(0, level));

  uLongf dest_len = compressBound(static_cast<uLong>(point_cloud.data.size()));
  msg.data.resize(dest_len);
  const int rc = compress2(msg.data.data(), &dest_len, point_cloud.data.data(),
                           static_cast<uLong>(point_cloud.data.size()), level);
  if (rc != Z_OK)
  {
    RCLCPP_WARN(this->get_logger(), "zlib compress2() failed (rc=%d), compressed cloud not published", rc);
    return;
  }
  msg.data.resize(dest_len);

  pointcloud_compressed_publisher_->publish(msg);
}

k4a_result_t K4AROS2Device::getImuFrame(const k4a_imu_sample_t& sample, std::shared_ptr<sensor_msgs::msg::Imu> imu_msg)
{
  imu_msg->header.frame_id = calibration_data_->tf_prefix_ + calibration_data_->imu_frame_;
  imu_msg->header.stamp = timestampToROS(sample.acc_timestamp_usec);
  this->printTimestampDebugMessage("IMU", imu_msg->header.stamp);

  // The correct convention in ROS is to publish the raw sensor data, in the
  // sensor coordinate frame. Do that here.
  imu_msg->angular_velocity.x = sample.gyro_sample.xyz.x;
  imu_msg->angular_velocity.y = sample.gyro_sample.xyz.y;
  imu_msg->angular_velocity.z = sample.gyro_sample.xyz.z;

  imu_msg->linear_acceleration.x = sample.acc_sample.xyz.x;
  imu_msg->linear_acceleration.y = sample.acc_sample.xyz.y;
  imu_msg->linear_acceleration.z = sample.acc_sample.xyz.z;

  // Disable the orientation component of the IMU message since it's invalid
  imu_msg->orientation_covariance[0] = -1.0;

  return K4A_RESULT_SUCCEEDED;
}


void K4AROS2Device::framePublisherThread()
{
  rclcpp::Rate loop_rate(this->get_parameter("fps").as_int());

  // k4a_wait_result_t wait_result;
  k4a_result_t result;

  std::shared_ptr<sensor_msgs::msg::CameraInfo> rgb_raw_camera_info = std::make_shared<sensor_msgs::msg::CameraInfo>();
  std::shared_ptr<sensor_msgs::msg::CameraInfo> depth_raw_camera_info = std::make_shared<sensor_msgs::msg::CameraInfo>();
  std::shared_ptr<sensor_msgs::msg::CameraInfo> rgb_rect_camera_info = std::make_shared<sensor_msgs::msg::CameraInfo>();
  std::shared_ptr<sensor_msgs::msg::CameraInfo> depth_rect_camera_info = std::make_shared<sensor_msgs::msg::CameraInfo>();
  std::shared_ptr<sensor_msgs::msg::CameraInfo> ir_raw_camera_info = std::make_shared<sensor_msgs::msg::CameraInfo>();

  rclcpp::Time capture_time;

  k4a::capture capture;

  calibration_data_->getDepthCameraInfo(depth_raw_camera_info);
  calibration_data_->getRgbCameraInfo(rgb_raw_camera_info);
  calibration_data_->getDepthCameraInfo(rgb_rect_camera_info);
  calibration_data_->getRgbCameraInfo(depth_rect_camera_info);
  calibration_data_->getDepthCameraInfo(ir_raw_camera_info);

  //while (running_ && rclcpp::ok() && !rclcpp::isShuttingDown())
  RCLCPP_INFO(this->get_logger(), "Starting image grab loop...");
  while (running_ && rclcpp::ok())
  {

    rclcpp::Time cycle_start_time = this->now();

    if (k4a_device_)
    {
      RCLCPP_DEBUG(this->get_logger(), "Processing k4a device loop");
      // TODO: consider appropriate capture timeout based on camera framerate
      if (!k4a_device_.get_capture(&capture, std::chrono::milliseconds(K4A_WAIT_INFINITE)))
      {
        RCLCPP_FATAL(this->get_logger(), "Failed to poll cameras: node cannot continue.");
        rclcpp::shutdown();
        return;
      }
      else
      {

        if (this->get_parameter("depth_enabled").as_bool())
        {
          // Update the timestamp offset based on the difference between the system timestamp (i.e., arrival at USB bus)
          // and device timestamp (i.e., hardware clock at exposure start).
          updateTimestampOffset(capture.get_ir_image().get_device_timestamp(),
                                capture.get_ir_image().get_system_timestamp());
        }
        else if (this->get_parameter("color_enabled").as_bool())
        {
          updateTimestampOffset(capture.get_color_image().get_device_timestamp(),
                                capture.get_color_image().get_system_timestamp());
        }
      }
    }
    else if (k4a_playback_handle_)
    {
      std::lock_guard<std::mutex> guard(k4a_playback_handle_mutex_);
      if (!k4a_playback_handle_.get_next_capture(&capture))
      {
        // rewind recording if looping is enabled
        if (this->get_parameter("recording_loop_enabled").as_bool())
        {
          k4a_playback_handle_.seek_timestamp(std::chrono::microseconds(0), K4A_PLAYBACK_SEEK_BEGIN);
          k4a_playback_handle_.get_next_capture(&capture);
          imu_stream_end_of_file_ = false;
          last_imu_time_usec_ = 0;
        }
        else
        {
          RCLCPP_INFO(this->get_logger(), "Recording reached end of file. Node will not continue.");
          rclcpp::shutdown();
          return;
        }
      }

      last_capture_time_usec_ = getCaptureTimestamp(capture).count();
    }

    // Instantiate messages to be published
    std::shared_ptr<sensor_msgs::msg::CompressedImage> rgb_jpeg_frame =
        std::shared_ptr<sensor_msgs::msg::CompressedImage>();

    std::shared_ptr<sensor_msgs::msg::Image> ir_raw_frame =
        std::make_shared<sensor_msgs::msg::Image>();

    std::shared_ptr<sensor_msgs::msg::Image> rgb_raw_frame =
        std::shared_ptr<sensor_msgs::msg::Image>();

    std::shared_ptr<sensor_msgs::msg::Image> rgb_rect_frame =
        std::shared_ptr<sensor_msgs::msg::Image>();

    std::shared_ptr<sensor_msgs::msg::Image> depth_raw_frame =
        std::shared_ptr<sensor_msgs::msg::Image>();

    std::shared_ptr<sensor_msgs::msg::Image> depth_rect_frame =
        std::shared_ptr<sensor_msgs::msg::Image>();

    std::shared_ptr<sensor_msgs::msg::PointCloud2> point_cloud =
        std::make_shared<sensor_msgs::msg::PointCloud2>();

    // The cloud is computed first in the cycle so its latency is ~1/fps instead
    // of (latency of all images + 1/fps); images can tolerate being computed after.
    const bool raw_cloud_subs = pointcloud_publisher_ && pointcloud_publisher_->get_subscription_count() > 0;
    const bool compressed_cloud_subs =
        pointcloud_compressed_publisher_ && pointcloud_compressed_publisher_->get_subscription_count() > 0;
    if (process_cloud_ && (raw_cloud_subs || compressed_cloud_subs) &&
        (k4a_device_ || (capture.get_color_image() != nullptr && capture.get_depth_image() != nullptr)))
    {
      RCLCPP_DEBUG(this->get_logger(), "Processing point cloud...");
      if (this->get_parameter("rgb_point_cloud").as_bool())
      {
        if (this->get_parameter("point_cloud_in_depth_frame").as_bool())
        {
          result = getRgbPointCloudInDepthFrame(capture, point_cloud);
        }
        else
        {
          result = getRgbPointCloudInRgbFrame(capture, point_cloud);
        }

        if (result != K4A_RESULT_SUCCEEDED)
        {
          RCLCPP_ERROR_STREAM(this->get_logger(), "Failed to get RGB Point Cloud");
          rclcpp::shutdown();
          return;
        }
      }
      else if (this->get_parameter("point_cloud").as_bool())
      {
        result = getPointCloud(capture, point_cloud);

        if (result != K4A_RESULT_SUCCEEDED)
        {
          RCLCPP_ERROR_STREAM(this->get_logger(), "Failed to get Point Cloud");
          rclcpp::shutdown();
          return;
        }
      }

      if (raw_cloud_subs)
      {
        pointcloud_publisher_->publish(*point_cloud);
      }
      if (compressed_cloud_subs)
      {
        publishCompressedPointCloud(*point_cloud);
      }
    }

    if (this->get_parameter("depth_enabled").as_bool())
    {
      // Only do compute if we have subscribers
      // Only create ir frame when we are using a device or we have an ir image.
      // Recordings may not have synchronized captures. For unsynchronized captures without ir image skip ir frame.
      if ((ir_raw_publisher_.getNumSubscribers() > 0) && (k4a_device_ || capture.get_ir_image() != nullptr))
      {
        // IR images are available in all depth modes
        result = getIrFrame(capture, ir_raw_frame);

        if (result != K4A_RESULT_SUCCEEDED)
        {
          RCLCPP_ERROR_STREAM(this->get_logger(), "Failed to get raw IR frame");
          rclcpp::shutdown();
          return;
        }
        else if (result == K4A_RESULT_SUCCEEDED)
        {
          capture_time = timestampToROS(capture.get_ir_image().get_device_timestamp());
          this->printTimestampDebugMessage("IR image", capture_time);

          // Re-sychronize the timestamps with the capture timestamp
          ir_raw_camera_info->header.stamp = capture_time;
          ir_raw_frame->header.stamp = capture_time;
          ir_raw_frame->header.frame_id = calibration_data_->tf_prefix_ + calibration_data_->depth_camera_frame_;

          ir_raw_publisher_.publish(ir_raw_frame, ir_raw_camera_info);
        }
      }

      // Depth images are not available in PASSIVE_IR mode
      if (calibration_data_->k4a_calibration_.depth_mode != K4A_DEPTH_MODE_PASSIVE_IR)
      {
        // Only create depth frame when we are using a device or we have an depth image.
        // Recordings may not have synchronized captures. For unsynchronized captures without depth image skip depth
        // frame.
        if ((depth_raw_publisher_.getNumSubscribers() > 0) &&
            (k4a_device_ || capture.get_depth_image() != nullptr))
        {
          RCLCPP_DEBUG_STREAM(this->get_logger(), "Processing depth raw subscription(s): " << depth_raw_publisher_.getNumSubscribers());

          result = getDepthFrame(capture, depth_raw_frame);

          if (result != K4A_RESULT_SUCCEEDED)
          {
            RCLCPP_ERROR_STREAM(this->get_logger(), "Failed to get raw depth frame");
            rclcpp::shutdown();
            return;
          }
          else if (result == K4A_RESULT_SUCCEEDED)
          {
            capture_time = timestampToROS(capture.get_depth_image().get_device_timestamp());
            this->printTimestampDebugMessage("Depth image", capture_time);

            // Re-sychronize the timestamps with the capture timestamp
            depth_raw_camera_info->header.stamp = capture_time;
            depth_raw_frame->header.stamp = capture_time;
            depth_raw_frame->header.frame_id = calibration_data_->tf_prefix_ + calibration_data_->depth_camera_frame_;

            depth_raw_publisher_.publish(depth_raw_frame,depth_raw_camera_info);
          }
        }

        // We can only rectify the depth into the color co-ordinates if the color camera is enabled!
        // Only create rect depth frame when we are using a device or we have an depth image.
        // Recordings may not have synchronized captures. For unsynchronized captures without depth image skip rect
        // depth frame.
        if (this->get_parameter("color_enabled").as_bool() &&
            depth_rect_publisher_.getNumSubscribers() > 0 &&
            (k4a_device_ || capture.get_depth_image() != nullptr))
        {
          RCLCPP_DEBUG_STREAM(this->get_logger(), "Processing depth rect subscription(s): " << depth_rect_publisher_.getNumSubscribers());

          result = getDepthFrame(capture, depth_rect_frame, true /* rectified */);

          if (result != K4A_RESULT_SUCCEEDED)
          {
            RCLCPP_ERROR_STREAM(this->get_logger(), "Failed to get rectifed depth frame");
            rclcpp::shutdown();
            return;
          }
          else if (result == K4A_RESULT_SUCCEEDED)
          {
            capture_time = timestampToROS(capture.get_depth_image().get_device_timestamp());
            this->printTimestampDebugMessage("Depth image", capture_time);

            depth_rect_frame->header.stamp = capture_time;
            depth_rect_frame->header.frame_id = calibration_data_->tf_prefix_ + calibration_data_->rgb_camera_frame_;

            // Re-synchronize the header timestamps since we cache the camera calibration message
            depth_rect_camera_info->header.stamp = capture_time;

            depth_rect_publisher_.publish(depth_rect_frame, depth_rect_camera_info);
          }
        }


      }
    }

    if (this->get_parameter("color_enabled").as_bool())
    {
      // Only create rgb frame when we are using a device or we have a color image.
      // Recordings may not have synchronized captures. For unsynchronized captures without color image skip rgb frame.
      if (this->get_parameter("color_format").as_string() == "jpeg")
      {
        if (rgb_jpeg_publisher_->get_subscription_count()  > 0 &&
            (k4a_device_ || capture.get_color_image() != nullptr))
        {
          result = getJpegRgbFrame(capture, rgb_jpeg_frame);

          if (result != K4A_RESULT_SUCCEEDED)
          {
            RCLCPP_ERROR_STREAM(this->get_logger(), "Failed to get Jpeg frame");
            rclcpp::shutdown();
            return;
          }

          capture_time = timestampToROS(capture.get_color_image().get_device_timestamp());
          this->printTimestampDebugMessage("Color image", capture_time);

          rgb_jpeg_frame->header.stamp = capture_time;
          rgb_jpeg_frame->header.frame_id = calibration_data_->tf_prefix_ + calibration_data_->rgb_camera_frame_;
          // Re-synchronize the header timestamps since we cache the camera calibration message
          rgb_raw_camera_info->header.stamp = capture_time;

          rgb_jpeg_publisher_->publish(*rgb_jpeg_frame);
          rgb_cam_info_jpeg_publisher_->publish(*rgb_raw_camera_info);
        }
      }
      else if (this->get_parameter("color_format").as_string() == "bgra")
      {
        if (rgb_raw_publisher_.getNumSubscribers() > 0 &&
            (k4a_device_ || capture.get_color_image() != nullptr))
        {
          RCLCPP_DEBUG_STREAM(this->get_logger(), "Processing RGB raw subscription(s): " << rgb_raw_publisher_.getNumSubscribers());

          result = getRbgFrame(capture, rgb_raw_frame);

          if (result != K4A_RESULT_SUCCEEDED)
          {
            RCLCPP_ERROR_STREAM(this->get_logger(), "Failed to get RGB frame");
            rclcpp::shutdown();
            return;
          }

          capture_time = timestampToROS(capture.get_color_image().get_device_timestamp());
          this->printTimestampDebugMessage("Color image", capture_time);

          rgb_raw_frame->header.stamp = capture_time;
          rgb_raw_frame->header.frame_id = calibration_data_->tf_prefix_ + calibration_data_->rgb_camera_frame_;

          // Re-synchronize the header timestamps since we cache the camera calibration message
          rgb_raw_camera_info->header.stamp = capture_time;

          rgb_raw_publisher_.publish(rgb_raw_frame, rgb_raw_camera_info);
        }

        // We can only rectify the color into the depth co-ordinates if the depth camera is enabled and processing depth
        // data Only create rgb rect frame when we are using a device or we have a synchronized image. Recordings may
        // not have synchronized captures. For unsynchronized captures image skip rgb rect frame.
        if (this->get_parameter("depth_enabled").as_bool() &&
            (calibration_data_->k4a_calibration_.depth_mode != K4A_DEPTH_MODE_PASSIVE_IR) &&
            rgb_rect_publisher_.getNumSubscribers() > 0 &&
            (k4a_device_ || (capture.get_color_image() != nullptr && capture.get_depth_image() != nullptr)))
        {
          RCLCPP_DEBUG_STREAM(this->get_logger(), "Processing RGB rect subscription(s): " << rgb_rect_publisher_.getNumSubscribers());
          result = getRbgFrame(capture, rgb_rect_frame, true /* rectified */);

          if (result != K4A_RESULT_SUCCEEDED)
          {
            RCLCPP_ERROR_STREAM(this->get_logger(), "Failed to get rectifed depth frame");
            rclcpp::shutdown();
            return;
          }

          capture_time = timestampToROS(capture.get_color_image().get_device_timestamp());
          this->printTimestampDebugMessage("Color image", capture_time);

          rgb_rect_frame->header.stamp = capture_time;
          rgb_rect_frame->header.frame_id = calibration_data_->tf_prefix_ + calibration_data_->depth_camera_frame_;

          // Re-synchronize the header timestamps since we cache the camera calibration message
          rgb_rect_camera_info->header.stamp = capture_time;

          rgb_rect_publisher_.publish(rgb_rect_frame,rgb_rect_camera_info);
        }
      }
    }


    rclcpp::Duration cycle_time = this->now() - cycle_start_time;

    // If the cycle took longer than the expected rate (1/fps)
    if (cycle_time > loop_rate.period())
    {
      RCLCPP_WARN_STREAM(this->get_logger(), "Image processing thread is running behind."
                                       << std::endl
                                       << "Expected max loop time: " << loop_rate.period().count() / 1000000000. << std::endl
                                       << "Actual loop time: " << cycle_time.seconds() << std::endl);
    }

    loop_rate.sleep();
  }
}

k4a_imu_sample_t K4AROS2Device::computeMeanIMUSample(const std::vector<k4a_imu_sample_t>& samples)
{
  // Compute mean sample
  // Using double-precision version of imu sample struct to avoid overflow
  k4a_imu_accumulator_t mean;
  for (auto imu_sample : samples)
  {
    mean += imu_sample;
  }
  float num_samples = samples.size();
  mean /= num_samples;

  // Convert to floating point
  k4a_imu_sample_t mean_float;
  mean.to_float(mean_float);
  // Use most timestamp of most recent sample
  mean_float.acc_timestamp_usec = samples.back().acc_timestamp_usec;
  mean_float.gyro_timestamp_usec = samples.back().gyro_timestamp_usec;

  return mean_float;
}

void K4AROS2Device::imuPublisherThread()
{
  rclcpp::Rate loop_rate(300);

  k4a_result_t result;
  k4a_imu_sample_t sample;

  // For IMU throttling
  unsigned int count = 0;
  unsigned int target_count = IMU_MAX_RATE / this->get_parameter("imu_rate_target").as_int();
  std::vector<k4a_imu_sample_t> accumulated_samples;
  accumulated_samples.reserve(target_count);
  bool throttling = target_count > 1;

  RCLCPP_DEBUG(this->get_logger(), "Starting IMU read loop.");

  //while (running_ && ros::ok() && !ros::isShuttingDown())
  while (running_ && rclcpp::ok())
  {
    if (k4a_device_)
    {
      // IMU messages are delivered in batches at 300 Hz. Drain the queue of IMU messages by
      // constantly reading until we get a timeout
      bool read = false;
      do
      {
        read = k4a_device_.get_imu_sample(&sample, std::chrono::milliseconds(0));

        if (read)
        {

          if (throttling)
          {
            accumulated_samples.push_back(sample);
            count++;
          }

          if (count % target_count == 0)
          {
            //ImuPtr imu_msg(new Imu);
            std::shared_ptr<sensor_msgs::msg::Imu> imu_msg = std::make_shared<sensor_msgs::msg::Imu>();


            if (throttling)
            {
              k4a_imu_sample_t mean_sample_float = computeMeanIMUSample(accumulated_samples);
              result = getImuFrame(mean_sample_float, imu_msg);
              accumulated_samples.clear();
              count = 0;
            }
            else
            {
              result = getImuFrame(sample, imu_msg);
            }

            if (result != K4A_RESULT_SUCCEEDED)
            {
              RCLCPP_FATAL(this->get_logger(), "Failed to get IMU frame, shutting down");
              rclcpp::shutdown();
            }


            imu_orientation_publisher_->publish(*imu_msg);
          }
        }

      } while (read);
    }
    else if (k4a_playback_handle_)
    {
      // publish imu messages as long as the imu timestamp is less than the last capture timestamp to catch up to the
      // cameras compare signed with unsigned shouldn't cause a problem because timestamps should always be positive
      while (last_imu_time_usec_ <= last_capture_time_usec_ && !imu_stream_end_of_file_)
      {
        std::lock_guard<std::mutex> guard(k4a_playback_handle_mutex_);
        if (!k4a_playback_handle_.get_next_imu_sample(&sample))
        {
          imu_stream_end_of_file_ = true;
        }
        else
        {
          if (throttling)
          {
            accumulated_samples.push_back(sample);
            count++;
          }

          if (count % target_count == 0)
          {
            std::shared_ptr<sensor_msgs::msg::Imu> imu_msg = std::make_shared<sensor_msgs::msg::Imu>();

            if (throttling)
            {
              k4a_imu_sample_t mean_sample_float = computeMeanIMUSample(accumulated_samples);
              result = getImuFrame(mean_sample_float, imu_msg);
              accumulated_samples.clear();
              count = 0;
            }
            else
            {
              result = getImuFrame(sample, imu_msg);
            }

            if (result != K4A_RESULT_SUCCEEDED)
            {
              RCLCPP_FATAL(this->get_logger(), "Failed to get IMU frame, shutting down");
              rclcpp::shutdown();
            }

            imu_orientation_publisher_->publish(*imu_msg);
            last_imu_time_usec_ = sample.acc_timestamp_usec;
          }
        }
      }
    }

    RCLCPP_DEBUG(this->get_logger(), "Frame grab cycle complete, sleeping...");
    loop_rate.sleep();
  }
}

void K4AROS2Device::audioPublisherThread()
{
  if (!audio_pcm_handle_)
  {
    return;
  }

  const bool format_is_s16 = (audio_format_ == SND_PCM_FORMAT_S16_LE);
  const size_t buffer_samples = static_cast<size_t>(audio_frames_per_buffer_) * audio_channels_;
  std::vector<int16_t> audio_buffer_s16;
  std::vector<int32_t> audio_buffer_s32;
  if (format_is_s16)
  {
    audio_buffer_s16.resize(buffer_samples);
  }
  else
  {
    audio_buffer_s32.resize(buffer_samples);
  }

  int consecutive_errors = 0;

  RCLCPP_INFO(this->get_logger(), "Starting audio capture loop...");
  while (running_ && rclcpp::ok())
  {
    int wait_rc = snd_pcm_wait(audio_pcm_handle_, 2000);
    if (wait_rc == 0)
    {
      RCLCPP_INFO(this->get_logger(), "Timeout... have you started listening ?");
      continue;
    }
    if (wait_rc < 0)
    {
      int recover_rc = snd_pcm_recover(audio_pcm_handle_, wait_rc, 1);
      if (recover_rc < 0)
      {
        RCLCPP_ERROR_STREAM(this->get_logger(), "ALSA wait error: " << snd_strerror(wait_rc));
        consecutive_errors++;
        std::this_thread::sleep_for(std::chrono::seconds(std::min(consecutive_errors, 5)));
        continue;
      }
    }

    snd_pcm_sframes_t frames = snd_pcm_readi(audio_pcm_handle_,
                                             format_is_s16 ? static_cast<void*>(audio_buffer_s16.data())
                                                           : static_cast<void*>(audio_buffer_s32.data()),
                                             audio_frames_per_buffer_);
    if (frames == -EAGAIN)
    {
      continue;
    }
    if (frames == -EPIPE)
    {
      int prepare_rc = snd_pcm_prepare(audio_pcm_handle_);
      if (prepare_rc < 0)
      {
        RCLCPP_ERROR_STREAM(this->get_logger(), "ALSA prepare failed after overrun: " << snd_strerror(prepare_rc));
        consecutive_errors++;
        std::this_thread::sleep_for(std::chrono::seconds(std::min(consecutive_errors, 5)));
      }
      continue;
    }
    if (frames < 0)
    {
      int recover_rc = snd_pcm_recover(audio_pcm_handle_, static_cast<int>(frames), 1);
      if (recover_rc < 0)
      {
        RCLCPP_ERROR_STREAM(this->get_logger(), "ALSA read error: " << snd_strerror(static_cast<int>(frames)));
        consecutive_errors++;
        std::this_thread::sleep_for(std::chrono::seconds(std::min(consecutive_errors, 5)));
      }
      continue;
    }

    if (frames == 0)
    {
      continue;
    }

    consecutive_errors = 0;

    const rclcpp::Time stamp = this->now();

    const bool publish_k4a = audio_publisher_ && audio_publisher_->get_subscription_count() > 0;
    const bool publish_common = audio_common_enabled_ && audio_common_publisher_ &&
                                audio_common_publisher_->get_subscription_count() > 0;
    const bool publish_multiarray = audio_multiarray_enabled_ && audio_multiarray_publisher_ &&
                                    audio_multiarray_publisher_->get_subscription_count() > 0;

    if (!publish_k4a && !publish_common && !publish_multiarray)
    {
      continue;
    }

    const size_t frames_count = static_cast<size_t>(frames);
    const size_t channels = static_cast<size_t>(audio_channels_);
    const size_t sample_count = frames_count * channels;

    if (publish_k4a)
    {
      auto msg = std::make_shared<azure_kinect_ros2_driver::msg::K4aAudio>();
      msg->header.stamp = stamp;
      msg->header.frame_id = calibration_data_->tf_prefix_ + audio_frame_id_;
      msg->sample_rate = audio_sample_rate_;
      msg->channels = static_cast<uint8_t>(audio_channels_);
      msg->format = format_is_s16 ? "s16" : "s32";
      msg->frame_count = static_cast<uint32_t>(frames);
      msg->data.resize(sample_count);

      if (format_is_s16)
      {
        for (size_t i = 0; i < sample_count; ++i)
        {
          msg->data[i] = static_cast<int32_t>(audio_buffer_s16[i]);
        }
      }
      else
      {
        std::copy_n(audio_buffer_s32.data(), sample_count, msg->data.begin());
      }

      audio_publisher_->publish(*msg);
    }

    if (publish_common)
    {
      audio_common_msgs::msg::AudioStamped msg;
      msg.header.stamp = stamp;
      msg.header.frame_id = calibration_data_->tf_prefix_ + audio_frame_id_;
      msg.audio.info.format = audio_common_format_;
      msg.audio.info.channels = static_cast<int32_t>(audio_channels_);
      msg.audio.info.rate = static_cast<int32_t>(audio_sample_rate_);
      msg.audio.info.chunk = static_cast<int32_t>(frames);

      if (audio_common_format_ == kAudioCommonFormatInt16)
      {
        msg.audio.audio_data.int16_data.assign(audio_buffer_s16.begin(), audio_buffer_s16.begin() + sample_count);
      }
      else
      {
        msg.audio.audio_data.int32_data.assign(audio_buffer_s32.begin(), audio_buffer_s32.begin() + sample_count);
      }

      audio_common_publisher_->publish(msg);
    }

    if (publish_multiarray)
    {
      const float scale = format_is_s16 ? kAudioS16Scale : kAudioS32Scale;
      std_msgs::msg::Float32MultiArray msg;
      msg.layout.dim.resize(2);
      msg.layout.dim[0].label = "channels";
      msg.layout.dim[0].size = static_cast<uint32_t>(channels);
      msg.layout.dim[0].stride = static_cast<uint32_t>(frames_count);
      msg.layout.dim[1].label = "frames";
      msg.layout.dim[1].size = static_cast<uint32_t>(frames_count);
      msg.layout.dim[1].stride = 1;
      msg.layout.data_offset = 0;
      msg.data.resize(sample_count);

      for (size_t channel = 0; channel < channels; ++channel)
      {
        for (size_t frame = 0; frame < frames_count; ++frame)
        {
          const size_t interleaved_idx = frame * channels + channel;
          const size_t out_idx = channel * frames_count + frame;
          const float sample = format_is_s16 ? static_cast<float>(audio_buffer_s16[interleaved_idx])
                                             : static_cast<float>(audio_buffer_s32[interleaved_idx]);
          msg.data[out_idx] = sample * scale;
        }
      }

      audio_multiarray_publisher_->publish(msg);
    }
  }
}
std::chrono::microseconds K4AROS2Device::getCaptureTimestamp(const k4a::capture& capture)
{
  // Captures don't actually have timestamps, images do, so we have to look at all the images
  // associated with the capture.  We just return the first one we get back.
  //
  // We check the IR capture instead of the depth capture because if the depth camera is started
  // in passive IR mode, it only has an IR image (i.e. no depth image), but there is no mode
  // where a capture will have a depth image but not an IR image.
  //
  const auto irImage = capture.get_ir_image();
  if (irImage != nullptr)
  {
    return irImage.get_device_timestamp();
  }

  const auto colorImage = capture.get_color_image();
  if (colorImage != nullptr)
  {
    return colorImage.get_device_timestamp();
  }

  return std::chrono::microseconds::zero();
}

// Converts a k4a *device* timestamp to a ros::Time object
rclcpp::Time K4AROS2Device::timestampToROS(const std::chrono::microseconds& k4a_timestamp_us)
{
  // This will give INCORRECT timestamps until the first image.
  if (device_to_realtime_offset_.count() == 0)
  {
    initializeTimestampOffset(k4a_timestamp_us);
  }

  std::chrono::nanoseconds timestamp_in_realtime = k4a_timestamp_us + device_to_realtime_offset_;
  // Set as ROS_TIME clock
  rclcpp::Time ros_time(timestamp_in_realtime.count(), RCL_ROS_TIME);

  return ros_time;
}

// Converts a k4a_imu_sample_t timestamp to a ros::Time object
rclcpp::Time K4AROS2Device::timestampToROS(const uint64_t& k4a_timestamp_us)
{
  return timestampToROS(std::chrono::microseconds(k4a_timestamp_us));
}

void K4AROS2Device::initializeTimestampOffset(const std::chrono::microseconds& k4a_device_timestamp_us)
{
  // We have no better guess than "now".
  std::chrono::nanoseconds realtime_clock = std::chrono::system_clock::now().time_since_epoch();

  device_to_realtime_offset_ = realtime_clock - k4a_device_timestamp_us;

  RCLCPP_WARN_STREAM(this->get_logger(), "Initializing the device to realtime offset based on wall clock: "
                  << device_to_realtime_offset_.count() << " ns");
}

void K4AROS2Device::updateTimestampOffset(const std::chrono::microseconds& k4a_device_timestamp_us,
                                         const std::chrono::nanoseconds& k4a_system_timestamp_ns)
{
  // System timestamp is on monotonic system clock.
  // Device time is on AKDK hardware clock.
  // We want to continuously estimate diff between realtime and AKDK hardware clock as low-pass offset.
  // This consists of two parts: device to monotonic, and monotonic to realtime.

  // First figure out realtime to monotonic offset. This will change to keep updating it.
  std::chrono::nanoseconds realtime_clock = std::chrono::system_clock::now().time_since_epoch();
  std::chrono::nanoseconds monotonic_clock = std::chrono::steady_clock::now().time_since_epoch();

  std::chrono::nanoseconds monotonic_to_realtime = realtime_clock - monotonic_clock;

  // Next figure out the other part (combined).
  std::chrono::nanoseconds device_to_realtime =
      k4a_system_timestamp_ns - k4a_device_timestamp_us + monotonic_to_realtime;
  // If we're over a second off, just snap into place.
  if (device_to_realtime_offset_.count() == 0 ||
      std::abs((device_to_realtime_offset_ - device_to_realtime).count()) > 1e7)
  {
    RCLCPP_WARN_STREAM(this->get_logger(), "Initializing or re-initializing the device to realtime offset: "
      << device_to_realtime.count() << " ns");

    device_to_realtime_offset_ = device_to_realtime;
  }
  else
  {
    // Low-pass filter!
    constexpr double alpha = 0.10;
    device_to_realtime_offset_ = device_to_realtime_offset_ +
                                 std::chrono::nanoseconds(static_cast<int64_t>(
                                     std::floor(alpha * (device_to_realtime - device_to_realtime_offset_).count())));
  }
}




void K4AROS2Device::printTimestampDebugMessage(const std::string& name, const rclcpp::Time& timestamp)
{

  rclcpp::Time now(this->now(), RCL_ROS_TIME);
  rclcpp::Duration lag = now - timestamp;

  auto it = map_min_max_.find(name);
  if (it == map_min_max_.end())
  {
    map_min_max_.insert(std::make_pair(name, std::make_pair(lag, lag)));
    it = map_min_max_.find(name);
  }
  else
  {
    auto& min_lag = it->second.first;
    auto& max_lag = it->second.second;
    if (lag < min_lag)
    {
      min_lag = lag;
    }
    if (lag > max_lag)
    {
      max_lag = lag;
    }
  }

  RCLCPP_DEBUG_STREAM(this->get_logger(), name << " timestamp lags node Time::now() by\n"
                        << std::setw(23) << lag.seconds() * 1000.0 << " ms. "
                        << "The lag ranges from " << it->second.first.seconds() * 1000.0 << "ms"
                        << " to " << it->second.second.seconds() * 1000.0 << "ms.");
}
