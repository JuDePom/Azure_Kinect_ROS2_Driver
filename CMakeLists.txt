cmake_minimum_required(VERSION 3.16)
project(azure_kinect_ros2_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)
find_package(k4a REQUIRED)
find_package(k4arecord REQUIRED)
find_package(ALSA REQUIRED)
find_package(ZLIB REQUIRED)

ament_auto_find_build_dependencies(REQUIRED
  rclcpp
  std_msgs
  sensor_msgs
  image_transport
  tf2
  tf2_ros
  tf2_geometry_msgs
  angles
  cv_bridge
  audio_common_msgs
)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/K4aAudio.msg"
  "msg/K4aPointCloudCompressed.msg"
  DEPENDENCIES std_msgs
)

ament_auto_add_executable(azure_kinect_node
  src/k4a_ros_node.cpp
  src/k4a_ros_device.cpp
  src/k4a_ros_device_params.cpp
  src/k4a_calibration_transform_data.cpp
)

target_link_libraries(azure_kinect_node
  cv_bridge::cv_bridge
  k4a::k4a k4arecord
  ${ALSA_LIBRARIES}
  ZLIB::ZLIB
)

target_include_directories(azure_kinect_node PRIVATE ${ALSA_INCLUDE_DIRS})

target_compile_features(azure_kinect_node PUBLIC c_std_99 cxx_std_17)

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(azure_kinect_node ${cpp_typesupport_target})

install(PROGRAMS
  scripts/test_azure_kinect_subscriber.py
  scripts/points2_decompressor.py

  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(FILES
  launch/driver.launch.py
  launch/k4a_device_launch.py
  launch/k4a_test_record_launch.py

  DESTINATION share/${PROJECT_NAME}/launch
)

ament_auto_package(INSTALL_TO_SHARE urdf meshes)