from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    ld = LaunchDescription()

    # Defaults match the driver; override on the command line, e.g.
    #   ros2 launch ... k4a_device_launch.py color_resolution:=720P fps:=5 ...
    args = [
        DeclareLaunchArgument('color_resolution', default_value='1536P'),
        DeclareLaunchArgument('depth_mode', default_value='NFOV_UNBINNED'),
        DeclareLaunchArgument('fps', default_value='30'),
        DeclareLaunchArgument('color_enabled', default_value='true'),
        DeclareLaunchArgument('depth_enabled', default_value='true'),
        DeclareLaunchArgument('rgb_point_cloud', default_value='true'),
        DeclareLaunchArgument('point_cloud', default_value='true'),
        # 1 = full resolution; 2 = every other pixel in x AND y (4x fewer points)
        DeclareLaunchArgument('point_cloud_decimation', default_value='1'),
        # '' (off) or 'zlib' -> also publishes k4a/points2/compressed
        DeclareLaunchArgument('point_cloud_compression', default_value=''),
        DeclareLaunchArgument('point_cloud_compression_level', default_value='1'),
        # true = RELIABLE QoS on points2 (useful over links, costs bandwidth)
        DeclareLaunchArgument('point_cloud_reliable', default_value='false'),
        DeclareLaunchArgument('audio_enabled', default_value='true'),
        DeclareLaunchArgument('audio_device', default_value=''),
        DeclareLaunchArgument('audio_multiarray_enabled', default_value='false'),
    ]
    for a in args:
        ld.add_action(a)

    def bool_param(name):
        return ParameterValue(LaunchConfiguration(name), value_type=bool)

    def int_param(name):
        return ParameterValue(LaunchConfiguration(name), value_type=int)

    def str_param(name):
        return ParameterValue(LaunchConfiguration(name), value_type=str)

    params = {
        'color_resolution': str_param('color_resolution'),
        'depth_mode': str_param('depth_mode'),
        'fps': int_param('fps'),
        'color_enabled': bool_param('color_enabled'),
        'depth_enabled': bool_param('depth_enabled'),
        'rgb_point_cloud': bool_param('rgb_point_cloud'),
        'point_cloud': bool_param('point_cloud'),
        'point_cloud_decimation': int_param('point_cloud_decimation'),
        'point_cloud_compression': str_param('point_cloud_compression'),
        'point_cloud_compression_level': int_param('point_cloud_compression_level'),
        'point_cloud_reliable': bool_param('point_cloud_reliable'),
        'audio_enabled': bool_param('audio_enabled'),
        'audio_device': str_param('audio_device'),
        'audio_multiarray_enabled': bool_param('audio_multiarray_enabled'),
    }

    k4a_node = Node(
        package="azure_kinect_ros2_driver",
        executable="azure_kinect_node",
        name="k4a_ros2_node",
        output="screen",
        emulate_tty=True,
        parameters=[params]
    )

    ld.add_action(k4a_node)
    return ld