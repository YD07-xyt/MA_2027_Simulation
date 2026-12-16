from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='RMUL2027',
                              choices=['RMUL2027', 'RMUC2027', 'test_terrain']),
        DeclareLaunchArgument('map_scan', default_value='false'),
        DeclareLaunchArgument('mid360', default_value='false'),
        DeclareLaunchArgument('headless', default_value='false'),
        Node(package='ma_mujoco_sim', executable='simulation', output='screen',
             on_exit=Shutdown(), parameters=[{
                 'world': LaunchConfiguration('world'),
                 'map_scan': ParameterValue(LaunchConfiguration('map_scan'), value_type=bool),
                 'mid360': ParameterValue(LaunchConfiguration('mid360'), value_type=bool),
                 'headless': ParameterValue(LaunchConfiguration('headless'), value_type=bool),
             }]),
    ])
