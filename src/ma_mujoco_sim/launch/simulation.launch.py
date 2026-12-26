from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='RMUL2027',
                              choices=['RMUL2027', 'RMUC2027', 'test_terrain', 'clearance_fixture']),
        DeclareLaunchArgument('robot', default_value='auto', choices=['auto', 'sentry', 'fixed']),
        DeclareLaunchArgument('config', default_value=PathJoinSubstitution([
            FindPackageShare('ma_mujoco_sim'), 'config', 'sentry.yaml'])),
        DeclareLaunchArgument('map_scan', default_value='false'),
        DeclareLaunchArgument('mid360', default_value='true'),
        DeclareLaunchArgument('appearance', default_value='auto',
                              choices=['auto', 'original', 'cad', 'realistic'],
                              description='MA27 original A, CAD B, or materialized B; auto honors exclude_cad_ring'),
        DeclareLaunchArgument('exclude_cad_ring', default_value='false',
                              description='MA27 comparison only: exclude the suspected CAD reference ring'),
        DeclareLaunchArgument('headless', default_value='false'),
        Node(package='ma_mujoco_sim', executable='simulation', output='screen',
             on_exit=Shutdown(), parameters=[LaunchConfiguration('config'), {
                 'robot': LaunchConfiguration('robot'),
                 'world': LaunchConfiguration('world'),
                 'map_scan': ParameterValue(LaunchConfiguration('map_scan'), value_type=bool),
                 'mid360': ParameterValue(LaunchConfiguration('mid360'), value_type=bool),
                 'appearance': LaunchConfiguration('appearance'),
                 'exclude_cad_ring': ParameterValue(LaunchConfiguration('exclude_cad_ring'), value_type=bool),
                 'headless': ParameterValue(LaunchConfiguration('headless'), value_type=bool),
             }]),
    ])
