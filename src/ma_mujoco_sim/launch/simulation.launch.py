from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='RMUL2027',
                              choices=['RMUL2027', 'RMUC2027', 'test_terrain', 'clearance_fixture']),
        DeclareLaunchArgument('robot', default_value='auto', choices=['auto', 'sentry', 'fixed']),
        DeclareLaunchArgument('teams', default_value='true',
                              description='3v3 on the two match maps with the articulated MA27'),
        DeclareLaunchArgument('nav_robot', default_value='red1',
                              choices=['red1', 'red2', 'red3', 'blue1', 'blue2', 'blue3']),
        DeclareLaunchArgument('team_config', default_value=PathJoinSubstitution([
            FindPackageShare('ma_mujoco_sim'), 'config', 'teams.yaml'])),
        DeclareLaunchArgument('config', default_value=PathJoinSubstitution([
            FindPackageShare('ma_mujoco_sim'), 'config', 'sentry.yaml'])),
        DeclareLaunchArgument('map_scan', default_value='false'),
        DeclareLaunchArgument('mid360', default_value='true'),
        DeclareLaunchArgument('appearance', default_value='auto',
                              choices=['auto', 'original', 'cad', 'realistic'],
                              description='MA27 original A, CAD B, or materialized B; auto honors exclude_cad_ring'),
        DeclareLaunchArgument('exclude_cad_ring', default_value='false',
                              description='MA27 comparison only: exclude the suspected CAD reference ring'),
        DeclareLaunchArgument('competition', default_value='false'),
        DeclareLaunchArgument('demo_navigation', default_value='false'),
        DeclareLaunchArgument('profile', default_value='false',
                              description='Print FPS, real-time factor and timings every 3 s'),
        DeclareLaunchArgument('nvidia', default_value='false',
                              description='Request NVIDIA PRIME OpenGL offload on hybrid Linux systems'),
        DeclareLaunchArgument('gpu_culling', default_value='false',
                              description='Use OpenGL 4.3 camera and shadow sample tests on dense MA27 meshes'),
        DeclareLaunchArgument('presentation', default_value='auto',
                              choices=['auto', 'direct', 'buffered'],
                              description='Auto uses a resolved framebuffer for PRIME offload'),
        SetEnvironmentVariable('__NV_PRIME_RENDER_OFFLOAD', '1',
                               condition=IfCondition(LaunchConfiguration('nvidia'))),
        SetEnvironmentVariable('__GLX_VENDOR_LIBRARY_NAME', 'nvidia',
                               condition=IfCondition(LaunchConfiguration('nvidia'))),
        DeclareLaunchArgument('headless', default_value='false'),
        Node(package='ma_mujoco_sim', executable='simulation', output='screen',
             on_exit=Shutdown(), parameters=[LaunchConfiguration('config'), LaunchConfiguration('team_config'), {
                 'competition': ParameterValue(LaunchConfiguration('competition'), value_type=bool),
                 'demo_navigation': ParameterValue(LaunchConfiguration('demo_navigation'), value_type=bool),
                 'teams': ParameterValue(LaunchConfiguration('teams'), value_type=bool),
                 'nav_robot': LaunchConfiguration('nav_robot'),
                 'robot': LaunchConfiguration('robot'),
                 'world': LaunchConfiguration('world'),
                 'map_scan': ParameterValue(LaunchConfiguration('map_scan'), value_type=bool),
                 'mid360': ParameterValue(LaunchConfiguration('mid360'), value_type=bool),
                 'appearance': LaunchConfiguration('appearance'),
                 'exclude_cad_ring': ParameterValue(LaunchConfiguration('exclude_cad_ring'), value_type=bool),
                 'profile': ParameterValue(LaunchConfiguration('profile'), value_type=bool),
                 'presentation': LaunchConfiguration('presentation'),
                 'gpu_culling': ParameterValue(LaunchConfiguration('gpu_culling'), value_type=bool),
                 'headless': ParameterValue(LaunchConfiguration('headless'), value_type=bool),
             }]),
    ])
