"""RMUC 2027 ground-only decision training. Regular simulation stays unchanged."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('ma_mujoco_sim')
    simulator = PathJoinSubstitution([share, 'launch', 'simulation.launch.py'])
    flags = ('headless', 'fullscreen', 'mid360', 'profile', 'nvidia', 'presentation',
             'gpu_culling', 'nav_robot')
    args = {key: LaunchConfiguration(key) for key in flags}
    args.update(world='RMUC2027', robot='sentry', teams='true', competition='true',
                team_config=LaunchConfiguration('match_config'),
                demo_navigation=LaunchConfiguration('navigator'))

    def agent(role):
        return Node(package='ma_mujoco_sim', executable='match_demo.py',
                    condition=IfCondition(LaunchConfiguration(role)),
                    name='sentry_' + role, output='screen',
                    arguments=[role], parameters=[{'use_sim_time': True}])

    return LaunchDescription([
        DeclareLaunchArgument('nav_robot', default_value='red1', choices=['red1', 'blue1']),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('fullscreen', default_value='false'),
        DeclareLaunchArgument('mid360', default_value='true'),
        DeclareLaunchArgument('profile', default_value='false'),
        DeclareLaunchArgument('nvidia', default_value='false'),
        DeclareLaunchArgument('gpu_culling', default_value='false'),
        DeclareLaunchArgument('presentation', default_value='auto',
                              choices=['auto', 'direct', 'buffered']),
        DeclareLaunchArgument('demo', default_value='true'),
        DeclareLaunchArgument('decision', default_value=LaunchConfiguration('demo')),
        DeclareLaunchArgument('navigator', default_value=LaunchConfiguration('demo')),
        DeclareLaunchArgument('match_config', default_value=PathJoinSubstitution(
            [share, 'config', 'match.yaml'])),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(simulator),
                                 launch_arguments=args.items()),
        agent('decision'), agent('navigator'),
    ])
