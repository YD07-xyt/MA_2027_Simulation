import subprocess

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.substitutions.executable_in_package import ExecutableInPackage
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _graphics_environment(context):
    if (IfCondition(LaunchConfiguration('headless')).evaluate(context) or
            not IfCondition(LaunchConfiguration('nvidia')).evaluate(context)):
        return {}

    logger = get_logger('ma_mujoco_sim.gpu')
    executable = ExecutableInPackage(package='ma_mujoco_sim', executable='simulation').perform(context)

    def renderer(overrides):
        try:
            result = subprocess.run(
                [executable, '--probe-renderer'], env={**context.environment, **overrides},
                capture_output=True, text=True, timeout=5, check=True)
            return result.stdout.strip()
        except (OSError, subprocess.SubprocessError) as exc:
            logger.warning(f'OpenGL renderer probe failed: {exc}')
            return ''

    # Forcing PRIME on a desktop already driven by NVIDIA can yield a black
    # window even when the application's back buffer contains a valid frame.
    default = renderer({})
    if not default:
        logger.warning('Renderer unknown, keeping desktop graphics settings')
        return {}
    if 'nvidia' in default.lower():
        logger.info(f'Desktop already uses {default}, no PRIME override needed')
        return {}

    prime = {'__NV_PRIME_RENDER_OFFLOAD': '1', '__GLX_VENDOR_LIBRARY_NAME': 'nvidia'}
    offloaded = renderer(prime)
    if 'nvidia' in offloaded.lower():
        logger.info(f'Using NVIDIA PRIME for the viewer: {offloaded}')
        return prime
    logger.warning(f'NVIDIA PRIME unavailable, keeping desktop renderer: {default}')
    return {}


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
                              description='Prefer NVIDIA, requesting PRIME only if needed and available'),
        DeclareLaunchArgument('gpu_culling', default_value='false',
                              description='Use OpenGL 4.3 camera and shadow sample tests on dense MA27 meshes'),
        DeclareLaunchArgument('presentation', default_value='auto',
                              choices=['auto', 'direct', 'buffered'],
                              description='Auto uses a resolved framebuffer for PRIME offload'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('fullscreen', default_value='false',
                              description='Start at desktop resolution, toggle with F11 or Alt+Enter'),
        OpaqueFunction(function=_start_simulation),
    ])


def _start_simulation(context):
    flags = ('competition', 'demo_navigation', 'teams', 'map_scan', 'mid360', 'exclude_cad_ring',
             'profile', 'gpu_culling', 'headless', 'fullscreen')
    params = {name: ParameterValue(LaunchConfiguration(name), value_type=bool) for name in flags}
    for name in ('nav_robot', 'robot', 'world', 'appearance', 'presentation'):
        params[name] = LaunchConfiguration(name)
    return [Node(
        package='ma_mujoco_sim', executable='simulation', output='screen',
        additional_env=_graphics_environment(context), on_exit=Shutdown(),
        parameters=[LaunchConfiguration('config'), LaunchConfiguration('team_config'), params],
    )]
