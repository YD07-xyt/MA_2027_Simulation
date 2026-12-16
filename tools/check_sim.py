"""Exercise the installed ROS launch file on a private local ROS domain."""

import argparse
from functools import partial
import os
import signal
import subprocess
import time

import rclpy
from geometry_msgs.msg import Twist
from livox_ros_driver2.msg import CustomMsg
from nav_msgs.msg import Odometry, Path
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, LaserScan, PointCloud2
from std_srvs.srv import Empty


def check(node, world):
    start = 3.21 if world == 'RMUC2027' else 1.25
    latest = {}
    for key, topic, kind in [('clock', '/clock', Clock), ('imu', '/livox/imu', Imu),
                             ('odometry', '/sim/ground_truth/odom', Odometry),
                             ('path', '/sim/ground_truth/path', Path),
                             ('lidar', '/livox/lidar', CustomMsg),
                             ('points', '/livox/points', PointCloud2),
                             ('scan', '/sim/map_scan', LaserScan)]:
        node.create_subscription(kind, topic, partial(latest.__setitem__, key), qos_profile_sensor_data)
    pub = node.create_publisher(Twist, '/cmd_vel', 1)
    clients = {name: node.create_client(Empty, '/sim/' + name)
               for name in ('pause', 'resume', 'reset')}

    def wait(predicate, reason, timeout=5):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                raise RuntimeError(f'Timeout: {reason}, received {list(latest)}')
            rclpy.spin_once(node, timeout_sec=0.02)

    def call(name):
        future = clients[name].call_async(Empty.Request())
        wait(future.done, name)
        future.result()

    def drain(seconds):
        end = time.monotonic() + seconds
        wait(lambda: time.monotonic() >= end, 'drain')

    wait(lambda: len(latest) == 7 and pub.get_subscription_count() == 1 and
         all(c.service_is_ready() for c in clients.values()), 'discovery', 60)
    scan = latest['scan']
    assert scan.header.frame_id == 'imu_frame' and len(scan.ranges) == 720
    assert 0 < min(scan.ranges) < 20
    lidar = latest['lidar']
    assert lidar.header.frame_id == 'livox_frame'
    assert lidar.timebase == lidar.header.stamp.sec * 10**9 + lidar.header.stamp.nanosec
    assert 0 < lidar.point_num == len(lidar.points) <= 20000
    times = [p.offset_time for p in lidar.points]
    assert times == sorted(times) and times[-1] < 100000000
    assert latest['points'].point_step == 26 and latest['points'].width > 0
    assert abs(latest['imu'].linear_acceleration.z - 9.81) < 0.1
    assert latest['odometry'].child_frame_id == 'base_link'
    cmd = Twist()
    cmd.linear.x = 0.5
    before = latest['clock'].clock
    deadline = time.monotonic() + 12
    while time.monotonic() < deadline:
        pub.publish(cmd)
        drain(0.05)
        now = latest['clock'].clock
        if now.sec - before.sec + (now.nanosec-before.nanosec)*1e-9 >= 0.6:
            break
    x = latest['odometry'].pose.pose.position.x
    assert x > start + 0.15, x
    call('pause')
    drain(0.1)
    frozen = latest['clock'].clock
    pub.publish(cmd)
    drain(0.15)
    assert latest['clock'].clock == frozen
    call('reset')
    wait(lambda: latest['clock'].clock.sec == 0 and latest['clock'].clock.nanosec == 0
         and len(latest['path'].poses) == 1 and latest['odometry'].pose.pose.position.x == start,
         'reset while paused')
    pub.publish(cmd)
    drain(0.1)
    reset_frames = []
    node.create_subscription(CustomMsg, '/livox/lidar', lambda msg: reset_frames.append(msg.timebase),
                             qos_profile_sensor_data)
    call('resume')
    wait(lambda: latest['path'].header.stamp.nanosec >= 400_000_000 and len(reset_frames) >= 3, 'resume')
    assert reset_frames[:3] == [0, 100000000, 200000000], reset_frames
    assert abs(latest['odometry'].pose.pose.position.x - start) < 1e-4
    print(f'PASS {world}: x={start} -> {x:.3f} -> {start} m; {lidar.point_num} returns, scan, IMU, clock, path, pause/reset/resume')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--viewer', action='store_true')
    parser.add_argument('--world', choices=['RMUL2027', 'RMUC2027'], default='RMUL2027')
    parser.add_argument('--domain', type=int, default=97)
    args = parser.parse_args()
    os.environ.update(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID=str(args.domain))
    rclpy.init()
    node = rclpy.create_node('ma_smoke_test')
    process = subprocess.Popen(['ros2', 'launch', 'ma_mujoco_sim', 'simulation.launch.py',
                                'world:=' + args.world, 'map_scan:=true', 'mid360:=true',
                                'headless:=' + str(not args.viewer).lower()], start_new_session=True)
    try:
        check(node, args.world)
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        node.destroy_node()
        rclpy.shutdown()
