"""Launch and check an articulated MA27 on a separate local ROS domain."""
import argparse
import math
import os
import signal
import subprocess
import time

import rclpy
from geometry_msgs.msg import Twist
from livox_ros_driver2.msg import CustomMsg
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState, PointCloud2
from std_msgs.msg import Bool, Float64, String
from std_srvs.srv import Empty
from tf2_msgs.msg import TFMessage


def check(node, process):
    last = {}
    topics = {
        '/livox/lidar': CustomMsg, '/livox/points': PointCloud2,
        '/livox/lidar/pointcloud': PointCloud2, '/livox/imu': Imu,
        '/joint_states': JointState, '/gimbal/fold_state': Float64,
        '/tf': TFMessage, '/sim/ground_truth/odom': Odometry,
    }
    for topic, kind in topics.items():
        def receive(msg, key=topic):
            last[key] = msg
        node.create_subscription(kind, topic, receive, qos_profile_sensor_data)
    pubs = {name: node.create_publisher(kind, name, 1) for name, kind in [
        ('/cmd_vel', Twist), ('/chassis/spin_speed', Float64),
        ('/chassis/spin_enable', Bool), ('/chassis/mode', String),
        ('/gimbal/big_yaw/cmd_pos', Float64), ('/gimbal/big_yaw/mode', String),
        ('/gimbal/small_yaw/cmd_pos', Float64), ('/gimbal/pitch/cmd_pos', Float64),
        ('/gimbal/fold', Bool), ('/gimbal/fold_ratio', Float64)]}
    reset = node.create_client(Empty, '/sim/reset')

    def wait(predicate, label, timeout=35):
        deadline = time.monotonic() + timeout
        while not predicate():
            if process.poll() is not None:
                raise RuntimeError(f'Launch terminated during {label}')
            if time.monotonic() > deadline:
                raise RuntimeError(f'Timeout waiting for {label}, missing {topics.keys() - last.keys()}')
            rclpy.spin_once(node, timeout_sec=.03)

    def send(topic, data):
        pubs[topic].publish(pubs[topic].msg_type(data=data))

    def joints():
        msg = last['/joint_states']
        return dict(zip(msg.name, msg.position))

    def odom():
        return last['/sim/ground_truth/odom']

    def clock():
        stamp = odom().header.stamp
        return stamp.sec + 1e-9 * stamp.nanosec

    wait(lambda: topics.keys() <= last.keys() and all(p.get_subscription_count() for p in pubs.values())
         and reset.service_is_ready(), 'ROS endpoints', 150)
    parents = {t.child_frame_id: t.header.frame_id for t in last['/tf'].transforms}
    assert parents['livox_frame'] == 'big_yaw_link' and parents['imu_frame'] == 'livox_frame'
    assert parents['small_yaw_link'] == 'big_yaw_link'
    assert len(joints()) == 11 and last['/livox/imu'].header.frame_id == 'imu_frame'
    for topic in ('/livox/points', '/livox/lidar/pointcloud'):
        assert last[topic].width > 0 and last[topic].header.frame_id == 'livox_frame'
    assert last['/livox/lidar'].point_num > 0
    print('ROS endpoints, clouds, IMU and TF OK', flush=True)

    send('/chassis/spin_speed', 5.0)
    send('/chassis/spin_enable', True)
    wait(lambda: abs(odom().twist.twist.angular.z-5.0) < .35, 'spin')
    start, initial = clock(), odom().pose.pose.position
    offset = joints()['big_yaw_joint']
    command = Twist()
    command.linear.x = .35
    next_cmd = start
    while clock() < start + .85:
        if clock() >= next_cmd:
            pubs['/cmd_vel'].publish(command)
            next_cmd = clock() + .04
        tick = clock()
        wait(lambda: clock() > tick, 'moving odometry')
    position = odom().pose.pose.position
    assert position.x > initial.x + .15 and abs(position.y-initial.y) < .12
    assert joints()['big_yaw_joint'] < offset - 2.5
    gyro = last['/livox/imu'].angular_velocity
    assert math.hypot(gyro.x, gyro.y, gyro.z) < .8
    send('/chassis/mode', 'stop')
    wait(lambda: abs(odom().twist.twist.angular.z) < .1, 'brake')
    print('Spin, stabilized heading and translation OK', flush=True)

    send('/gimbal/big_yaw/cmd_pos', .4)
    send('/gimbal/small_yaw/cmd_pos', -.35)
    send('/gimbal/pitch/cmd_pos', .1)

    def reached():
        j = joints()
        return (abs(math.remainder(j['big_yaw_joint']-.4, 2*math.pi)) < .06
                and abs(j['small_yaw_joint']+.35) < .06
                and abs(j['pitch_joint']-j['fold_joint']-.1) < .04)
    wait(reached, 'independent yaw and pitch')
    send('/gimbal/big_yaw/mode', 'hold_world')
    send('/gimbal/fold', True)
    wait(lambda: last['/gimbal/fold_state'].data > .96, 'fold')
    assert abs(joints()['small_yaw_joint']) < .06
    send('/gimbal/fold_ratio', .5)
    wait(lambda: abs(last['/gimbal/fold_state'].data-.5) < .03, 'half stroke')
    send('/gimbal/fold', False)
    wait(lambda: last['/gimbal/fold_state'].data < .04, 'unfold')
    future = reset.call_async(Empty.Request())
    wait(future.done, 'reset')
    future.result()
    wait(lambda: abs(joints()['big_yaw_joint']) < .02 and clock() < 2, 'initial state')
    print('Independent axes, folding and reset OK', flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--world', choices=['RMUL2027', 'RMUC2027'], default='RMUL2027')
    parser.add_argument('--domain', type=int, default=87)
    args = parser.parse_args()
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='1')
    rclpy.init()
    node = rclpy.create_node('sentry_probe')
    process = subprocess.Popen(['ros2', 'launch', 'ma_mujoco_sim', 'simulation.launch.py',
                                'world:=' + args.world, 'robot:=sentry', 'headless:=true',
                                'mid360:=true'], start_new_session=True)
    try:
        check(node, process)
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=10)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
