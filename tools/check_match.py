"""Headless ROS integration smoke test, run from a sourced Ubuntu workspace."""
import argparse
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from ma_mujoco_sim.msg import MatchEvent, Radar, Referee, SentryOrder
from nav_msgs.msg import Odometry
import rclpy
from std_srvs.srv import Empty
import yaml


def probe(node, process, nav):
    latest = {}
    events = []
    orders = []
    motions = []
    topics = {'/match/referee': Referee, '/match/radar': Radar, '/match/goal': PoseStamped,
              '/match/order': SentryOrder, '/cmd_vel': Twist, '/sim/ground_truth/odom': Odometry}
    for topic, cls in topics.items():
        def receive(msg, key=topic):
            latest[key] = msg
            if key == '/match/order':
                orders.append(msg)
            if key == '/cmd_vel' and math.hypot(msg.linear.x, msg.linear.y) > .1:
                motions.append(msg)
        node.create_subscription(cls, topic, receive, 5)
    node.create_subscription(MatchEvent, '/match/events', lambda msg: events.append(msg), 100)
    services = {s: node.create_client(Empty, '/sim/'+s) for s in ('pause','reset','resume')}

    def wait(test, name, timeout=45):
        deadline = time.monotonic() + timeout
        while not test():
            if process.poll() is not None:
                raise RuntimeError(f'launch exited during {name}')
            if time.monotonic() > deadline:
                raise RuntimeError(f'timeout: {name}, missing {topics.keys()-latest.keys()}')
            rclpy.spin_once(node, timeout_sec=.1)

    def call(name):
        future = services[name].call_async(Empty.Request())
        wait(future.done, name)
        future.result()

    def state():
        return latest['/match/referee']

    wait(lambda: '/match/referee' in latest and all(c.service_is_ready() for c in services.values()),
         'ready', 180)
    call('pause')
    wait(lambda: state().phase in ('paused', 'finished'), 'paused')
    call('reset')
    wait(lambda: state().phase == 'paused' and state().remaining == 12 and
         state().header.stamp.sec == 0 and state().header.stamp.nanosec == 0, 'reset')
    assert state().controlled_robot == nav
    assert len(state().robots) == 6 and len(state().facilities) == 4
    for color in ('red', 'blue'):
        team = [u for u in state().robots if u.team == color]
        assert sorted(u.number for u in team) == [3, 4, 7]
        assert sorted(u.hp for u in team) == [150, 150, 400]
    assert sorted(d.hp for d in state().facilities) == [1000, 1000, 10000, 10000]
    assert sum(d.shielded for d in state().facilities) == 2
    latest.clear()
    events.clear()
    orders.clear()
    motions.clear()
    call('resume')
    wait(lambda: topics.keys() <= latest.keys() and len(orders) > 4 and len(motions) > 5,
         'simultaneous decisions and commands', 120)
    frame = latest['/match/radar']
    assert frame.receiver == nav and len(frame.tracks) == 3
    assert all(t.name.startswith('blue' if nav == 'red1' else 'red') for t in frame.tracks)
    assert latest['/match/goal'].header.frame_id == 'map'
    start = (3.21, 9.60) if nav == 'red1' else (24.79, 6.40)

    def moved():
        p = latest['/sim/ground_truth/odom'].pose.pose.position
        return math.dist((p.x,p.y), start) > .3

    wait(moved, 'MuJoCo motion')
    wait(lambda: state().phase == 'finished' and any(e.kind == 'finished' for e in events),
         'match result', 180)
    assert state().remaining == 0 and state().winner in ('red', 'blue', 'draw')
    print('PASS', nav, state().winner, state().reason, 'orders', len(orders), 'motions', len(motions))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--nav-robot', choices=['red1', 'blue1'], default='red1')
    parser.add_argument('--domain', type=int, default=89)
    args = parser.parse_args()
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='1')
    share = Path(get_package_share_directory('ma_mujoco_sim'))
    config = yaml.safe_load((share / 'config/match.yaml').read_text())
    config['ma_mujoco_sim']['ros__parameters']['match'].update(
        seconds=12, countdown=2, radar_loss=0.0, bots_fire=False)
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / 'short.yaml'
        path.write_text(yaml.safe_dump(config))
        rclpy.init()
        node = rclpy.create_node('check_match')
        proc = subprocess.Popen(['ros2','launch','ma_mujoco_sim','match.launch.py',
                                 'headless:=true','mid360:=false','nav_robot:='+args.nav_robot,
                                 'match_config:='+str(path)], start_new_session=True)
        try:
            probe(node, proc, args.nav_robot)
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGTERM)
                    proc.wait(timeout=10)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
