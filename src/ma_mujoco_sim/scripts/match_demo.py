#!/usr/bin/env python3
"""Two independent ROS nodes for the default home-side RMUC training lanes."""
import heapq
import math
import sys

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from ma_mujoco_sim.msg import Radar, Referee, SentryOrder
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String


def seconds(header):
    return header.stamp.sec + 1e-9 * header.stamp.nanosec


def xy(p):
    return p.x, p.y


def mirror(p, blue):
    return (28.0-p[0], 16.0-p[1]) if blue else p


class Decision(Node):
    """React to a referee update. No subscriptions to opponent ground truth."""
    def __init__(self):
        super().__init__('sentry_decision')
        self.goal = self.create_publisher(PoseStamped, '/match/goal', 1)
        self.order = self.create_publisher(SentryOrder, '/match/order', 1)
        self.intent = self.create_publisher(String, '/match/decision', 1)
        self.radar = self.position = None
        self.resupply = False
        self.create_subscription(Radar, '/match/radar', self.observe, 1)
        self.create_subscription(Odometry, '/sim/ground_truth/odom', self.localize, 1)
        self.create_subscription(Referee, '/match/referee', self.decide, 1)

    def observe(self, msg):
        self.radar = msg

    def localize(self, msg):
        self.position = xy(msg.pose.pose.position)

    def decide(self, state):
        if state.phase != 'running' or self.position is None:
            self.radar = None
            self.resupply = False
            return
        me = next(u for u in state.robots if u.name == state.controlled_robot)
        if not me.alive:
            self.intent.publish(String(data='reviving'))
            return
        blue = me.team == 'blue'
        live = {u.name for u in state.robots if u.alive and u.team != me.team}
        threats = []
        if (self.radar and self.radar.receiver == me.name and
                0 <= seconds(state.header)-seconds(self.radar.header) <= .7):
            threats = sorted((math.dist(self.position, xy(t.position)), t.name, xy(t.position))
                             for t in self.radar.tracks if t.name in live)
        own = next(f for f in state.facilities if f.name == me.team + '_outpost')
        other = next((f for f in state.facilities if f.name.endswith('_outpost') and
                      f.owner != me.team and f.hp > 0), None)
        if me.hp <= .35*me.max_hp or me.weak or me.ammo < 10:
            self.resupply = True
        elif me.hp >= .9*me.max_hp and me.ammo >= 80:
            self.resupply = False
        contact = bool(threats and threats[0][0] <= 10)
        target = threats[0][1] if contact else other.name if other else 'hold'
        if self.resupply:
            intent, p = 'resupply', xy(state.supply)
        elif not own.full or own.controlled_by != me.team:
            intent, p = 'defend', mirror((8.25, 6.85), blue)
        elif contact:
            y = mirror(threats[0][2], blue)[1]
            intent, p = 'intercept', mirror((8.25, 9.85 if y >= 8 else 6.85), blue)
        else:
            intent, p = 'advance', mirror((8.25, 9.85), blue)
        stance = 'defend' if contact and me.hp < .6*me.max_hp else 'attack' if contact else 'move'
        self.order.publish(SentryOrder(target=target, stance=stance if me.switch_cooldown <= 0 else ''))
        goal = PoseStamped()
        goal.header = state.header
        goal.pose.position.x, goal.pose.position.y = p
        goal.pose.orientation.w = 1.
        self.goal.publish(goal)
        self.intent.publish(String(data=intent))


# A small route graph around the home platform. External navigation stacks
# can replace this entire node, preserving /match/goal and /cmd_vel.
LANES = [(3.21, 9.6), (4.6, 9.8), (8.25, 9.85), (4.6, 6.85),
         (8.25, 6.85), (2.1, 5.6), (2.1, 2.1)]
EDGES = [(0, 1), (1, 2), (1, 3), (3, 4), (3, 5), (5, 6)]


def route(start, goal, blue):
    points = [mirror(p, blue) for p in LANES]
    def closest(p):
        return min(range(len(points)), key=lambda i: math.dist(p, points[i]))
    first, last = closest(start), closest(goal)
    queue = [(0., first, [first])]
    seen = set()
    while queue:
        cost, i, path = heapq.heappop(queue)
        if i == last:
            return [points[j] for j in path] + [goal]
        if i in seen:
            continue
        seen.add(i)
        for a, b in EDGES:
            if i not in (a, b):
                continue
            j = b if a == i else a
            if j not in seen:
                heapq.heappush(queue, (cost + math.dist(points[i], points[j]), j, path + [j]))
    return []


class Navigator(Node):
    def __init__(self):
        super().__init__('sentry_navigator')
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 1)
        self.active = self.blue = False
        self.goal = None
        self.path = []
        self.last = -1.
        self.create_subscription(PoseStamped, '/match/goal', self.set_goal, 1)
        self.create_subscription(Referee, '/match/referee', self.referee, 1)
        self.create_subscription(Odometry, '/sim/ground_truth/odom', self.move, 1)

    def referee(self, state):
        me = next(u for u in state.robots if u.name == state.controlled_robot)
        self.active = me.alive and state.phase == 'running'
        self.blue = me.team == 'blue'
        if not self.active:
            self.last = -1.
            self.goal = None
            self.path = []

    def set_goal(self, msg):
        p = xy(msg.pose.position)
        if not self.active or msg.header.frame_id != 'map' or not all(map(math.isfinite, p)):
            return
        if self.goal is None or math.dist(self.goal, p) > .08:
            self.goal = p
            self.path = []
        self.updated = seconds(msg.header)

    def move(self, msg):
        now = seconds(msg.header)
        if not self.active or self.goal is None or 0 <= now-self.last < .019:
            return
        self.last = now
        cmd = Twist()
        if not -.1 <= now-self.updated <= .5:
            self.cmd.publish(cmd)
            return
        p = xy(msg.pose.pose.position)
        if not self.path:
            self.path = route(p, self.goal, self.blue)
        while len(self.path) > 1 and math.dist(p, self.path[0]) < .16:
            self.path.pop(0)
        if self.path:
            x, y = self.path[0]
            d = math.dist(p, (x, y))
            if d > .07:
                k = min(2., 1.5/d)
                cmd.linear.x, cmd.linear.y = k*(x-p[0]), k*(y-p[1])
        self.cmd.publish(cmd)


def main():
    rclpy.init()
    # Launch selects a single role for this process.
    node = Navigator() if 'navigator' in sys.argv else Decision()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
