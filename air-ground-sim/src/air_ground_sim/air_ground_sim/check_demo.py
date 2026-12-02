import argparse
import json
import math
import time

import rclpy
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu, Range
from std_msgs.msg import String

from air_ground_sim.navigation import Course


class DemoCheck(Node):
    def __init__(self, scenario):
        super().__init__('air_ground_demo_check')
        self.scenario = scenario
        self.course = Course()
        self.position = None
        self.closest_obstacle = math.inf
        self.plan = []
        self.arrived = False
        self.first_range = None
        self.range = None
        self.imu_norm = None
        self.start_x = None
        self.rover_x = None
        self.rover_speed = None
        self.air_altitude = None
        self.drone_min_y = math.inf
        self.drone_max_y = -math.inf
        self.command_received = False
        self.driving_received = False
        self.stop_received = False
        self.telemetry_pose = False
        self.link_stats = None
        topics = [
            (Range, '/ground/tof/range', self.on_range),
            (Imu, '/ground/imu/data', self.on_imu),
            (Odometry, '/ground/pose', self.on_rover),
            (Odometry, '/air/odom', self.on_drone),
            (String, '/ground/lora/rx', self.on_command),
            (String, '/air/lora/rx', self.on_telemetry),
            (String, '/lora/stats', self.on_link_stats),
        ]
        for message_type, topic, callback in topics:
            self.create_subscription(message_type, topic, callback, qos_profile_sensor_data)
        if scenario == 'avoid':
            self.create_subscription(
                Path, '/ground/plan', self.on_plan,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )

    def on_plan(self, message):
        self.plan = [(waypoint.pose.position.x, waypoint.pose.position.y)
                     for waypoint in message.poses]

    def on_range(self, message):
        if self.first_range is None and math.isfinite(message.range):
            self.first_range = message.range
        self.range = message.range

    def on_imu(self, message):
        q = message.orientation
        self.imu_norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)

    def on_rover(self, message):
        position = message.pose.pose.position
        self.position = (position.x, position.y)
        self.closest_obstacle = min(
            self.closest_obstacle, *(obstacle.distance(*self.position)
                                    for obstacle in self.course.obstacles))
        self.rover_x = position.x
        self.rover_speed = message.twist.twist.linear.x
        if self.start_x is None:
            self.start_x = self.rover_x

    def on_drone(self, message):
        position = message.pose.pose.position
        self.air_altitude = position.z
        self.drone_min_y = min(self.drone_min_y, position.y)
        self.drone_max_y = max(self.drone_max_y, position.y)

    def on_command(self, message):
        packet = json.loads(message.data)
        if self.scenario == 'avoid':
            self.command_received |= (
                packet.get('type') == 'navigate' and packet.get('speed', 0) > 0
                and packet.get('goal') == list(self.course.goal))
        else:
            self.command_received |= packet.get('type') == 'drive' and packet.get('speed', 0) > 0

    def on_telemetry(self, message):
        packet = json.loads(message.data)
        travel_state = 'navigating' if self.scenario == 'avoid' else 'driving'
        self.driving_received |= packet.get('state') == travel_state
        self.arrived |= packet.get('state') == 'arrived'
        self.stop_received |= packet.get('state') == 'tof_stop'
        angles = packet.get('rpy_deg')
        self.telemetry_pose |= isinstance(angles, list) and len(angles) == 3

    def on_link_stats(self, message):
        self.link_stats = json.loads(message.data)

    def checks(self, stop_distance, expect_link_loss):
        checks = {
            'initial ToF agrees with the wall at 1.34 m':
                self.first_range is not None and abs(self.first_range - 1.34) < 0.10,
            'IMU publishes a unit orientation quaternion':
                self.imu_norm is not None and abs(self.imu_norm - 1.0) < 0.01,
            'Drone moves horizontally at 1.55 m altitude':
                self.air_altitude is not None and abs(self.air_altitude - 1.55) < 0.08
                and self.drone_max_y - self.drone_min_y > 0.15,
        }
        if expect_link_loss:
            checks.update({
                'LoRa drops all packets':
                    self.link_stats is not None and self.link_stats['dropped'] >= 4
                    and self.link_stats['delivered'] == 0 and not self.command_received,
                'Rover stays stationary without LoRa commands':
                    self.rover_x is not None and abs(self.rover_x - self.start_x) < 0.03
                    and abs(self.rover_speed) < 0.02,
            })
        elif self.scenario == 'avoid':
            checks.update({
                'LoRa navigation command and motion telemetry arrive':
                    self.command_received and self.driving_received,
                'A* publishes a collision-free detour':
                    len(self.plan) > 2 and all(self.course.visible(a, b)
                                               for a, b in zip(self.plan, self.plan[1:])),
                'Rover reaches the goal at rest and clears the obstacles':
                    self.position is not None and math.dist(self.position, self.course.goal) < 0.12
                    and abs(self.rover_speed) < 0.02 and self.closest_obstacle > 0.39,
                'LoRa sends arrival state and attitude back to the drone':
                    self.arrived and self.telemetry_pose,
            })
        else:
            checks.update({
                'LoRa command and driving telemetry arrive':
                    self.command_received and self.driving_received,
                'LoRa sends stop state and attitude back to the drone':
                    self.stop_received and self.telemetry_pose,
                'Rover drives and comes to rest before the wall':
                    self.rover_x is not None and self.rover_x - self.start_x > 0.50
                    and abs(self.rover_speed) < 0.02 and self.range is not None
                    and stop_distance - 0.10 <= self.range <= stop_distance + 0.03,
            })
        return checks


def main():
    parser = argparse.ArgumentParser(description='Start this before launching the demo.')
    parser.add_argument('--scenario', choices=('avoid', 'stop'), default='avoid')
    parser.add_argument('--timeout', type=float, default=45)
    parser.add_argument('--stop-distance', type=float, default=0.35)
    parser.add_argument('--expect-link-loss', action='store_true')
    args = parser.parse_args()

    rclpy.init(args=[])
    node = DemoCheck(args.scenario)
    stable_since = None
    checks = {}
    deadline = time.monotonic() + args.timeout
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            checks = node.checks(args.stop_distance, args.expect_link_loss)
            if not all(checks.values()):
                stable_since = None
            elif stable_since is None:
                stable_since = time.monotonic()
            elif time.monotonic() - stable_since > 1.0:
                break
        else:
            checks['All checks held for one second'] = False
        for label, passed in checks.items():
            print(f"{'PASS' if passed else 'FAIL'}  {label}")
        print(f'Initial and final ToF (m): {node.first_range}, {node.range}')
        print(f'Initial and final rover world x (m): {node.start_x}, {node.rover_x}')
        if args.scenario == 'avoid' and node.position is not None:
            print(f'Goal error (m): {math.dist(node.position, node.course.goal):.3f}')
            print(f'Minimum rover-centre distance to obstacles (m): {node.closest_obstacle:.3f}')
        print(f'Drone altitude (m): {node.air_altitude}')
        print(f'Drone lateral travel (m): {node.drone_max_y - node.drone_min_y}')
        print(f'LoRa counters: {node.link_stats}')
        return 0 if all(checks.values()) else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
