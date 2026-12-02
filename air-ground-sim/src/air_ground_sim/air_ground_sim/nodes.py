import json
import math
import random
from collections import deque
from time import monotonic

import rclpy
from geometry_msgs.msg import PoseStamped, Twist, Vector3Stamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from nav_msgs.srv import GetPlan
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan, Range
from std_msgs.msg import Bool, String

from air_ground_sim.navigation import Course
from air_ground_sim.simulation_assets import WAREHOUSE_GOALS, compact_hybrid_grid, load_warehouse_grid


def sim_seconds(node):
    return node.get_clock().now().nanoseconds / 1e9


def publish_packet(publisher, packet):
    publisher.publish(String(data=json.dumps(packet, separators=(',', ':'), allow_nan=False)))


def read_packet(message):
    try:
        packet = json.loads(message.data)
    except (ValueError, RecursionError):
        return {}
    return packet if isinstance(packet, dict) else {}


def euler_degrees(orientation):
    x, y, z, w = orientation.x, orientation.y, orientation.z, orientation.w
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return tuple(math.degrees(angle) for angle in (roll, pitch, yaw))


class ToF(Node):
    def __init__(self):
        super().__init__('tof_adapter')
        self.range_pub = self.create_publisher(Range, '/ground/tof/range', 10)
        self.create_subscription(
            LaserScan, '/ground/tof/scan_raw', self.on_scan, qos_profile_sensor_data
        )

    def on_scan(self, scan):
        if not scan.ranges:
            return
        reading = Range()
        reading.header = scan.header
        reading.radiation_type = Range.INFRARED
        reading.field_of_view = scan.angle_max - scan.angle_min
        reading.min_range = scan.range_min
        reading.max_range = scan.range_max
        # A near return takes precedence over other rays that saw free space.
        returns = [distance for distance in scan.ranges if distance <= scan.range_max]
        if returns:
            nearest = min(returns)
            reading.range = nearest if nearest >= scan.range_min else -math.inf
        elif all(math.isnan(distance) for distance in scan.ranges):
            reading.range = math.nan
        else:
            reading.range = math.inf
        self.range_pub.publish(reading)


class LoRa(Node):
    def __init__(self):
        super().__init__('lora_link')
        self.delay = self.declare_parameter('delay_ms', 100.0).value / 1000.0
        self.loss = self.declare_parameter('packet_loss', 0.06).value
        self.bitrate = self.declare_parameter('bitrate_bps', 4800).value
        seed = self.declare_parameter('random_seed', 42).value
        if not (math.isfinite(self.delay) and self.delay >= 0 and 0 <= self.loss <= 1
                and self.bitrate > 0):
            raise ValueError('Invalid LoRa delay, packet loss, or bitrate')
        self.random = random.Random(seed)
        self.pending = deque()
        self.channel_free = 0.0
        self.last_update = 0.0
        self.counters = dict(accepted=0, delivered=0, dropped=0, rejected=0)
        self.stats_pub = self.create_publisher(String, '/lora/stats', 10)

        for sender, receiver in (('air', 'ground'), ('ground', 'air')):
            receiver_pub = self.create_publisher(String, f'/{receiver}/lora/rx', 10)
            self.create_subscription(
                String, f'/{sender}/lora/tx',
                lambda message, pub=receiver_pub: self.queue_packet(message, pub), 10
            )

        self.create_timer(0.02, self.deliver)
        self.create_timer(1.0, lambda: publish_packet(self.stats_pub, self.counters))

    def radio_time(self):
        now = sim_seconds(self)
        if now < self.last_update:
            self.pending.clear()
            self.channel_free = now
            self.counters = dict.fromkeys(self.counters, 0)
        self.last_update = now
        return now

    def queue_packet(self, message, publisher):
        now = self.radio_time()
        size = len(message.data.encode('utf-8'))
        if size > 220 or len(self.pending) >= 32:
            self.counters['rejected'] += 1
            return
        airtime = (size + 12) * 8 / self.bitrate
        self.channel_free = max(now, self.channel_free) + airtime
        lost = self.random.random() < self.loss
        self.pending.append((self.channel_free + self.delay, publisher, message, lost))
        self.counters['accepted'] += 1

    def deliver(self):
        now = self.radio_time()
        while self.pending and self.pending[0][0] <= now:
            _, publisher, message, lost = self.pending.popleft()
            if lost:
                self.counters['dropped'] += 1
            else:
                publisher.publish(message)
                self.counters['delivered'] += 1


class Ground(Node):
    def __init__(self):
        super().__init__('ground_controller')
        self.stop_distance = self.declare_parameter('stop_distance_m', 0.35).value
        if not 0.03 < self.stop_distance < 1.95:
            raise ValueError('stop_distance_m must be between 0.03 and 1.95')
        self.range = math.nan
        self.last_range_at = -math.inf
        self.last_command_at = -math.inf
        self.speed = 0.0
        self.avoid = self.declare_parameter('avoid', True).value
        scene = self.declare_parameter('scene', 'compact').value
        self.hybrid = self.avoid and self.declare_parameter('planner', 'grid').value == 'autoware'
        map_yaml = self.declare_parameter('map_yaml', '').value
        self.course = Course() if self.avoid and scene == 'compact' else None
        self.plan_future = None
        self.next_plan_at = 0.0
        self.pose = None
        self.last_pose_at = -math.inf
        self.goal = None
        self.route = []
        self.waypoint = 1
        self.imu_pose = None
        self.blocked = False
        self.state = None
        self.velocity = self.create_publisher(Twist, '/ground/cmd_vel', 10)
        self.telemetry = self.create_publisher(String, '/ground/lora/tx', 10)
        self.attitude = self.create_publisher(Vector3Stamped, '/ground/imu/rpy_deg', 10)
        self.create_subscription(Range, '/ground/tof/range', self.on_range, 10)
        self.create_subscription(Imu, '/ground/imu/data', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(String, '/ground/lora/rx', self.on_command, 10)
        if self.avoid:
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.map_pub = self.create_publisher(OccupancyGrid, '/ground/map', latched)
            self.path_pub = self.create_publisher(Path, '/ground/plan', latched)
            self.create_subscription(
                Odometry, '/ground/pose', self.on_pose, qos_profile_sensor_data
            )
            if self.hybrid:
                self.plan_client = self.create_client(GetPlan, '/ground/autoware/get_plan')
                grid = (load_warehouse_grid(map_yaml) if map_yaml
                        else compact_hybrid_grid(self.course))
                self.map_pub.publish(grid)
            else:
                self.publish_map()
        self.create_timer(0.05, self.control)
        self.create_timer(0.5, self.report)

    def on_range(self, reading):
        self.last_range_at = sim_seconds(self)
        self.range = reading.range
        threshold = self.stop_distance + (0.04 if self.blocked else 0.0)
        self.blocked = self.range <= threshold

    def on_imu(self, reading):
        self.imu_pose = euler_degrees(reading.orientation)
        attitude = Vector3Stamped()
        attitude.header = reading.header
        attitude.vector.x, attitude.vector.y, attitude.vector.z = self.imu_pose
        self.attitude.publish(attitude)

    def on_pose(self, message):
        pose = message.pose.pose
        self.pose = (pose.position.x, pose.position.y, math.radians(euler_degrees(pose.orientation)[2]))
        self.last_pose_at = sim_seconds(self)

    def publish_map(self):
        grid = OccupancyGrid()
        grid.header.frame_id = 'world'
        grid.info.resolution = self.course.resolution
        min_x, min_y = self.course.grid_min
        max_x, max_y = self.course.grid_max
        grid.info.width = max_x - min_x + 1
        grid.info.height = max_y - min_y + 1
        grid.info.origin.position.x = (min_x - 0.5) * self.course.resolution
        grid.info.origin.position.y = (min_y - 0.5) * self.course.resolution
        grid.info.origin.orientation.w = 1.0
        grid.data = [
            0 if self.course.valid_cell((x, y)) else 100
            for y in range(min_y, max_y + 1) for x in range(min_x, max_x + 1)
        ]
        self.map_pub.publish(grid)

    def plan_pose(self, point, yaw=0.0):
        pose = PoseStamped()
        pose.header.frame_id = 'world'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = point
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)
        return pose

    def publish_plan(self):
        path = Path()
        path.header.frame_id = 'world'
        path.header.stamp = self.get_clock().now().to_msg()
        path.poses = [self.plan_pose(point) for point in self.route]
        self.path_pub.publish(path)

    def request_hybrid_plan(self, point, yaw):
        now = monotonic()
        if self.plan_future is None:
            if now >= self.next_plan_at and self.plan_client.service_is_ready():
                request = GetPlan.Request()
                request.start = self.plan_pose(point, yaw)
                request.goal = self.plan_pose(self.goal)
                self.plan_future = self.plan_client.call_async(request)
                self.next_plan_at = now + 2.5
            return 'planning'

        if not self.plan_future.done():
            if now >= self.next_plan_at:
                self.clear_pending_plan()
                return 'no_route'
            return 'planning'

        try:
            response = self.plan_future.result()
        except Exception as error:
            self.get_logger().warning(f'Hybrid A* service error: {error}')
            response = None
        self.plan_future = None
        self.next_plan_at = now + 1.0
        if response is None or not response.plan.poses:
            return 'no_route'

        path = response.plan
        points = [(pose.pose.position.x, pose.pose.position.y) for pose in path.poses]
        if (path.header.frame_id != 'world'
                or not all(math.isfinite(x) and math.isfinite(y) for x, y in points)
                or math.dist(points[0], point) > 0.25 or math.dist(points[-1], self.goal) > 0.20):
            self.get_logger().warning('Discarding a Hybrid A* path with invalid endpoints')
            return 'no_route'

        if points[-1] != self.goal:
            path.poses.append(self.plan_pose(self.goal))
            points.append(self.goal)
        self.route = points
        self.path_pub.publish(path)
        self.get_logger().info(f'Following {len(points)} Autoware Hybrid A* waypoints')
        return 'navigating'

    def clear_pending_plan(self):
        if self.plan_future is not None:
            self.plan_client.remove_pending_request(self.plan_future)
            self.plan_future = None
        self.next_plan_at = 0.0

    def on_command(self, message):
        packet = read_packet(message)
        speed = packet.get('speed')
        expected = 'navigate' if self.avoid else 'drive'
        if packet.get('type') != expected or type(speed) not in (int, float):
            return
        if not 0.0 <= speed <= 0.6:
            return
        if self.avoid:
            goal = packet.get('goal')
            if not (isinstance(goal, list) and len(goal) == 2
                    and all(type(value) in (int, float) and -10 <= value <= 10 for value in goal)):
                return
            goal = tuple(goal)
            if goal != self.goal:
                self.goal = goal
                self.route = []
                self.waypoint = 1
                if self.hybrid:
                    self.clear_pending_plan()
                self.publish_plan()
        self.speed = float(speed)
        self.last_command_at = sim_seconds(self)

    def navigate(self, now, command):
        if not 0 <= now - self.last_pose_at <= 0.4:
            return 'pose_unavailable'
        x, y, yaw = self.pose
        if math.dist((x, y), self.goal) <= 0.11:
            return 'arrived'
        if not self.route:
            if self.hybrid:
                return self.request_hybrid_plan((x, y), yaw)
            self.route = self.course.plan((x, y), self.goal)
            if not self.route:
                return 'no_route'
            self.publish_plan()
            self.get_logger().info(f'A* planned waypoints: {self.route}')

        waypoint_radius = 0.28 if self.hybrid else 0.075
        while self.waypoint < len(self.route) - 1:
            if math.dist((x, y), self.route[self.waypoint]) > waypoint_radius:
                break
            self.waypoint += 1

        tx, ty = self.route[self.waypoint]
        angle = math.atan2(ty - y, tx - x)
        error = math.atan2(math.sin(angle - yaw), math.cos(angle - yaw))
        command.angular.z = max(-1.4, min(1.4, 2.6 * error))
        if abs(error) < 0.36:
            speed = min(self.speed, max(0.10, 1.5 * math.dist((x, y), (tx, ty))))
            command.linear.x = speed * math.cos(error)
        return 'navigating'

    def control(self):
        now = sim_seconds(self)
        command = Twist()
        if not 0 <= now - self.last_range_at <= 0.5 or math.isnan(self.range):
            state = 'tof_unavailable'
        elif self.blocked:
            state = 'tof_stop'
        elif not 0 <= now - self.last_command_at <= 1.8:
            state = 'waiting_for_lora'
        elif self.speed == 0.0:
            state = 'idle'
        elif self.avoid:
            state = self.navigate(now, command)
        else:
            state = 'driving'
            command.linear.x = self.speed

        self.velocity.publish(command)
        if state != self.state:
            self.state = state
            self.get_logger().info(f'Ground state: {state}')

    def report(self):
        age = sim_seconds(self) - self.last_range_at
        distance = self.range if 0 <= age <= 0.5 else math.nan
        publish_packet(self.telemetry, {
            'type': 'telemetry',
            'state': self.state,
            'tof_m': round(distance, 3) if math.isfinite(distance) else None,
            'tof_status': ('too_close' if distance == -math.inf else
                           'out_of_range' if distance == math.inf else
                           'unavailable' if math.isnan(distance) else 'valid'),
            'rpy_deg': [round(angle, 2) for angle in self.imu_pose] if self.imu_pose else None,
        })


class Air(Node):
    def __init__(self):
        super().__init__('air_mission')
        self.active = self.declare_parameter('auto_start', True).value
        avoid = self.declare_parameter('avoid', True).value
        scene = self.declare_parameter('scene', 'compact').value
        self.goal = None
        if avoid:
            self.goal = WAREHOUSE_GOALS[scene] if scene in WAREHOUSE_GOALS else Course().goal
        self.cruise_speed = self.declare_parameter('rover_speed_mps', 0.35).value
        if not 0.0 < self.cruise_speed <= 0.6:
            raise ValueError('rover_speed_mps must be in (0, 0.6]')
        self.last_state = None
        self.position = None
        self.command_pub = self.create_publisher(String, '/air/lora/tx', 10)
        self.velocity_pub = self.create_publisher(Twist, '/air/cmd_vel', 10)
        self.create_subscription(String, '/air/lora/rx', self.on_telemetry, 10)
        self.create_subscription(Bool, '/air/mission/enable', self.on_enable, 10)
        self.create_subscription(
            Odometry, '/air/odom', self.on_odometry, qos_profile_sensor_data
        )
        self.create_timer(0.5, self.send_command)
        self.create_timer(0.05, self.patrol)

    def on_enable(self, message):
        self.active = message.data
        self.send_command()

    def on_odometry(self, message):
        self.position = message.pose.pose.position

    def patrol(self):
        command = Twist()
        if self.active and self.position is not None:
            target_y = -0.85 + 0.36 * math.sin(sim_seconds(self) * 0.7)
            command.linear.y = 1.6 * (target_y - self.position.y)
        self.velocity_pub.publish(command)

    def send_command(self):
        packet = {'type': 'drive', 'speed': self.cruise_speed if self.active else 0.0}
        if self.goal:
            packet.update(type='navigate', goal=list(self.goal))
        publish_packet(self.command_pub, packet)

    def on_telemetry(self, message):
        packet = read_packet(message)
        if packet.get('type') != 'telemetry':
            return
        state = packet.get('state')
        if state != self.last_state:
            self.last_state = state
            self.get_logger().info(f'LoRa rover telemetry: {message.data}')


def spin(node_type):
    rclpy.init()
    node = None
    try:
        node = node_type()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


def tof_main():
    spin(ToF)


def lora_main():
    spin(LoRa)


def ground_main():
    spin(Ground)


def air_main():
    spin(Air)
