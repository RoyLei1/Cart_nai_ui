"""Read-only ROS inputs for the cart monitor."""

import base64
import json
import math
import threading
import time
from array import array
from collections import deque
from pathlib import Path as FilePath

import geometry
from battery_telemetry import from_ros_battery, normalize
from cart_health import CartHealth


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def age_seconds(stamp, now):
    return max(0.0, now - stamp) if stamp and stamp <= now + 2 else None


def yaw_of(quaternion):
    x, y, z, w = quaternion.x, quaternion.y, quaternion.z, quaternion.w
    length = math.hypot(x, y, z, w)
    if not math.isfinite(length) or length < 1e-9:
        return None
    x, y, z, w = (v / length for v in (x, y, z, w))
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class LiveBackend:
    def __init__(self, options):
        import rclpy
        from action_msgs.msg import GoalStatusArray
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import OccupancyGrid, Odometry, Path
        from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from rclpy.signals import SignalHandlerOptions
        from rclpy.time import Time
        from sensor_msgs.msg import BatteryState, LaserScan
        from tf2_ros import Buffer, TransformException, TransformListener

        self.ros = rclpy
        self.latest_time = Time()
        self.transform_error = TransformException
        self.map_frame, self.base_frame = options.map_frame.lstrip("/"), options.base_frame.lstrip("/")
        if not self.map_frame or not self.base_frame or self.map_frame == self.base_frame:
            raise ValueError("Map and base frames must be distinct nonempty TF frame names")
        self.battery_file = FilePath(options.battery_file).expanduser() if options.battery_file else None
        self.battery_file_id = None
        self.next_battery_read = 0
        self.lock = threading.Lock()
        self.grid = None
        self.pending_map = None
        self.next_map_read = 0
        self.map_revision = 0
        self.map_status = f"Waiting for {options.map_topic}"
        self.pose = self.odom = self.battery = self.path = None
        self.nav_status = None
        self.pose_status = "Waiting for map-to-base TF"
        self.odom_status = f"Waiting for {options.odom_topic}"
        self.trail = deque(maxlen=160)
        self.map_received = None              # wall time of the last /map message
        self.scans = {}                       # topic -> latest LaserScan
        self.scan_points = []                 # flat [x0, y0, x1, y1, ...] in the map frame
        self.scan_stamp = None
        self.goal = None

        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node("cart_ui_monitor", enable_rosout=False, start_parameter_services=False)
        sensor_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        map_qos = sensor_qos if options.map_volatile else QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self.node, qos=sensor_qos)
        self.node.create_subscription(OccupancyGrid, options.map_topic, self.receive_map, map_qos)
        self.node.create_subscription(Odometry, options.odom_topic, self.receive_odom, sensor_qos)
        if options.path_topic:
            self.node.create_subscription(Path, options.path_topic, self.receive_path, sensor_qos)
        if options.nav_status_topic:
            status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.node.create_subscription(GoalStatusArray, options.nav_status_topic,
                                          self.receive_nav_status, status_qos)
        scan_topics = dict.fromkeys(t.strip() for t in (options.scan_topics or "").split(",") if t.strip())
        for topic in scan_topics:
            self.node.create_subscription(
                LaserScan, topic, lambda message, name=topic: self.receive_scan(name, message), sensor_qos,
            )
        if options.goal_topic:
            self.node.create_subscription(PoseStamped, options.goal_topic, self.receive_goal, 10)
        if options.battery_topic:
            self.node.create_subscription(BatteryState, options.battery_topic, self.receive_battery, sensor_qos)
        self.device_health = CartHealth(
            self.node, FilePath(__file__).with_name("cart_health.local.json"), scan_topics,
        )
        self.node.create_timer(1.0, self.device_health.refresh)
        self.node.create_timer(0.2, self.update)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)

        def spin():
            try:
                self.executor.spin()
            except ExternalShutdownException:
                pass

        self.thread = threading.Thread(target=spin, name="cart-ui-ros", daemon=True)
        self.thread.start()

    def close(self):
        self.executor.shutdown()
        self.thread.join()
        self.listener.unregister()
        self.node.destroy_node()
        self.ros.try_shutdown()

    def receive_map(self, message):
        self.pending_map = message
        self.map_received = time.time()

    def receive_goal(self, message):
        if message.header.frame_id.lstrip("/") != self.map_frame:
            return
        p = message.pose
        yaw = yaw_of(p.orientation)
        if yaw is None or not math.isfinite(p.position.x) or not math.isfinite(p.position.y):
            return
        with self.lock:
            self.goal = {"x": p.position.x, "y": p.position.y, "yaw": yaw, "stamp": time.time()}

    def receive_scan(self, topic, message):
        self.scans[topic] = message
        self.device_health.receive_scan(topic)

    def update_scans(self, max_range=12.0, per_scan=360):
        """Latest scan of each topic, transformed into the map frame (read-only, ~5 Hz)."""
        points, now, newest = [], time.time(), None
        for message in list(self.scans.values()):
            stamp = stamp_seconds(message.header.stamp)
            age = age_seconds(stamp, now)
            if age is None or age > 1.0:
                continue
            try:
                tf = self.buffer.lookup_transform(self.map_frame, message.header.frame_id.lstrip("/"),
                                                  self.latest_time)
            except self.transform_error:
                continue
            tyaw = yaw_of(tf.transform.rotation)
            if tyaw is None:
                continue
            tx, ty = tf.transform.translation.x, tf.transform.translation.y
            c, s = math.cos(tyaw), math.sin(tyaw)
            step = max(1, math.ceil(len(message.ranges) / per_scan))
            lo, hi = max(message.range_min, 0.02), min(message.range_max or max_range, max_range)
            for k in range(0, len(message.ranges), step):
                r = message.ranges[k]
                if not math.isfinite(r) or r < lo or r > hi:
                    continue
                a = message.angle_min + k * message.angle_increment
                lx, ly = r * math.cos(a), r * math.sin(a)
                points.append(round(tx + c * lx - s * ly, 3))
                points.append(round(ty + s * lx + c * ly, 3))
            newest = stamp if newest is None else max(newest, stamp)
        with self.lock:
            self.scan_points, self.scan_stamp = points, newest

    def update_map(self):
        if self.pending_map is None or time.monotonic() < self.next_map_read:
            return
        message, self.pending_map = self.pending_map, None
        self.next_map_read = time.monotonic() + 1
        frame = message.header.frame_id.lstrip("/")
        if frame != self.map_frame:
            with self.lock:
                self.grid = None
                self.map_status = f"Map frame {frame or '(empty)'} differs from {self.map_frame}"
            return
        info = message.info
        yaw = yaw_of(info.origin.orientation)
        x, y = info.origin.position.x, info.origin.position.y
        if (not info.width or not info.height or len(message.data) != info.width * info.height
                or not math.isfinite(info.resolution) or info.resolution <= 0
                or not math.isfinite(x) or not math.isfinite(y) or yaw is None):
            return
        encoded = base64.b64encode(array("b", message.data).tobytes()).decode("ascii")
        grid = {"frame_id": frame, "origin": [x, y, yaw], "width": info.width,
                "height": info.height, "resolution": info.resolution, "data_b64": encoded}
        with self.lock:
            if self.grid != grid:
                self.grid = grid
                self.map_revision += 1
            self.map_status = f"Map loaded in {frame}"

    def receive_odom(self, message):
        if message.child_frame_id.lstrip("/") != self.base_frame:
            with self.lock:
                self.odom = None
                self.odom_status = f"Odometry child frame differs from {self.base_frame}"
            return
        twist = message.twist.twist
        values = (twist.linear.x, twist.linear.y, twist.angular.z)
        if not all(math.isfinite(v) for v in values):
            return
        stamp = stamp_seconds(message.header.stamp)
        with self.lock:
            self.odom = {"v": values[0], "speed": math.hypot(*values[:2]), "w": values[2],
                         "stamp": stamp or time.time()}
            self.odom_status = "Estimated from odometry" if stamp else "Odometry · receipt time"

    def receive_path(self, message):
        if message.header.frame_id.lstrip("/") != self.map_frame:
            return
        if any(p.header.frame_id and p.header.frame_id.lstrip("/") != self.map_frame for p in message.poses):
            return
        step = max(1, math.ceil(len(message.poses) / 300))
        poses = message.poses[::step]
        if poses and (len(message.poses) - 1) % step:
            poses.append(message.poses[-1])
        path = [[p.pose.position.x, p.pose.position.y] for p in poses]
        if all(math.isfinite(v) for point in path for v in point):
            with self.lock:
                self.path = (path, stamp_seconds(message.header.stamp) or time.time())

    def receive_battery(self, message):
        try:
            sample = from_ros_battery(message)
        except ValueError:
            return
        with self.lock:
            self.battery = sample

    def receive_nav_status(self, message):
        latest = max(message.status_list, key=lambda entry: stamp_seconds(entry.goal_info.stamp),
                     default=None)
        with self.lock:
            self.nav_status = None if latest is None else {
                "label": {1: "Accepted", 2: "Executing", 3: "Canceling", 4: "Succeeded",
                          5: "Canceled", 6: "Aborted"}.get(latest.status, "Unknown"),
                "goal_stamp": stamp_seconds(latest.goal_info.stamp),
            }

    def update_battery_file(self):
        if self.battery_file is None or time.monotonic() < self.next_battery_read:
            return
        self.next_battery_read = time.monotonic() + 0.5
        try:
            stat = self.battery_file.stat()
            current = (stat.st_ino, stat.st_mtime_ns)
            if current == self.battery_file_id:
                return
            sample = normalize(json.loads(self.battery_file.read_text()))
            self.battery_file_id = current
        except (OSError, ValueError):
            self.battery_file_id = None
            sample = None
        with self.lock:
            self.battery = sample

    def update(self):
        self.update_map()
        self.update_battery_file()
        self.update_scans()
        try:
            transform = self.buffer.lookup_transform(self.map_frame, self.base_frame, self.latest_time)
        except self.transform_error:
            with self.lock:
                self.pose = None
                self.pose_status = f"Waiting for TF {self.map_frame} → {self.base_frame}"
            return
        x, y = transform.transform.translation.x, transform.transform.translation.y
        yaw = yaw_of(transform.transform.rotation)
        stamp = stamp_seconds(transform.header.stamp)
        age = age_seconds(stamp, time.time())
        with self.lock:
            if yaw is None or not math.isfinite(x) or not math.isfinite(y) or age is None or age > 2:
                self.pose = None
                self.pose_status = "TF stale or invalid"
                return
            self.pose = {"x": x, "y": y, "yaw": yaw, "stamp": stamp}
            self.pose_status = "Live map pose"
            if not self.trail or math.dist(self.trail[-1], (x, y)) >= 0.04:
                self.trail.append((x, y))

    def get_map(self):
        with self.lock:
            return None if self.grid is None else {**self.grid, "revision": self.map_revision}

    def get_config(self):
        return geometry.robot_config()

    def get_state(self):
        with self.lock:
            now = time.time()
            pose_age = age_seconds(self.pose["stamp"], now) if self.pose else None
            odom_age = age_seconds(self.odom["stamp"], now) if self.odom else None
            battery_age = age_seconds(self.battery["observed_at"], now) if self.battery else None
            robot = self.pose if pose_age is not None and pose_age <= 2 else None
            velocity = self.odom if odom_age is not None and odom_age <= 2 else None
            battery = None
            if self.battery:
                battery = {**self.battery, "age_s": battery_age,
                           "stale": battery_age is None or battery_age > 8}
            path_age = age_seconds(self.path[1], now) if self.path else None
            scan_age = age_seconds(self.scan_stamp, now) if self.scan_stamp else None
            return {
                "state": "MONITOR", "label": "Live · read-only",
                "map_revision": self.map_revision if self.grid is not None else None,
                "map_status": self.map_status,
                "pose_status": self.pose_status if robot or not self.pose else "TF stale",
                "odom_status": self.odom_status if velocity or not self.odom else "Odometry stale",
                "robot": robot, "velocity": velocity, "battery": battery,
                "device_health": self.device_health.snapshot(),
                "nav_status": self.nav_status,
                "trail": list(self.trail), "boxes": [],
                "path": self.path[0] if path_age is not None and path_age <= 5 else [],
                "map_age_s": None if self.map_received is None else now - self.map_received,
                "scan": self.scan_points if scan_age is not None and scan_age <= 1.0 else [],
                "goal": self.goal,
            }
