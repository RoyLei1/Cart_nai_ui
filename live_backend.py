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
from cart_reports import CartReports, DRIVE_TOPIC, nearly_still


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
        from diagnostic_msgs.msg import DiagnosticArray
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import OccupancyGrid, Odometry, Path
        from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from rclpy.signals import SignalHandlerOptions
        from rclpy.time import Time
        from rcl_interfaces.msg import Log
        from sensor_msgs.msg import BatteryState, LaserScan
        from std_msgs.msg import String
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
        self.nav_status_topic = options.nav_status_topic
        self.still_since = None
        self.reports = CartReports()
        self.pose_status = "Waiting for map-to-base TF"
        self.odom_status = f"Waiting for {options.odom_topic}"
        self.odom_topic = options.odom_topic
        self.odom_has_publisher = True
        self.trail = deque(maxlen=160)
        self.map_received = None              # wall time of the last /map message
        self.scans = {}                       # topic -> latest LaserScan
        self.projected_scans = {}             # topic -> (LaserScan, range cap, point cap, projected points)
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
        scan_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for topic in scan_topics:
            self.node.create_subscription(
                LaserScan, topic, lambda message, name=topic: self.receive_scan(name, message), scan_qos,
            )
        if options.goal_topic:
            self.node.create_subscription(PoseStamped, options.goal_topic, self.receive_goal, 10)
        if options.battery_topic:
            self.node.create_subscription(BatteryState, options.battery_topic, self.receive_battery, sensor_qos)
        self.device_health = CartHealth(
            self.node, FilePath(__file__).with_name("cart_health.local.json"), scan_topics,
        )
        for message_type, topic, callback in (
            (DiagnosticArray, "/diagnostics", self.reports.receive_diagnostics),
            (Log, "/rosout", self.reports.receive_log),
            (String, DRIVE_TOPIC, self.reports.receive_drive),
        ):
            self.node.create_subscription(
                message_type, topic, lambda message, fn=callback: self.receive_report(fn, message), sensor_qos,
            )
        self.node.create_timer(1.0, self.refresh_sources)
        self.node.create_timer(0.2, self.update)
        if scan_topics:
            self.node.create_timer(0.5, self.update_scans)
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
        """Refresh the display overlay at 2 Hz and reuse projected scans until they expire."""
        points, now, newest = [], time.time(), None
        projected = {}
        for topic, message in self.scans.items():
            stamp = stamp_seconds(message.header.stamp)
            age = age_seconds(stamp, now)
            if age is None or age > 1.0:
                continue
            saved = self.projected_scans.get(topic)
            if saved and saved[0] is message and saved[1:3] == (max_range, per_scan):
                projected[topic] = saved
                points.extend(saved[3])
                newest = stamp if newest is None else max(newest, stamp)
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
            scan_points = []
            for k in range(0, len(message.ranges), step):
                r = message.ranges[k]
                if not math.isfinite(r) or r < lo or r > hi:
                    continue
                a = message.angle_min + k * message.angle_increment
                lx, ly = r * math.cos(a), r * math.sin(a)
                scan_points.append(round(tx + c * lx - s * ly, 3))
                scan_points.append(round(ty + s * lx + c * ly, 3))
            points.extend(scan_points)
            projected[topic] = (message, max_range, per_scan, scan_points)
            newest = stamp if newest is None else max(newest, stamp)
        self.projected_scans = projected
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
            self.projected_scans.clear()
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
                self.still_since = None
                self.odom_status = f"Odometry child frame differs from {self.base_frame}"
            return
        twist = message.twist.twist
        values = (twist.linear.x, twist.linear.y, twist.angular.z)
        if not all(math.isfinite(v) for v in values):
            return
        stamp = stamp_seconds(message.header.stamp)
        odom = {"v": values[0], "speed": math.hypot(*values[:2]), "w": values[2],
                "stamp": stamp or time.time()}
        with self.lock:
            if not nearly_still(odom):
                self.still_since = None
            elif self.still_since is None or not self.odom or not (0 <= odom["stamp"] - self.odom["stamp"] <= 2):
                self.still_since = odom["stamp"]
            self.odom = odom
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
            if latest is None:
                self.nav_status = None
                return
            goal_id = bytes(latest.goal_info.goal_id.uuid).hex()
            previous = self.nav_status
            same_goal = previous and previous["goal_id"] == goal_id
            transition_at = previous["transition_at"] if same_goal else None
            if same_goal and previous["code"] in (1, 2, 3) and latest.status in (4, 5, 6):
                transition_at = time.time()
            self.nav_status = {
                "label": {1: "Accepted", 2: "Executing", 3: "Canceling", 4: "Succeeded",
                          5: "Canceled", 6: "Aborted"}.get(latest.status, "Unknown"),
                "goal_stamp": stamp_seconds(latest.goal_info.stamp),
                "goal_id": goal_id, "code": latest.status, "transition_at": transition_at,
                "topic": self.nav_status_topic,
            }
            if transition_at is not None and same_goal and previous["transition_at"] != transition_at:
                self.reports.record(
                    self.reports.events, (goal_id, latest.status), "Navigation",
                    f"Goal {self.nav_status['label'].lower()}", "error" if latest.status == 6 else "info",
                    transition_at,
                )

    def receive_report(self, callback, message):
        with self.lock:
            callback(message, time.time())

    def refresh_sources(self):
        self.device_health.refresh()
        with self.lock:
            self.odom_has_publisher = bool(self.node.count_publishers(self.odom_topic))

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

    def get_state(self, *, compact=False):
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
            path_current = path_age is not None and path_age <= 5
            scan_current = scan_age is not None and scan_age <= 1
            health = self.device_health.snapshot()
            pose_status = self.pose_status if robot or not self.pose else "TF stale"
            odom_status = self.odom_status if velocity or not self.odom else "Odometry stale"
            if velocity is None and not self.odom_has_publisher:
                odom_status = f"No ROS publisher on {self.odom_topic}"
            stopped = bool(velocity and self.still_since is not None
                           and velocity["stamp"] - self.still_since >= 0.5)
            reports = self.reports.snapshot(
                now=now, velocity=velocity, stopped=stopped, health=health, map_status=self.map_status,
                pose_status=pose_status, odom_status=odom_status, battery=battery, nav=self.nav_status,
                include_recent=not compact,
            )
            state = {
                "state": "MONITOR", "label": "Live · read-only",
                "map_revision": self.map_revision if self.grid is not None else None,
                "map_status": self.map_status,
                "pose_status": pose_status,
                "odom_status": odom_status,
                "robot": robot, "velocity": velocity, "battery": battery,
                "device_health": health,
                "reports": reports,
                "nav_status": self.nav_status,
                "map_age_s": None if self.map_received is None else now - self.map_received,
                "goal": self.goal,
            }
            if compact:
                state.update(path_current=path_current, scan_current=scan_current)
            else:
                state.update(trail=list(self.trail), boxes=[],
                             path=self.path[0] if path_current else [],
                             scan=self.scan_points if scan_current else [])
            return state
