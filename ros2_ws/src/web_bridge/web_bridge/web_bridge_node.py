import hashlib
import http.client
import json
import math
import os
import queue
import threading
import time
from math import atan2
from urllib.parse import urlsplit

import rclpy
from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticArray
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav2_msgs.action import BackUp, NavigateToPose, Spin
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rcl_interfaces.msg import Log as RosoutLog
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data,
)
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

from .departure import DepartureConfig, departure_command, needs_departure, scan_clearances
from .home_approach import HomeApproachConfig, HomeApproachSequence, is_home_goal, reverse_command
from .http_auth import build_bridge_headers, resolve_bridge_token
from .measurement import (
    MapOdomHistory,
    RecoveryReasonTracker,
    SettleDetector,
    build_arrival,
    collect_run_config,
    consistent_map_pose,
    evaluate_config_flags,
    imu_health,
    is_yaw_controlled,
    make_snapshot,
    se2_compose,
    se2_inverse,
    wall_time_iso,
)
from .scan_diagnostics import ScanDiagnostics, scan_status
from .hardware_telemetry import parse_hardware_status, parse_odometry
from .time_utils import ros_time_to_seconds, transform_timestamp


def quaternion_to_yaw(quaternion):
    return atan2(
        2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y ** 2 + quaternion.z ** 2),
    )


class _PersistentHttpClient:
    """Thread-safe HTTP/1.1 Keep-Alive client using stdlib http.client (zero extra deps).

    Each calling thread keeps its own persistent TCP connection so timer-thread GET polls
    and sender-thread POST uploads reuse sockets concurrently without contention.
    """

    _RETRYABLE_ERRORS = (
        http.client.RemoteDisconnected,
        http.client.BadStatusLine,
        http.client.CannotSendRequest,
        http.client.ResponseNotReady,
        BrokenPipeError,
        ConnectionResetError,
    )

    def __init__(self, base_url: str, default_headers: dict | None = None):
        parsed = urlsplit(base_url.rstrip("/"))
        self.scheme = (parsed.scheme or "http").lower()
        self.host = parsed.hostname or "127.0.0.1"
        self.port = parsed.port or (443 if self.scheme == "https" else 80)
        self.base_path = parsed.path.rstrip("/")
        self.default_headers = dict(default_headers) if default_headers else {}
        self._local = threading.local()
        self._conns_lock = threading.Lock()
        self._conns = []

    def _get_conn(self, timeout: float):
        conn = getattr(self._local, "conn", None)
        if conn is not None:
            conn.timeout = timeout
            if conn.sock is not None:
                conn.sock.settimeout(timeout)
            return conn
        cls = (
            http.client.HTTPSConnection
            if self.scheme == "https"
            else http.client.HTTPConnection
        )
        conn = cls(self.host, self.port, timeout=timeout)
        self._local.conn = conn
        with self._conns_lock:
            self._conns.append(conn)
        return conn

    def _drop_conn(self):
        conn = getattr(self._local, "conn", None)
        if conn is None:
            return
        self._local.conn = None
        with self._conns_lock:
            if conn in self._conns:
                self._conns.remove(conn)
        try:
            conn.close()
        except Exception:
            pass

    def request(self, method: str, endpoint: str, body: bytes | None = None,
                headers: dict | None = None, timeout: float = 1.0):
        path = f"{self.base_path}{endpoint}"
        req_headers = {"Connection": "keep-alive"}
        if self.default_headers:
            req_headers.update(self.default_headers)
        if headers:
            req_headers.update(headers)

        last_exc = None
        for attempt in range(2):
            conn = self._get_conn(timeout)
            try:
                conn.request(method, path, body=body, headers=req_headers)
                response = conn.getresponse()
                raw = response.read()
                status = response.status
                if response.will_close:
                    self._drop_conn()
                return status, raw
            except self._RETRYABLE_ERRORS as exc:
                last_exc = exc
                self._drop_conn()
                if attempt == 0:
                    continue
                raise
            except Exception:
                self._drop_conn()
                raise
        raise last_exc

    def close_all(self):
        with self._conns_lock:
            conns = list(self._conns)
            self._conns.clear()
        for conn in conns:
            try:
                conn.close()
            except Exception:
                pass


def project_scan_to_map(
    ranges,
    angle_min,
    angle_increment,
    range_min,
    range_max,
    origin_x,
    origin_y,
    origin_yaw,
    max_points=180,
    max_range_m=4.5,
):
    """Project finite LaserScan beams into compact [[x, y], ...] points in map frame."""
    if not ranges:
        return []
    r_min = max(0.16, float(range_min or 0.0))
    r_max = min(float(max_range_m), float(range_max or max_range_m))
    valid = []
    for idx, raw_r in enumerate(ranges):
        r = float(raw_r)
        if not math.isfinite(r) or r < r_min or r > r_max:
            continue
        ang = float(origin_yaw) + float(angle_min) + idx * float(angle_increment)
        x = float(origin_x) + r * math.cos(ang)
        y = float(origin_y) + r * math.sin(ang)
        valid.append([round(x, 3), round(y, 3)])
    if max_points > 0 and len(valid) > max_points:
        step = len(valid) / float(max_points)
        valid = [valid[int(i * step)] for i in range(max_points)]
    return valid


class WebBridge(Node):
    def __init__(self):
        super().__init__("web_bridge")

        self.declare_parameter("managed_maps", False)
        self.declare_parameter("backend_url", "http://127.0.0.1:8000")
        self.declare_parameter("bridge_token", "")
        self.declare_parameter("robot_id", 1)
        self.declare_parameter("map_topic", "/map")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("navigation_path_topic", "/plan")
        self.declare_parameter("nav2_action_name", "/navigate_to_pose")
        self.declare_parameter("map_frame", "map")
        # Benchmark: settled map->base_link / map->odom snapshot attached to SUCCEEDED.
        self.declare_parameter("arrival_measurement", True)
        self.declare_parameter("robot_base_frame", "base_link")
        self.declare_parameter("pose_publish_period_sec", 0.2)
        self.declare_parameter("heartbeat_period_sec", 0.2)
        self.declare_parameter("scan_stale_sec", 0.5)
        self.declare_parameter("scan_offline_sec", 3.0)
        self.declare_parameter("map_stale_sec", 10.0)
        self.declare_parameter("navigation_poll_period_sec", 0.2)
        self.declare_parameter("telemetry_source", "SIMULATION")
        self.declare_parameter("telemetry_only", False)
        # Reverse-in HOME approach (see home_approach.py). Applied on HARDWARE only.
        self.declare_parameter("home_reverse_approach", False)
        self.declare_parameter("home_x", 0.0)
        self.declare_parameter("home_y", 0.0)
        self.declare_parameter("home_exit_yaw", 0.0)
        self.declare_parameter("home_pre_distance", 0.40)
        self.declare_parameter("home_align_tolerance", 0.12)
        self.declare_parameter("home_backup_speed", 0.18)
        self.declare_parameter("home_settle_still_sec", 0.6)
        self.declare_parameter("home_settle_timeout_sec", 3.0)
        self.declare_parameter("spin_action_name", "/spin")
        self.declare_parameter("backup_action_name", "/backup")
        # closed_loop: web_bridge steers the reverse onto HOME itself, publishing on the
        # velocity_smoother input so velocity_smoother + collision_monitor still apply.
        self.declare_parameter("home_reverse_mode", "closed_loop")
        self.declare_parameter("home_reverse_speed", 0.18)
        self.declare_parameter("home_reverse_max_w", 0.35)
        self.declare_parameter("home_reverse_align_tolerance", 0.35)
        self.declare_parameter("home_reverse_stall_sec", 1.5)
        self.declare_parameter("cmd_vel_nav_topic", "/cmd_vel_nav")
        # Nose-to-wall departure (departure.py): straight reverse before any new goal.
        self.declare_parameter("depart_reverse", False)
        self.declare_parameter("depart_scan_topic", "/scan_fixed")
        self.declare_parameter("depart_trigger_front", 0.32)
        self.declare_parameter("depart_target_front", 0.36)
        self.declare_parameter("depart_max_distance", 0.15)
        self.declare_parameter("depart_speed", 0.18)
        # Real-robot saved maps (real_maps.py, HARDWARE only). Empty -> env AMR_MAPS_DIR /
        # MAP_NAME / SLAM_MODE exported by start_robot.sh.
        self.declare_parameter("real_maps", True)
        self.declare_parameter("maps_dir", "")

        self.backend_url = str(
            self.get_parameter("backend_url").value
        ).rstrip("/")
        self.bridge_token = resolve_bridge_token(
            str(self.get_parameter("bridge_token").value)
        )
        self._http_client = _PersistentHttpClient(
            self.backend_url,
            default_headers=build_bridge_headers(self.bridge_token),
        )
        self.robot_id = int(self.get_parameter("robot_id").value)
        self.map_topic = str(self.get_parameter("map_topic").value)
        self.scan_topic = str(self.get_parameter("scan_topic").value)
        self.navigation_path_topic = str(
            self.get_parameter("navigation_path_topic").value
        )
        self.nav2_action_name = str(
            self.get_parameter("nav2_action_name").value
        )
        self.map_frame = str(self.get_parameter("map_frame").value)
        self.robot_base_frame = str(
            self.get_parameter("robot_base_frame").value
        )
        self.pose_period = float(
            self.get_parameter("pose_publish_period_sec").value
        )
        self.heartbeat_period = float(
            self.get_parameter("heartbeat_period_sec").value
        )
        self.scan_stale_sec = float(
            self.get_parameter("scan_stale_sec").value
        )
        self.map_stale_sec = float(
            self.get_parameter("map_stale_sec").value
        )
        self.navigation_poll_period = float(
            self.get_parameter("navigation_poll_period_sec").value
        )
        self.telemetry_source = str(self.get_parameter("telemetry_source").value)
        self.telemetry_only = bool(self.get_parameter("telemetry_only").value)
        if self.telemetry_source not in {"HARDWARE", "SIMULATION"}:
            raise ValueError("telemetry_source must be HARDWARE or SIMULATION")
        if self.telemetry_only and self.get_parameter("managed_maps").value:
            raise ValueError("telemetry_only cannot manage Nav2 maps")

        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.map_sub = self.create_subscription(
            OccupancyGrid,
            self.map_topic,
            self._map_callback,
            map_qos,
        )
        self.scan_sub = self.create_subscription(
            LaserScan,
            self.scan_topic,
            self._scan_callback,
            qos_profile_sensor_data,
        )
        self.odom_sub = self.create_subscription(
            Odometry, "/odom", self._odom_callback, 20,
        )
        self.hardware_sub = (self.create_subscription(
            DiagnosticArray, "/hardware/status", self._hardware_status_callback, 10,
        ) if self.telemetry_source == "HARDWARE" else None)
        # IMU freshness only (the EKF fuses it); the firmware never streams IMU when the MPU6050
        # calibration at ESP32 boot fails, and nothing else would notice.
        self._imu_monitor = self.telemetry_source == "HARDWARE"
        self._imu_required = os.environ.get("USE_EKF", "").strip().lower() in {"1", "true", "yes"}
        self._last_imu_monotonic = None
        self.imu_sub = (self.create_subscription(
            Imu, "/imu/data", self._imu_callback, qos_profile_sensor_data,
        ) if self._imu_monitor else None)
        self.motor_telemetry_sub = (self.create_subscription(
            String, "/hardware/motor_telemetry", self._motor_telemetry_callback, 10,
        ) if self.telemetry_source == "HARDWARE" else None)
        self.estop_pub = (self.create_publisher(
            Bool, "/hardware/emergency_stop", 10,
        ) if self.telemetry_source == "HARDWARE" else None)
        self.fault_ack_pub = (self.create_publisher(
            String, "/hardware/acknowledge_fault", 10,
        ) if self.telemetry_source == "HARDWARE" else None)
        self.path_sub = self.create_subscription(
            Path,
            self.navigation_path_topic,
            self._path_callback,
            10,
        )

        self.nav_client = ActionClient(
            self,
            NavigateToPose,
            self.nav2_action_name,
        )
        self.home_cfg = HomeApproachConfig(
            enabled=(
                bool(self.get_parameter("home_reverse_approach").value)
                and self.telemetry_source == "HARDWARE"
            ),
            home_x=float(self.get_parameter("home_x").value),
            home_y=float(self.get_parameter("home_y").value),
            exit_yaw=float(self.get_parameter("home_exit_yaw").value),
            pre_distance=float(self.get_parameter("home_pre_distance").value),
            align_tolerance=float(self.get_parameter("home_align_tolerance").value),
            backup_speed=float(self.get_parameter("home_backup_speed").value),
            reverse_mode=str(self.get_parameter("home_reverse_mode").value),
            reverse_speed=float(self.get_parameter("home_reverse_speed").value),
            reverse_max_w=float(self.get_parameter("home_reverse_max_w").value),
            reverse_align_tolerance=float(self.get_parameter("home_reverse_align_tolerance").value),
        ).validate()
        self.home_reverse_stall_sec = float(self.get_parameter("home_reverse_stall_sec").value)
        self._home_reverse_timer = None
        self.depart_cfg = DepartureConfig(
            enabled=(
                bool(self.get_parameter("depart_reverse").value)
                and self.telemetry_source == "HARDWARE"
            ),
            trigger_front=float(self.get_parameter("depart_trigger_front").value),
            target_front=float(self.get_parameter("depart_target_front").value),
            max_distance=float(self.get_parameter("depart_max_distance").value),
            speed=float(self.get_parameter("depart_speed").value),
        ).validate()
        self._depart_timer = None
        self._depart_scan = None
        self._depart_scan_time = None
        self._arrival_measurement = bool(self.get_parameter("arrival_measurement").value)
        self._arrival_timer = None
        self._map_odom_history = MapOdomHistory()
        self._recovery_tracker = RecoveryReasonTracker()
        self._run_config = collect_run_config() if self._arrival_measurement else None
        self._rosout_sub = None
        self._controller_param_client = None
        self._slam_param_client = None
        self._nav2_runtime_queried = False
        self._slam_runtime_queried = False
        if self._arrival_measurement:
            self._rosout_sub = self.create_subscription(
                RosoutLog, "/rosout", self._rosout_callback, 100,
            )
            self._controller_param_client = self.create_client(
                GetParameters, "/controller_server/get_parameters",
            )
            self._slam_param_client = self.create_client(
                GetParameters, "/slam_toolbox/get_parameters",
            )
            self.get_logger().info("Arrival measurement enabled; run config %s" % json.dumps(self._run_config))
        if self.depart_cfg.enabled:
            self.depart_scan_sub = self.create_subscription(
                LaserScan, str(self.get_parameter("depart_scan_topic").value),
                self._depart_scan_callback, qos_profile_sensor_data,
            )
            self.get_logger().info(
                "Nose-to-wall departure enabled: front < %.2f m -> reverse <= %.2f m @ %.2f m/s"
                % (self.depart_cfg.trigger_front, self.depart_cfg.max_distance, self.depart_cfg.speed)
            )
        self.cmd_vel_nav_pub = (
            self.create_publisher(Twist, str(self.get_parameter("cmd_vel_nav_topic").value), 10)
            if (self.home_cfg.enabled and self.home_cfg.reverse_mode == "closed_loop")
            or self.depart_cfg.enabled else None
        )
        self.spin_client = ActionClient(
            self, Spin, str(self.get_parameter("spin_action_name").value),
        )
        self.backup_client = ActionClient(
            self, BackUp, str(self.get_parameter("backup_action_name").value),
        )
        self._home_seq = None
        self._home_started = None
        self._home_recoveries = 0
        self._home_last_error_code = 0
        self._home_settle_timer = None
        self.home_settle_still_sec = float(self.get_parameter("home_settle_still_sec").value)
        self.home_settle_timeout_sec = float(self.get_parameter("home_settle_timeout_sec").value)
        if self.home_cfg.enabled:
            self.get_logger().info(
                "HOME reverse approach enabled (%s): pre-pose %.2f m along yaw %.2f, reverse @ %.2f m/s"
                % (self.home_cfg.reverse_mode, self.home_cfg.pre_distance, self.home_cfg.exit_yaw,
                   self.home_cfg.reverse_speed if self.home_cfg.reverse_mode == "closed_loop"
                   else self.home_cfg.backup_speed)
            )
        self._navigation_command = None
        self._navigation_goal_handle = None
        self._cancel_requested = False
        self._cancel_in_flight = False
        self._navigation_state = "IDLE"
        self._navigation_feedback = {}
        self._last_path_signature = None
        self._next_navigation_poll = 0.0
        self._next_navigation_status = 0.0
        self._next_hardware_poll = 0.0
        self._pending_estop_release_at = None

        self._latest_map = None
        self._latest_map_raw_key = None
        self._latest_map_hash = None
        self._sent_map_hash = None
        self._queued_map_hash = None
        self._last_map_received = None
        self._scan = ScanDiagnostics(
            self.scan_stale_sec,
            float(self.get_parameter("scan_offline_sec").value),
        )
        self._last_pose = None
        self._latest_scan_msg = None
        self._last_scan_msg_monotonic = None
        self._next_scan_points_publish = 0.0
        self._scan_points_in_flight = False
        self._latest_hardware_status = None
        self._last_hardware_status = None
        self._latest_battery_voltage = None
        self._latest_battery_percent = None
        self._latest_odom = None
        self._last_odom = None
        self._last_telemetry_sent = (None, None)
        self._next_telemetry_publish = 0.0
        self._next_pose_publish = 0.0
        self._next_heartbeat = 0.0
        self._last_warning = 0.0

        self._outbox = queue.Queue(maxsize=32)
        self._hw_cmd_inbox = queue.Queue()
        self._nav_cmd_inbox = queue.Queue()
        self._want_hw_poll = False
        self._want_nav_poll = False
        self._poll_wakeup = threading.Event()
        self._stop_sender = threading.Event()
        self._sender = threading.Thread(
            target=self._send_loop,
            name="web-bridge-http",
            daemon=True,
        )
        self._sender.start()
        self._poller = threading.Thread(
            target=self._poll_loop,
            name="web-bridge-poller",
            daemon=True,
        )
        self._poller.start()
        # HTTP polling / heartbeats must continue even when Gazebo is paused.
        self._timer = self.create_timer(
            0.1, self._publish_updates, clock=Clock(clock_type=ClockType.STEADY_TIME),
        )

        self.managed_maps = None
        if self.get_parameter("managed_maps").value:
            from web_bridge.managed_maps import ManagedMaps
            self.managed_maps = ManagedMaps(self)

        self.real_maps = None
        if (self.telemetry_source == "HARDWARE" and not self.telemetry_only
                and self.managed_maps is None and bool(self.get_parameter("real_maps").value)):
            from web_bridge.real_maps import RealMapManager, default_maps_dir
            maps_dir = str(self.get_parameter("maps_dir").value).strip() or default_maps_dir()
            self.real_maps = RealMapManager(
                self, maps_dir, os.environ.get("MAP_NAME", "warehouse_arena"),
                os.environ.get("SLAM_MODE", "mapping"),
            )
            self.get_logger().info(
                "Real map manager: dir=%s active=%s mode=%s"
                % (maps_dir, self.real_maps.active_map_name, self.real_maps.slam_mode)
            )

    def _map_callback(self, message):
        origin = message.info.origin
        origin_yaw = quaternion_to_yaw(origin.orientation)
        frame_id = message.header.frame_id or self.map_frame
        width = int(message.info.width)
        height = int(message.info.height)
        resolution = float(message.info.resolution)
        ox = float(origin.position.x)
        oy = float(origin.position.y)
        stamp_sec = ros_time_to_seconds(message.header.stamp)

        raw_data = message.data
        raw_bytes = (
            raw_data.tobytes()
            if hasattr(raw_data, "tobytes")
            else bytes((int(v) & 0xFF) for v in raw_data)
        )
        raw_key = (
            width,
            height,
            resolution,
            ox,
            oy,
            origin_yaw,
            frame_id,
            hashlib.sha1(raw_bytes).digest(),
        )
        if (
            self._latest_map is not None
            and getattr(self, "_latest_map_raw_key", None) == raw_key
        ):
            self._latest_map["timestamp"] = stamp_sec
            self._last_map_received = time.monotonic()
            return

        data = (
            raw_data.tolist()
            if hasattr(raw_data, "tolist")
            else [int(value) for value in raw_data]
        )
        digest = hashlib.sha1(
            json.dumps(
                {
                    "width": width,
                    "height": height,
                    "resolution": resolution,
                    "origin": [
                        ox,
                        oy,
                        origin_yaw,
                    ],
                    "frame_id": frame_id,
                    "data": data,
                },
                separators=(",", ":"),
            ).encode("utf-8")
        ).hexdigest()

        self._latest_map = {
            "width": width,
            "height": height,
            "resolution": resolution,
            "origin": {
                "x": ox,
                "y": oy,
                "yaw": origin_yaw,
            },
            "frame_id": frame_id,
            "timestamp": stamp_sec,
            "map_hash": digest,
            "data": data,
        }
        self._latest_map_raw_key = raw_key
        self._latest_map_hash = digest
        self._last_map_received = time.monotonic()

    def _scan_callback(self, message):
        now = time.monotonic()
        self._scan.receive(message, now)
        self._latest_scan_msg = message
        self._last_scan_msg_monotonic = now

    def _hardware_status_callback(self, message):
        parsed = parse_hardware_status(message)
        if parsed is not None:
            if self._latest_battery_voltage is not None:
                parsed["battery_voltage"] = self._latest_battery_voltage
                parsed["battery_percent"] = self._latest_battery_percent
            self._latest_hardware_status = parsed
            self._last_hardware_status = time.monotonic()

            # Interlock: if hardware ESTOP or a firmware fault becomes active,
            # immediately cancel any in-flight Nav2 goal so recovery/spin cannot
            # resume later when ESTOP is released.
            if parsed.get("emergency_stop") and self._navigation_command is not None and not self._cancel_requested:
                self._cancel_requested = True
                self._cancel_navigation_goal()
                self.get_logger().warning(
                    "Hardware ESTOP/fault active — auto-cancelling active Nav2 goal"
                )

    def _motor_telemetry_callback(self, message):
        try:
            data = json.loads(message.data)
            vin = float(data.get("vin"))
        except (TypeError, ValueError, json.JSONDecodeError):
            return
        if not math.isfinite(vin) or vin <= 0.0:
            return
        # 3S Li-ion pack: 9.6V (0%) -> 12.6V (100%)
        pct = max(0.0, min(100.0, ((vin - 9.6) / 3.0) * 100.0))
        self._latest_battery_voltage = round(vin, 2)
        self._latest_battery_percent = round(pct, 1)
        if self._latest_hardware_status is not None:
            self._latest_hardware_status["battery_voltage"] = self._latest_battery_voltage
            self._latest_hardware_status["battery_percent"] = self._latest_battery_percent

    def _odom_callback(self, message):
        if (self.telemetry_source == "HARDWARE"
                and (not (self._latest_hardware_status or {}).get("encoder_online")
                     or self._last_hardware_status is None
                     or time.monotonic() - self._last_hardware_status > 2.0)):
            return
        parsed = parse_odometry(message, "odom", self.robot_base_frame)
        if parsed is not None:
            self._latest_odom = parsed
            self._last_odom = time.monotonic()

    def _path_callback(self, message):
        if self._navigation_command is None:
            return

        poses = [
            {
                "x": float(pose.pose.position.x),
                "y": float(pose.pose.position.y),
            }
            for pose in message.poses
        ]
        payload = {
            "command_id": self._navigation_command["id"],
            "frame_id": message.header.frame_id or self.map_frame,
            "poses": poses,
        }
        signature = json.dumps(payload, separators=(",", ":"))
        if signature == self._last_path_signature:
            return

        self._last_path_signature = signature
        self._enqueue("/api/ros/navigation/path", payload)

    def _lookup_transform_pose(self, target_frame, source_frame, stamp=None):
        query_time = Time()
        if stamp is not None:
            try:
                query_time = Time.from_msg(stamp)
            except Exception:
                query_time = Time()
        try:
            transform = self.tf_buffer.lookup_transform(
                target_frame,
                source_frame,
                query_time,
            )
        except TransformException:
            if stamp is None:
                return None
            try:
                transform = self.tf_buffer.lookup_transform(
                    target_frame,
                    source_frame,
                    Time(),
                )
            except TransformException:
                return None
        translation = transform.transform.translation
        return (
            float(translation.x),
            float(translation.y),
            quaternion_to_yaw(transform.transform.rotation),
        )

    def _lookup_transform_stamped(self, target_frame, source_frame):
        """Latest target->source as ((x, y, yaw), header stamp in s), or (None, None)."""
        try:
            transform = self.tf_buffer.lookup_transform(target_frame, source_frame, Time())
        except TransformException:
            return None, None
        translation = transform.transform.translation
        pose = (
            float(translation.x),
            float(translation.y),
            quaternion_to_yaw(transform.transform.rotation),
        )
        return pose, ros_time_to_seconds(transform.header.stamp)

    def _lookup_frame_pose(self, source_frame, stamp=None):
        return self._lookup_transform_pose(self.map_frame, source_frame, stamp=stamp)

    def _lookup_pose(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.robot_base_frame,
                Time(),
            )
        except TransformException:
            return None

        translation = transform.transform.translation
        return {
            "robot_id": self.robot_id,
            "frame_id": self.map_frame,
            "timestamp": transform_timestamp(transform, time.time()),
            "x": float(translation.x),
            "y": float(translation.y),
            "yaw": quaternion_to_yaw(transform.transform.rotation),
        }

    def _imu_callback(self, _msg):
        self._last_imu_monotonic = time.monotonic()

    def _publish_updates(self):
        now = time.monotonic()

        if now >= self._next_telemetry_publish:
            self._next_telemetry_publish = now + 0.2
            marker = (self._last_hardware_status, self._last_odom)
            if marker != self._last_telemetry_sent and any(value is not None for value in marker):
                self._last_telemetry_sent = marker
                self._enqueue("/api/ros/hardware-telemetry", {
                    "robot_id": self.robot_id, "source": self.telemetry_source,
                    "diagnostics": self._latest_hardware_status,
                    "odometry": self._latest_odom,
                    "status_age_ms": ((now - self._last_hardware_status) * 1000
                                      if self._last_hardware_status is not None else None),
                    "odom_age_ms": ((now - self._last_odom) * 1000
                                    if self._last_odom is not None else None),
                })
        if self.telemetry_only:
            return

        if getattr(self, "_arrival_measurement", False):
            self._map_odom_history.add(now, self._lookup_frame_pose("odom"))
            self._query_runtime_params_if_ready()

        if (
            self._latest_map is not None
            and self._latest_map_hash != self._sent_map_hash
            and self._latest_map_hash != self._queued_map_hash
        ):
            self._queued_map_hash = self._latest_map_hash
            self._enqueue(
                "/api/ros/map",
                self._latest_map,
                self._map_result,
            )

        if now >= self._next_pose_publish:
            self._next_pose_publish = now + self.pose_period
            pose = self._lookup_pose()
            self._last_pose = pose
            if pose is not None:
                self._enqueue("/api/ros/pose", pose)

        if (
            now >= self._next_scan_points_publish
            and not self._scan_points_in_flight
            and self._latest_scan_msg is not None
            and self._last_scan_msg_monotonic is not None
            and now - self._last_scan_msg_monotonic <= 0.3
        ):
            self._next_scan_points_publish = now + 0.33
            scan_msg = self._latest_scan_msg
            scan_header = getattr(scan_msg, "header", None)
            scan_frame = getattr(scan_header, "frame_id", "") or self.robot_base_frame
            scan_stamp = getattr(scan_header, "stamp", None)
            tf_pose = self._lookup_frame_pose(scan_frame, stamp=scan_stamp)
            if tf_pose is None and self._last_pose is not None:
                tf_pose = (self._last_pose["x"], self._last_pose["y"], self._last_pose["yaw"])
            if tf_pose is not None:
                pts = project_scan_to_map(
                    scan_msg.ranges,
                    scan_msg.angle_min,
                    scan_msg.angle_increment,
                    scan_msg.range_min,
                    scan_msg.range_max,
                    tf_pose[0],
                    tf_pose[1],
                    tf_pose[2],
                )
                self._scan_points_in_flight = True
                self._enqueue(
                    "/api/ros/scan-points",
                    {
                        "frame_id": self.map_frame,
                        "timestamp": time.time(),
                        "points": pts,
                    },
                    self._scan_points_result,
                )

        if now >= self._next_heartbeat:
            self._next_heartbeat = now + self.heartbeat_period
            map_received = self._last_map_received is not None
            map_fresh = map_received and (
                now - self._last_map_received <= self.map_stale_sec
            )
            self._enqueue(
                "/api/ros/state",
                {
                    "bridge_online": True,
                    "nav2_online": self.nav_client.server_is_ready(),
                    "slam_online": map_fresh,
                    "map_status": "RECEIVED" if map_received else "WAITING",
                    **self._scan.snapshot(now),
                    "localization_available": self._last_pose is not None,
                    "tf_available": self._last_pose is not None,
                    **(imu_health(self._last_imu_monotonic, now, self._imu_required)
                       if getattr(self, "_imu_monitor", False) else {}),
                    "timestamp": time.time(),
                    **(self.real_maps.snapshot()
                       if getattr(self, "real_maps", None) is not None else {}),
                },
            )

        if (
            self._pending_estop_release_at is not None
            and now >= self._pending_estop_release_at
        ):
            self._pending_estop_release_at = None
            self.get_logger().warning(
                "Web UI: timed out waiting for FAULT_ACK confirmation; keeping ESTOP latched"
            )

        while True:
            try:
                hw_cmd = self._hw_cmd_inbox.get_nowait()
            except queue.Empty:
                break
            self._handle_hardware_command(hw_cmd)

        while True:
            try:
                nav_cmd = self._nav_cmd_inbox.get_nowait()
            except queue.Empty:
                break
            self._handle_navigation_command(nav_cmd)

        if self.telemetry_source == "HARDWARE" and now >= self._next_hardware_poll:
            self._next_hardware_poll = now + 0.25
            if (
                self.estop_pub is not None
                and self.fault_ack_pub is not None
                and self._hw_cmd_inbox.empty()
            ):
                self._want_hw_poll = True
                self._poll_wakeup.set()

        if now >= self._next_navigation_poll:
            self._next_navigation_poll = (
                now + self.navigation_poll_period
            )
            if self.nav_client.server_is_ready() and self._nav_cmd_inbox.empty():
                self._want_nav_poll = True
                self._poll_wakeup.set()

        if (
            self._navigation_command is not None
            and now >= self._next_navigation_status
        ):
            self._next_navigation_status = now + 0.2
            self._queue_navigation_status()

    def _poll_hardware_command(self):
        if self.estop_pub is None or self.fault_ack_pub is None:
            return
        command = self._get_json("/api/ros/hardware/command")
        if command:
            self._handle_hardware_command(command)

    def _handle_hardware_command(self, command):
        if self.estop_pub is None or self.fault_ack_pub is None:
            return
        action = command.get("action")
        fault_code = (command.get("fault_code") or "").strip()
        if action == "ENGAGE_ESTOP":
            self._pending_estop_release_at = None
            if self._navigation_command is not None and not self._cancel_requested:
                self._cancel_requested = True
                self._cancel_navigation_goal()
            self.estop_pub.publish(Bool(data=True))
            self.get_logger().info("Web UI: published /hardware/emergency_stop = true")
        elif action == "RELEASE_ESTOP":
            self._pending_estop_release_at = None
            if self._navigation_command is not None:
                self.get_logger().warning(
                    "Web UI: RELEASE_ESTOP blocked while Nav2 goal is still active"
                )
                return
            self.estop_pub.publish(Bool(data=False))
            self.get_logger().info("Web UI: published /hardware/emergency_stop = false")
        elif action == "CLEAR_FAULT_AND_ARM":
            self._pending_estop_release_at = None
            if self._navigation_command is not None and not self._cancel_requested:
                self._cancel_requested = True
                self._cancel_navigation_goal()
            code = fault_code
            if not code:
                reason = (self._latest_hardware_status or {}).get("fault_reason") or ""
                for candidate in ("LEFT_WHEEL_STALL", "RIGHT_WHEEL_STALL", "LEFT_OVERSPEED", "RIGHT_OVERSPEED", "CMD_TIMEOUT_500MS", "PROFILE_NOT_STARTED"):
                    if candidate in reason:
                        code = candidate
                        break
            if not code:
                self.get_logger().warning(
                    "Web UI: CLEAR_FAULT_AND_ARM ignored — no single recoverable fault identified"
                )
                return
            self.fault_ack_pub.publish(String(data=code))
            self.get_logger().info(
                f"Web UI: sent FAULT_ACK for {code} (ESTOP stays latched; release separately)"
            )

    def _poll_navigation_command(self):
        if not self.nav_client.server_is_ready():
            return

        command = self._get_json("/api/ros/navigation/command")
        if not command:
            return
        self._handle_navigation_command(command)

    def _handle_navigation_command(self, command):
        if command["command"] == "NAVIGATE_TO_POSE":
            if not self.nav_client.server_is_ready():
                self._post_navigation_terminal(
                    command["id"], "REJECTED", 0, "Nav2 action server unavailable"
                )
                return
            if self._navigation_command is not None:
                return
            real_maps = getattr(self, "real_maps", None)
            if real_maps is not None and real_maps.busy:
                self._post_navigation_terminal(
                    command["id"], "REJECTED", 0, "Map operation %s in progress" % real_maps.busy
                )
                return
            if self.telemetry_source == "HARDWARE":
                hw = self._latest_hardware_status
                hw_stale = (
                    self._last_hardware_status is None
                    or time.monotonic() - self._last_hardware_status > 2.0
                )
                if hw is None or hw_stale:
                    self._post_navigation_terminal(
                        command["id"], "REJECTED", 0, "Hardware status unavailable or stale"
                    )
                    return
                if hw.get("emergency_stop") is not False:
                    self._post_navigation_terminal(
                        command["id"], "REJECTED", 0, "Hardware ESTOP is active"
                    )
                    return
            elif (self._latest_hardware_status or {}).get("emergency_stop"):
                self._post_navigation_terminal(
                    command["id"], "REJECTED", 0, "Hardware ESTOP is active"
                )
                return
            self._navigation_command = command
            self._navigation_state = "SENDING"
            self._navigation_feedback = {}
            self._cancel_requested = False
            self._cancel_in_flight = False
            self._last_path_signature = None
            tracker = getattr(self, "_recovery_tracker", None)
            if tracker is not None:
                tracker.reset()
            if getattr(self, "managed_maps", None):
                self.managed_maps.dispatch(command)
            else:
                self._send_navigation_goal(command)
            return

        if command["command"] == "CANCEL":
            if (
                self._navigation_command is None
                or command["navigation_command_id"] != self._navigation_command["id"]
            ):
                return
            # The send_goal response may still be pending. Cancel after acceptance.
            self._cancel_requested = True
            self._cancel_navigation_goal()

    def _cancel_navigation_goal(self):
        if self._navigation_goal_handle is None or self._cancel_in_flight:
            return
        command_id = self._navigation_command["id"]
        self._cancel_in_flight = True
        try:
            cancel_future = self._navigation_goal_handle.cancel_goal_async()
            cancel_future.add_done_callback(
                lambda future: self._cancel_response_callback(
                    future, command_id,
                )
            )
        except Exception as error:
            self._cancel_in_flight = False
            self._cancel_requested = False
            self._navigation_feedback["error_message"] = str(error)
            self._queue_navigation_status(force=True)

    def _send_navigation_goal(self, command):
        managed = getattr(self, "managed_maps", None)
        if managed and (not managed.reported.get("ready") or time.monotonic()-managed.report_time > 4):
            self._post_navigation_terminal(command["id"], "REJECTED", 0, "Map/localization not verified")
            return
        if self._maybe_depart(command):
            return
        self._dispatch_navigation_goal(command)

    def _depart_scan_callback(self, message):
        self._depart_scan = message
        self._depart_scan_time = time.monotonic()

    def _depart_clearances(self):
        if self._depart_scan is None or time.monotonic() - (self._depart_scan_time or 0.0) > 0.6:
            return None, None
        return scan_clearances(self._depart_scan, self.depart_cfg)

    def _maybe_depart(self, command):
        """Back straight out first when the nose is boxed in (see departure.py)."""
        cfg = getattr(self, "depart_cfg", None)
        if cfg is None or not cfg.enabled:
            return False
        front, back = self._depart_clearances()
        if not needs_departure(cfg, front, back):
            return False
        self.get_logger().info(
            "Departure: nose boxed in (front %.3f m, back %s) -> straight reverse"
            % (front, "-" if back is None else "%.2f m" % back)
        )
        self._home_settle(lambda: self._start_departure(command))
        return True

    def _start_departure(self, command):
        self._cancel_departure()
        if self._navigation_command is not command:
            return
        cfg = self.depart_cfg
        started = time.monotonic()
        start_pose = self._current_pose_tuple()
        state = {"moved": False, "slow_since": None}

        def finish(reason):
            self._cancel_departure()
            self._publish_home_twist(0.0, 0.0)
            if self._navigation_command is not command:
                return
            if self._cancel_requested:
                self._post_navigation_terminal(command["id"], "CANCELLED", 0, "Cancelled during departure")
                return
            self.get_logger().info(f"Departure done: {reason}")
            # Wheels still again before Nav2 may rotate/drive forward (REVERSAL latch).
            self._home_settle(lambda: self._dispatch_navigation_goal(command)
                              if self._navigation_command is command and not self._cancel_requested
                              else self._post_navigation_terminal(command["id"], "CANCELLED", 0,
                                                                  "Cancelled during departure"))

        def tick():
            if self._navigation_command is not command:
                self._cancel_departure()
                self._publish_home_twist(0.0, 0.0)
                return
            now = time.monotonic()
            if self._cancel_requested:
                return finish("cancelled")
            if (self._latest_hardware_status or {}).get("emergency_stop"):
                self._cancel_requested = True
                return finish("hardware ESTOP/fault")
            if now - started > cfg.time_allowance:
                return finish("time allowance")
            pose = self._current_pose_tuple()
            front, back = self._depart_clearances()
            if pose is None or start_pose is None or front is None:
                return finish("no pose/scan")
            travelled = math.hypot(pose[0] - start_pose[0], pose[1] - start_pose[1])
            v, done, reason = departure_command(cfg, travelled, front, back)
            if done:
                return finish(f"{reason} (front {front:.3f} m, {travelled * 100:.1f} cm)")
            odom = self._latest_odom or {}
            fresh = self._last_odom is not None and now - self._last_odom < 0.5
            if fresh and abs(float(odom.get("linear_mps") or 0.0)) > 0.05:
                state["moved"] = True
                state["slow_since"] = None
            elif state["moved"] or now - started > 2.5:
                state["slow_since"] = state["slow_since"] or now
                if now - state["slow_since"] > 1.5:
                    return finish("robot not moving (collision_monitor stop?)")
            self._publish_home_twist(v, 0.0)

        self._depart_timer = self.create_timer(
            0.05, tick, clock=Clock(clock_type=ClockType.STEADY_TIME),
        )

    def _cancel_departure(self):
        timer = getattr(self, "_depart_timer", None)
        if timer is not None:
            timer.cancel()
            self.destroy_timer(timer)
            self._depart_timer = None

    def _dispatch_navigation_goal(self, command):
        self._home_seq = None
        if is_home_goal(getattr(self, "home_cfg", HomeApproachConfig()), command["x"], command["y"]):
            # Same backend API/command: web_bridge alone expands HOME into pre-pose -> Spin -> BackUp.
            self._home_seq = HomeApproachSequence(self.home_cfg)
            self._home_started = time.monotonic()
            self._home_recoveries = 0
            self._home_last_error_code = 0
            self._run_home_step(self._home_seq.start(self._current_pose_tuple()))
            return
        self._send_nav_pose(float(command["x"]), float(command["y"]), float(command["yaw"]))

    def _send_nav_pose(self, x, y, yaw):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
        goal.pose.pose.orientation.w = math.cos(float(yaw) / 2.0)

        send_future = self.nav_client.send_goal_async(
            goal,
            feedback_callback=self._feedback_callback,
        )
        send_future.add_done_callback(self._goal_response_callback)

    def _current_pose_tuple(self):
        pose = self._lookup_pose()
        if pose is None:
            return None
        return (pose["x"], pose["y"], pose["yaw"])

    def _home_elapsed(self):
        return None if self._home_started is None else time.monotonic() - self._home_started

    def _run_home_step(self, step):
        command = self._navigation_command
        if command is None or self._home_seq is None:
            return
        if self._cancel_requested:
            self._post_navigation_terminal(command["id"], "CANCELLED", 0, "Cancelled during HOME approach")
            return
        self._navigation_goal_handle = None
        logger = self.get_logger()
        if step.kind == "succeeded":
            pose = self._current_pose_tuple()
            if pose is not None:
                self._navigation_feedback["current_pose"] = {"x": pose[0], "y": pose[1], "yaw": pose[2]}
                logger.info(
                    "HOME reverse approach done: residual %.1f cm"
                    % (100.0 * math.hypot(pose[0] - self.home_cfg.home_x, pose[1] - self.home_cfg.home_y))
                )
            self._navigation_feedback["distance_remaining"] = 0.0
            if getattr(self, "_arrival_measurement", False):
                command_id = command["id"]
                self._measure_arrival(lambda arrival: self._post_navigation_terminal(
                    command_id, "SUCCEEDED", 0, "", arrival=arrival,
                ))
                return
            self._post_navigation_terminal(command["id"], "SUCCEEDED", 0, "")
            return
        if step.kind == "failed":
            self._post_navigation_terminal(command["id"], "FAILED", self._home_last_error_code, step.message)
            return
        if step.kind == "navigate":
            if step.message:
                logger.warning(f"HOME approach fallback to direct NavigateToPose: {step.message}")
            self._send_nav_pose(step.x, step.y, step.yaw)
            return
        if step.kind == "reverse":
            self._start_home_reverse(step.value)
            return
        if step.kind == "spin":
            client = self.spin_client
            goal = Spin.Goal()
            goal.target_yaw = float(step.value)
            goal.time_allowance = Duration(sec=int(self.home_cfg.spin_time_allowance))
        else:
            client = self.backup_client
            goal = BackUp.Goal()
            # nav2 BackUp drives -|target.x| at -|speed|; collision checks stay enabled.
            goal.target = Point(x=float(step.value), y=0.0, z=0.0)
            goal.speed = float(self.home_cfg.backup_speed)
            goal.time_allowance = Duration(sec=int(self.home_cfg.backup_time_allowance))
        if not client.server_is_ready():
            self._advance_home(False, f"{step.kind} action server unavailable")
            return
        logger.info(f"HOME approach: {step.kind} {step.value:+.3f}")
        send_future = client.send_goal_async(goal, feedback_callback=self._home_behavior_feedback)
        send_future.add_done_callback(self._goal_response_callback)

    def _home_settle(self, continuation):
        """Run continuation once odom has been still for home_settle_still_sec (or timeout)."""
        self._cancel_home_settle()
        started = time.monotonic()
        state = {"still_since": None}

        def tick():
            if self._navigation_command is None:
                self._cancel_home_settle()
                return
            now = time.monotonic()
            odom = self._latest_odom or {}
            fresh = self._last_odom is not None and now - self._last_odom < 0.5
            still = (
                fresh
                and abs(float(odom.get("linear_mps") or 0.0)) < 0.01
                and abs(float(odom.get("angular_radps") or 0.0)) < 0.05
            )
            if still:
                state["still_since"] = state["still_since"] or now
            else:
                state["still_since"] = None
            settled = still and now - state["still_since"] >= self.home_settle_still_sec
            if settled or self._cancel_requested or now - started >= self.home_settle_timeout_sec:
                if not settled and not self._cancel_requested:
                    self.get_logger().warning("HOME approach: robot not still after settle timeout")
                self._cancel_home_settle()
                continuation()

        self._home_settle_timer = self.create_timer(
            0.1, tick, clock=Clock(clock_type=ClockType.STEADY_TIME),
        )

    def _start_home_reverse(self, along):
        """Closed-loop reverse onto HOME (20 Hz) through /cmd_vel_nav.

        Starts only after _home_settle (wheels still), so the ESP32 never sees a sign change
        on a moving wheel. reverse_command keeps v constant (-speed) and |w| <= max_w, so
        both wheels stay inside [0.125, 0.24] m/s with the same sign the whole time.
        """
        self._cancel_home_reverse()
        cfg = self.home_cfg
        started = time.monotonic()
        allowance = min(cfg.backup_time_allowance, 3.0 + 2.0 * along / cfg.reverse_speed)
        state = {"moved": False, "slow_since": None}
        self.get_logger().info(f"HOME approach: reverse {along:+.3f} (closed loop)")

        def finish(ok, message=""):
            self._cancel_home_reverse()
            self._publish_home_twist(0.0, 0.0)
            if self._navigation_command is None or self._home_seq is None:
                return
            if not ok:
                self.get_logger().warning(f"HOME approach: reverse stopped: {message}")
            self._home_settle(lambda: self._advance_home(ok, message))

        def tick():
            if self._navigation_command is None or self._home_seq is None:
                self._cancel_home_reverse()
                self._publish_home_twist(0.0, 0.0)
                return
            now = time.monotonic()
            if self._cancel_requested:
                return finish(False, "cancelled")
            if (self._latest_hardware_status or {}).get("emergency_stop"):
                # Same interlock as the status callback: end the command, no retry/fallback.
                self._cancel_requested = True
                return finish(False, "hardware ESTOP/fault")
            if now - started > allowance:
                return finish(False, f"time allowance {allowance:.1f} s exceeded")
            pose = self._current_pose_tuple()
            if pose is None:
                return finish(False, "no map pose")
            v, w, done = reverse_command(cfg, pose)
            if done:
                return finish(True)
            # collision_monitor (or a stall) holding the robot: odom stays ~0 after it moved,
            # or never starts once the ~1 s actuation latency is long past.
            odom = self._latest_odom or {}
            speed = abs(float(odom.get("linear_mps") or 0.0))
            fresh = self._last_odom is not None and now - self._last_odom < 0.5
            if fresh and speed > 0.05:
                state["moved"] = True
                state["slow_since"] = None
            elif state["moved"] or now - started > 2.5:
                state["slow_since"] = state["slow_since"] or now
                if now - state["slow_since"] > self.home_reverse_stall_sec:
                    return finish(False, "robot not moving (collision_monitor stop?)")
            self._publish_home_twist(v, w)

        self._home_reverse_timer = self.create_timer(
            0.05, tick, clock=Clock(clock_type=ClockType.STEADY_TIME),
        )

    def _publish_home_twist(self, v, w):
        if self.cmd_vel_nav_pub is None:
            return
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.cmd_vel_nav_pub.publish(msg)

    def _cancel_home_reverse(self):
        timer = getattr(self, "_home_reverse_timer", None)
        if timer is not None:
            timer.cancel()
            self.destroy_timer(timer)
            self._home_reverse_timer = None

    def _cancel_home_settle(self):
        timer = getattr(self, "_home_settle_timer", None)
        if timer is not None:
            timer.cancel()
            self.destroy_timer(timer)
            self._home_settle_timer = None

    def _advance_home(self, succeeded, message="", error_code=0):
        if self._home_seq is None or self._navigation_command is None:
            return
        self._home_last_error_code = int(error_code)
        self._run_home_step(self._home_seq.on_result(succeeded, self._current_pose_tuple(), message))

    def _home_behavior_feedback(self, _feedback_message):
        feedback = dict(self._navigation_feedback)
        pose = self._current_pose_tuple()
        if pose is not None:
            feedback["current_pose"] = {"x": pose[0], "y": pose[1], "yaw": pose[2]}
            feedback["distance_remaining"] = math.hypot(
                pose[0] - self.home_cfg.home_x, pose[1] - self.home_cfg.home_y,
            )
        feedback["navigation_time"] = self._home_elapsed()
        self._navigation_feedback = feedback

    def _goal_response_callback(self, future):
        command = self._navigation_command
        if command is None:
            return
        command_id = command["id"]
        try:
            goal_handle = future.result()
        except Exception as error:
            if getattr(self, "_home_seq", None) is not None:
                self._advance_home(False, str(error))
                return
            self._post_navigation_terminal(
                command_id,
                "FAILED",
                0,
                str(error),
            )
            return

        if not goal_handle.accepted:
            if getattr(self, "_home_seq", None) is not None:
                self._advance_home(False, "Nav2 rejected a HOME approach step")
                return
            self._post_navigation_terminal(
                command_id,
                "REJECTED",
                0,
                "Nav2 rejected the goal",
            )
            return

        self._navigation_goal_handle = goal_handle
        self._navigation_state = "NAVIGATING"
        self._queue_navigation_status(force=True)
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda result: self._result_callback(result, command_id)
        )
        if self._cancel_requested:
            self._cancel_navigation_goal()

    def _feedback_callback(self, feedback_message):
        feedback = feedback_message.feedback
        current = feedback.current_pose.pose
        recoveries = max(0, int(feedback.number_of_recoveries))
        navigation_time = (
            float(feedback.navigation_time.sec)
            + float(feedback.navigation_time.nanosec) * 1e-9
        )
        distance_remaining = self._finite_or_none(feedback.distance_remaining)
        home_seq = getattr(self, "_home_seq", None)
        if home_seq is not None:
            # One HOME command = several Nav2 actions: report cumulative time/recoveries.
            recoveries += self._home_recoveries
            navigation_time = self._home_elapsed()
            if distance_remaining is not None and home_seq.phase == HomeApproachSequence.NAV_PRE:
                distance_remaining += self.home_cfg.pre_distance
        self._navigation_feedback = {
            "error_message": self._navigation_feedback.get("error_message", ""),
            "distance_remaining": distance_remaining,
            "current_pose": {
                "x": float(current.position.x),
                "y": float(current.position.y),
                "yaw": quaternion_to_yaw(current.orientation),
            },
            "navigation_time": navigation_time,
            "number_of_recoveries": recoveries,
        }

    def _cancel_response_callback(self, future, command_id):
        if (
            self._navigation_command is None
            or self._navigation_command["id"] != command_id
        ):
            return
        self._cancel_in_flight = False
        try:
            response = future.result()
            if response.goals_canceling:
                # Only the action result may declare the goal CANCELLED.
                return
            message = "Nav2 did not accept cancel; goal is still tracked"
        except Exception as error:
            message = str(error)
        self._cancel_requested = False
        self._navigation_feedback["error_message"] = message
        self._queue_navigation_status(force=True)

    def _result_callback(self, future, command_id):
        command = self._navigation_command
        if command is None or command["id"] != command_id:
            return
        try:
            result_wrapper = future.result()
            result = result_wrapper.result
            if result_wrapper.status == GoalStatus.STATUS_CANCELED:
                state = "CANCELLED"
            elif (
                result_wrapper.status == GoalStatus.STATUS_SUCCEEDED
                and int(getattr(result, "error_code", 0)) == 0
            ):
                state = "SUCCEEDED"
            else:
                state = "FAILED"
            error_code = int(getattr(result, "error_code", 0))
            error_msg = str(getattr(result, "error_msg", ""))
            home_seq = getattr(self, "_home_seq", None)
            if home_seq is not None and state != "CANCELLED":
                if home_seq.phase in (HomeApproachSequence.NAV_PRE, HomeApproachSequence.FALLBACK):
                    # Bank this NavigateToPose's recoveries before the next step starts.
                    self._home_recoveries = int(
                        self._navigation_feedback.get("number_of_recoveries") or 0
                    )
                succeeded = state == "SUCCEEDED"
                # Measure only once the robot stands still (coasting Spin -> pivoting BackUp).
                self._home_settle(
                    lambda: self._advance_home(succeeded, error_msg, error_code)
                )
                return
            if state == "SUCCEEDED":
                self._navigation_feedback["distance_remaining"] = 0.0
            if getattr(self, "_arrival_measurement", False):
                if state == "SUCCEEDED":
                    # Terminal status waits (timer, never blocking) for the settled snapshot.
                    self._measure_arrival(lambda arrival: self._post_navigation_terminal(
                        command_id, state, error_code, error_msg, arrival=arrival,
                    ))
                    return
                self._post_navigation_terminal(
                    command_id, state, error_code, error_msg,
                    arrival=build_arrival(
                        self._arrival_snapshot(),
                        run_config=self._current_run_config(),
                        recovery_reasons=(
                            self._recovery_tracker.summary()
                            if getattr(self, "_recovery_tracker", None) is not None
                            else None
                        ),
                    ),
                )
                return
            self._post_navigation_terminal(
                command_id,
                state,
                error_code,
                error_msg,
            )
        except Exception as error:
            self._post_navigation_terminal(
                command_id,
                "FAILED",
                0,
                str(error),
            )

    def _queue_navigation_status(self, force=False):
        if self._navigation_command is None:
            return

        if not force and self._navigation_state == "IDLE":
            return

        payload = {
            "command_id": self._navigation_command["id"],
            "state": self._navigation_state,
            "distance_remaining": self._navigation_feedback.get(
                "distance_remaining"
            ),
            "current_pose": self._navigation_feedback.get("current_pose"),
            "navigation_time": self._navigation_feedback.get(
                "navigation_time"
            ),
            "number_of_recoveries": self._navigation_feedback.get(
                "number_of_recoveries",
                0,
            ),
            "error_code": 0,
            "error_message": self._navigation_feedback.get("error_message", ""),
            "cancel_requested": self._cancel_requested,
        }
        self._enqueue(
            "/api/ros/navigation/command/"
            f"{self._navigation_command['id']}/status",
            payload,
        )

    def _rosout_callback(self, message):
        if self._navigation_command is None:
            return
        tracker = getattr(self, "_recovery_tracker", None)
        if tracker is not None:
            tracker.record(
                getattr(message, "name", ""),
                getattr(message, "level", 0),
                getattr(message, "msg", ""),
            )

    @staticmethod
    def _extract_param_value(param_val):
        ptype = getattr(param_val, "type", 0)
        if ptype == 1:
            return bool(param_val.bool_value)
        if ptype == 2:
            return int(param_val.integer_value)
        if ptype == 3:
            return float(param_val.double_value)
        if ptype == 4:
            return str(param_val.string_value)
        return None

    def _query_runtime_params_if_ready(self):
        if self._run_config is None:
            return
        ctrl_client = getattr(self, "_controller_param_client", None)
        if ctrl_client is not None and not getattr(self, "_nav2_runtime_queried", False):
            if ctrl_client.service_is_ready():
                self._nav2_runtime_queried = True
                req = GetParameters.Request()
                names = [
                    "general_goal_checker.xy_goal_tolerance",
                    "general_goal_checker.yaw_goal_tolerance",
                    "general_goal_checker.stateful",
                    "general_goal_checker.plugin",
                    "FollowPath.plugin",
                    "FollowPath.min_approach_linear_velocity",
                    "FollowPath.desired_linear_vel",
                ]
                req.names = names
                fut = ctrl_client.call_async(req)
                fut.add_done_callback(lambda f: self._on_nav2_params_response(f, names))
        slam_client = getattr(self, "_slam_param_client", None)
        if slam_client is not None and not getattr(self, "_slam_runtime_queried", False):
            if slam_client.service_is_ready():
                self._slam_runtime_queried = True
                req = GetParameters.Request()
                names = [
                    "mode",
                    "minimum_travel_distance",
                    "minimum_travel_heading",
                    "do_loop_closing",
                ]
                req.names = names
                fut = slam_client.call_async(req)
                fut.add_done_callback(lambda f: self._on_slam_params_response(f, names))

    def _on_nav2_params_response(self, future, names):
        try:
            resp = future.result()
        except Exception:
            return
        if resp is None or not getattr(resp, "values", None) or self._run_config is None:
            return
        parsed = {n: self._extract_param_value(v) for n, v in zip(names, resp.values)}
        if not any(v is not None for v in parsed.values()):
            return
        nav2 = dict(self._run_config.get("nav2_params") or {})
        mapping = {
            "general_goal_checker.xy_goal_tolerance": "xy_goal_tolerance",
            "general_goal_checker.yaw_goal_tolerance": "yaw_goal_tolerance",
            "general_goal_checker.stateful": "goal_checker_stateful",
            "general_goal_checker.plugin": "goal_checker_plugin",
            "FollowPath.plugin": "controller_plugin",
            "FollowPath.min_approach_linear_velocity": "min_approach_linear_velocity",
            "FollowPath.desired_linear_vel": "desired_linear_vel",
        }
        for src_key, dst_key in mapping.items():
            if parsed.get(src_key) is not None:
                nav2[dst_key] = parsed[src_key]
        nav2["source"] = "ros_runtime"
        self._run_config["nav2_params"] = nav2
        if nav2.get("yaw_goal_tolerance") is not None:
            self._run_config["yaw_goal_tolerance"] = nav2["yaw_goal_tolerance"]
            self._run_config["yaw_controlled"] = is_yaw_controlled(nav2["yaw_goal_tolerance"])

    def _on_slam_params_response(self, future, names):
        try:
            resp = future.result()
        except Exception:
            return
        if resp is None or not getattr(resp, "values", None) or self._run_config is None:
            return
        parsed = {n: self._extract_param_value(v) for n, v in zip(names, resp.values)}
        if not any(v is not None for v in parsed.values()):
            return
        slam = dict(self._run_config.get("slam_params") or {})
        for key in names:
            if parsed.get(key) is not None:
                slam[key] = parsed[key]
        slam["source"] = "ros_runtime"
        self._run_config["slam_params"] = slam

    def _collect_runtime_topics(self):
        try:
            slip_pubs = int(self.count_publishers("/odom_slip_aware"))
            slip_subs = int(self.count_subscribers("/odom_slip_aware"))
            reloc_pubs = int(self.count_publishers("/localization/health"))
        except Exception:
            return None
        topics = {
            "odom_slip_aware_publishers": slip_pubs,
            "odom_slip_aware_subscribers": slip_subs,
            "odom_slip_aware_active": slip_pubs > 0 and slip_subs > 0,
            "localization_health_publishers": reloc_pubs,
            "localization_health_active": reloc_pubs > 0,
        }
        if getattr(self, "_imu_monitor", False):
            last = self._last_imu_monotonic
            topics["imu_age_s"] = None if last is None else round(time.monotonic() - last, 3)
        return topics

    def _current_run_config(self):
        base = getattr(self, "_run_config", None)
        if base is None:
            return None
        cfg = dict(base)
        real_maps = getattr(self, "real_maps", None)
        if real_maps is not None and real_maps.active_map_name:
            cfg["MAP_NAME"] = real_maps.active_map_name
        topics = self._collect_runtime_topics()
        if topics is not None:
            cfg["runtime_topics"] = topics
        cfg.update(
            evaluate_config_flags(
                use_ekf=cfg.get("USE_EKF"),
                slip_aware=cfg.get("SLIP_AWARE"),
                auto_reloc=cfg.get("AUTO_RELOC"),
                slip_aware_effective_env=cfg.get("SLIP_AWARE_EFFECTIVE"),
                runtime_topics=topics,
            )
        )
        return cfg

    def _arrival_snapshot(self):
        odom = self._latest_odom or {}
        # Two direct lookups composed (P0): a chain lookup of map->base_link resolves to an older,
        # future-stamped map->odom than the direct one (Decomp_Residual > 0 after corrections).
        map_odom, map_odom_stamp = self._lookup_transform_stamped(self.map_frame, "odom")
        odom_pose, odom_stamp = self._lookup_transform_stamped("odom", self.robot_base_frame)
        chain = None
        if map_odom is None or odom_pose is None:
            chain = self._lookup_frame_pose(self.robot_base_frame)
        map_pose, tf_source = consistent_map_pose(map_odom, odom_pose, chain)
        return make_snapshot(
            map_pose,
            map_odom,
            odom.get("linear_mps"),
            odom.get("angular_radps"),
            ros_stamp=self.get_clock().now().nanoseconds * 1e-9,
            wall_time=wall_time_iso(),
            odom_pose=odom_pose,
            map_odom_stamp_s=map_odom_stamp,
            odom_stamp_s=odom_stamp,
            tf_source=tf_source,
        )

    def _measure_arrival(self, continuation):
        """Snapshot now, then again once /odom is still (or 3 s), and hand both to continuation."""
        self._cancel_arrival_settle()
        started = time.monotonic()
        succ = self._arrival_snapshot()
        mo = succ["map_odom"]
        mo_tuple = None if mo is None else (mo["x"], mo["y"], mo["yaw"])
        op = succ.get("odom_pose")
        if op is not None:
            p_odom_succ = (op["x"], op["y"], op["yaw"])
        elif mo_tuple is not None and succ.get("pose") is not None:
            sp = succ["pose"]
            p_odom_succ = se2_compose(se2_inverse(mo_tuple), (sp["x"], sp["y"], sp["yaw"]))
        else:
            p_odom_succ = None
        tf_drift = self._map_odom_history.drift_cm(started, reference=mo_tuple)
        base_drift = self._map_odom_history.base_drift_cm(started, p_odom_succ, reference=mo_tuple)
        corr_age = self._map_odom_history.last_correction_age_s(started)
        detector = SettleDetector(started)
        command_id = self._navigation_command["id"]

        def tick():
            if self._navigation_command is None or self._navigation_command["id"] != command_id:
                self._cancel_arrival_settle()
                return
            now = time.monotonic()
            odom = self._latest_odom or {}
            fresh = self._last_odom is not None and now - self._last_odom < 0.5
            result = detector.update(now, odom.get("linear_mps"), odom.get("angular_radps"), fresh=fresh)
            if result is None and not self._cancel_requested:
                return
            self._cancel_arrival_settle()
            if result != "settled":
                self.get_logger().warning("Arrival measurement: robot not still before settle timeout")
            tracker = getattr(self, "_recovery_tracker", None)
            continuation(build_arrival(
                succ,
                self._arrival_snapshot(),
                settle_s=detector.elapsed(now),
                settle_timeout=result != "settled",
                drift_2s_cm=tf_drift,
                base_drift_2s_cm=base_drift,
                run_config=self._current_run_config(),
                recovery_reasons=tracker.summary() if tracker is not None else None,
                last_map_odom_corr_age_s=corr_age,
            ))

        self._arrival_timer = self.create_timer(
            0.05, tick, clock=Clock(clock_type=ClockType.STEADY_TIME),
        )

    def _cancel_arrival_settle(self):
        timer = getattr(self, "_arrival_timer", None)
        if timer is not None:
            timer.cancel()
            self.destroy_timer(timer)
            self._arrival_timer = None

    def _post_navigation_terminal(
        self,
        command_id,
        state,
        error_code,
        error_message,
        arrival=None,
    ):
        if getattr(self, "_home_seq", None) is not None and self._home_started is not None:
            self._navigation_feedback["navigation_time"] = self._home_elapsed()
        payload = {
            "command_id": command_id,
            "state": state,
            "distance_remaining": self._navigation_feedback.get(
                "distance_remaining"
            ),
            "current_pose": self._navigation_feedback.get("current_pose"),
            "navigation_time": self._navigation_feedback.get(
                "navigation_time"
            ),
            "number_of_recoveries": self._navigation_feedback.get(
                "number_of_recoveries",
                0,
            ),
            "error_code": error_code,
            "error_message": error_message,
        }
        if arrival is not None:
            payload["arrival"] = arrival
        self._enqueue(
            "/api/ros/navigation/command/"
            f"{command_id}/status",
            payload,
        )
        self._navigation_state = state
        self._navigation_goal_handle = None
        self._cancel_requested = False
        self._cancel_in_flight = False
        self._navigation_command = None
        self._last_path_signature = None
        self._home_seq = None
        self._home_started = None
        self._cancel_home_settle()
        self._cancel_arrival_settle()
        if getattr(self, "_home_reverse_timer", None) is not None:
            self._cancel_home_reverse()
            self._publish_home_twist(0.0, 0.0)
        if getattr(self, "_depart_timer", None) is not None:
            self._cancel_departure()
            self._publish_home_twist(0.0, 0.0)

    @staticmethod
    def _finite_or_none(value):
        value = float(value)
        return value if math.isfinite(value) else None

    def _map_result(self, success):
        if success:
            self._sent_map_hash = self._queued_map_hash
        self._queued_map_hash = None

    def _scan_points_result(self, _success):
        self._scan_points_in_flight = False

    def _enqueue(self, endpoint, payload, callback=None):
        if endpoint in {"/api/ros/state", "/api/ros/hardware-telemetry", "/api/ros/scan-points"}:
            payload = {**payload, "_queued_at": time.monotonic()}
        try:
            self._outbox.put_nowait((endpoint, payload, callback))
        except queue.Full:
            if callback is not None:
                callback(False)
            now = time.monotonic()
            if now - self._last_warning > 5.0:
                self._last_warning = now
                self.get_logger().warning(
                    "WRMS backend queue is full; dropping telemetry"
                )

    def _send_loop(self):
        while not self._stop_sender.is_set():
            try:
                endpoint, payload, callback = self._outbox.get(timeout=0.2)
            except queue.Empty:
                continue

            if endpoint == "/api/ros/scan-points":
                delay = max(0.0, time.monotonic() - payload.pop("_queued_at"))
                if delay > 0.5:
                    if callback is not None:
                        callback(False)
                    continue
                success = self._post_json(endpoint, payload)
                if callback is not None:
                    callback(success)
                continue

            if endpoint in {"/api/ros/state", "/api/ros/hardware-telemetry"}:
                # A slow HTTP sender must not make queued scans look fresh.
                delay = max(0.0, time.monotonic() - payload.pop("_queued_at"))
                if delay > 3.0:
                    continue
                if endpoint == "/api/ros/hardware-telemetry":
                    for key in ("status_age_ms", "odom_age_ms"):
                        if payload[key] is not None:
                            payload[key] += delay * 1000
                    success = self._post_json(endpoint, payload)
                    if callback is not None:
                        callback(success)
                    continue
                payload["bridge_queue_age_ms"] = delay * 1000
                if payload["last_scan_age_ms"] is not None:
                    payload["last_scan_age_ms"] += delay * 1000
                payload["lidar_status"] = scan_status(
                    payload["last_scan_age_ms"], payload["scan_stale_sec"],
                    payload["scan_offline_sec"],
                )
                payload["lidar_online"] = payload["lidar_status"] == "ONLINE"
                if not payload["lidar_online"]:
                    payload["scan_rate_hz"] = None
            success = self._post_json(endpoint, payload)
            if callback is not None:
                callback(success)

    def _poll_loop(self):
        while not self._stop_sender.is_set():
            self._poll_wakeup.wait(timeout=0.2)
            self._poll_wakeup.clear()
            if self._stop_sender.is_set():
                break
            if self._want_hw_poll:
                self._want_hw_poll = False
                cmd = self._get_json("/api/ros/hardware/command")
                if cmd:
                    self._hw_cmd_inbox.put(cmd)
            if self._want_nav_poll:
                self._want_nav_poll = False
                cmd = self._get_json("/api/ros/navigation/command")
                if cmd:
                    self._nav_cmd_inbox.put(cmd)

    def _get_http_client(self):
        client = getattr(self, "_http_client", None)
        if client is None:
            token = getattr(self, "bridge_token", "") or resolve_bridge_token()
            client = _PersistentHttpClient(
                self.backend_url,
                default_headers=build_bridge_headers(token),
            )
            self._http_client = client
        return client

    def _get_json(self, endpoint):
        try:
            status, raw = self._get_http_client().request(
                "GET",
                endpoint,
                timeout=0.2,
            )
            if not (200 <= status < 300):
                return None
            return json.loads(raw) if raw else None
        except (http.client.HTTPException, OSError, ValueError):
            return None

    def _post_json(self, endpoint, payload):
        body = json.dumps(payload).encode("utf-8")
        try:
            status, _ = self._get_http_client().request(
                "POST",
                endpoint,
                body=body,
                headers={"Content-Type": "application/json"},
                timeout=1.0,
            )
            return 200 <= status < 300
        except Exception as exc:
            self._sent_map_hash = None
            now = time.monotonic()
            if now - self._last_warning > 5.0:
                self._last_warning = now
                self.get_logger().warning(
                    f"WRMS backend unavailable: {exc}"
                )
            return False

    def destroy_node(self):
        if self.managed_maps:
            self.managed_maps.close()
        if getattr(self, "real_maps", None) is not None:
            self.real_maps.close()
        self._stop_sender.set()
        if hasattr(self, "_poll_wakeup"):
            self._poll_wakeup.set()
        self._sender.join(timeout=1.5)
        poller = getattr(self, "_poller", None)
        if poller is not None:
            poller.join(timeout=1.0)
        client = getattr(self, "_http_client", None)
        if client is not None:
            client.close_all()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = WebBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
