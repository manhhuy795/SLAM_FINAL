import hashlib
import http.client
import json
import math
import queue
import threading
import time
from math import atan2
from urllib.parse import urlsplit

import rclpy
from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data,
)
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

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

    def __init__(self, base_url: str):
        parsed = urlsplit(base_url.rstrip("/"))
        self.scheme = (parsed.scheme or "http").lower()
        self.host = parsed.hostname or "127.0.0.1"
        self.port = parsed.port or (443 if self.scheme == "https" else 80)
        self.base_path = parsed.path.rstrip("/")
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


class WebBridge(Node):
    def __init__(self):
        super().__init__("web_bridge")

        self.declare_parameter("managed_maps", False)
        self.declare_parameter("backend_url", "http://127.0.0.1:8000")
        self.declare_parameter("robot_id", 1)
        self.declare_parameter("map_topic", "/map")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("navigation_path_topic", "/plan")
        self.declare_parameter("nav2_action_name", "/navigate_to_pose")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("robot_base_frame", "base_link")
        self.declare_parameter("pose_publish_period_sec", 0.2)
        self.declare_parameter("heartbeat_period_sec", 0.2)
        self.declare_parameter("scan_stale_sec", 0.5)
        self.declare_parameter("scan_offline_sec", 3.0)
        self.declare_parameter("map_stale_sec", 10.0)
        self.declare_parameter("navigation_poll_period_sec", 0.2)
        self.declare_parameter("telemetry_source", "SIMULATION")
        self.declare_parameter("telemetry_only", False)

        self.backend_url = str(
            self.get_parameter("backend_url").value
        ).rstrip("/")
        self._http_client = _PersistentHttpClient(self.backend_url)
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
        self._scan.receive(message, time.monotonic())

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
                    "timestamp": time.time(),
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
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(command["x"])
        goal.pose.pose.position.y = float(command["y"])
        goal.pose.pose.orientation.z = math.sin(float(command["yaw"]) / 2.0)
        goal.pose.pose.orientation.w = math.cos(float(command["yaw"]) / 2.0)

        send_future = self.nav_client.send_goal_async(
            goal,
            feedback_callback=self._feedback_callback,
        )
        send_future.add_done_callback(self._goal_response_callback)

    def _goal_response_callback(self, future):
        command = self._navigation_command
        if command is None:
            return
        command_id = command["id"]
        try:
            goal_handle = future.result()
        except Exception as error:
            self._post_navigation_terminal(
                command_id,
                "FAILED",
                0,
                str(error),
            )
            return

        if not goal_handle.accepted:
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
        self._navigation_feedback = {
            "error_message": self._navigation_feedback.get("error_message", ""),
            "distance_remaining": self._finite_or_none(
                feedback.distance_remaining
            ),
            "current_pose": {
                "x": float(current.position.x),
                "y": float(current.position.y),
                "yaw": quaternion_to_yaw(current.orientation),
            },
            "navigation_time": (
                float(feedback.navigation_time.sec)
                + float(feedback.navigation_time.nanosec) * 1e-9
            ),
            "number_of_recoveries": max(
                0,
                int(feedback.number_of_recoveries),
            ),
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
                and int(result.error_code) == 0
            ):
                state = "SUCCEEDED"
            else:
                state = "FAILED"
            if state == "SUCCEEDED":
                self._navigation_feedback["distance_remaining"] = 0.0
            self._post_navigation_terminal(
                command_id,
                state,
                int(result.error_code),
                str(result.error_msg),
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

    def _post_navigation_terminal(
        self,
        command_id,
        state,
        error_code,
        error_message,
    ):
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

    @staticmethod
    def _finite_or_none(value):
        value = float(value)
        return value if math.isfinite(value) else None

    def _map_result(self, success):
        if success:
            self._sent_map_hash = self._queued_map_hash
        self._queued_map_hash = None

    def _enqueue(self, endpoint, payload, callback=None):
        if endpoint in {"/api/ros/state", "/api/ros/hardware-telemetry"}:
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
            client = _PersistentHttpClient(self.backend_url)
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
