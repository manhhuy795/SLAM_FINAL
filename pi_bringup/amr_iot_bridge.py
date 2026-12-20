#!/usr/bin/env python3
"""
ROS 2 Jazzy -> AGV_IoT Server (:5000) WebSocket Bridge for AMR_01 (Raspberry Pi 5)

Zero external pip dependencies (uses Python stdlib RFC 6455 WebSocket + HMAC-SHA256).
Run on Raspberry Pi 5 alongside start_robot.sh:
    ROS_DOMAIN_ID=0 python3 ~/SLAM_KLTN_FINAL/pi_bringup/amr_iot_bridge.py \
        --server ws://192.168.1.111:5000/ws/amr
"""

from __future__ import annotations

import argparse
import base64
import hashlib
import hmac
import json
import math
import os
import queue
import socket
import ssl
import struct
import threading
import time
from urllib.parse import urlparse

import rclpy
from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener


STATION_COORDS = {
    "HOME": (0.00, 0.00, 0.0),
    "CENTER": (0.80, 0.06, 0.0),
    "DE_DO_1": (1.74, -0.28, 0.0),
    "DE_DO_2": (1.06, 0.66, 1.57),
    "DE_DO_3": (0.82, -0.82, -1.57),
}


def sign_payload(raw_bytes: bytes, secret: str) -> str:
    return hmac.new(secret.encode("utf-8"), raw_bytes, hashlib.sha256).hexdigest()[:32]


def verify_command_sig(cmd_id: int, cmd: str, route: str, sig: str, secret: str) -> bool:
    if not secret:
        return True
    msg = f"{int(cmd_id)}:{str(cmd or '').strip()}:{str(route or '').strip()}".encode("utf-8")
    expected = hmac.new(secret.encode("utf-8"), msg, hashlib.sha256).hexdigest()[:32]
    return hmac.compare_digest(expected, str(sig or "").strip().lower())


def quaternion_to_yaw(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class SimpleWSClient:
    """Minimal RFC 6455 masked text WebSocket client using Python stdlib sockets."""

    def __init__(self, url: str, device_token: str, device_id: str = "AMR_01", timeout: float = 5.0, insecure_tls: bool = True):
        self.url = url
        self.device_token = device_token
        self.device_id = device_id
        self.timeout = timeout
        self.insecure_tls = insecure_tls
        self.sock: socket.socket | None = None
        self._send_lock = threading.Lock()

    def connect(self) -> None:
        parsed = urlparse(self.url)
        host = parsed.hostname or "127.0.0.1"
        is_tls = parsed.scheme.lower() == "wss"
        port = parsed.port or (443 if is_tls else 80)
        path = parsed.path or "/ws/amr"
        if parsed.query:
            path = f"{path}?{parsed.query}"

        s = socket.create_connection((host, port), timeout=self.timeout)
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        if is_tls:
            ctx = ssl.create_default_context()
            if self.insecure_tls:
                ctx.check_hostname = False
                ctx.verify_mode = ssl.CERT_NONE
            s = ctx.wrap_socket(s, server_hostname=host)
        ws_key = base64.b64encode(os.urandom(16)).decode("ascii")
        req = (
            f"GET {path} HTTP/1.1\r\n"
            f"Host: {host}:{port}\r\n"
            f"Upgrade: websocket\r\n"
            f"Connection: Upgrade\r\n"
            f"Sec-WebSocket-Key: {ws_key}\r\n"
            f"Sec-WebSocket-Version: 13\r\n"
            f"X-Device-Token: {self.device_token}\r\n"
            f"X-Device-Id: {self.device_id}\r\n"
            f"\r\n"
        )
        s.sendall(req.encode("ascii"))
        resp = b""
        while b"\r\n\r\n" not in resp:
            chunk = s.recv(1024)
            if not chunk:
                s.close()
                raise ConnectionError("WebSocket handshake closed by server")
            resp += chunk
        status_line = resp.split(b"\r\n", 1)[0].decode("ascii", errors="ignore")
        if "101" not in status_line:
            s.close()
            raise ConnectionError(f"WebSocket upgrade rejected: {status_line}")
        s.settimeout(0.5)
        self.sock = s

    def close(self) -> None:
        if self.sock is not None:
            try:
                self.sock.close()
            except Exception:
                pass
            self.sock = None

    def _send_frame(self, opcode: int, payload: bytes) -> None:
        if self.sock is None:
            raise ConnectionError("WebSocket not connected")
        mask_key = os.urandom(4)
        length = len(payload)
        hdr = bytearray([0x80 | (opcode & 0x0F)])
        if length < 126:
            hdr.append(0x80 | length)
        elif length <= 0xFFFF:
            hdr.append(0x80 | 126)
            hdr.extend(struct.pack("!H", length))
        else:
            hdr.append(0x80 | 127)
            hdr.extend(struct.pack("!Q", length))
        hdr.extend(mask_key)
        masked = bytes(b ^ mask_key[i & 3] for i, b in enumerate(payload))
        with self._send_lock:
            self.sock.sendall(bytes(hdr) + masked)

    def send_text(self, text: str) -> None:
        self._send_frame(0x1, text.encode("utf-8"))

    def _recv_exact(self, n: int) -> bytes:
        assert self.sock is not None
        buf = bytearray()
        while len(buf) < n:
            chunk = self.sock.recv(n - len(buf))
            if not chunk:
                raise ConnectionError("WebSocket closed")
            buf.extend(chunk)
        return bytes(buf)

    def recv_json(self) -> dict | None:
        if self.sock is None:
            raise ConnectionError("WebSocket not connected")
        try:
            hdr = self.sock.recv(2)
        except socket.timeout:
            return None
        if not hdr:
            raise ConnectionError("WebSocket closed")
        if len(hdr) < 2:
            hdr += self._recv_exact(2 - len(hdr))
        opcode = hdr[0] & 0x0F
        masked = bool(hdr[1] & 0x80)
        length = hdr[1] & 0x7F
        if length == 126:
            length = struct.unpack("!H", self._recv_exact(2))[0]
        elif length == 127:
            length = struct.unpack("!Q", self._recv_exact(8))[0]
        mask_key = self._recv_exact(4) if masked else None
        payload = self._recv_exact(length) if length else b""
        if masked and mask_key:
            payload = bytes(b ^ mask_key[i & 3] for i, b in enumerate(payload))
        if opcode == 0x9:  # PING -> PONG
            self._send_frame(0xA, payload)
            return None
        if opcode == 0x8:  # CLOSE
            raise ConnectionError("WebSocket CLOSE received")
        if opcode == 0x1:
            try:
                return json.loads(payload.decode("utf-8", errors="ignore"))
            except json.JSONDecodeError:
                return None
        return None


class AMRIoTBridgeNode(Node):
    def __init__(self, server_url: str, device_token: str, hmac_secret: str, robot_id: str = "AMR_01"):
        super().__init__("amr_iot_bridge")
        self.server_url = server_url
        self.device_token = device_token
        self.hmac_secret = hmac_secret
        self.robot_id = robot_id

        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.nav_client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.estop_pub = self.create_publisher(Bool, "/hardware/emergency_stop", 10)
        self.fault_ack_pub = self.create_publisher(String, "/hardware/acknowledge_fault", 10)
        self.peer_agv_pub = self.create_publisher(String, "/fleet/peer_agv_state", 10)

        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(DiagnosticArray, "/hardware/status", self._on_hw_status, 10)
        self.create_subscription(String, "/hardware/motor_telemetry", self._on_motor_tel, 10)

        self._linear_mps = 0.0
        self._angular_radps = 0.0
        self._nearest_obstacle_m: float | None = None
        self._last_scan_ts = 0.0
        self._voltage = 0.0
        self._battery_pct = 0.0
        self._estop_active = True
        self._fault_reason = ""
        self._firmware_fault = "NONE"
        self._pending_release_at = 0.0
        self._nav_state = "IDLE"
        self._target_station = ""
        self._goal_handle = None
        self._goal_seq = 0
        self._last_ack_cmd_id = 0
        self._cmd_queue: queue.Queue[dict] = queue.Queue(maxsize=16)

        self._stop_evt = threading.Event()
        self._ws_thread = threading.Thread(target=self._ws_loop, daemon=True)
        self._ws_thread.start()

        self.create_timer(0.1, self._process_incoming_commands)
        self.get_logger().info(f"AMR IoT Bridge started -> {self.server_url} (robot_id={self.robot_id})")

    def _on_odom(self, msg: Odometry) -> None:
        self._linear_mps = float(msg.twist.twist.linear.x)
        self._angular_radps = float(msg.twist.twist.angular.z)

    def _on_scan(self, msg: LaserScan) -> None:
        rmin = max(0.08, float(msg.range_min or 0.08))
        rmax = min(12.0, float(msg.range_max or 12.0))
        valid = [r for r in msg.ranges if math.isfinite(r) and rmin <= r <= rmax]
        self._nearest_obstacle_m = round(min(valid), 3) if valid else None
        self._last_scan_ts = time.monotonic()

    def _on_hw_status(self, msg: DiagnosticArray) -> None:
        for st in msg.status:
            vals = {kv.key: kv.value for kv in st.values}
            if "emergency_stop" in vals:
                self._estop_active = str(vals["emergency_stop"]).lower() in ("true", "1", "yes")
            if "fault_reason" in vals:
                self._fault_reason = str(vals["fault_reason"])
            if "firmware_fault" in vals:
                self._firmware_fault = str(vals["firmware_fault"]).strip()

    def _on_motor_tel(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            vin = float(data.get("vin", 0.0))
        except Exception:
            return
        if math.isfinite(vin) and vin > 0.0:
            self._voltage = round(vin, 2)
            self._battery_pct = round(max(0.0, min(100.0, ((vin - 9.6) / 3.0) * 100.0)), 1)

    def _lookup_map_pose(self) -> tuple[float, float, float]:
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_link", Time())
            t = tf.transform.translation
            yaw_deg = math.degrees(quaternion_to_yaw(tf.transform.rotation))
            return float(t.x), float(t.y), float(yaw_deg)
        except TransformException:
            return 0.0, 0.0, 0.0

    def _build_telemetry_payload(self) -> dict:
        x, y, yaw_deg = self._lookup_map_pose()
        nearest_obs = (
            self._nearest_obstacle_m
            if (self._last_scan_ts > 0.0 and (time.monotonic() - self._last_scan_ts) <= 2.0)
            else None
        )
        return {
            "robot_id": self.robot_id,
            "x": round(x, 3),
            "y": round(y, 3),
            "yaw_deg": round(yaw_deg, 1),
            "linear_mps": round(self._linear_mps, 3),
            "angular_radps": round(self._angular_radps, 3),
            "voltage": self._voltage,
            "battery_pct": self._battery_pct,
            "nav_state": self._nav_state,
            "estop_active": self._estop_active,
            "fault_reason": self._fault_reason,
            "target_station": self._target_station,
            "nearest_obstacle_m": nearest_obs,
            "ack_cmd_id": self._last_ack_cmd_id,
        }

    def _ws_loop(self) -> None:
        while not self._stop_evt.is_set():
            client = SimpleWSClient(self.server_url, self.device_token, self.robot_id)
            try:
                client.connect()
                self._last_ack_cmd_id = 0
                self.get_logger().info(f"Connected to AGV_IoT server: {self.server_url}")
                next_tx = 0.0
                while not self._stop_evt.is_set():
                    now = time.monotonic()
                    if now >= next_tx:
                        next_tx = now + 0.10  # 10 Hz telemetry for fast collision avoidance
                        raw = json.dumps(self._build_telemetry_payload(), separators=(",", ":")).encode("utf-8")
                        sig = sign_payload(raw, self.hmac_secret)
                        client.send_text(f"{sig}|{raw.decode('utf-8')}")
                    msg = client.recv_json()
                    if not msg:
                        continue
                    mtype = msg.get("type")
                    if mtype == "telemetry_ack":
                        peer = msg.get("peer_agv")
                        if peer is not None:
                            self.peer_agv_pub.publish(String(data=json.dumps(peer)))
                        pending = msg.get("pending_command")
                        if isinstance(pending, dict) and int(pending.get("cmd_id", 0) or 0) > self._last_ack_cmd_id:
                            self._enqueue_cmd(pending)
                    elif mtype == "amr_command":
                        self._enqueue_cmd(msg)
            except Exception as exc:
                self.get_logger().warning(f"AGV_IoT WS disconnected ({exc}); retrying in 2s...")
                client.close()
                time.sleep(2.0)

    def _enqueue_cmd(self, cmd: dict) -> None:
        try:
            self._cmd_queue.put_nowait(cmd)
        except queue.Full:
            pass

    def _process_incoming_commands(self) -> None:
        if self._pending_release_at > 0.0 and time.monotonic() >= self._pending_release_at:
            self._pending_release_at = 0.0
            self.get_logger().info("Publishing E-STOP release after fault acknowledgment")
            self.estop_pub.publish(Bool(data=False))
        while True:
            try:
                cmd = self._cmd_queue.get_nowait()
            except queue.Empty:
                return
            cmd_id = int(cmd.get("cmd_id", 0) or 0)
            if cmd_id <= self._last_ack_cmd_id:
                continue
            action = str(cmd.get("cmd", "")).upper()
            station = str(cmd.get("station", "")).upper()
            x = cmd.get("x")
            y = cmd.get("y")
            route_key = station or (f"{float(x):.3f},{float(y):.3f}" if x is not None and y is not None else "")
            if self.hmac_secret and not verify_command_sig(cmd_id, action, route_key, cmd.get("cmd_sig", ""), self.hmac_secret):
                self.get_logger().warning(f"Rejected AMR command #{cmd_id}: invalid HMAC signature")
                continue

            self._last_ack_cmd_id = cmd_id
            self.get_logger().info(f"Executing AGV_IoT command #{cmd_id}: {action} (station={station})")

            if action == "ESTOP":
                self._pending_release_at = 0.0
                self._cancel_goal()
                self.estop_pub.publish(Bool(data=True))
            elif action == "RELEASE_ESTOP":
                fw_fault = str(self._firmware_fault or "").strip().upper()
                if fw_fault and fw_fault not in ("NONE", "UNKNOWN", "OK"):
                    self.get_logger().info(f"Acknowledging firmware fault '{fw_fault}' before releasing E-STOP")
                    self.fault_ack_pub.publish(String(data=fw_fault))
                    self._pending_release_at = time.monotonic() + 0.65
                else:
                    self._pending_release_at = 0.0
                    self.estop_pub.publish(Bool(data=False))
            elif action == "CANCEL":
                self._cancel_goal()
            elif action in ("GOTO_STATION", "GOTO_POSE"):
                if self._estop_active:
                    self.get_logger().warning("Ignored GOTO command while E-STOP is active")
                    continue
                if action == "GOTO_STATION" and station in STATION_COORDS:
                    tx, ty, tyaw = STATION_COORDS[station]
                    self._target_station = station
                else:
                    tx, ty, tyaw = float(x), float(y), float(cmd.get("yaw", 0.0) or 0.0)
                    self._target_station = ""
                self._send_nav_goal(tx, ty, tyaw)

    def _cancel_goal(self) -> None:
        self._goal_seq += 1
        if self._goal_handle is not None:
            try:
                self._goal_handle.cancel_goal_async()
            except Exception:
                pass
            self._goal_handle = None
        self._nav_state = "CANCELLED"
        self._target_station = ""

    def _send_nav_goal(self, x: float, y: float, yaw: float) -> None:
        if not self.nav_client.server_is_ready():
            self.get_logger().warning("Nav2 action server not ready; skipping goal")
            return
        self._goal_seq += 1
        seq = self._goal_seq
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
        goal.pose.pose.orientation.w = math.cos(float(yaw) / 2.0)
        self._nav_state = "SENDING"
        fut = self.nav_client.send_goal_async(goal)
        fut.add_done_callback(lambda f, s=seq: self._on_goal_response(f, s))

    def _on_goal_response(self, fut, seq: int) -> None:
        if seq != self._goal_seq:
            return
        try:
            handle = fut.result()
        except Exception as exc:
            self._nav_state = "FAILED"
            self.get_logger().warning(f"Nav2 send_goal error: {exc}")
            return
        if not handle.accepted:
            self._nav_state = "REJECTED"
            self.get_logger().warning("Nav2 REJECTED goal (bt_navigator inactive or busy)")
            return
        self._goal_handle = handle
        self._nav_state = "NAVIGATING"
        self.get_logger().info(f"Nav2 ACCEPTED goal -> {self._target_station or 'pose'}")
        handle.get_result_async().add_done_callback(lambda f, s=seq: self._on_goal_result(f, s))

    def _on_goal_result(self, fut, seq: int) -> None:
        if seq != self._goal_seq:
            return
        self._goal_handle = None
        try:
            res = fut.result()
            if res.status == GoalStatus.STATUS_SUCCEEDED:
                self._nav_state = "SUCCEEDED"
            elif res.status == GoalStatus.STATUS_CANCELED:
                self._nav_state = "CANCELLED"
            else:
                self._nav_state = "FAILED"
            self.get_logger().info(f"Nav2 goal finished: {self._nav_state}")
        except Exception as exc:
            self._nav_state = "FAILED"
            self.get_logger().warning(f"Nav2 result error: {exc}")

    def destroy_node(self) -> bool:
        self._stop_evt.set()
        return super().destroy_node()


def main() -> None:
    parser = argparse.ArgumentParser(description="ROS 2 <-> AGV_IoT (:5000) WebSocket bridge for AMR_01")
    parser.add_argument("--server", default=os.getenv("AGV_IOT_WS_URL", "ws://127.0.0.1:5000/ws/amr"))
    parser.add_argument("--token", default=os.getenv("AGV_DEVICE_TOKEN", ""))
    parser.add_argument("--hmac-secret", default=os.getenv("AGV_HMAC_SECRET", ""))
    parser.add_argument("--robot-id", default=os.getenv("AMR_ROBOT_ID", "AMR_01"))
    args = parser.parse_args()

    if not args.token or not args.hmac_secret:
        raise SystemExit(
            "ERROR: Missing AGV credentials. Set AGV_DEVICE_TOKEN and AGV_HMAC_SECRET "
            "via environment (e.g. pi_bringup/backend.env) or --token / --hmac-secret."
        )

    rclpy.init()
    node = AMRIoTBridgeNode(args.server, args.token, args.hmac_secret, args.robot_id)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
