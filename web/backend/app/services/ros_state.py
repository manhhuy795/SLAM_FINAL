from copy import deepcopy
from threading import Lock
from time import monotonic, time


class RosState:
    def __init__(self, heartbeat_timeout_sec=3.0):
        self._lock = Lock()
        self.heartbeat_timeout_sec = heartbeat_timeout_sec
        self._last_heartbeat_monotonic = None
        self._status = {
            "bridge_online": False,
            "nav2_online": False,
            "slam_online": False,
            "map_status": "WAITING",
            "lidar_online": False,
            "lidar_status": "OFFLINE",
            "localization_available": False,
            "tf_available": False,
            "scan_rate_hz": None,
            "last_scan_age_ms": None,
            "imu_status": None,
            "imu_age_ms": None,
            "imu_required": None,
            "timestamp": None,
        }
        self._map = None
        self._pose = None
        self._scan_points = None
        self._last_scan_points_monotonic = None
        self._amr_telemetry = {}
        self._pending_hardware_command = None
        # Real-robot map commands (SAVE/LOAD_SLAM_MAP, SET_INITIAL_POSE): one at a time.
        self._next_map_command_id = 1
        self._map_command = None
        self._map_command_claimed_at = None

    MAP_COMMAND_CLAIM_TIMEOUT_SEC = 120.0
    # A command the Pi did not pick up quickly is dropped, never executed late.
    MAP_COMMAND_PENDING_TIMEOUT_SEC = 10.0

    def _expire_pending_map_command(self):
        cmd = self._map_command
        if (cmd is not None and cmd["state"] == "PENDING"
                and monotonic() - cmd["_queued_monotonic"] > self.MAP_COMMAND_PENDING_TIMEOUT_SEC):
            cmd.update(state="EXPIRED", finished_at=time(),
                       message="web_bridge did not claim the command within %.0f s"
                       % self.MAP_COMMAND_PENDING_TIMEOUT_SEC)

    def enqueue_map_command(self, data):
        """Queue one map command; refuses while another is pending or running."""
        with self._lock:
            self._expire_pending_map_command()
            current = self._map_command
            if current is not None and current["state"] in {"PENDING", "RUNNING"}:
                stale = (current["state"] == "RUNNING"
                         and self._map_command_claimed_at is not None
                         and monotonic() - self._map_command_claimed_at
                         > self.MAP_COMMAND_CLAIM_TIMEOUT_SEC)
                if not stale:
                    raise ValueError("Map command %s is still %s"
                                     % (current["command"], current["state"].lower()))
            cmd = dict(data)
            cmd.update(id=self._next_map_command_id, state="PENDING", message="",
                       details={}, created_at=time(), finished_at=None,
                       _queued_monotonic=monotonic())
            self._next_map_command_id += 1
            self._map_command = cmd
            self._map_command_claimed_at = None
            return self._public_map_command()

    def _public_map_command(self):
        cmd = self._map_command
        if cmd is None:
            return None
        return {k: deepcopy(v) for k, v in cmd.items() if not k.startswith("_")}

    def claim_map_command(self):
        with self._lock:
            self._expire_pending_map_command()
            cmd = self._map_command
            if cmd is None or cmd["state"] != "PENDING":
                return None
            cmd["state"] = "RUNNING"
            self._map_command_claimed_at = monotonic()
            return self._public_map_command()

    def set_map_command_result(self, command_id, result):
        with self._lock:
            cmd = self._map_command
            if cmd is None or cmd["id"] != command_id or cmd["state"] != "RUNNING":
                raise KeyError("Unknown or not running map command %s" % command_id)
            cmd.update(state=result["state"], message=result.get("message") or "",
                       details=deepcopy(result.get("details") or {}),
                       duration_s=result.get("duration_s"), finished_at=time())
            for key in ("active_map_name", "slam_mode"):
                if result.get(key):
                    self._status[key] = result[key]
            return self._public_map_command()

    def get_map_command(self):
        with self._lock:
            self._expire_pending_map_command()
            return self._public_map_command()

    def enqueue_hardware_command(self, data):
        with self._lock:
            cmd = dict(data)
            cmd["timestamp"] = time()
            self._pending_hardware_command = cmd
            return deepcopy(cmd)

    def claim_hardware_command(self):
        with self._lock:
            cmd = self._pending_hardware_command
            self._pending_hardware_command = None
            return deepcopy(cmd)

    def set_amr_telemetry(self, data):
        with self._lock:
            key = (data["robot_id"], data["source"])
            self._amr_telemetry[key] = (deepcopy(data), monotonic(), time())
            return self._amr_telemetry_status(key)

    def get_amr_telemetry(self, robot_id, source):
        with self._lock:
            return self._amr_telemetry_status((robot_id, source))

    def _amr_telemetry_status(self, key):
        entry = self._amr_telemetry.get(key)
        result = {"robot_id": key[0], "source": key[1], "state": "OFFLINE",
                  "diagnostics_state": "OFFLINE", "odometry_state": "OFFLINE",
                  "diagnostics": None, "odometry": None, "last_update": None}
        if entry is None:
            return result
        data, received, timestamp = entry
        elapsed_ms = max(0, monotonic() - received) * 1000
        def freshness(age):
            if age is None or age + elapsed_ms > 5000:
                return "OFFLINE"
            return "STALE" if age + elapsed_ms > 2000 else "ONLINE"
        result.update(diagnostics_state=freshness(data["status_age_ms"]),
                      odometry_state=freshness(data["odom_age_ms"]),
                      diagnostics=deepcopy(data["diagnostics"]),
                      odometry=deepcopy(data["odometry"]), last_update=timestamp)
        if key[1] == "HARDWARE":
            if not (data["diagnostics"] or {}).get("encoder_online"):
                result["odometry_state"] = "OFFLINE"
            elif result["diagnostics_state"] == "OFFLINE":
                result["odometry_state"] = "OFFLINE"
            elif result["diagnostics_state"] == "STALE" and result["odometry_state"] == "ONLINE":
                result["odometry_state"] = "STALE"
        result["state"] = (result["diagnostics_state"] if key[1] == "HARDWARE"
                           else result["odometry_state"])
        return result

    def set_status(self, data):
        with self._lock:
            self._status = dict(data)
            self._last_heartbeat_monotonic = monotonic()
            return deepcopy(self._status)

    def get_status(self, now=None):
        with self._lock:
            status = deepcopy(self._status)
            current_time = monotonic() if now is None else now
            heartbeat_missing = self._last_heartbeat_monotonic is None
            heartbeat_expired = (
                not heartbeat_missing
                and current_time - self._last_heartbeat_monotonic
                > self.heartbeat_timeout_sec
            )

            status["heartbeat_age_ms"] = (
                None if heartbeat_missing else
                max(0.0, current_time - self._last_heartbeat_monotonic) * 1000
            )
            status["heartbeat_timeout_sec"] = self.heartbeat_timeout_sec
            if not heartbeat_missing and status.get("last_scan_age_ms") is not None:
                status["last_scan_age_ms"] += status["heartbeat_age_ms"]
            if status.get("scan_stale_sec") is not None:
                age = status.get("last_scan_age_ms")
                if age is None or age > status["scan_offline_sec"] * 1000:
                    lidar_status = "OFFLINE"
                elif age > status["scan_stale_sec"] * 1000:
                    lidar_status = "STALE"
                else:
                    lidar_status = "ONLINE"
                status["lidar_status"] = lidar_status
                status["lidar_online"] = lidar_status == "ONLINE"
                if not status["lidar_online"]:
                    status["scan_rate_hz"] = None

            if heartbeat_missing or heartbeat_expired:
                status.update({
                    "bridge_online": False,
                    "nav2_online": False,
                    "slam_online": False,
                    "lidar_online": False,
                    "lidar_status": "OFFLINE",
                    "localization_available": False,
                    "tf_available": False,
                    "scan_rate_hz": None,
                    "last_scan_age_ms": None,
                    "imu_status": None,  # unknown without the bridge
                    "imu_age_ms": None,
                })

            return status

    def set_map(self, data):
        with self._lock:
            changed = (
                self._map is None
                or self._map.get("map_hash") != data["map_hash"]
            )
            self._map = dict(data)
            return changed, deepcopy(self._map)

    def get_map(self):
        with self._lock:
            return deepcopy(self._map)

    def set_pose(self, data):
        with self._lock:
            self._pose = dict(data)
            return deepcopy(self._pose)

    def get_pose(self):
        with self._lock:
            return deepcopy(self._pose)

    def set_scan_points(self, data):
        with self._lock:
            self._scan_points = dict(data)
            self._last_scan_points_monotonic = monotonic()
            return deepcopy(self._scan_points)

    def get_scan_points(self, now=None, max_age_sec=3.0):
        with self._lock:
            if self._scan_points is None or self._last_scan_points_monotonic is None:
                return None
            current_time = monotonic() if now is None else now
            if current_time - self._last_scan_points_monotonic > max_age_sec:
                return None
            return deepcopy(self._scan_points)


ros_state = RosState()
