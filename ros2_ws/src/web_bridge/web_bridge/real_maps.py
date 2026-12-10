"""Real-robot (slam_toolbox on the Pi) saved-map management for web_bridge.

Active only with telemetry_source=HARDWARE. Pure helpers (name validation, map
directory scan, PGM/YAML writer, motion gate) carry no ROS imports so they run in
Windows unit tests; RealMapManager imports ROS types lazily.

slam_toolbox (ROS 2 Jazzy) facts this module relies on:
  * /slam_toolbox/serialize_map  (slam_toolbox/srv/SerializePoseGraph): writes
    <filename>.posegraph + <filename>.data; response.result == RESULT_SUCCESS (0).
  * /slam_toolbox/deserialize_map (slam_toolbox/srv/DeserializePoseGraph): the
    localization node (localization_slam_toolbox_node) only accepts
    match_type == LOCALIZE_AT_POSE (3) and rejects others with a log line only.
    The response is EMPTY, so success is verified from /map + TF afterwards.
  * /initialpose (geometry_msgs/PoseWithCovarianceStamped, frame "map") is
    subscribed by localization_slam_toolbox_node only (LocalizePoseCallback): it
    resets the scan matcher near the given pose without reloading the graph. The
    mapping node (async_slam_toolbox_node) has no such subscriber.
Mode switching (mapping <-> localization) needs a different node, so it is NOT
done here: restart start_robot.sh with SLAM_MODE / MAP_NAME instead.
"""
from __future__ import annotations

import math
import os
import re
import threading
import time
from pathlib import Path

MAP_NAME_RE = re.compile(r"^[A-Za-z0-9_-]{1,64}$")
SLAM_MODES = ("mapping", "localization")
MAP_COMMANDS = ("SAVE_SLAM_MAP", "LOAD_SLAM_MAP", "SET_INITIAL_POSE")
LOCALIZE_AT_POSE = 3  # slam_toolbox/srv/DeserializePoseGraph.Request.LOCALIZE_AT_POSE

# Scan-to-map match after SET_INITIAL_POSE / LOAD_SLAM_MAP: same metric and defaults as
# pi_bringup/relocalization_monitor.py (endpoint within match_tol_m of an occupied cell).
MATCH_TOL_M = 0.06
MIN_MATCH_RATIO = 0.45
MATCH_MIN_POINTS = 30

STILL_LINEAR_MPS = 0.01
STILL_ANGULAR_RADPS = 0.05
ODOM_MAX_AGE_S = 1.0


def default_maps_dir(env=None):
    env = os.environ if env is None else env
    explicit = (env.get("AMR_MAPS_DIR") or "").strip()
    if explicit:
        return Path(explicit)
    return Path.home() / "SLAM_KLTN_FINAL" / "maps"


def validate_map_name(name):
    if not isinstance(name, str) or not MAP_NAME_RE.fullmatch(name):
        raise ValueError("map_name must match ^[A-Za-z0-9_-]{1,64}$")
    return name


def normalize_slam_mode(mode):
    mode = str(mode or "").strip().lower()
    return mode if mode in SLAM_MODES else "mapping"


def resolve_map_base(maps_dir, name):
    """Absolute <maps_dir>/<name> (no extension); refuses anything leaving maps_dir."""
    validate_map_name(name)
    root = Path(maps_dir).resolve()
    base = (root / name).resolve()
    if base.parent != root:
        raise ValueError("map path escapes the maps directory")
    return base


def scan_available_maps(maps_dir):
    """Top-level <name>.posegraph + <name>.data pairs (sub-folders such as backup/ ignored)."""
    root = Path(maps_dir)
    if not root.is_dir():
        return []
    maps = []
    for entry in sorted(root.iterdir(), key=lambda p: p.name):
        if not entry.is_file() or entry.suffix != ".posegraph":
            continue
        name = entry.stem
        if not MAP_NAME_RE.fullmatch(name):
            continue
        data = root / (name + ".data")
        if not data.is_file():
            continue
        pgm, yaml = root / (name + ".pgm"), root / (name + ".yaml")
        files = [entry, data] + [p for p in (pgm, yaml) if p.is_file()]
        maps.append({
            "name": name,
            "updated_at": max(p.stat().st_mtime for p in (entry, data)),
            "size_bytes": sum(p.stat().st_size for p in files),
            "has_grid": pgm.is_file() and yaml.is_file(),
        })
    return maps


def occupancy_to_pgm(width, height, data, occupied_thresh=0.65, free_thresh=0.25):
    """nav2 map_saver 'trinary' encoding: occupied 0, free 254, unknown 205.

    OccupancyGrid row 0 is the bottom (min y); PGM row 0 is the top, so rows flip.
    """
    width, height = int(width), int(height)
    if width <= 0 or height <= 0 or len(data) != width * height:
        raise ValueError("occupancy grid size does not match its data")
    occ_cut, free_cut = occupied_thresh * 100.0, free_thresh * 100.0
    pixels = bytearray(width * height)
    for row in range(height):
        src = (height - 1 - row) * width
        dst = row * width
        for col in range(width):
            value = int(data[src + col])
            if value < 0:
                pixels[dst + col] = 205
            elif value >= occ_cut:
                pixels[dst + col] = 0
            elif value <= free_cut:
                pixels[dst + col] = 254
            else:
                pixels[dst + col] = 205
    return b"P5\n# CREATOR: web_bridge real_maps\n%d %d\n255\n" % (width, height) + bytes(pixels)


def map_yaml_text(image_name, resolution, origin, occupied_thresh=0.65, free_thresh=0.25):
    values = [float(resolution), *(float(origin[k]) for k in ("x", "y", "yaw"))]
    if not all(math.isfinite(v) for v in values) or values[0] <= 0:
        raise ValueError("invalid map resolution/origin")
    return (
        f"image: {image_name}\n"
        "mode: trinary\n"
        f"resolution: {values[0]:.6g}\n"
        f"origin: [{values[1]:.6g}, {values[2]:.6g}, {values[3]:.6g}]\n"
        "negate: 0\n"
        f"occupied_thresh: {occupied_thresh}\n"
        f"free_thresh: {free_thresh}\n"
    )


def _atomic_write(path, payload):
    tmp = path.with_name(path.name + ".tmp")
    with open(tmp, "wb") as handle:
        handle.write(payload)
        handle.flush()
        os.fsync(handle.fileno())
    os.replace(tmp, path)


def write_grid_files(base, grid):
    """Write <base>.pgm + <base>.yaml from a web_bridge `_latest_map` dict."""
    base = Path(base)
    if grid.get("frame_id", "map") != "map":
        raise ValueError("occupancy grid must be in the map frame")
    pgm = occupancy_to_pgm(grid["width"], grid["height"], grid["data"])
    yaml = map_yaml_text(base.name + ".pgm", grid["resolution"], grid["origin"])
    _atomic_write(base.with_suffix(".pgm"), pgm)
    _atomic_write(base.with_suffix(".yaml"), yaml.encode("utf-8"))
    return [str(base.with_suffix(".pgm")), str(base.with_suffix(".yaml"))]


def parse_pose(raw, required=True):
    if raw is None:
        if required:
            raise ValueError("pose {x, y, yaw} is required")
        return None
    try:
        pose = tuple(float(raw[k]) for k in ("x", "y", "yaw"))
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError("pose needs numeric x, y, yaw") from error
    if not all(math.isfinite(v) for v in pose) or max(abs(pose[0]), abs(pose[1])) > 1000:
        raise ValueError("pose values must be finite (|x|,|y| <= 1000 m)")
    return pose


def motion_block_reason(navigation_active, sequence_active, odom, odom_age_s):
    """Why a map operation must not run now (None = robot idle and stationary)."""
    if navigation_active:
        return "Nav2 goal is active; cancel navigation first"
    if sequence_active:
        return "A departure/HOME motion sequence is running"
    if odom is None or odom_age_s is None or odom_age_s > ODOM_MAX_AGE_S:
        return "Odometry unavailable; cannot confirm the robot is stationary"
    if (abs(float(odom.get("linear_mps") or 0.0)) > STILL_LINEAR_MPS
            or abs(float(odom.get("angular_radps") or 0.0)) > STILL_ANGULAR_RADPS):
        return "Robot is moving; wait until it is stationary"
    return None


def pose_close(pose, target, xy_tol=0.5, yaw_tol=0.8):
    if pose is None:
        return False
    dyaw = math.atan2(math.sin(pose[2] - target[2]), math.cos(pose[2] - target[2]))
    return math.hypot(pose[0] - target[0], pose[1] - target[1]) <= xy_tol and abs(dyaw) <= yaw_tol


def project_scan(ranges, angle_min, angle_increment, range_min, range_max, pose, max_range=5.0):
    """LaserScan endpoints in the map frame for laser pose (x, y, yaw)."""
    x0, y0, yaw0 = (float(v) for v in pose)
    r_min = max(0.16, float(range_min or 0.0))
    r_max = min(float(max_range), float(range_max or max_range))
    points = []
    for index, raw in enumerate(ranges):
        r = float(raw)
        if not math.isfinite(r) or r < r_min or r > r_max:
            continue
        angle = yaw0 + float(angle_min) + index * float(angle_increment)
        points.append((x0 + r * math.cos(angle), y0 + r * math.sin(angle)))
    return points


def scan_match_ratio(grid, points, tol_m=MATCH_TOL_M, occ_thresh=65, min_points=MATCH_MIN_POINTS):
    """Share of scan endpoints within tol_m of an occupied /map cell (None if not measurable).

    Points outside the grid count as misses, like relocalization_monitor.match_ratio.
    """
    if not grid or len(points) < min_points:
        return None
    width, height = int(grid["width"]), int(grid["height"])
    resolution = float(grid["resolution"])
    data = grid["data"]
    if width <= 0 or height <= 0 or resolution <= 0 or len(data) != width * height:
        return None
    origin = grid.get("origin") or {}
    ox, oy, oyaw = (float(origin.get(k, 0.0)) for k in ("x", "y", "yaw"))
    cos_o, sin_o = math.cos(oyaw), math.sin(oyaw)
    tol = max(1, int(round(tol_m / resolution)))
    hits = 0
    for x, y in points:
        dx, dy = x - ox, y - oy
        col = int(math.floor((cos_o * dx + sin_o * dy) / resolution))
        row = int(math.floor((-sin_o * dx + cos_o * dy) / resolution))
        hit = False
        for rr in range(max(0, row - tol), min(height, row + tol + 1)):
            base = rr * width
            for cc in range(max(0, col - tol), min(width, col + tol + 1)):
                if data[base + cc] >= occ_thresh:
                    hit = True
                    break
            if hit:
                break
        hits += hit
    return hits / len(points)


def match_verdict(ratio, threshold=MIN_MATCH_RATIO):
    """(state, note) for a measured scan-to-map match ratio."""
    if ratio is None:
        return "WARNING", "scan-to-map match could not be measured (no fresh scan/map/TF)"
    if ratio < threshold:
        return "WARNING", ("LiDAR does not fit the map walls (match %.0f%% < %.0f%%): "
                           "set the 2D pose again" % (ratio * 100, threshold * 100))
    return "SUCCEEDED", "LiDAR fits the map walls (match %.0f%%)" % (ratio * 100)


class RealMapManager:
    """Polls /api/ros/real-maps/command off the executor and runs one command at a time."""

    LIST_REFRESH_S = 3.0
    # slam_toolbox applies its scan-matching correction on the first scan after /initialpose.
    MATCH_SETTLE_S = 0.8
    MATCH_SAMPLES = 3
    MATCH_TIMEOUT_S = 3.0

    def __init__(self, node, maps_dir, active_map_name, slam_mode):
        from geometry_msgs.msg import PoseWithCovarianceStamped

        self.node = node
        self.maps_dir = Path(maps_dir)
        self.slam_mode = normalize_slam_mode(slam_mode)
        try:
            self.active_map_name = validate_map_name(active_map_name)
        except ValueError:
            self.active_map_name = None
        self.busy = None
        self.last_result = None
        self._maps = []
        self._maps_time = 0.0
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._pose_msg_type = PoseWithCovarianceStamped
        self.pose_pub = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
        try:
            from slam_toolbox.srv import DeserializePoseGraph, SerializePoseGraph
        except ImportError:
            self._srv = None
            self.serialize_client = self.deserialize_client = None
        else:
            self._srv = (SerializePoseGraph, DeserializePoseGraph)
            self.serialize_client = node.create_client(SerializePoseGraph, "/slam_toolbox/serialize_map")
            self.deserialize_client = node.create_client(DeserializePoseGraph, "/slam_toolbox/deserialize_map")
        self._worker = threading.Thread(target=self._run, name="web-bridge-real-maps", daemon=True)
        self._worker.start()

    # ---- state for the heartbeat ----
    def available_maps(self):
        now = time.monotonic()
        with self._lock:
            if now - self._maps_time >= self.LIST_REFRESH_S:
                try:
                    self._maps = scan_available_maps(self.maps_dir)
                except OSError:
                    self._maps = []
                self._maps_time = now
            return [dict(item) for item in self._maps]

    def snapshot(self):
        return {
            "active_map_name": self.active_map_name,
            "slam_mode": self.slam_mode,
            "available_maps": self.available_maps(),
            "map_operation": self.busy,
        }

    # ---- command loop ----
    def _run(self):
        while not self._stop.is_set():
            try:
                command = self.node._get_json("/api/ros/real-maps/command")
                if command:
                    self._execute(command)
            except Exception as error:  # never kill the poller
                self.node.get_logger().warning("Real map command loop: %s" % error)
            self._stop.wait(0.5)

    def _execute(self, command):
        command_id = command.get("id")
        operation = command.get("command")
        started = time.monotonic()
        self.busy = operation
        try:
            if operation not in MAP_COMMANDS:
                raise ValueError("Unknown map command %r" % operation)
            self._check_idle()
            handler = {"SAVE_SLAM_MAP": self._save, "LOAD_SLAM_MAP": self._load,
                       "SET_INITIAL_POSE": self._set_initial_pose}[operation]
            state, message, details = handler(command)
        except Exception as error:
            state, message, details = "FAILED", str(error), {}
        finally:
            self.busy = None
        self.last_result = {"id": command_id, "command": operation, "state": state,
                            "message": message, "details": details,
                            "duration_s": round(time.monotonic() - started, 3)}
        with self._lock:
            self._maps_time = 0.0
        self.node.get_logger().info("Real map %s -> %s: %s" % (operation, state, message))
        if command_id is not None:
            self.node._post_json("/api/ros/real-maps/command/%s/result" % int(command_id),
                                 {**self.last_result, "active_map_name": self.active_map_name,
                                  "slam_mode": self.slam_mode})

    def _check_idle(self):
        node = self.node
        last_odom = getattr(node, "_last_odom", None)
        odom_age = None if last_odom is None else time.monotonic() - last_odom
        sequence = any(getattr(node, name, None) is not None for name in
                       ("_home_seq", "_depart_timer", "_home_reverse_timer", "_home_settle_timer"))
        reason = motion_block_reason(getattr(node, "_navigation_command", None) is not None,
                                     sequence, getattr(node, "_latest_odom", None), odom_age)
        if reason:
            raise RuntimeError(reason)

    def _call(self, client, request, timeout):
        if client is None:
            raise RuntimeError("slam_toolbox interfaces are not installed on this host")
        if not client.wait_for_service(timeout_sec=2.0):
            raise RuntimeError("%s unavailable (is slam_toolbox running?)" % client.srv_name)
        future = client.call_async(request)
        done = threading.Event()
        future.add_done_callback(lambda _future: done.set())
        if not done.wait(timeout):
            raise RuntimeError("%s timed out after %.0f s" % (client.srv_name, timeout))
        return future.result()

    def _current_pose(self):
        pose = self.node._lookup_pose()
        return None if pose is None else (pose["x"], pose["y"], pose["yaw"])

    def _measure_match(self):
        """Mean scan-to-map match over a few fresh scans (robot is stationary here)."""
        time.sleep(self.MATCH_SETTLE_S)
        after = time.monotonic()
        deadline = after + self.MATCH_TIMEOUT_S
        ratios, seen = [], None
        while time.monotonic() < deadline and len(ratios) < self.MATCH_SAMPLES:
            scan = getattr(self.node, "_latest_scan_msg", None)
            received = getattr(self.node, "_last_scan_msg_monotonic", None)
            if scan is not None and scan is not seen and received is not None and received >= after:
                seen = scan
                frame = getattr(scan.header, "frame_id", "") or self.node.robot_base_frame
                laser = self.node._lookup_frame_pose(frame)
                if laser is not None:
                    ratio = scan_match_ratio(self.node._latest_map, project_scan(
                        scan.ranges, scan.angle_min, scan.angle_increment,
                        scan.range_min, scan.range_max, laser))
                    if ratio is not None:
                        ratios.append(ratio)
            time.sleep(0.1)
        return sum(ratios) / len(ratios) if ratios else None

    # ---- SAVE_SLAM_MAP ----
    def _save(self, command):
        name = validate_map_name(command.get("map_name"))
        if self.slam_mode != "mapping":
            raise RuntimeError("SAVE_SLAM_MAP needs SLAM_MODE=mapping (localization keeps a "
                               "rolling scan buffer that must not be saved as a new map)")
        base = resolve_map_base(self.maps_dir, name)
        posegraph, data = base.with_suffix(".posegraph"), base.with_suffix(".data")
        if (posegraph.exists() or data.exists()) and not command.get("overwrite"):
            raise RuntimeError("Map %s already exists; enable overwrite to replace it" % name)
        grid = self.node._latest_map
        received = getattr(self.node, "_last_map_received", None)
        if grid is None or received is None or time.monotonic() - received > 10.0:
            raise RuntimeError("No fresh /map occupancy grid to save")
        grid = dict(grid)
        if self._srv is None:
            raise RuntimeError("slam_toolbox interfaces are not installed on this host")
        self.maps_dir.mkdir(parents=True, exist_ok=True)
        # Serialize into a hidden temp base first (never listed: '.' fails MAP_NAME_RE),
        # so a failed save never destroys the previous map.
        tmp = base.with_name(".saving_" + name)
        for suffix in (".posegraph", ".data"):
            tmp.with_suffix(suffix).unlink(missing_ok=True)
        request = self._srv[0].Request()
        request.filename = str(tmp)
        response = self._call(self.serialize_client, request, 30.0)
        success_code = getattr(self._srv[0].Response, "RESULT_SUCCESS", 0)
        if getattr(response, "result", success_code) != success_code:
            raise RuntimeError("slam_toolbox serialize_map failed (result=%s)" % response.result)
        deadline = time.monotonic() + 5.0
        while not (tmp.with_suffix(".posegraph").is_file() and tmp.with_suffix(".data").is_file()):
            if time.monotonic() > deadline:
                raise RuntimeError("serialize_map returned but %s.{posegraph,data} not found" % tmp)
            time.sleep(0.1)
        backup = []
        if posegraph.exists() or data.exists():
            backup_dir = self.maps_dir / "backup"
            backup_dir.mkdir(exist_ok=True)
            stamp = time.strftime("%Y%m%d_%H%M%S")
            for suffix in (".posegraph", ".data", ".pgm", ".yaml"):
                src = base.with_suffix(suffix)
                if src.exists():
                    dst = backup_dir / ("%s_%s%s" % (name, stamp, suffix))
                    os.replace(src, dst)
                    backup.append(str(dst))
        os.replace(tmp.with_suffix(".posegraph"), posegraph)
        os.replace(tmp.with_suffix(".data"), data)
        grid_files = write_grid_files(base, grid)
        self.active_map_name = name  # stations/benchmarks now refer to the saved name
        return "SUCCEEDED", "Saved %s (posegraph + data + pgm/yaml)" % name, {
            "files": [str(posegraph), str(data), *grid_files], "backup": backup}

    # ---- LOAD_SLAM_MAP ----
    def _load(self, command):
        name = validate_map_name(command.get("map_name"))
        if self.slam_mode != "localization":
            raise RuntimeError("LOAD_SLAM_MAP needs SLAM_MODE=localization; restart with "
                               "SLAM_MODE=localization MAP_NAME=%s" % name)
        base = resolve_map_base(self.maps_dir, name)
        if not (base.with_suffix(".posegraph").is_file() and base.with_suffix(".data").is_file()):
            raise RuntimeError("Map %s has no .posegraph/.data pair" % name)
        pose = parse_pose(command.get("initial_pose"), required=False) or (0.0, 0.0, 0.0)
        if self._srv is None:
            raise RuntimeError("slam_toolbox interfaces are not installed on this host")
        previous_hash = getattr(self.node, "_latest_map_hash", None)
        request = self._srv[1].Request()
        request.filename = str(base)
        request.match_type = getattr(self._srv[1].Request, "LOCALIZE_AT_POSE", LOCALIZE_AT_POSE)
        request.initial_pose.x, request.initial_pose.y, request.initial_pose.theta = pose
        called = time.monotonic()
        self._call(self.deserialize_client, request, 60.0)
        # Empty response: confirm via a /map republish (new grid) and TF near the pose.
        same_map = name == self.active_map_name
        deadline = time.monotonic() + 15.0
        map_ok = tf_ok = False
        while time.monotonic() < deadline:
            received = getattr(self.node, "_last_map_received", None) or 0.0
            map_ok = received > called and (same_map or self.node._latest_map_hash != previous_hash)
            tf_ok = pose_close(self._current_pose(), pose)
            if map_ok and tf_ok:
                break
            time.sleep(0.2)
        self.active_map_name = name
        details = {"initial_pose": dict(zip(("x", "y", "yaw"), pose)),
                   "map_republished": map_ok, "pose_near_initial": tf_ok}
        if map_ok and tf_ok:
            ratio = self._measure_match()
            details.update(match_ratio=None if ratio is None else round(ratio, 3),
                           match_threshold=MIN_MATCH_RATIO)
            state, note = match_verdict(ratio)
            return state, "Loaded %s at (%.2f, %.2f, %.2f); %s" % (name, *pose, note), details
        return ("WARNING", "deserialize_map returned but the new map/pose was not confirmed in 15 s; "
                "check the slam_toolbox log and set the initial pose", details)

    # ---- SET_INITIAL_POSE ----
    def _set_initial_pose(self, command):
        pose = parse_pose(command.get("initial_pose") or command)
        if self.slam_mode != "localization":
            raise RuntimeError("SET_INITIAL_POSE needs SLAM_MODE=localization "
                               "(the mapping node does not subscribe /initialpose)")
        if self.pose_pub.get_subscription_count() < 1:
            raise RuntimeError("No /initialpose subscriber (localization_slam_toolbox_node not running)")
        msg = self._pose_msg_type()
        msg.header.frame_id = "map"
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = pose[0], pose[1]
        msg.pose.pose.orientation.z = math.sin(pose[2] / 2.0)
        msg.pose.pose.orientation.w = math.cos(pose[2] / 2.0)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.01
        msg.pose.covariance[35] = 0.02
        self.pose_pub.publish(msg)
        deadline = time.monotonic() + 6.0
        while time.monotonic() < deadline:
            if pose_close(self._current_pose(), pose):
                # Accepted only means slam_toolbox took the pose; whether it is the TRUE pose
                # shows in how well the LiDAR endpoints land on the map walls.
                ratio = self._measure_match()
                state, note = match_verdict(ratio)
                return state, "Initial pose (%.2f, %.2f, %.2f) accepted; %s" % (*pose, note), {
                    "initial_pose": dict(zip(("x", "y", "yaw"), pose)),
                    "match_ratio": None if ratio is None else round(ratio, 3),
                    "match_threshold": MIN_MATCH_RATIO}
            time.sleep(0.2)
        return "WARNING", "Published /initialpose but map->base_link did not move near it in 6 s", {
            "initial_pose": dict(zip(("x", "y", "yaw"), pose))}

    def close(self):
        self._stop.set()
        self._worker.join(timeout=2.0)
