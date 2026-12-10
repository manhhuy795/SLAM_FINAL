import math
import os
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

from web_bridge.real_maps import (
    LOCALIZE_AT_POSE,
    MIN_MATCH_RATIO,
    match_verdict,
    project_scan,
    scan_match_ratio,
    RealMapManager,
    default_maps_dir,
    map_yaml_text,
    motion_block_reason,
    normalize_slam_mode,
    occupancy_to_pgm,
    parse_pose,
    pose_close,
    resolve_map_base,
    scan_available_maps,
    validate_map_name,
    write_grid_files,
)


@pytest.mark.parametrize("name", ["warehouse_arena", "corridor_rooms", "A-1_b", "x" * 64])
def test_valid_map_names(name):
    assert validate_map_name(name) == name


@pytest.mark.parametrize("name", ["", "x" * 65, "../etc", "a/b", "a\\b", "a b", "map.yaml",
                                  ".hidden", "..", "tên", None, 5])
def test_invalid_map_names_rejected(name):
    with pytest.raises(ValueError):
        validate_map_name(name)


def test_resolve_map_base_stays_inside_maps_dir(tmp_path):
    base = resolve_map_base(tmp_path, "corridor_rooms")
    assert base == (tmp_path / "corridor_rooms").resolve()
    for bad in ("../outside", "..", "sub/x"):
        with pytest.raises(ValueError):
            resolve_map_base(tmp_path, bad)


def test_default_maps_dir_env_override(tmp_path):
    assert default_maps_dir({"AMR_MAPS_DIR": str(tmp_path)}) == tmp_path
    assert default_maps_dir({}).parts[-2:] == ("SLAM_KLTN_FINAL", "maps")


def test_normalize_slam_mode():
    assert normalize_slam_mode("LOCALIZATION") == "localization"
    assert normalize_slam_mode("mapping") == "mapping"
    assert normalize_slam_mode(None) == "mapping"


def test_scan_lists_only_complete_top_level_pairs(tmp_path):
    for name in ("warehouse_arena.posegraph", "warehouse_arena.data", "warehouse_arena.pgm",
                 "warehouse_arena.yaml", "corridor_rooms.posegraph", "corridor_rooms.data",
                 "only_graph.posegraph", ".saving_x.posegraph", ".saving_x.data",
                 "bad name.posegraph", "bad name.data"):
        (tmp_path / name).write_bytes(b"1234")
    backup = tmp_path / "backup"
    backup.mkdir()
    (backup / "old.posegraph").write_bytes(b"1")
    (backup / "old.data").write_bytes(b"1")
    maps = scan_available_maps(tmp_path)
    assert [m["name"] for m in maps] == ["corridor_rooms", "warehouse_arena"]
    by_name = {m["name"]: m for m in maps}
    assert by_name["warehouse_arena"]["has_grid"] is True
    assert by_name["warehouse_arena"]["size_bytes"] == 16
    assert by_name["corridor_rooms"]["has_grid"] is False
    assert by_name["corridor_rooms"]["updated_at"] > 0
    assert scan_available_maps(tmp_path / "missing") == []


def test_pgm_trinary_encoding_flips_rows():
    # 3x2 grid, row 0 = bottom (min y): free, occupied, unknown / 50, 100, 10
    data = [0, 100, -1, 50, 100, 10]
    pgm = occupancy_to_pgm(3, 2, data)
    header, pixels = pgm.rsplit(b"255\n", 1)
    assert header.startswith(b"P5\n") and b"3 2\n" in header
    assert list(pixels) == [205, 0, 254, 254, 0, 205]
    with pytest.raises(ValueError):
        occupancy_to_pgm(3, 3, data)


def test_yaml_and_grid_files_round_trip(tmp_path):
    grid = {"width": 2, "height": 2, "resolution": 0.03, "frame_id": "map",
            "origin": {"x": -1.5, "y": -0.75, "yaw": 0.0}, "data": [0, 100, -1, 0]}
    files = write_grid_files(tmp_path / "corridor_rooms", grid)
    assert [Path(f).name for f in files] == ["corridor_rooms.pgm", "corridor_rooms.yaml"]
    text = (tmp_path / "corridor_rooms.yaml").read_text(encoding="utf-8")
    assert "image: corridor_rooms.pgm" in text
    assert "mode: trinary" in text
    assert "resolution: 0.03" in text
    assert "origin: [-1.5, -0.75, 0]" in text
    assert "\r\n" not in text
    raw = (tmp_path / "corridor_rooms.pgm").read_bytes()
    assert raw.startswith(b"P5") and raw.endswith(bytes([205, 254, 254, 0]))
    assert not list(tmp_path.glob("*.tmp"))
    with pytest.raises(ValueError):
        map_yaml_text("x.pgm", float("nan"), grid["origin"])
    with pytest.raises(ValueError):
        write_grid_files(tmp_path / "odom_grid", {**grid, "frame_id": "odom"})


def test_parse_pose_and_pose_close():
    assert parse_pose({"x": "1", "y": 2, "yaw": 0.5}) == (1.0, 2.0, 0.5)
    assert parse_pose(None, required=False) is None
    for bad in (None, {"x": 1, "y": 2}, {"x": float("nan"), "y": 0, "yaw": 0},
                {"x": 1e6, "y": 0, "yaw": 0}, {"x": "a", "y": 0, "yaw": 0}):
        with pytest.raises(ValueError):
            parse_pose(bad)
    assert pose_close((0.1, 0.1, math.pi - 0.1), (0.0, 0.0, -math.pi + 0.1))
    assert not pose_close((1.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    assert not pose_close(None, (0.0, 0.0, 0.0))


def test_motion_block_reason():
    still = {"linear_mps": 0.0, "angular_radps": 0.0}
    assert motion_block_reason(False, False, still, 0.1) is None
    assert "Nav2" in motion_block_reason(True, False, still, 0.1)
    assert "sequence" in motion_block_reason(False, True, still, 0.1)
    assert "Odometry" in motion_block_reason(False, False, None, None)
    assert "Odometry" in motion_block_reason(False, False, still, 5.0)
    assert "moving" in motion_block_reason(False, False, {"linear_mps": 0.05, "angular_radps": 0}, 0.1)
    assert "moving" in motion_block_reason(False, False, {"linear_mps": 0, "angular_radps": 0.3}, 0.1)


# ---- scan-to-map match (same metric as relocalization_monitor) ----

RES = 0.05


def _wall_grid():
    """3 x 3 m grid, origin (-1.5, -1.5); occupied wall column at x in [0.5, 0.55)."""
    width = height = 60
    data = [0] * (width * height)
    for row in range(height):
        data[row * width + 40] = 100
    return {"width": width, "height": height, "resolution": RES, "frame_id": "map",
            "origin": {"x": -1.5, "y": -1.5, "yaw": 0.0}, "data": data}


def _wall_scan():
    """61 beams from a laser at (0, 0, 0) ending on x = 0.525 (the wall cell centre)."""
    angles = [-0.6 + 0.02 * i for i in range(61)]
    return SimpleNamespace(header=SimpleNamespace(frame_id="laser"), angle_min=-0.6,
                           angle_increment=0.02, range_min=0.1, range_max=8.0,
                           ranges=[0.525 / math.cos(a) for a in angles])


def _ratio_at(pose, grid=None):
    scan = _wall_scan()
    points = project_scan(scan.ranges, scan.angle_min, scan.angle_increment,
                          scan.range_min, scan.range_max, pose)
    return scan_match_ratio(grid or _wall_grid(), points)


def test_match_ratio_true_pose_fits_and_offset_pose_does_not():
    assert _ratio_at((0.0, 0.0, 0.0)) == 1.0
    assert _ratio_at((0.03, 0.0, 0.0)) == 1.0          # within 0.06 m tolerance
    assert _ratio_at((0.30, 0.0, 0.0)) == 0.0          # 30 cm off: dots float past the wall
    # A single straight wall only partly constrains heading: 20 deg off still lands ~62%
    # of the beams near it, a 90 deg error lands none.
    assert _ratio_at((0.0, 0.0, 0.35)) < 0.7
    assert _ratio_at((0.0, 0.0, math.pi / 2)) == 0.0


def test_match_ratio_edge_cases():
    grid = _wall_grid()
    assert scan_match_ratio(grid, [(0.52, 0.0)] * 10) is None       # too few points
    assert scan_match_ratio(None, [(0.52, 0.0)] * 40) is None
    assert scan_match_ratio(grid, [(9.0, 9.0)] * 40) == 0.0         # outside the grid = miss
    assert project_scan([float("nan"), float("inf"), 0.05, 1.0], 0.0, 0.1, 0.1, 8.0, (0, 0, 0)) == [
        (pytest.approx(1.0 * math.cos(0.3)), pytest.approx(1.0 * math.sin(0.3)))]
    # Rotated grid origin: rotate the same wall/scan 90 degrees about the map origin.
    rotated = {**grid, "origin": {"x": 1.5, "y": -1.5, "yaw": math.pi / 2}}
    assert _ratio_at((0.0, 0.0, math.pi / 2), rotated) == 1.0


def test_match_verdict():
    assert match_verdict(0.9)[0] == "SUCCEEDED"
    state, note = match_verdict(0.2)
    assert state == "WARNING" and "20%" in note and "2D pose again" in note
    assert match_verdict(None)[0] == "WARNING"


# ---- manager command handling with fake ROS objects (no rclpy needed) ----

class _Future:
    def __init__(self, result):
        self._result = result

    def add_done_callback(self, callback):
        callback(self)

    def result(self):
        return self._result


class _Client:
    def __init__(self, name, on_call, ready=True):
        self.srv_name = name
        self.on_call = on_call
        self.ready = ready
        self.requests = []

    def wait_for_service(self, timeout_sec):
        return self.ready

    def call_async(self, request):
        self.requests.append(request)
        return _Future(self.on_call(request))


class _Publisher:
    def __init__(self, subscribers=1):
        self.subscribers = subscribers
        self.messages = []

    def get_subscription_count(self):
        return self.subscribers

    def publish(self, msg):
        self.messages.append(msg)


class _Node:
    def __init__(self):
        self._navigation_command = None
        self._latest_odom = {"linear_mps": 0.0, "angular_radps": 0.0}
        self._last_odom = time.monotonic()
        self._latest_map = _wall_grid()
        self.robot_base_frame = "base_link"
        self.laser_pose = (0.0, 0.0, 0.0)  # TF map->laser that makes the scan fit the wall
        self._latest_map_hash = "h0"
        self._last_map_received = time.monotonic()
        self.pose = None
        self.posted = []

    @property
    def _latest_scan_msg(self):
        return _wall_scan()  # a fresh message object on every read

    @property
    def _last_scan_msg_monotonic(self):
        return time.monotonic()

    def _lookup_frame_pose(self, frame, stamp=None):
        return self.laser_pose

    def _lookup_pose(self):
        return None if self.pose is None else dict(zip(("x", "y", "yaw"), self.pose))

    def _post_json(self, endpoint, payload):
        self.posted.append((endpoint, payload))
        return True

    def get_logger(self):
        return SimpleNamespace(info=lambda *_: None, warning=lambda *_: None)

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: None))


def _srv_types():
    class Req:
        LOCALIZE_AT_POSE = LOCALIZE_AT_POSE

        def __init__(self):
            self.filename = ""
            self.match_type = 0
            self.initial_pose = SimpleNamespace(x=0.0, y=0.0, theta=0.0)

    class Resp:
        RESULT_SUCCESS = 0

        def __init__(self, result=0):
            self.result = result

    return SimpleNamespace(Request=Req, Response=Resp)


def _manager(tmp_path, mode, node=None):
    manager = RealMapManager.__new__(RealMapManager)
    manager.node = node or _Node()
    manager.maps_dir = tmp_path
    manager.slam_mode = mode
    manager.active_map_name = "warehouse_arena"
    manager.busy = None
    manager.last_result = None
    manager.MATCH_SETTLE_S = 0.0
    manager._maps, manager._maps_time = [], 0.0
    import threading
    manager._lock = threading.Lock()
    manager.pose_pub = _Publisher()
    manager._pose_msg_type = lambda: SimpleNamespace(
        header=SimpleNamespace(frame_id="", stamp=None),
        pose=SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=0, y=0),
                                                  orientation=SimpleNamespace(z=0, w=1)),
                             covariance=[0.0] * 36))
    serialize, deserialize = _srv_types(), _srv_types()
    manager._srv = (serialize, deserialize)

    def do_serialize(request):
        Path(request.filename + ".posegraph").write_bytes(b"graph")
        Path(request.filename + ".data").write_bytes(b"data")
        return serialize.Response(0)

    manager.serialize_client = _Client("/slam_toolbox/serialize_map", do_serialize)
    manager.deserialize_client = _Client("/slam_toolbox/deserialize_map", lambda _r: SimpleNamespace())
    return manager


def test_save_writes_posegraph_and_grid_and_backs_up_old(tmp_path):
    manager = _manager(tmp_path, "mapping")
    manager._execute({"id": 7, "command": "SAVE_SLAM_MAP", "map_name": "corridor_rooms"})
    assert manager.last_result["state"] == "SUCCEEDED", manager.last_result
    for suffix in (".posegraph", ".data", ".pgm", ".yaml"):
        assert (tmp_path / ("corridor_rooms" + suffix)).is_file()
    assert not list(tmp_path.glob(".saving_*"))
    assert manager.active_map_name == "corridor_rooms"
    assert manager.node.posted[-1][0] == "/api/ros/real-maps/command/7/result"
    # Existing name without overwrite -> refused, files untouched.
    manager._execute({"id": 8, "command": "SAVE_SLAM_MAP", "map_name": "corridor_rooms"})
    assert manager.last_result["state"] == "FAILED"
    assert "overwrite" in manager.last_result["message"]
    manager._execute({"id": 9, "command": "SAVE_SLAM_MAP", "map_name": "corridor_rooms",
                      "overwrite": True})
    assert manager.last_result["state"] == "SUCCEEDED"
    assert len(list((tmp_path / "backup").glob("corridor_rooms_*.posegraph"))) == 1


def test_save_rejects_traversal_localization_and_motion(tmp_path):
    manager = _manager(tmp_path, "mapping")
    manager._execute({"id": 1, "command": "SAVE_SLAM_MAP", "map_name": "../evil"})
    assert manager.last_result["state"] == "FAILED"
    assert not (tmp_path.parent / "evil.posegraph").exists()
    manager.node._navigation_command = {"id": 3}
    manager._execute({"id": 2, "command": "SAVE_SLAM_MAP", "map_name": "x"})
    assert "Nav2" in manager.last_result["message"]
    loc = _manager(tmp_path, "localization")
    loc._execute({"id": 3, "command": "SAVE_SLAM_MAP", "map_name": "x"})
    assert "mapping" in loc.last_result["message"]
    assert loc.serialize_client.requests == []


def test_load_requires_localization_and_uses_localize_at_pose(tmp_path):
    (tmp_path / "corridor_rooms.posegraph").write_bytes(b"g")
    (tmp_path / "corridor_rooms.data").write_bytes(b"d")
    mapping = _manager(tmp_path, "mapping")
    mapping._execute({"id": 1, "command": "LOAD_SLAM_MAP", "map_name": "corridor_rooms"})
    assert mapping.last_result["state"] == "FAILED"
    assert "localization" in mapping.last_result["message"]

    node = _Node()
    node.pose = (0.5, 0.2, 1.0)
    manager = _manager(tmp_path, "localization", node)

    def deserialize(request):
        node._latest_map_hash = "h1"
        node._last_map_received = time.monotonic() + 0.01
        return SimpleNamespace()

    manager.deserialize_client.on_call = deserialize
    manager._execute({"id": 2, "command": "LOAD_SLAM_MAP", "map_name": "corridor_rooms",
                      "initial_pose": {"x": 0.5, "y": 0.2, "yaw": 1.0}})
    assert manager.last_result["state"] == "SUCCEEDED", manager.last_result
    request = manager.deserialize_client.requests[0]
    assert request.match_type == LOCALIZE_AT_POSE
    assert request.filename == str((tmp_path / "corridor_rooms").resolve())
    assert (request.initial_pose.x, request.initial_pose.y, request.initial_pose.theta) == (0.5, 0.2, 1.0)
    assert manager.active_map_name == "corridor_rooms"
    assert manager.last_result["details"]["match_ratio"] == 1.0

    manager._execute({"id": 3, "command": "LOAD_SLAM_MAP", "map_name": "missing"})
    assert "no .posegraph" in manager.last_result["message"]


def test_load_reports_service_unavailable(tmp_path):
    (tmp_path / "m.posegraph").write_bytes(b"g")
    (tmp_path / "m.data").write_bytes(b"d")
    manager = _manager(tmp_path, "localization")
    manager.deserialize_client.ready = False
    manager._execute({"id": 1, "command": "LOAD_SLAM_MAP", "map_name": "m"})
    assert manager.last_result["state"] == "FAILED"
    assert "unavailable" in manager.last_result["message"]


def test_set_initial_pose_publishes_map_frame_pose(tmp_path):
    node = _Node()
    node.pose = (1.0, -0.5, 1.5)
    manager = _manager(tmp_path, "localization", node)
    manager._execute({"id": 4, "command": "SET_INITIAL_POSE",
                      "initial_pose": {"x": 1.0, "y": -0.5, "yaw": 1.5}})
    assert manager.last_result["state"] == "SUCCEEDED", manager.last_result
    assert manager.last_result["details"]["match_ratio"] == 1.0
    msg = manager.pose_pub.messages[0]
    assert msg.header.frame_id == "map"
    assert msg.pose.pose.position.x == 1.0
    assert math.isclose(2 * math.atan2(msg.pose.pose.orientation.z, msg.pose.pose.orientation.w), 1.5)

    # Pose accepted by slam_toolbox but wrong: the LiDAR no longer fits the walls.
    node.laser_pose = (0.3, 0.0, 0.0)
    manager._execute({"id": 7, "command": "SET_INITIAL_POSE",
                      "initial_pose": {"x": 1.0, "y": -0.5, "yaw": 1.5}})
    assert manager.last_result["state"] == "WARNING", manager.last_result
    assert manager.last_result["details"]["match_ratio"] == 0.0
    assert "2D pose again" in manager.last_result["message"]

    mapping = _manager(tmp_path, "mapping")
    mapping._execute({"id": 5, "command": "SET_INITIAL_POSE",
                      "initial_pose": {"x": 0, "y": 0, "yaw": 0}})
    assert mapping.last_result["state"] == "FAILED"
    no_sub = _manager(tmp_path, "localization")
    no_sub.pose_pub.subscribers = 0
    no_sub._execute({"id": 6, "command": "SET_INITIAL_POSE",
                     "initial_pose": {"x": 0, "y": 0, "yaw": 0}})
    assert "subscriber" in no_sub.last_result["message"]


def test_unknown_command_fails_and_busy_clears(tmp_path):
    manager = _manager(tmp_path, "localization")
    manager._execute({"id": 1, "command": "REBOOT"})
    assert manager.last_result["state"] == "FAILED"
    assert manager.busy is None
    assert os.path.basename(manager.node.posted[-1][0]) == "result"
