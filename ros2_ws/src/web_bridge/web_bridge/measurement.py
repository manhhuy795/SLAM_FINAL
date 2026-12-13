"""Arrival measurement for the Nav2 benchmark (pure Python, no ROS imports).

At SUCCEEDED the bridge takes two snapshots of TF map->base_link, map->odom, and odom->base_link:
  succ    -- the instant the NavigateToPose result arrives (what the goal checker accepted)
  settled -- once /odom shows |vx| < 0.01 m/s and |wz| < 0.02 rad/s for 0.5 s (3 s timeout)
and decomposes the map-frame movement between them into:
  - Odom_Travel_cm: physical base_link motion in odom frame
  - MapOdom_BaseJump_cm/deg: base_link displacement in map caused solely by map->odom changing
  - Decomp_Residual_cm: consistency check ||(Settled - Succ)_map - (R(T_old)*d_odom + d_jump_base)||
Poses are self-estimated (SLAM + odometry), not ground truth.
"""
from __future__ import annotations

from collections import deque
from datetime import datetime, timedelta, timezone
import hashlib
import math
import os
from pathlib import Path
import re
import subprocess

try:
    import yaml
except ImportError:  # pragma: no cover - PyYAML is present on both Windows and Pi
    yaml = None

SETTLE_V_EPS = 0.01  # m/s
SETTLE_W_EPS = 0.02  # rad/s
SETTLE_HOLD_S = 0.5
SETTLE_TIMEOUT_S = 3.0
DRIFT_WINDOW_S = 2.0
HISTORY_S = 5.0
# A map->odom change smaller than this between two history samples is TF noise, not a correction.
CORR_MIN_CM = 0.1
CORR_MIN_DEG = 0.05
RECOVERY_REASONS_MAX_LEN = 200

HCM_TZ = timezone(timedelta(hours=7))  # Asia/Ho_Chi_Minh (fixed UTC+07:00, no DST)

RUN_CONFIG_ENV = ("SLAM_MODE", "USE_EKF", "SLIP_AWARE", "SLIP_AWARE_EFFECTIVE", "AUTO_RELOC", "MAP_NAME", "EXTRA_PAYLOAD_KG")
HASHED_CONFIGS = ("nav2_real.yaml", "slam_localization.yaml", "ekf.yaml")


def format_iso_hcm(dt: datetime | None = None, timespec: str = "milliseconds") -> str:
    """Format a datetime (default: now) as ISO 8601 with explicit +07:00 offset."""
    if dt is None:
        dt = datetime.now(HCM_TZ)
    elif dt.tzinfo is None:
        dt = dt.replace(tzinfo=HCM_TZ)
    else:
        dt = dt.astimezone(HCM_TZ)
    return dt.isoformat(timespec=timespec)


def normalize_iso_hcm(
    value: str | None,
    fallback: datetime | None = None,
    timespec: str = "seconds",
) -> str:
    """Convert an ISO 8601 string (UTC 'Z', offset, or naive) to +07:00."""
    if value:
        try:
            parsed = datetime.fromisoformat(str(value).strip().replace("Z", "+00:00"))
            return format_iso_hcm(parsed, timespec=timespec)
        except ValueError:
            pass
    return format_iso_hcm(fallback, timespec=timespec)


def wall_time_iso() -> str:
    return format_iso_hcm(timespec="milliseconds")


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def se2_inverse(pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return (-c * x - s * y, s * x - c * y, -yaw)


def se2_compose(a, b):
    ax, ay, ayaw = a
    bx, by, byaw = b
    c, s = math.cos(ayaw), math.sin(ayaw)
    return (ax + c * bx - s * by, ay + s * bx + c * by, wrap_angle(ayaw + byaw))


def se2_jump(before, after):
    """(cm, deg) of the relative transform before^-1 * after (map->odom origin displacement)."""
    if before is None or after is None:
        return None, None
    dx, dy, dyaw = se2_compose(se2_inverse(before), after)
    return math.hypot(dx, dy) * 100.0, abs(math.degrees(wrap_angle(dyaw)))


def se2_base_jump(t_old, t_new, p_odom):
    """(cm, deg) of base_link displacement in map caused solely by map->odom changing T_old -> T_new.

    Jump_Base_cm  = ||(T_new o p_odom).xy - (T_old o p_odom).xy|| * 100
    Jump_Base_deg = |wrap(T_new.yaw - T_old.yaw)| in degrees
    """
    if t_old is None or t_new is None or p_odom is None:
        return None, None
    p_old_map = se2_compose(t_old, p_odom)
    p_new_map = se2_compose(t_new, p_odom)
    dist_cm = math.hypot(p_new_map[0] - p_old_map[0], p_new_map[1] - p_old_map[1]) * 100.0
    dyaw_deg = abs(math.degrees(wrap_angle(t_new[2] - t_old[2])))
    return dist_cm, dyaw_deg


def decompose_map_displacement(
    succ_pose,
    settled_pose,
    t_old,
    t_new,
    p_odom_succ=None,
    p_odom_settled=None,
):
    """Decompose (Settled - Succ) in map into odom travel + map->odom base jump + residual.

    Exact vector identity in map frame:
      (T_new o p_odom_settled).xy - (T_old o p_odom_succ).xy
        = [(T_old o p_odom_settled).xy - (T_old o p_odom_succ).xy]    (odom travel rotated into map)
        + [(T_new o p_odom_settled).xy - (T_old o p_odom_settled).xy] (base jump from T_old -> T_new)
    """
    if p_odom_succ is None and t_old is not None and succ_pose is not None:
        p_odom_succ = se2_compose(se2_inverse(t_old), succ_pose)
    if p_odom_settled is None and t_new is not None and settled_pose is not None:
        p_odom_settled = se2_compose(se2_inverse(t_new), settled_pose)

    base_jump_cm, base_jump_deg = se2_base_jump(t_old, t_new, p_odom_settled)

    odom_travel_cm = None
    if p_odom_succ is not None and p_odom_settled is not None:
        odom_travel_cm = math.hypot(
            p_odom_settled[0] - p_odom_succ[0],
            p_odom_settled[1] - p_odom_succ[1],
        ) * 100.0

    decomp_residual_cm = None
    if (
        succ_pose is not None
        and settled_pose is not None
        and t_old is not None
        and t_new is not None
        and p_odom_succ is not None
        and p_odom_settled is not None
    ):
        p_old_at_succ = se2_compose(t_old, p_odom_succ)
        p_old_at_settled = se2_compose(t_old, p_odom_settled)
        p_new_at_settled = se2_compose(t_new, p_odom_settled)
        odom_vec_map_x = p_old_at_settled[0] - p_old_at_succ[0]
        odom_vec_map_y = p_old_at_settled[1] - p_old_at_succ[1]
        jump_vec_x = p_new_at_settled[0] - p_old_at_settled[0]
        jump_vec_y = p_new_at_settled[1] - p_old_at_settled[1]
        map_dx = settled_pose[0] - succ_pose[0]
        map_dy = settled_pose[1] - succ_pose[1]
        decomp_residual_cm = math.hypot(
            map_dx - (odom_vec_map_x + jump_vec_x),
            map_dy - (odom_vec_map_y + jump_vec_y),
        ) * 100.0

    return {
        "map_odom_base_jump_cm": base_jump_cm,
        "map_odom_base_jump_deg": base_jump_deg,
        "odom_travel_cm": odom_travel_cm,
        "decomp_residual_cm": decomp_residual_cm,
    }


def is_yaw_controlled(yaw_goal_tolerance: float | None) -> bool:
    if yaw_goal_tolerance is None:
        return False
    try:
        val = float(yaw_goal_tolerance)
    except (TypeError, ValueError):
        return False
    return math.isfinite(val) and val < (math.pi - 0.01)


class SettleDetector:
    """update() returns None while waiting, then 'settled' or 'timeout' (once decided, sticky)."""

    def __init__(self, start, v_eps=SETTLE_V_EPS, w_eps=SETTLE_W_EPS,
                 hold_s=SETTLE_HOLD_S, timeout_s=SETTLE_TIMEOUT_S):
        self.start = float(start)
        self.v_eps = v_eps
        self.w_eps = w_eps
        self.hold_s = hold_s
        self.timeout_s = timeout_s
        self.still_since = None
        self.result = None
        self.decided_at = None

    def update(self, now, vx, wz, fresh=True):
        if self.result is not None:
            return self.result
        still = (
            fresh
            and vx is not None and wz is not None
            and abs(float(vx)) < self.v_eps
            and abs(float(wz)) < self.w_eps
        )
        if still:
            if self.still_since is None:
                self.still_since = now
        else:
            self.still_since = None
        if still and now - self.still_since >= self.hold_s:
            self.result = "settled"
        elif now - self.start >= self.timeout_s:
            self.result = "timeout"
        if self.result is not None:
            self.decided_at = now
        return self.result

    def elapsed(self, now=None):
        end = self.decided_at if self.decided_at is not None else now
        return None if end is None else max(0.0, end - self.start)


class MapOdomHistory:
    """Ring buffer of (monotonic t, map->odom pose) samples kept for `horizon_s` seconds."""

    def __init__(self, horizon_s=HISTORY_S):
        self.horizon_s = horizon_s
        self._samples = deque()

    def add(self, t, pose):
        if pose is None:
            return
        self._samples.append((float(t), tuple(float(v) for v in pose)))
        while self._samples and t - self._samples[0][0] > self.horizon_s:
            self._samples.popleft()

    def drift_cm(self, now, window_s=DRIFT_WINDOW_S, reference=None):
        """Largest map->odom TF-origin displacement (cm) in [now - window_s, now] from reference."""
        recent = [pose for t, pose in self._samples if now - window_s <= t <= now]
        if reference is None:
            if not recent:
                return None
            reference = recent[-1]
        values = [se2_jump(pose, reference)[0] for pose in recent]
        return max(values) if values else None

    def last_correction_age_s(self, now, min_cm=CORR_MIN_CM, min_deg=CORR_MIN_DEG):
        """Seconds from the newest map->odom correction (consecutive samples differing by more
        than min_cm or min_deg) to `now`; None if the buffer holds no correction."""
        samples = list(self._samples)
        for (_t0, before), (t1, after) in zip(reversed(samples[:-1]), reversed(samples[1:])):
            if t1 > now:
                continue
            cm, deg = se2_jump(before, after)
            if cm > min_cm or deg > min_deg:
                return now - t1
        return None

    def base_drift_cm(self, now, p_odom, window_s=DRIFT_WINDOW_S, reference=None):
        """Largest base_link displacement (cm) in map caused by map->odom over [now - window_s, now]."""
        if p_odom is None:
            return None
        recent = [pose for t, pose in self._samples if now - window_s <= t <= now]
        if reference is None:
            if not recent:
                return None
            reference = recent[-1]
        values = [se2_base_jump(pose, reference, p_odom)[0] for pose in recent]
        values = [v for v in values if v is not None]
        return max(values) if values else None


class RecoveryReasonTracker:
    """Tracks Nav2 recovery behaviors and latest warning/error from /rosout during one leg."""

    WATCHED_NODES = frozenset({"behavior_server", "bt_navigator", "controller_server"})
    _BEHAVIOR_PATTERNS = (
        ("spin", re.compile(r"\brunning spin\b|\bturning\b.*\bspin\b|\bspin failed\b", re.I)),
        ("backup", re.compile(r"\brunning backup\b|\bbackup failed\b|\bbackup completed\b", re.I)),
        ("wait", re.compile(r"\brunning wait\b|\bwait completed\b", re.I)),
        ("clear_costmap", re.compile(r"\bclear(?:ing)?\b.*costmap|\bclear_entirely\b", re.I)),
    )

    def __init__(self, max_len: int = RECOVERY_REASONS_MAX_LEN):
        self.max_len = int(max_len)
        self.reset()

    def reset(self):
        self._behaviors: dict[str, int] = {}
        self._last_error: str | None = None

    @classmethod
    def _normalize_node(cls, name: str | None) -> str:
        raw = str(name or "").strip().lstrip("/")
        if not raw:
            return ""
        # Handle namespaces or sub-loggers like "local_costmap.local_costmap" or "controller_server.rclcpp"
        head = raw.split("/")[-1].split(".")[0]
        return head

    def record(self, node_name: str | None, level: int, msg: str | None):
        node = self._normalize_node(node_name)
        text = " ".join(str(msg or "").split())
        if not text:
            return
        # Accept behavior_server, bt_navigator, controller_server (plus local/global costmap clear logs)
        is_costmap_clear = node in {"local_costmap", "global_costmap"} and "clear" in text.lower()
        if node not in self.WATCHED_NODES and not is_costmap_clear:
            return

        # Count behavior invocations (avoid double-counting start + completion for the same behavior)
        low = text.lower()
        if "running spin" in low:
            self._behaviors["spin"] = self._behaviors.get("spin", 0) + 1
        elif "running backup" in low:
            self._behaviors["backup"] = self._behaviors.get("backup", 0) + 1
        elif "running wait" in low:
            self._behaviors["wait"] = self._behaviors.get("wait", 0) + 1
        elif "clear" in low and "costmap" in low:
            self._behaviors["clear_costmap"] = self._behaviors.get("clear_costmap", 0) + 1
        else:
            for bname, pat in self._BEHAVIOR_PATTERNS:
                if pat.search(text) and bname not in self._behaviors:
                    self._behaviors[bname] = 1
                    break

        # ROS 2 rcl_interfaces/Log levels: DEBUG=10, INFO=20, WARN=30, ERROR=40, FATAL=50
        if int(level or 0) >= 30:
            self._last_error = f"{node}: {text}"

    def summary(self) -> str | None:
        parts = []
        if self._behaviors:
            b_str = ",".join(f"{k}({v})" for k, v in self._behaviors.items())
            parts.append(f"behaviors=[{b_str}]")
        if self._last_error:
            parts.append(f"last_err={self._last_error}")
        if not parts:
            return None
        joined = "; ".join(parts)
        if len(joined) <= self.max_len:
            return joined
        return joined[: self.max_len - 3].rstrip() + "..."


def consistent_map_pose(map_odom, odom_pose, chain_pose=None):
    """map->base_link for a snapshot, consistent with the map->odom it is stored with.

    slam_toolbox stamps map->odom ahead of time (scan stamp + transform_timeout), so a single
    lookup_transform(map, base_link, Time()) resolves to an older map->odom than a direct
    lookup of map->odom: after a correction the two disagree by the whole correction
    (Decomp_Residual > 0). Composing the two direct lookups keeps pose == map_odom o odom_pose.
    Returns (pose, source) with source "composed", "chain" (fallback) or None.
    """
    if map_odom is not None and odom_pose is not None:
        return se2_compose(map_odom, odom_pose), "composed"
    if chain_pose is not None:
        return tuple(chain_pose), "chain"
    return None, None


def make_snapshot(map_pose, map_odom, vx, wz, ros_stamp, wall_time, odom_pose=None,
                  map_odom_stamp_s=None, odom_stamp_s=None, tf_source=None):
    """map_pose/map_odom/odom_pose: (x, y, yaw) tuples or None; *_stamp_s: TF header stamps (s)."""
    def pose_dict(pose):
        if pose is None:
            return None
        return {"x": float(pose[0]), "y": float(pose[1]), "yaw": float(pose[2])}

    return {
        "pose": pose_dict(map_pose),
        "map_odom": pose_dict(map_odom),
        "odom_pose": pose_dict(odom_pose),
        "vx": None if vx is None else float(vx),
        "wz": None if wz is None else float(wz),
        "ros_stamp": ros_stamp,
        "wall_time": wall_time,
        "map_odom_stamp_s": map_odom_stamp_s,
        "odom_stamp_s": odom_stamp_s,
        "map_odom_stamp_lead_s": (
            map_odom_stamp_s - odom_stamp_s
            if map_odom_stamp_s is not None and odom_stamp_s is not None else None
        ),
        "tf_source": tf_source,
    }


def _tuple(pose_dict):
    if not pose_dict:
        return None
    return (pose_dict["x"], pose_dict["y"], pose_dict["yaw"])


def build_arrival(
    succ,
    settled=None,
    settle_s=None,
    settle_timeout=None,
    drift_2s_cm=None,
    base_drift_2s_cm=None,
    run_config=None,
    recovery_reasons=None,
    last_map_odom_corr_age_s=None,
):
    t_old = _tuple(succ.get("map_odom"))
    t_new = _tuple((settled or {}).get("map_odom"))
    succ_pose = _tuple(succ.get("pose"))
    settled_pose = _tuple((settled or {}).get("pose"))
    p_odom_succ = _tuple(succ.get("odom_pose"))
    p_odom_settled = _tuple((settled or {}).get("odom_pose"))

    tf_jump_cm, tf_jump_deg = se2_jump(t_old, t_new)
    decomp = decompose_map_displacement(
        succ_pose,
        settled_pose,
        t_old,
        t_new,
        p_odom_succ=p_odom_succ,
        p_odom_settled=p_odom_settled,
    )

    settle_yaw_change_deg = None
    if succ_pose is not None and settled_pose is not None:
        settle_yaw_change_deg = abs(math.degrees(wrap_angle(settled_pose[2] - succ_pose[2])))

    if recovery_reasons is not None:
        recovery_reasons = str(recovery_reasons).strip()
        if len(recovery_reasons) > RECOVERY_REASONS_MAX_LEN:
            recovery_reasons = recovery_reasons[: RECOVERY_REASONS_MAX_LEN - 3].rstrip() + "..."
        if not recovery_reasons:
            recovery_reasons = None

    return {
        "succ": succ,
        "settled": settled,
        "settle_s": settle_s,
        "settle_timeout": settle_timeout,
        # Renamed TF-origin metrics (kept legacy aliases below for compatibility)
        "map_odom_tf_jump_cm": tf_jump_cm,
        "map_odom_tf_jump_deg": tf_jump_deg,
        "map_odom_tf_drift_2s_cm": drift_2s_cm,
        "map_odom_jump_cm": tf_jump_cm,
        "map_odom_jump_deg": tf_jump_deg,
        "map_odom_drift_2s_cm": drift_2s_cm,
        # New base_link-referenced displacement & decomposition metrics
        "map_odom_base_jump_cm": decomp["map_odom_base_jump_cm"],
        "map_odom_base_jump_deg": decomp["map_odom_base_jump_deg"],
        "map_odom_base_drift_2s_cm": base_drift_2s_cm,
        "odom_travel_cm": decomp["odom_travel_cm"],
        "decomp_residual_cm": decomp["decomp_residual_cm"],
        "settle_yaw_change_deg": settle_yaw_change_deg,
        # TF timing at SUCCEEDED (P0): map->odom stamp, its lead over odom->base_link, the age of
        # the newest map->odom correction, and whether the pose was composed or chain-looked-up.
        "map_odom_stamp_s": succ.get("map_odom_stamp_s"),
        "map_odom_stamp_lead_s": succ.get("map_odom_stamp_lead_s"),
        "last_map_odom_corr_age_s": last_map_odom_corr_age_s,
        "tf_pose_source": succ.get("tf_source"),
        "recovery_reasons": recovery_reasons,
        "run_config": run_config,
    }


def _sha256(path):
    try:
        return hashlib.sha256(Path(path).read_bytes()).hexdigest()
    except OSError:
        return None


def get_git_info(repo_dir) -> dict:
    """Return {git_sha, git_dirty, git_reason}; never leaves git_sha as None."""
    if not repo_dir or not Path(repo_dir).exists():
        return {"git_sha": "unknown", "git_dirty": None, "git_reason": "repo_dir not found"}
    try:
        out = subprocess.run(
            ["git", "rev-parse", "HEAD"],
            cwd=str(repo_dir),
            capture_output=True,
            text=True,
            timeout=2.0,
            check=False,
        )
    except OSError as exc:
        return {"git_sha": "unknown", "git_dirty": None, "git_reason": f"git unavailable: {exc}"}
    except subprocess.SubprocessError as exc:
        return {"git_sha": "unknown", "git_dirty": None, "git_reason": f"git failed: {exc}"}

    sha = out.stdout.strip()
    if out.returncode != 0 or not sha:
        reason = out.stderr.strip() or f"git rev-parse exited {out.returncode}"
        return {"git_sha": "unknown", "git_dirty": None, "git_reason": reason}

    dirty = None
    try:
        st = subprocess.run(
            ["git", "status", "--porcelain"],
            cwd=str(repo_dir),
            capture_output=True,
            text=True,
            timeout=2.0,
            check=False,
        )
        if st.returncode == 0:
            dirty = bool(st.stdout.strip())
    except (OSError, subprocess.SubprocessError):
        dirty = None

    return {"git_sha": sha, "git_dirty": dirty, "git_reason": None}


def _load_yaml_dict(path: Path) -> dict | None:
    if yaml is None or not path.is_file():
        return None
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
        return data if isinstance(data, dict) else None
    except Exception:
        return None


def read_nav2_yaml_params(bringup_dir) -> dict | None:
    if not bringup_dir:
        return None
    data = _load_yaml_dict(Path(bringup_dir) / "nav2_real.yaml")
    if not data:
        return None
    cs = (data.get("controller_server") or {}).get("ros__parameters") or {}
    gc_plugins = cs.get("goal_checker_plugins") or ["general_goal_checker"]
    gc_key = gc_plugins[0] if isinstance(gc_plugins, list) and gc_plugins else "general_goal_checker"
    gc = cs.get(gc_key) or {}
    ctrl_plugins = cs.get("controller_plugins") or ["FollowPath"]
    ctrl_key = ctrl_plugins[0] if isinstance(ctrl_plugins, list) and ctrl_plugins else "FollowPath"
    ctrl = cs.get(ctrl_key) or {}
    return {
        "xy_goal_tolerance": gc.get("xy_goal_tolerance"),
        "yaw_goal_tolerance": gc.get("yaw_goal_tolerance"),
        "goal_checker_stateful": gc.get("stateful"),
        "goal_checker_plugin": gc.get("plugin"),
        "controller_plugin": ctrl.get("plugin"),
        "min_approach_linear_velocity": ctrl.get("min_approach_linear_velocity"),
        "desired_linear_vel": ctrl.get("desired_linear_vel"),
        "source": "nav2_real.yaml",
    }


def read_slam_yaml_params(bringup_dir, slam_mode: str | None = "localization") -> dict | None:
    if not bringup_dir:
        return None
    filename = "slam_real.yaml" if str(slam_mode or "").lower() == "mapping" else "slam_localization.yaml"
    data = _load_yaml_dict(Path(bringup_dir) / filename)
    if not data:
        return None
    sp = (data.get("slam_toolbox") or {}).get("ros__parameters") or {}
    return {
        "mode": sp.get("mode"),
        "minimum_travel_distance": sp.get("minimum_travel_distance"),
        "minimum_travel_heading": sp.get("minimum_travel_heading"),
        "do_loop_closing": sp.get("do_loop_closing"),
        "source": filename,
    }


IMU_STALE_S = 1.0


def imu_health(last_imu_monotonic, now, required, timeout=IMU_STALE_S) -> dict:
    """Heartbeat fields for the /imu/data stream the EKF fuses (None age = never received)."""
    age = None if last_imu_monotonic is None else max(0.0, now - last_imu_monotonic)
    return {
        "imu_required": bool(required),
        "imu_status": "ONLINE" if age is not None and age <= timeout else "OFFLINE",
        "imu_age_ms": None if age is None else round(age * 1000.0, 1),
    }


def _flag_on(val) -> bool:
    return str(val if val is not None else "").strip().lower() in {"1", "true", "yes"}


def evaluate_config_flags(
    use_ekf,
    slip_aware,
    auto_reloc=None,
    slip_aware_effective_env=None,
    runtime_topics: dict | None = None,
) -> dict:
    """Compute effective flags, warnings, and canonical config_label from effective flags."""
    warnings: list[str] = []
    use_ekf_decl = _flag_on(use_ekf)
    slip_decl = _flag_on(slip_aware)
    auto_reloc_decl = _flag_on(auto_reloc)

    if slip_decl and not use_ekf_decl:
        warnings.append(
            "SLIP_AWARE=1 has no effect when USE_EKF=0 (slip_aware_odom and EKF are not running); "
            "slip_aware_effective forced to False."
        )

    if slip_aware_effective_env is not None and str(slip_aware_effective_env).strip() != "":
        slip_eff = _flag_on(slip_aware_effective_env) and use_ekf_decl
    else:
        slip_eff = bool(use_ekf_decl and slip_decl)

    ekf_eff = use_ekf_decl
    auto_reloc_eff = auto_reloc_decl
    imu_ok = None

    if isinstance(runtime_topics, dict):
        slip_pubs = runtime_topics.get("odom_slip_aware_publishers")
        slip_subs = runtime_topics.get("odom_slip_aware_subscribers")
        if use_ekf_decl and slip_pubs is not None and slip_subs is not None:
            if int(slip_pubs) == 0 or int(slip_subs) == 0:
                warnings.append(
                    f"USE_EKF=1 declared but /odom_slip_aware has publishers={slip_pubs}, "
                    f"subscribers={slip_subs} (EKF pipeline inactive)."
                )
                ekf_eff = False
                slip_eff = False
        if use_ekf_decl and "imu_age_s" in runtime_topics:
            imu_age = runtime_topics.get("imu_age_s")
            imu_ok = imu_age is not None and float(imu_age) <= IMU_STALE_S
            if not imu_ok:
                warnings.append(
                    "USE_EKF=1 but /imu/data is silent ("
                    + ("never received" if imu_age is None else f"{float(imu_age):.1f} s")
                    + "): the EKF runs on wheel odometry only and slip-aware falls back. "
                    "Reset the ESP32 with the robot standing still, then check the MPU6050 wiring."
                )
                slip_eff = False
        reloc_pubs = runtime_topics.get("localization_health_publishers")
        if auto_reloc_decl and reloc_pubs is not None and int(reloc_pubs) == 0:
            warnings.append(
                "AUTO_RELOC=1 declared but /localization/health has 0 publishers "
                "(relocalization_monitor not running)."
            )
            auto_reloc_eff = False

    if not ekf_eff and not slip_eff and not auto_reloc_eff:
        label = "A_baseline"
    elif ekf_eff and not slip_eff and not auto_reloc_eff:
        label = "B_ekf"
    elif ekf_eff and slip_eff and not auto_reloc_eff:
        label = "C_ekf_slip"
    else:
        label = "custom"
    if imu_ok is False:
        label = "custom"  # not comparable with B/C runs, which fuse the gyro

    return {
        "use_ekf_effective": ekf_eff,
        "slip_aware_effective": slip_eff,
        "auto_reloc_effective": auto_reloc_eff,
        "config_label": label,
        "config_warnings": warnings,
        "imu_ok": imu_ok,
    }


def collect_run_config(env=None, bringup_dir=None, runtime_topics: dict | None = None):
    """Snapshot of the launch configuration exported by start_robot.sh, for summary.json."""
    env = os.environ if env is None else env
    bringup_dir = bringup_dir or env.get("AMR_BRINGUP_DIR")
    config = {key: env.get(key) for key in RUN_CONFIG_ENV}
    git_info = get_git_info(bringup_dir) if bringup_dir else {
        "git_sha": "unknown",
        "git_dirty": None,
        "git_reason": "AMR_BRINGUP_DIR not set",
    }
    config["git_sha"] = git_info["git_sha"]
    config["git_dirty"] = git_info["git_dirty"]
    if git_info.get("git_reason"):
        config["git_reason"] = git_info["git_reason"]
    config["config_sha256"] = {
        name: (_sha256(Path(bringup_dir) / name) if bringup_dir else None)
        for name in HASHED_CONFIGS
    }
    nav2_params = read_nav2_yaml_params(bringup_dir)
    slam_params = read_slam_yaml_params(bringup_dir, slam_mode=config.get("SLAM_MODE"))
    if nav2_params is not None:
        config["nav2_params"] = nav2_params
        config["yaw_goal_tolerance"] = nav2_params.get("yaw_goal_tolerance")
        config["yaw_controlled"] = is_yaw_controlled(nav2_params.get("yaw_goal_tolerance"))
    if slam_params is not None:
        config["slam_params"] = slam_params

    if runtime_topics is not None:
        config["runtime_topics"] = dict(runtime_topics)

    flag_eval = evaluate_config_flags(
        use_ekf=config.get("USE_EKF"),
        slip_aware=config.get("SLIP_AWARE"),
        auto_reloc=config.get("AUTO_RELOC"),
        slip_aware_effective_env=config.get("SLIP_AWARE_EFFECTIVE"),
        runtime_topics=runtime_topics,
    )
    config.update(flag_eval)
    return config
