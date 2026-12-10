from __future__ import annotations

import csv
import json
import math
import os
import re
import subprocess
import sys
import threading
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Any

try:
    import yaml
except ImportError:  # pragma: no cover
    yaml = None


REPO_ROOT = Path(__file__).resolve().parents[4]
DEFAULT_BENCHMARK_DIR = Path(
    os.getenv("NAV_BENCHMARK_DIR", str(REPO_ROOT / "logs" / "benchmarks"))
)
RUN_ID_RE = re.compile(r"^[A-Za-z0-9_-]{4,96}$")
STATION_ORDER = ["HOME", "CENTER", "CENTER (+)", "DE_DO_1", "DE_DO_2", "DE_DO_3"]
STATION_COLORS = {
    "HOME": "#16a34a",
    "CENTER": "#2563eb",
    "CENTER (+)": "#2563eb",
    "DE_DO_1": "#ea580c",
    "DE_DO_2": "#ca8a04",
    "DE_DO_3": "#9333ea",
}
_PLOT_LOCK = threading.Lock()
HCM_TZ = timezone(timedelta(hours=7))  # Asia/Ho_Chi_Minh (fixed UTC+07:00)
RECOVERY_REASONS_MAX_LEN = 200

# arrivals.csv: the first 13 columns are the original format (kept for old readers).
# Err_cm / Actual_X / Actual_Y = the SETTLED pose when the bridge measured one (see
# docs/nav_benchmark.md); Succ_* is the pose at the instant Nav2 returned SUCCEEDED.
LEGACY_COLUMNS = [
    "Index", "Station", "Stage", "State", "Target_X", "Target_Y", "Actual_X", "Actual_Y",
    "dX_cm", "dY_cm", "Err_cm", "Time_s", "Recoveries",
]
# (CSV column, row key, decimals or None for text/bool)
MEASUREMENT_COLUMNS = [
    ("Wall_Time", "wall_time", None),
    ("Ros_Stamp", "ros_stamp", 3),
    ("Target_Yaw", "target_yaw", 3),
    ("Yaw_Controlled", "yaw_controlled", None),
    ("Succ_X", "succ_x", 3),
    ("Succ_Y", "succ_y", 3),
    ("Succ_Yaw", "succ_yaw", 3),
    ("Succ_Err_cm", "succ_err_cm", 2),
    ("Succ_V", "succ_v", 3),
    ("Settled_X", "settled_x", 3),
    ("Settled_Y", "settled_y", 3),
    ("Settled_Yaw", "settled_yaw", 3),
    ("Settled_Err_cm", "settled_err_cm", 2),
    ("Settled_YawErr_deg", "settled_yaw_err_deg", 2),
    ("Settle_YawChange_deg", "settle_yaw_change_deg", 2),
    ("Settle_s", "settle_s", 2),
    ("Settle_Timeout", "settle_timeout", None),
    ("MapOdom_TfJump_cm", "map_odom_tf_jump_cm", 2),
    ("MapOdom_TfJump_deg", "map_odom_tf_jump_deg", 2),
    ("MapOdom_TfDrift_2s_cm", "map_odom_tf_drift_2s_cm", 2),
    ("MapOdom_BaseJump_cm", "map_odom_base_jump_cm", 2),
    ("MapOdom_BaseJump_deg", "map_odom_base_jump_deg", 2),
    ("MapOdom_BaseDrift_2s_cm", "map_odom_base_drift_2s_cm", 2),
    ("Odom_Travel_cm", "odom_travel_cm", 2),
    ("Decomp_Residual_cm", "decomp_residual_cm", 2),
    ("Recovery_Reasons", "recovery_reasons", None),
    ("Pose_Source", "pose_source", None),
    ("GT_X", "gt_x", 3),
    ("GT_Y", "gt_y", 3),
    # P0 (appended so every older column keeps its position): map->odom header stamp at
    # SUCCEEDED, its lead over odom->base_link (slam_toolbox future stamp), age of the newest
    # map->odom correction, and "composed" / "chain" for how map->base_link was built.
    ("MapOdom_Stamp_s", "map_odom_stamp_s", 3),
    ("MapOdom_Stamp_Lead_s", "map_odom_stamp_lead_s", 3),
    ("MapOdom_LastCorr_Age_s", "last_map_odom_corr_age_s", 2),
    ("TF_Pose_Source", "tf_pose_source", None),
]

# Legacy CSV column names from runs prior to BaseJump split (e.g. nav_20261209_235002).
_LEGACY_CSV_ALIASES = {
    "map_odom_tf_jump_cm": ("MapOdom_TfJump_cm", "MapOdom_Jump_cm"),
    "map_odom_tf_jump_deg": ("MapOdom_TfJump_deg", "MapOdom_Jump_deg"),
    "map_odom_tf_drift_2s_cm": ("MapOdom_TfDrift_2s_cm", "MapOdom_Drift_2s_cm"),
}
_BOOL_KEYS = frozenset({"settle_timeout", "yaw_controlled"})


def format_iso_hcm(dt: datetime | None = None, timespec: str = "seconds") -> str:
    """Unified ISO 8601 formatter with explicit +07:00 (Asia/Ho_Chi_Minh) offset."""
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
) -> str | None:
    """Convert any ISO 8601 timestamp (including UTC 'Z' or naive) to +07:00."""
    if value:
        try:
            parsed = datetime.fromisoformat(str(value).strip().replace("Z", "+00:00"))
            return format_iso_hcm(parsed, timespec=timespec)
        except ValueError:
            pass
    return format_iso_hcm(fallback, timespec=timespec) if fallback is not None else None


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def is_yaw_controlled(yaw_goal_tolerance: float | None) -> bool:
    if yaw_goal_tolerance is None:
        return False
    try:
        val = float(yaw_goal_tolerance)
    except (TypeError, ValueError):
        return False
    return math.isfinite(val) and val < (math.pi - 0.01)


def _safe_slug(value: str, fallback: str = "run") -> str:
    cleaned = re.sub(r"[^A-Za-z0-9_-]+", "_", str(value or "").strip()).strip("_")
    return (cleaned[:40] or fallback)


def _to_float(val: Any) -> float | None:
    if val is None or val == "":
        return None
    try:
        num = float(val)
    except (TypeError, ValueError):
        return None
    return num if math.isfinite(num) else None


def _to_int(val: Any, default: int = 0) -> int:
    try:
        return int(val)
    except (TypeError, ValueError):
        return default


def _format_cell(value: Any, digits: int | None) -> Any:
    if value is None or value == "":
        return ""
    if digits is None:
        return value
    num = _to_float(value)
    return f"{num:.{digits}f}" if num is not None else ""


def _parse_bool(value: Any) -> bool | None:
    if isinstance(value, bool):
        return value
    text = str(value or "").strip().lower()
    if text in {"true", "1", "yes"}:
        return True
    if text in {"false", "0", "no"}:
        return False
    return None


def _flag_on(value: Any) -> bool:
    return str(value if value is not None else "").strip().lower() in {"1", "true", "yes"}


def _run_timestamp(started_at: str | None, fallback: datetime) -> datetime:
    if started_at:
        try:
            parsed = datetime.fromisoformat(str(started_at).strip().replace("Z", "+00:00"))
            if parsed.tzinfo is not None:
                return parsed.astimezone(HCM_TZ)
            return parsed.replace(tzinfo=HCM_TZ)
        except ValueError:
            pass
    return fallback.astimezone(HCM_TZ) if fallback.tzinfo else fallback.replace(tzinfo=HCM_TZ)


def _base_stage_name(stage: str | None) -> str | None:
    if not stage:
        return None
    return re.sub(r"\s*\(\d+/\d+\)\s*$", "", str(stage).strip()) or None


def _percentile(sorted_vals: list[float], pct: float) -> float | None:
    if not sorted_vals:
        return None
    if len(sorted_vals) == 1:
        return sorted_vals[0]
    k = (len(sorted_vals) - 1) * (pct / 100.0)
    f = math.floor(k)
    c = math.ceil(k)
    if f == c:
        return sorted_vals[int(k)]
    return sorted_vals[f] * (c - k) + sorted_vals[c] * (k - f)


def get_git_info(repo_root: Path | None = None) -> dict[str, Any]:
    """Read git HEAD sha and dirty state from repo_root; never returns None for git_sha."""
    target = Path(repo_root) if repo_root is not None else REPO_ROOT
    if not target.exists():
        return {"git_sha": "unknown", "git_dirty": None, "git_reason": "repo root not found"}
    try:
        out = subprocess.run(
            ["git", "rev-parse", "HEAD"],
            cwd=str(target),
            capture_output=True,
            text=True,
            timeout=2.0,
            check=False,
        )
    except (OSError, subprocess.SubprocessError) as exc:
        return {"git_sha": "unknown", "git_dirty": None, "git_reason": f"git unavailable: {exc}"}

    sha = out.stdout.strip()
    if out.returncode != 0 or not sha:
        reason = out.stderr.strip() or f"git rev-parse exited {out.returncode}"
        return {"git_sha": "unknown", "git_dirty": None, "git_reason": reason}

    dirty: bool | None = None
    try:
        st = subprocess.run(
            ["git", "status", "--porcelain"],
            cwd=str(target),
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


def _load_yaml_dict(path: Path) -> dict[str, Any] | None:
    if yaml is None or not path.is_file():
        return None
    try:
        loaded = yaml.safe_load(path.read_text(encoding="utf-8"))
        return loaded if isinstance(loaded, dict) else None
    except Exception:
        return None


def read_nav2_yaml_params(bringup_dir: Path | None = None) -> dict[str, Any] | None:
    folder = Path(bringup_dir) if bringup_dir is not None else (REPO_ROOT / "pi_bringup")
    data = _load_yaml_dict(folder / "nav2_real.yaml")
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


def read_slam_yaml_params(
    bringup_dir: Path | None = None,
    slam_mode: str | None = "localization",
) -> dict[str, Any] | None:
    folder = Path(bringup_dir) if bringup_dir is not None else (REPO_ROOT / "pi_bringup")
    filename = "slam_real.yaml" if str(slam_mode or "").lower() == "mapping" else "slam_localization.yaml"
    data = _load_yaml_dict(folder / filename)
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


def evaluate_config_flags(
    use_ekf: Any,
    slip_aware: Any,
    auto_reloc: Any = None,
    slip_aware_effective_env: Any = None,
    runtime_topics: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Derive effective flags, warnings, and canonical config_label from effective state."""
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

    return {
        "use_ekf_effective": ekf_eff,
        "slip_aware_effective": slip_eff,
        "auto_reloc_effective": auto_reloc_eff,
        "config_label": label,
        "config_warnings": warnings,
    }


def enrich_run_config(
    raw_config: dict[str, Any] | None,
    repo_root: Path | None = None,
    bringup_dir: Path | None = None,
) -> dict[str, Any]:
    """Ensure git_sha/git_dirty, Nav2/SLAM params, yaw_controlled, and effective flags are populated."""
    cfg: dict[str, Any] = dict(raw_config) if isinstance(raw_config, dict) else {}
    target_root = Path(repo_root) if repo_root is not None else REPO_ROOT
    target_bringup = Path(bringup_dir) if bringup_dir is not None else (target_root / "pi_bringup")

    sha = cfg.get("git_sha")
    if not sha or str(sha).strip().lower() == "unknown":
        git_info = get_git_info(target_root)
        cfg["git_sha"] = git_info["git_sha"]
        cfg["git_dirty"] = git_info["git_dirty"]
        if git_info.get("git_reason"):
            cfg["git_reason"] = git_info["git_reason"]
        else:
            cfg.pop("git_reason", None)
    elif "git_dirty" not in cfg:
        git_info = get_git_info(target_root)
        cfg["git_dirty"] = git_info["git_dirty"]

    if not cfg.get("nav2_params"):
        nav2_params = read_nav2_yaml_params(target_bringup)
        if nav2_params is not None:
            cfg["nav2_params"] = nav2_params
    nav2_params = cfg.get("nav2_params") or {}
    if cfg.get("yaw_goal_tolerance") is None and nav2_params.get("yaw_goal_tolerance") is not None:
        cfg["yaw_goal_tolerance"] = nav2_params["yaw_goal_tolerance"]
    cfg["yaw_controlled"] = is_yaw_controlled(cfg.get("yaw_goal_tolerance"))

    if not cfg.get("slam_params"):
        slam_params = read_slam_yaml_params(target_bringup, slam_mode=cfg.get("SLAM_MODE"))
        if slam_params is not None:
            cfg["slam_params"] = slam_params

    # Only compute config_label & effective flags when launch env flags exist (or preserve existing).
    has_env_flags = any(
        cfg.get(k) is not None for k in ("USE_EKF", "SLIP_AWARE", "AUTO_RELOC", "SLIP_AWARE_EFFECTIVE")
    )
    if has_env_flags or cfg.get("runtime_topics") is not None:
        eval_res = evaluate_config_flags(
            use_ekf=cfg.get("USE_EKF"),
            slip_aware=cfg.get("SLIP_AWARE"),
            auto_reloc=cfg.get("AUTO_RELOC"),
            slip_aware_effective_env=cfg.get("SLIP_AWARE_EFFECTIVE"),
            runtime_topics=cfg.get("runtime_topics"),
        )
        cfg.update(eval_res)
    else:
        cfg.setdefault("slip_aware_effective", False)
        cfg.setdefault("config_warnings", [])
        cfg.setdefault("config_label", "custom")

    return cfg


def _prepare_rows(
    rows: list[dict[str, Any]],
    run_config: dict[str, Any],
) -> list[dict[str, Any]]:
    default_yaw_ctrl = bool(run_config.get("yaw_controlled", False))
    prepared: list[dict[str, Any]] = []
    for raw in rows:
        r = dict(raw)
        # Map legacy map_odom_jump_* fields into renamed map_odom_tf_* fields if needed
        if r.get("map_odom_tf_jump_cm") is None and r.get("map_odom_jump_cm") is not None:
            r["map_odom_tf_jump_cm"] = r["map_odom_jump_cm"]
        if r.get("map_odom_tf_jump_deg") is None and r.get("map_odom_jump_deg") is not None:
            r["map_odom_tf_jump_deg"] = r["map_odom_jump_deg"]
        if r.get("map_odom_tf_drift_2s_cm") is None and r.get("map_odom_drift_2s_cm") is not None:
            r["map_odom_tf_drift_2s_cm"] = r["map_odom_drift_2s_cm"]

        if r.get("wall_time"):
            r["wall_time"] = normalize_iso_hcm(r["wall_time"], timespec="milliseconds")

        yaw_ctrl = r.get("yaw_controlled")
        if yaw_ctrl is None:
            yaw_ctrl = default_yaw_ctrl
        else:
            yaw_ctrl = bool(yaw_ctrl)
        r["yaw_controlled"] = yaw_ctrl

        succ_yaw = _to_float(r.get("succ_yaw"))
        settled_yaw = _to_float(r.get("settled_yaw"))
        target_yaw = _to_float(r.get("target_yaw"))

        if r.get("settle_yaw_change_deg") is None and succ_yaw is not None and settled_yaw is not None:
            r["settle_yaw_change_deg"] = round(abs(math.degrees(wrap_angle(settled_yaw - succ_yaw))), 2)

        if yaw_ctrl:
            if r.get("settled_yaw_err_deg") is None and settled_yaw is not None and target_yaw is not None:
                r["settled_yaw_err_deg"] = round(abs(math.degrees(wrap_angle(settled_yaw - target_yaw))), 2)
        else:
            # Never populate or average yaw error when Nav2 is not controlling yaw.
            r["settled_yaw_err_deg"] = None

        reasons = r.get("recovery_reasons")
        if reasons is not None:
            text = " ".join(str(reasons).split())
            if len(text) > RECOVERY_REASONS_MAX_LEN:
                text = text[: RECOVERY_REASONS_MAX_LEN - 3].rstrip() + "..."
            r["recovery_reasons"] = text or None

        prepared.append(r)
    return prepared


def _group_stats(rows: list[dict[str, Any]], tolerance_cm: float) -> dict[str, Any]:
    total = len(rows)
    succeeded = sum(1 for r in rows if str(r.get("state", "")).upper() == "SUCCEEDED")
    failed = total - succeeded
    ok_rows = [r for r in rows if str(r.get("state", "")).upper() == "SUCCEEDED"]
    # Accuracy only means something for legs that arrived: a FAILED leg's "error" is the
    # distance from where the robot gave up (e.g. 149.8 cm) and would swamp mean/RMSE.
    errs = [e for r in ok_rows if (e := _to_float(r.get("err_cm"))) is not None]
    times = [t for r in rows if (t := _to_float(r.get("time_s"))) is not None]
    ok_times = [t for r in ok_rows if (t := _to_float(r.get("time_s"))) is not None]
    recs = [_to_int(r.get("recoveries"), 0) for r in rows]

    sorted_errs = sorted(errs)
    mean_err = (sum(errs) / len(errs)) if errs else None
    rmse = math.sqrt(sum(e * e for e in errs) / len(errs)) if errs else None
    std_err = (
        math.sqrt(sum((e - mean_err) ** 2 for e in errs) / (len(errs) - 1))  # sample std
        if len(errs) > 1 and mean_err is not None
        else None
    )
    within_tol = sum(1 for e in errs if e <= tolerance_cm)
    zero_rec = sum(1 for c in recs if c == 0)

    # Yaw error stats: computed ONLY when Yaw_Controlled == True.
    yaw_errs = [
        y
        for r in ok_rows
        if r.get("yaw_controlled") is True
        and (y := _to_float(r.get("settled_yaw_err_deg"))) is not None
    ]
    sorted_yaw_errs = sorted(yaw_errs)

    yaw_changes = [
        y for r in ok_rows if (y := _to_float(r.get("settle_yaw_change_deg"))) is not None
    ]
    base_jumps = [
        v for r in ok_rows if (v := _to_float(r.get("map_odom_base_jump_cm"))) is not None
    ]
    odom_travels = [
        v for r in ok_rows if (v := _to_float(r.get("odom_travel_cm"))) is not None
    ]
    residuals = [
        v for r in ok_rows if (v := _to_float(r.get("decomp_residual_cm"))) is not None
    ]

    return {
        "total_legs": total,
        "succeeded": succeeded,
        "failed": failed,
        "success_rate_pct": round((succeeded / total) * 100.0, 2) if total else 0.0,
        "mean_err_cm": round(mean_err, 2) if mean_err is not None else None,
        "rmse_cm": round(rmse, 2) if rmse is not None else None,
        "std_err_cm": round(std_err, 2) if std_err is not None else None,
        "median_err_cm": (
            round(_percentile(sorted_errs, 50.0), 2) if sorted_errs else None
        ),
        "p95_err_cm": (
            round(_percentile(sorted_errs, 95.0), 2) if sorted_errs else None
        ),
        "max_err_cm": round(max(errs), 2) if errs else None,
        "within_tolerance_count": within_tol,
        "within_tolerance_pct": (
            round((within_tol / len(errs)) * 100.0, 2) if errs else 0.0
        ),
        "tolerance_cm": round(float(tolerance_cm), 2),
        "mean_time_s": round(sum(ok_times) / len(ok_times), 2) if ok_times else None,
        "total_time_s": round(sum(times), 2) if times else 0.0,
        "total_recoveries": sum(recs),
        "zero_recovery_legs": zero_rec,
        "zero_recovery_pct": round((zero_rec / total) * 100.0, 2) if total else 0.0,
        "mean_yaw_err_deg": round(sum(yaw_errs) / len(yaw_errs), 2) if yaw_errs else None,
        "p95_yaw_err_deg": round(_percentile(sorted_yaw_errs, 95.0), 2) if sorted_yaw_errs else None,
        "max_yaw_err_deg": round(max(yaw_errs), 2) if yaw_errs else None,
        "mean_settle_yaw_change_deg": (
            round(sum(yaw_changes) / len(yaw_changes), 2) if yaw_changes else None
        ),
        "max_settle_yaw_change_deg": round(max(yaw_changes), 2) if yaw_changes else None,
        "mean_base_jump_cm": round(sum(base_jumps) / len(base_jumps), 2) if base_jumps else None,
        "max_base_jump_cm": round(max(base_jumps), 2) if base_jumps else None,
        "mean_odom_travel_cm": (
            round(sum(odom_travels) / len(odom_travels), 2) if odom_travels else None
        ),
        "max_decomp_residual_cm": round(max(residuals), 3) if residuals else None,
    }


def compute_benchmark_metrics(
    rows: list[dict[str, Any]],
    tolerance_cm: float = 6.0,
) -> dict[str, Any]:
    overall = _group_stats(rows, tolerance_cm=tolerance_cm)

    station_buckets: dict[str, list[dict[str, Any]]] = {}
    stage_buckets: dict[str, list[dict[str, Any]]] = {}
    stage_order: list[str] = []

    for row in rows:
        st = str(row.get("station") or "UNKNOWN").strip() or "UNKNOWN"
        station_buckets.setdefault(st, []).append(row)
        base_stage = _base_stage_name(row.get("stage"))
        if base_stage:
            if base_stage not in stage_buckets:
                stage_order.append(base_stage)
            stage_buckets.setdefault(base_stage, []).append(row)

    ordered_stations = sorted(
        station_buckets.keys(),
        key=lambda s: (STATION_ORDER.index(s) if s in STATION_ORDER else 99, s),
    )
    by_station = [
        {"station": st, **_group_stats(station_buckets[st], tolerance_cm=tolerance_cm)}
        for st in ordered_stations
    ]
    by_stage = [
        {"stage": sg, **_group_stats(stage_buckets[sg], tolerance_cm=tolerance_cm)}
        for sg in stage_order
    ]

    return {
        "overall": overall,
        "by_station": by_station,
        "by_stage": by_stage,
    }


def render_benchmark_chart(
    rows: list[dict[str, Any]],
    metrics: dict[str, Any],
    route_label: str,
    out_png: Path,
    tolerance_cm: float = 6.0,
    run_config: dict[str, Any] | None = None,
) -> Path:
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure
    from matplotlib.patches import Circle

    overall = metrics["overall"]
    by_station = metrics["by_station"]
    by_stage = metrics["by_stage"]

    with _PLOT_LOCK:
        fig = Figure(figsize=(14, 9.2), dpi=200, facecolor="#ffffff")
        FigureCanvasAgg(fig)
        axes = fig.subplots(2, 2)
        ax1, ax2 = axes[0]
        ax3, ax4 = axes[1]

        yaw_part = ""
        if (run_config or {}).get("yaw_controlled") and overall.get("mean_yaw_err_deg") is not None:
            yaw_part = f" | YawErr {overall['mean_yaw_err_deg']:.1f} deg"
        cfg_tag = ""
        if (run_config or {}).get("config_label"):
            cfg_tag = f" [{run_config['config_label']}]"

        title_stats = (
            f"Success {overall['succeeded']}/{overall['total_legs']} ({overall['success_rate_pct']:.1f}%) | "
            f"Mean {overall['mean_err_cm'] if overall['mean_err_cm'] is not None else '-'} cm | "
            f"RMSE {overall['rmse_cm'] if overall['rmse_cm'] is not None else '-'} cm | "
            f"P95 {overall['p95_err_cm'] if overall['p95_err_cm'] is not None else '-'} cm | "
            f"Max {overall['max_err_cm'] if overall['max_err_cm'] is not None else '-'} cm | "
            f"Rec {overall['total_recoveries']}{yaw_part}"
        )
        fig.suptitle(
            f"AMR-01 Navigation Benchmark{cfg_tag}: {route_label}\n{title_stats}",
            fontsize=12.5,
            fontweight="bold",
            color="#0f172a",
            y=0.98,
        )

        # Panel 1: Per-leg goal error
        leg_indices = list(range(1, len(rows) + 1))
        errs = [_to_float(r.get("err_cm")) for r in rows]
        valid_x = [i for i, e in zip(leg_indices, errs) if e is not None]
        valid_y = [e for e in errs if e is not None]
        if valid_x:
            ax1.plot(valid_x, valid_y, color="#2563eb", linewidth=1.6, marker="o", markersize=4, label="Goal error (cm)")
            ax1.axhline(tolerance_cm, color="#16a34a", linestyle="--", linewidth=1.3, label=f"xy_goal_tolerance ({tolerance_cm:.0f} cm)")
            if overall["mean_err_cm"] is not None:
                ax1.axhline(overall["mean_err_cm"], color="#f59e0b", linestyle="-.", linewidth=1.3, label=f"Mean ({overall['mean_err_cm']:.2f} cm)")
            rec_x = [i for i, r, e in zip(leg_indices, rows, errs) if e is not None and _to_int(r.get("recoveries")) > 0]
            rec_y = [e for r, e in zip(rows, errs) if e is not None and _to_int(r.get("recoveries")) > 0]
            if rec_x:
                ax1.scatter(rec_x, rec_y, color="#ea580c", marker="*", s=95, zorder=5, label="Recovery leg")
            fail_x = [i for i, r, e in zip(leg_indices, rows, errs) if e is not None and str(r.get("state", "")).upper() != "SUCCEEDED"]
            fail_y = [e for r, e in zip(rows, errs) if e is not None and str(r.get("state", "")).upper() != "SUCCEEDED"]
            if fail_x:
                ax1.scatter(fail_x, fail_y, color="#dc2626", marker="x", s=70, zorder=6, label="Failed leg")
            ax1.set_ylim(0, max(10.0, max(valid_y) * 1.2))
            ax1.legend(loc="upper right", fontsize=8, framealpha=0.9)
        ax1.set_title("1. Sai so dung theo tung chang (cm)", fontsize=10.5, fontweight="bold")
        ax1.set_xlabel("Chang (Leg #)", fontsize=9)
        ax1.set_ylabel("Sai so Euclidean (cm)", fontsize=9)
        ax1.grid(True, linestyle=":", alpha=0.55)

        # Panel 2: Per-station mean +/- std and max
        st_labels = [s["station"] for s in by_station]
        st_means = [s["mean_err_cm"] or 0.0 for s in by_station]
        st_stds = [s["std_err_cm"] or 0.0 for s in by_station]
        st_maxs = [s["max_err_cm"] or 0.0 for s in by_station]
        if st_labels:
            x_pos = list(range(len(st_labels)))
            colors = [STATION_COLORS.get(lbl, "#3b82f6") for lbl in st_labels]
            bars = ax2.bar(x_pos, st_means, yerr=st_stds, capsize=4, color=colors, alpha=0.82, edgecolor="#1e293b", linewidth=0.7, label="Mean +/- SD")
            ax2.scatter(x_pos, st_maxs, color="#dc2626", marker="D", s=38, zorder=5, label="Max (cm)")
            ax2.axhline(tolerance_cm, color="#16a34a", linestyle="--", linewidth=1.2)
            for bar, mean_v, std_v, st in zip(bars, st_means, st_stds, by_station):
                ax2.text(
                    bar.get_x() + bar.get_width() / 2.0,
                    mean_v + std_v + 0.35,
                    f"{mean_v:.1f}\n(n={st['total_legs']})",
                    ha="center",
                    va="bottom",
                    fontsize=8,
                    fontweight="bold",
                )
            ax2.set_xticks(x_pos)
            ax2.set_xticklabels(st_labels, fontsize=8.5)
            top_y = max(st_maxs + [m + s + 1.8 for m, s in zip(st_means, st_stds)] + [tolerance_cm])
            ax2.set_ylim(0, max(10.0, top_y * 1.18))
            ax2.legend(loc="upper right", fontsize=8)
        ax2.set_title("2. Sai so theo tung tram (Mean +/- SD & Max)", fontsize=10.5, fontweight="bold")
        ax2.set_ylabel("Sai so (cm)", fontsize=9)
        ax2.grid(True, axis="y", linestyle=":", alpha=0.55)

        # Panel 3: 2D landing scatter (dX, dY)
        pts_dx = []
        pts_dy = []
        for st_info in by_station:
            st = st_info["station"]
            dx_list = []
            dy_list = []
            for r in rows:
                if str(r.get("station") or "UNKNOWN").strip() == st:
                    dx = _to_float(r.get("dx_cm"))
                    dy = _to_float(r.get("dy_cm"))
                    if dx is not None and dy is not None:
                        dx_list.append(dx)
                        dy_list.append(dy)
            if dx_list:
                pts_dx.extend(dx_list)
                pts_dy.extend(dy_list)
                ax3.scatter(
                    dx_list,
                    dy_list,
                    s=36,
                    alpha=0.85,
                    color=STATION_COLORS.get(st, "#3b82f6"),
                    edgecolors="#0f172a",
                    linewidths=0.4,
                    label=st,
                )
        lim = max(10.0, *(abs(v) * 1.25 for v in (pts_dx + pts_dy))) if (pts_dx or pts_dy) else 12.0
        ax3.add_patch(Circle((0, 0), tolerance_cm, fill=False, edgecolor="#16a34a", linestyle="--", linewidth=1.3, label=f"R={tolerance_cm:.0f} cm"))
        ax3.add_patch(Circle((0, 0), 10.0, fill=False, edgecolor="#f59e0b", linestyle=":", linewidth=1.1, label="R=10 cm"))
        ax3.axhline(0, color="#94a3b8", linewidth=0.8)
        ax3.axvline(0, color="#94a3b8", linewidth=0.8)
        ax3.set_xlim(-lim, lim)
        ax3.set_ylim(-lim, lim)
        ax3.set_aspect("equal", adjustable="box")
        ax3.legend(loc="upper right", fontsize=7.5, ncol=2, framealpha=0.9)
        ax3.set_title("3. Phan tan diem dung 2D (dX, dY quanh muc tieu)", fontsize=10.5, fontweight="bold")
        ax3.set_xlabel("dX (cm)", fontsize=9)
        ax3.set_ylabel("dY (cm)", fontsize=9)
        ax3.grid(True, linestyle=":", alpha=0.55)

        # Panel 4: Stage summary (if multi-stage suite) or per-leg time & recoveries
        if len(by_stage) >= 2:
            sg_labels = [s["stage"] for s in by_stage]
            sg_errs = [s["mean_err_cm"] or 0.0 for s in by_stage]
            sg_times = [s["mean_time_s"] or 0.0 for s in by_stage]
            x_sg = list(range(len(sg_labels)))
            w = 0.38
            b1 = ax4.bar([x - w / 2 for x in x_sg], sg_errs, width=w, color="#2563eb", alpha=0.85, label="Mean Err (cm)")
            ax4_t = ax4.twinx()
            b2 = ax4_t.bar([x + w / 2 for x in x_sg], sg_times, width=w, color="#f97316", alpha=0.78, label="Mean Time (s)")
            for bar, v in zip(b1, sg_errs):
                ax4.text(bar.get_x() + bar.get_width() / 2, v + 0.2, f"{v:.1f}", ha="center", va="bottom", fontsize=7.5, color="#1d4ed8")
            for bar, v in zip(b2, sg_times):
                ax4_t.text(bar.get_x() + bar.get_width() / 2, v + 0.4, f"{v:.1f}s", ha="center", va="bottom", fontsize=7.5, color="#c2410c")
            ax4.set_xticks(x_sg)
            ax4.set_xticklabels(sg_labels, rotation=18, ha="right", fontsize=8)
            ax4.set_ylabel("Mean Err (cm)", fontsize=9, color="#1d4ed8")
            ax4_t.set_ylabel("Mean Time (s)", fontsize=9, color="#c2410c")
            ax4.set_ylim(0, max(10.0, max(sg_errs) * 1.3))
            ax4_t.set_ylim(0, max(10.0, max(sg_times) * 1.3))
            ax4.set_title("4. So sanh tung kieu vong (Sai so TB & Thoi gian TB)", fontsize=10.5, fontweight="bold")
            ax4.grid(True, axis="y", linestyle=":", alpha=0.55)
        else:
            times = [_to_float(r.get("time_s")) or 0.0 for r in rows]
            recs = [_to_int(r.get("recoveries"), 0) for r in rows]
            bar_colors = ["#ea580c" if c > 0 else "#0ea5e9" for c in recs]
            ax4.bar(leg_indices, times, color=bar_colors, alpha=0.85, edgecolor="#0f172a", linewidth=0.5)
            if overall["mean_time_s"] is not None:
                ax4.axhline(overall["mean_time_s"], color="#0f172a", linestyle="--", linewidth=1.2, label=f"Mean {overall['mean_time_s']:.1f}s")
                ax4.legend(loc="upper right", fontsize=8)
            ax4.set_title("4. Thoi gian chay tung chang (cam = co recovery)", fontsize=10.5, fontweight="bold")
            ax4.set_xlabel("Chang (Leg #)", fontsize=9)
            ax4.set_ylabel("Thoi gian (s)", fontsize=9)
            ax4.grid(True, axis="y", linestyle=":", alpha=0.55)

        fig.tight_layout(rect=[0, 0, 1, 0.92])
        out_png.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(out_png, dpi=200)

    return out_png


def _benchmark_map_name(requested: Any, run_config: dict[str, Any] | None) -> str | None:
    for candidate in ((run_config or {}).get("MAP_NAME"), requested):
        if isinstance(candidate, str) and re.fullmatch(r"[A-Za-z0-9_-]{1,64}", candidate):
            return candidate
    return None


def save_benchmark_report(
    payload: dict[str, Any],
    base_dir: Path | None = None,
) -> dict[str, Any]:
    raw_rows = list(payload.get("rows") or [])
    if not raw_rows:
        raise ValueError("Benchmark report requires at least 1 arrival row.")

    route_id = str(payload.get("route_id") or "custom").strip() or "custom"
    route_label = str(payload.get("route_label") or route_id).strip() or route_id
    outcome = str(payload.get("outcome") or "COMPLETED").strip() or "COMPLETED"
    tolerance_cm = float(payload.get("tolerance_cm") or 6.0)

    root = Path(base_dir) if base_dir is not None else DEFAULT_BENCHMARK_DIR
    root.mkdir(parents=True, exist_ok=True)

    now = datetime.now(HCM_TZ)
    started_at_iso = normalize_iso_hcm(payload.get("started_at"), timespec="seconds")
    ended_at_iso = normalize_iso_hcm(payload.get("ended_at"), fallback=now, timespec="seconds")
    created_at_iso = format_iso_hcm(now, timespec="seconds")

    # run_id follows the run's START time in +07:00 when provided (else save time).
    ts_str = _run_timestamp(started_at_iso, now).strftime("%Y%m%d_%H%M%S")
    run_id = f"nav_{ts_str}_{_safe_slug(route_id, 'run')}"
    run_dir = root / run_id
    suffix = 1
    while True:
        try:
            run_dir.mkdir()  # atomic claim: two concurrent saves never share a run_id
            break
        except FileExistsError:
            run_id = f"nav_{ts_str}_{_safe_slug(route_id, 'run')}_{suffix}"
            run_dir = root / run_id
            suffix += 1

    run_config = enrich_run_config(payload.get("run_config"))
    rows = _prepare_rows(raw_rows, run_config)
    metrics = compute_benchmark_metrics(rows, tolerance_cm=tolerance_cm)

    csv_path = run_dir / "arrivals.csv"
    fieldnames = LEGACY_COLUMNS + [column for column, _key, _digits in MEASUREMENT_COLUMNS]
    with csv_path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for idx, r in enumerate(rows, start=1):
            writer.writerow(
                {
                    "Index": idx,
                    "Station": r.get("station", ""),
                    "Stage": r.get("stage") or "",
                    "State": r.get("state", ""),
                    "Target_X": f"{_to_float(r.get('target_x')):.3f}" if _to_float(r.get("target_x")) is not None else "",
                    "Target_Y": f"{_to_float(r.get('target_y')):.3f}" if _to_float(r.get("target_y")) is not None else "",
                    "Actual_X": f"{_to_float(r.get('actual_x')):.3f}" if _to_float(r.get("actual_x")) is not None else "",
                    "Actual_Y": f"{_to_float(r.get('actual_y')):.3f}" if _to_float(r.get("actual_y")) is not None else "",
                    "dX_cm": f"{_to_float(r.get('dx_cm')):.2f}" if _to_float(r.get("dx_cm")) is not None else "",
                    "dY_cm": f"{_to_float(r.get('dy_cm')):.2f}" if _to_float(r.get("dy_cm")) is not None else "",
                    "Err_cm": f"{_to_float(r.get('err_cm')):.2f}" if _to_float(r.get("err_cm")) is not None else "",
                    "Time_s": f"{_to_float(r.get('time_s')):.2f}" if _to_float(r.get("time_s")) is not None else "",
                    "Recoveries": _to_int(r.get("recoveries"), 0),
                    **{
                        column: _format_cell(r.get(key), digits)
                        for column, key, digits in MEASUREMENT_COLUMNS
                    },
                }
            )

    chart_path = run_dir / "benchmark_report.png"
    render_benchmark_chart(
        rows=rows,
        metrics=metrics,
        route_label=route_label,
        out_png=chart_path,
        tolerance_cm=tolerance_cm,
        run_config=run_config,
    )

    report = {
        "run_id": run_id,
        "created_at": created_at_iso,
        "route_id": route_id,
        "route_label": route_label,
        "outcome": outcome,
        "started_at": started_at_iso,
        "ended_at": ended_at_iso,
        "run_config": run_config,
        # Which saved slam_toolbox map the run used (warehouse_arena vs corridor_rooms ...).
        "map_name": _benchmark_map_name(payload.get("map_name"), run_config),
        "error_definition": "Err_cm = settled pose (map->base_link after |v|,|w| ~ 0 for 0.5 s) vs goal; "
                            "self-estimated, not ground truth",
        "output_dir": str(run_dir),
        "chart_url": f"/api/ros/navigation/benchmark-reports/{run_id}/chart.png",
        "csv_url": f"/api/ros/navigation/benchmark-reports/{run_id}/arrivals.csv",
        **metrics,
    }
    (run_dir / "summary.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    return report


def resolve_benchmark_artifact(
    run_id: str,
    filename: str,
    base_dir: Path | None = None,
) -> Path:
    if not RUN_ID_RE.match(str(run_id or "")):
        raise ValueError("Invalid benchmark run_id")
    if filename not in {"benchmark_report.png", "arrivals.csv", "summary.json"}:
        raise ValueError("Unsupported artifact filename")
    root = (Path(base_dir) if base_dir is not None else DEFAULT_BENCHMARK_DIR).resolve()
    target = (root / run_id / filename).resolve()
    if root not in target.parents or not target.is_file():
        raise FileNotFoundError(f"Benchmark artifact not found: {run_id}/{filename}")
    return target


def list_benchmark_reports(
    limit: int = 12,
    base_dir: Path | None = None,
) -> list[dict[str, Any]]:
    root = Path(base_dir) if base_dir is not None else DEFAULT_BENCHMARK_DIR
    if not root.is_dir():
        return []
    reports: list[dict[str, Any]] = []
    for entry in sorted(root.iterdir(), key=lambda p: p.name, reverse=True):
        if not entry.is_dir():
            continue
        summary_file = entry / "summary.json"
        if not summary_file.is_file():
            continue
        try:
            data = json.loads(summary_file.read_text(encoding="utf-8"))
            reports.append(data)
        except Exception:
            continue
        if len(reports) >= limit:
            break
    return reports


def _read_csv_col(raw: dict[str, Any], column: str, key: str) -> Any:
    if column in raw and raw[column] not in (None, ""):
        return raw[column]
    for alias in _LEGACY_CSV_ALIASES.get(key, ()):
        if alias in raw and raw[alias] not in (None, ""):
            return raw[alias]
    return None


def load_rows_from_csv(csv_path: Path) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    with csv_path.open("r", encoding="utf-8", newline="") as f:
        reader = csv.DictReader(f)
        for raw in reader:
            extra: dict[str, Any] = {}
            for column, key, digits in MEASUREMENT_COLUMNS:
                val = _read_csv_col(raw, column, key)
                if key in _BOOL_KEYS:
                    extra[key] = _parse_bool(val)
                elif digits is None:
                    extra[key] = val or None
                else:
                    extra[key] = _to_float(val)
            # Keep legacy alias keys populated when reading old or new CSVs
            extra["map_odom_jump_cm"] = extra["map_odom_tf_jump_cm"]
            extra["map_odom_jump_deg"] = extra["map_odom_tf_jump_deg"]
            extra["map_odom_drift_2s_cm"] = extra["map_odom_tf_drift_2s_cm"]
            rows.append(
                {
                    "station": raw.get("Station") or raw.get("station") or "",
                    "stage": raw.get("Stage") or raw.get("stage") or None,
                    "state": raw.get("State") or raw.get("state") or "SUCCEEDED",
                    "target_x": _to_float(raw.get("Target_X") or raw.get("target_x")),
                    "target_y": _to_float(raw.get("Target_Y") or raw.get("target_y")),
                    "actual_x": _to_float(raw.get("Actual_X") or raw.get("actual_x")),
                    "actual_y": _to_float(raw.get("Actual_Y") or raw.get("actual_y")),
                    "dx_cm": _to_float(raw.get("dX_cm") or raw.get("dx_cm")),
                    "dy_cm": _to_float(raw.get("dY_cm") or raw.get("dy_cm")),
                    "err_cm": _to_float(raw.get("Err_cm") or raw.get("err_cm")),
                    "time_s": _to_float(raw.get("Time_s") or raw.get("time_s")),
                    "recoveries": _to_int(raw.get("Recoveries") or raw.get("recoveries"), 0),
                    **extra,
                }
            )
    return rows


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: python -m app.services.nav_benchmark <arrivals.csv> [route_label]")
        raise SystemExit(2)
    src_csv = Path(sys.argv[1])
    label = sys.argv[2] if len(sys.argv) > 2 else src_csv.stem
    loaded = load_rows_from_csv(src_csv)
    saved = save_benchmark_report(
        {"route_id": src_csv.stem, "route_label": label, "outcome": "OFFLINE_CSV", "rows": loaded}
    )
    print(json.dumps(saved, ensure_ascii=False, indent=2))
