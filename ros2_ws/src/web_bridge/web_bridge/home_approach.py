"""Reverse-in HOME approach for AMR-01 (pure Python, no ROS imports).

Flight log 2026-12-09 (78 legs): 61/135 "Controller patience exceeded" happened
while leaving HOME and 8/11 failed BackUps were at HOME. The robot parked nose-first
(+0.21 m nose) against the -X obstacle (~0.21 m from HOME at scan height), then could
neither rotate (0.25 m nose sweep) nor back up (current footprint already on a lethal
cell). This sequence keeps HOME at (0, 0) and the real footprint, but parks the robot
facing open space so the next departure needs no in-place turn:

  1. NavigateToPose -> pre-pose = HOME + pre_distance along exit_yaw (open space).
  2. Spin until |yaw - exit_yaw| <= align_tolerance. general_goal_checker ignores yaw
     (yaw_goal_tolerance 3.14), so the robot often arrives heading ~180 deg.
  3. Reverse onto HOME: closed loop (reverse_command, steering on the HOME line, via
     /cmd_vel_nav) or nav2 BackUp by the measured projection of (pose - HOME).
  4. Any failed align/backup falls back to a plain NavigateToPose(HOME).
The node waits for the robot to stand still (odom) after every action before the next
on_result(): a BackUp started while the Spin was still coasting made one wheel reverse
~1 s late and the robot pivoted 50-75 deg while backing (field run 2026-12-09 19:30).
"""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class HomeApproachConfig:
    enabled: bool = False
    home_x: float = 0.0
    home_y: float = 0.0
    exit_yaw: float = 0.0
    pre_distance: float = 0.40  # 0.30 m left too little travel to steer out 20-25 deg
    match_radius: float = 0.03
    already_home_radius: float = 0.06
    align_tolerance: float = 0.15
    max_align_attempts: int = 2
    backup_speed: float = 0.18
    min_backup: float = 0.03
    success_radius: float = 0.06
    max_backup: float = 0.55
    max_cross_track: float = 0.08
    max_backup_attempts: int = 2
    # Full pre-pose -> align -> reverse cycles before the nose-first NavigateToPose fallback
    # (a nose-first HOME arrival left the next departure stuck, field 2026-12-09 21:04).
    max_cycles: int = 2
    spin_time_allowance: float = 10.0
    backup_time_allowance: float = 10.0
    # "closed_loop": web_bridge steers while reversing (publishes /cmd_vel_nav, so the
    # velocity_smoother + collision_monitor chain still applies). "backup": nav2 BackUp.
    reverse_mode: str = "closed_loop"
    reverse_speed: float = 0.18
    # Field 2026-12-09: commanded 0.40 rad/s gave 0.94-1.03 rad/s (inner wheel at 0.13 m/s
    # barely turns under load), so the executed yaw gain is ~2.5x: keep w and gains low.
    # Gains chosen by simulation over executed-yaw gain 1.0-2.5x and 0.3-0.6 s lag.
    reverse_max_w: float = 0.35
    reverse_k_cross: float = 0.8
    reverse_k_heading: float = 1.0
    reverse_max_heading: float = 0.35
    reverse_stop_lead: float = 0.03
    reverse_align_tolerance: float = 0.35
    reverse_max_cross: float = 0.06

    def validate(self):
        for name in ("home_x", "home_y", "exit_yaw", "pre_distance", "backup_speed"):
            if not math.isfinite(float(getattr(self, name))):
                raise ValueError(f"home_approach.{name} must be finite")
        # BackUp speed is one wheel speed for both wheels: keep it in the ESP32 envelope.
        if not 0.125 <= self.backup_speed <= 0.24:
            raise ValueError("home_approach.backup_speed must be within [0.125, 0.24] m/s")
        if not 0.10 <= self.pre_distance <= self.max_backup:
            raise ValueError("home_approach.pre_distance must be within [0.10, max_backup]")
        if (self.align_tolerance <= 0 or self.max_align_attempts < 1 or self.max_backup_attempts < 1
                or self.max_cycles < 1):
            raise ValueError("home_approach tolerances/attempts must be positive")
        if self.reverse_mode not in ("closed_loop", "backup"):
            raise ValueError("home_approach.reverse_mode must be closed_loop or backup")
        # Both wheels must stay inside {0} U [0.125, 0.24] m/s and never change sign while
        # steering: |v| -/+ w_max * half_track (0.125 m).
        slow = self.reverse_speed - self.reverse_max_w * 0.125
        fast = self.reverse_speed + self.reverse_max_w * 0.125
        if slow < 0.125 - 1e-9 or fast > 0.24 + 1e-9:
            raise ValueError("home_approach reverse_speed/reverse_max_w leave the wheel envelope")
        if not 0.0 < self.reverse_max_heading < 1.0 or self.reverse_stop_lead < 0.0:
            raise ValueError("home_approach reverse gains out of range")
        return self

    @property
    def gate_tolerance(self):
        """Heading error accepted before reversing (closed loop corrects the rest)."""
        return self.reverse_align_tolerance if self.reverse_mode == "closed_loop" else self.align_tolerance

    @property
    def gate_cross(self):
        return self.reverse_max_cross if self.reverse_mode == "closed_loop" else self.max_cross_track


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def is_home_goal(cfg, x, y):
    return bool(cfg.enabled) and math.hypot(float(x) - cfg.home_x, float(y) - cfg.home_y) <= cfg.match_radius


def pre_pose(cfg):
    return (
        cfg.home_x + cfg.pre_distance * math.cos(cfg.exit_yaw),
        cfg.home_y + cfg.pre_distance * math.sin(cfg.exit_yaw),
        cfg.exit_yaw,
    )


def align_delta(cfg, yaw):
    """Relative Spin target (rad) that turns the robot onto the exit heading."""
    return normalize_angle(cfg.exit_yaw - float(yaw))


def home_offsets(cfg, x, y):
    """(along, cross): pose - HOME expressed in the exit-heading frame."""
    dx, dy = float(x) - cfg.home_x, float(y) - cfg.home_y
    c, s = math.cos(cfg.exit_yaw), math.sin(cfg.exit_yaw)
    return dx * c + dy * s, -dx * s + dy * c


def reverse_command(cfg, pose):
    """Closed-loop reverse onto HOME along the exit line: (v, w, done).

    Line frame: along = distance in front of HOME on the exit heading, cross = left offset,
    e = yaw - exit_yaw. Reversing at speed s gives d(cross)/dt = -s*sin(e), so steering e
    towards asin(k*cross/s) makes cross decay; v stays constant (no wheel sign change).
    """
    along, cross = home_offsets(cfg, pose[0], pose[1])
    if along <= cfg.reverse_stop_lead:
        return 0.0, 0.0, True
    speed = cfg.reverse_speed
    limit = math.sin(cfg.reverse_max_heading)
    desired = math.asin(max(-limit, min(limit, cfg.reverse_k_cross * cross / speed)))
    heading = normalize_angle(float(pose[2]) - cfg.exit_yaw)
    w = cfg.reverse_k_heading * normalize_angle(desired - heading)
    w = max(-cfg.reverse_max_w, min(cfg.reverse_max_w, w))
    return -speed, w, False


@dataclass(frozen=True)
class Step:
    kind: str  # navigate | spin | backup | reverse | succeeded | failed
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    value: float = 0.0
    message: str = ""


class HomeApproachSequence:
    NAV_PRE = "NAV_PRE"
    ALIGN = "ALIGN"
    BACKUP = "BACKUP"
    FALLBACK = "FALLBACK"
    DONE = "DONE"

    def __init__(self, cfg):
        self.cfg = cfg
        self.phase = None
        self.align_attempts = 0
        self.backup_attempts = 0
        self.cycles = 0
        self.fallback_reason = ""

    def start(self, pose=None):
        if pose is not None and math.hypot(pose[0] - self.cfg.home_x, pose[1] - self.cfg.home_y) <= self.cfg.already_home_radius:
            return self._fallback("already at HOME")
        return self._nav_pre()

    def _nav_pre(self, message=""):
        self.cycles += 1
        self.align_attempts = 0
        self.backup_attempts = 0
        self.phase = self.NAV_PRE
        px, py, pyaw = pre_pose(self.cfg)
        return Step("navigate", x=px, y=py, yaw=pyaw, message=message)

    def _retry(self, reason):
        """Go back to the pre-pose for another cycle; nose-first fallback only at the end."""
        if self.cycles < self.cfg.max_cycles:
            return self._nav_pre(f"retry pre-pose: {reason}")
        return self._fallback(reason)

    def on_result(self, succeeded, pose, message=""):
        """Advance after the running action finished; pose = (x, y, yaw) in map or None."""
        phase = self.phase
        if phase == self.NAV_PRE:
            if not succeeded:
                return self._done(Step("failed", message=message or "Pre-HOME navigation failed"))
            return self._after_aligned_check(pose)
        if phase == self.ALIGN:
            return self._after_aligned_check(pose)
        if phase == self.BACKUP:
            # Success or not, re-measure: odom BackUp can stop short of HOME in the map frame.
            return self._plan_backup(pose) or self._done(Step("succeeded"))
        if phase == self.FALLBACK:
            if succeeded:
                return self._done(Step("succeeded"))
            return self._done(Step("failed", message=message or "HOME fallback navigation failed"))
        return self._done(Step("failed", message=f"Unexpected HOME approach phase {phase}"))

    def _after_aligned_check(self, pose):
        if pose is None:
            return self._fallback("pose unavailable")
        delta = align_delta(self.cfg, pose[2])
        if abs(delta) > self.cfg.gate_tolerance:
            if self.align_attempts >= self.cfg.max_align_attempts:
                return self._retry(f"align failed (|dyaw|={abs(delta):.2f} rad)")
            self.align_attempts += 1
            self.phase = self.ALIGN
            return Step("spin", value=delta)
        return self._plan_backup(pose) or self._done(Step("succeeded"))

    def _plan_backup(self, pose):
        """Return the next BackUp step, a fallback, or None when HOME is reached."""
        if pose is None:
            return self._fallback("pose unavailable")
        along, cross = home_offsets(self.cfg, pose[0], pose[1])
        if along < self.cfg.min_backup:
            residual = math.hypot(along, cross)
            if residual <= self.cfg.success_radius:
                return None
            return self._retry(f"residual {residual * 100:.1f} cm after reversing")
        if self.backup_attempts >= self.cfg.max_backup_attempts:
            return self._retry(f"reverse left {along * 100:.1f} cm to HOME")
        if along > self.cfg.max_backup or abs(cross) > self.cfg.gate_cross:
            return self._retry(f"off the HOME line (along={along:.2f} m, cross={cross:.2f} m)")
        if abs(align_delta(self.cfg, pose[2])) > 1.5 * self.cfg.gate_tolerance:
            return self._retry("heading drifted before reversing")
        self.backup_attempts += 1
        self.phase = self.BACKUP
        kind = "reverse" if self.cfg.reverse_mode == "closed_loop" else "backup"
        return Step(kind, value=along)

    def _fallback(self, reason):
        self.fallback_reason = reason
        self.phase = self.FALLBACK
        return Step("navigate", x=self.cfg.home_x, y=self.cfg.home_y, yaw=self.cfg.exit_yaw, message=reason)

    def _done(self, step):
        self.phase = self.DONE
        return step
