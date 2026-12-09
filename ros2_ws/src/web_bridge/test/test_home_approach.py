"""Reverse-in HOME approach: pure sequence logic (no ROS needed)."""

import math

import pytest

from web_bridge.home_approach import (
    HomeApproachConfig,
    HomeApproachSequence,
    align_delta,
    home_offsets,
    is_home_goal,
    pre_pose,
    reverse_command,
)


# nav2 BackUp mode, single cycle, original 0.30 m pre-pose (keeps the field-case tests exact).
CFG = HomeApproachConfig(enabled=True, reverse_mode="backup", pre_distance=0.30, max_backup=0.45, max_cycles=1).validate()
CL = HomeApproachConfig(enabled=True).validate()  # default: closed-loop reverse


def test_only_home_goal_matches_and_disabled_never_matches():
    assert is_home_goal(CFG, 0.0, 0.0)
    assert is_home_goal(CFG, 0.02, -0.01)
    assert not is_home_goal(CFG, 0.80, 0.06)  # CENTER
    assert not is_home_goal(HomeApproachConfig(enabled=False), 0.0, 0.0)


def test_pre_pose_is_along_exit_heading():
    assert pre_pose(CFG) == pytest.approx((0.30, 0.0, 0.0))
    cfg = HomeApproachConfig(enabled=True, home_x=1.0, home_y=2.0, exit_yaw=math.pi / 2)
    assert pre_pose(cfg) == pytest.approx((1.0, 2.40, math.pi / 2))  # default 0.40 m


def test_config_rejects_wheel_speed_outside_esp32_envelope():
    with pytest.raises(ValueError):
        HomeApproachConfig(enabled=True, backup_speed=0.10).validate()
    with pytest.raises(ValueError):
        HomeApproachConfig(enabled=True, backup_speed=0.30).validate()


def test_align_delta_takes_shortest_turn():
    assert align_delta(CFG, math.radians(-174)) == pytest.approx(math.radians(174))
    assert align_delta(CFG, math.radians(170)) == pytest.approx(math.radians(-170))
    assert align_delta(CFG, 0.05) == pytest.approx(-0.05)


def test_happy_path_arriving_backwards_heading_spins_then_backs_up_measured_distance():
    seq = HomeApproachSequence(CFG)
    step = seq.start((0.80, 0.06, math.pi))
    assert (step.kind, step.x, step.y, step.yaw) == ("navigate", pytest.approx(0.30), 0.0, 0.0)

    # general_goal_checker ignores yaw: robot reaches the pre-pose still heading ~180 deg.
    step = seq.on_result(True, (0.31, 0.01, math.radians(-176)))
    assert step.kind == "spin"
    assert step.value == pytest.approx(math.radians(176))

    step = seq.on_result(True, (0.31, 0.012, 0.04))
    assert step.kind == "backup"
    assert step.value == pytest.approx(0.31 * math.cos(0) + 0.012 * 0)  # actual x, not 0.30

    step = seq.on_result(True, (0.012, 0.004, 0.03))
    assert step.kind == "succeeded"


def test_spin_retried_once_then_fallback_to_direct_home():
    seq = HomeApproachSequence(CFG)
    seq.start((0.8, 0.0, 0.0))
    assert seq.on_result(True, (0.30, 0.0, math.pi)).kind == "spin"
    assert seq.on_result(False, (0.30, 0.0, 2.0)).kind == "spin"
    step = seq.on_result(False, (0.30, 0.0, 2.0))
    assert (step.kind, step.x, step.y) == ("navigate", 0.0, 0.0)
    assert seq.phase == HomeApproachSequence.FALLBACK
    assert seq.on_result(True, (0.01, 0.0, 2.0)).kind == "succeeded"


def test_short_backup_is_topped_up_then_falls_back():
    seq = HomeApproachSequence(CFG)
    seq.start((0.8, 0.0, 0.0))
    assert seq.on_result(True, (0.30, 0.0, 0.0)).kind == "backup"
    # BackUp aborted (e.g. Collision Ahead) after 0.10 m: retry with the remaining 0.20 m.
    step = seq.on_result(False, (0.20, 0.0, 0.01))
    assert step.kind == "backup" and step.value == pytest.approx(0.20)
    # Still short after the 2nd attempt -> legacy direct NavigateToPose(HOME).
    assert seq.on_result(False, (0.12, 0.0, 0.01)).kind == "navigate"
    assert seq.phase == HomeApproachSequence.FALLBACK


def test_overshoot_or_within_tolerance_counts_as_home():
    seq = HomeApproachSequence(CFG)
    seq.start((0.8, 0.0, 0.0))
    seq.on_result(True, (0.30, 0.0, 0.0))
    assert seq.on_result(True, (-0.01, 0.0, 0.0)).kind == "succeeded"


def test_off_line_pre_pose_falls_back_instead_of_backing_into_side_obstacle():
    seq = HomeApproachSequence(CFG)
    seq.start((0.8, 0.0, 0.0))
    step = seq.on_result(True, (0.30, 0.12, 0.0))
    assert step.kind == "navigate" and "off the HOME line" in step.message


def test_pre_pose_navigation_failure_is_terminal_failure():
    seq = HomeApproachSequence(CFG)
    seq.start((0.8, 0.0, 0.0))
    step = seq.on_result(False, (0.6, 0.0, math.pi), "Failed to make progress")
    assert step.kind == "failed" and step.message == "Failed to make progress"
    assert seq.phase == HomeApproachSequence.DONE


def test_already_at_home_or_missing_pose_uses_direct_navigation():
    seq = HomeApproachSequence(CFG)
    assert seq.start((0.02, 0.01, 0.0)).kind == "navigate"
    assert seq.phase == HomeApproachSequence.FALLBACK
    seq = HomeApproachSequence(CFG)
    seq.start(None)
    assert seq.on_result(True, None).kind == "navigate"


def test_home_offsets_rotated_exit_heading():
    cfg = HomeApproachConfig(enabled=True, exit_yaw=math.pi / 2)
    along, cross = home_offsets(cfg, 0.02, 0.30)
    assert along == pytest.approx(0.30)
    assert cross == pytest.approx(-0.02)


def test_backup_that_curved_off_line_is_not_reported_as_success():
    # Field run 19:30: BackUp pivoted, along~0 but 27 cm sideways -> must not be SUCCEEDED.
    seq = HomeApproachSequence(CFG)
    seq.start((0.8, 0.0, 0.0))
    assert seq.on_result(True, (0.30, 0.0, 0.0)).kind == "backup"
    step = seq.on_result(True, (0.01, 0.27, -1.2))
    assert step.kind == "navigate" and "residual" in step.message
    assert seq.phase == HomeApproachSequence.FALLBACK


def test_default_mode_is_closed_loop_with_spin_gate():
    seq = HomeApproachSequence(CL)
    assert seq.start((0.9, 0.0, math.pi)).x == pytest.approx(0.40)
    # 17 deg off after Spin is accepted: the reverse controller steers it out.
    step = seq.on_result(True, (0.40, 0.02, math.radians(17)))
    assert step.kind == "reverse" and step.value == pytest.approx(0.40)
    # Nose towards HOME still needs a Spin first.
    seq = HomeApproachSequence(CL)
    seq.start((0.9, 0.0, math.pi))
    assert seq.on_result(True, (0.40, 0.0, math.pi)).kind == "spin"


def test_failures_retry_the_pre_pose_before_nose_first_fallback():
    # Field 21:03-21:04: a 20.5 cm reverse residual and an "off the HOME line" pre-pose both
    # went straight to the nose-first fallback, which jammed the next departure.
    seq = HomeApproachSequence(CL)
    seq.start((0.9, 0.0, math.pi))
    step = seq.on_result(True, (0.47, 0.13, 0.2))  # Nav2 "reached" the pre-pose 15 cm off
    assert (step.kind, step.x, seq.phase, seq.cycles) == ("navigate", pytest.approx(0.40), "NAV_PRE", 2)
    assert step.message.startswith("retry pre-pose")
    assert seq.on_result(True, (0.40, 0.0, 0.0)).kind == "reverse"
    step = seq.on_result(True, (-0.09, 0.18, 0.5))  # curved reverse, residual 20 cm
    assert (step.kind, step.x, seq.phase) == ("navigate", 0.0, "FALLBACK")


def test_reverse_wheel_envelope_validation():
    with pytest.raises(ValueError):
        HomeApproachConfig(enabled=True, reverse_speed=0.16, reverse_max_w=0.4).validate()
    with pytest.raises(ValueError):
        HomeApproachConfig(enabled=True, reverse_mode="drive").validate()


def test_reverse_command_signs():
    v, w, done = reverse_command(CL, (0.40, 0.0, 0.0))
    assert (v, w, done) == (pytest.approx(-0.18), pytest.approx(0.0), False)
    # Left of the line while reversing: rotate CCW so -s*sin(e) pulls cross back to 0.
    assert reverse_command(CL, (0.40, 0.05, 0.0))[1] > 0
    assert reverse_command(CL, (0.40, -0.05, 0.0))[1] < 0
    assert reverse_command(CL, (0.02, 0.0, 0.0))[2] is True


def _simulate(cfg, pose, yaw_gain=1.0, lag=0.3, dt=0.05, steps=600, start_delay=1.0):
    """Unicycle: wheels idle for start_delay (field ~1 s), then follow commands with a pipeline
    lag (field stop: 0.045 -> 0.006 m, ~0.2 s) and an executed-yaw gain (field ~2.5x)."""
    x, y, yaw = pose
    lag_steps = int(round(lag / dt))
    queue = [(0.0, 0.0)] * lag_steps
    wheels = []
    for k in range(steps):
        v, w, done = reverse_command(cfg, (x, y, yaw))
        if done:
            break
        wheels.append((v - w * 0.125, v + w * 0.125))
        queue.append((v, w))
        av, aw = queue.pop(0)
        if k * dt < start_delay:
            continue
        x += av * math.cos(yaw) * dt
        y += av * math.sin(yaw) * dt
        yaw += yaw_gain * aw * dt
    for av, aw in queue:  # coast out the commands still in the pipe
        x += av * math.cos(yaw) * dt
        y += av * math.sin(yaw) * dt
        yaw += yaw_gain * aw * dt
    return (x, y, yaw), wheels


@pytest.mark.parametrize("yaw_gain", [1.0, 2.5])
@pytest.mark.parametrize("lag", [0.2, 0.3])
@pytest.mark.parametrize("start", [
    (0.40, 0.00, 0.0),
    (0.40, 0.03, math.radians(15)),
    (0.38, -0.03, math.radians(-15)),
    (0.42, 0.00, math.radians(20)),
])
def test_closed_loop_reverse_converges_inside_wheel_envelope(start, lag, yaw_gain):
    end, wheels = _simulate(CL, start, yaw_gain, lag)
    assert math.hypot(end[0], end[1]) <= CL.success_radius
    assert end[0] > -0.06  # tail (-0.06) stays clear of the wall ~0.30 m behind HOME
    for left, right in wheels:
        assert left < 0 and right < 0  # never a sign change -> no REVERSAL latch
        assert 0.125 - 1e-9 <= -left <= 0.24 and 0.125 - 1e-9 <= -right <= 0.24


# --- nose-to-wall departure -------------------------------------------------------------

from types import SimpleNamespace as _NS

from web_bridge.departure import (
    DepartureConfig, departure_command, needs_departure, scan_clearances, sector_min,
)

DEP = DepartureConfig(enabled=True).validate()


def _scan(front, back, side=1.0, n=360):
    ranges = []
    for i in range(n):
        deg = i * 360.0 / n
        if deg <= 30 or deg >= 330:
            ranges.append(front)
        elif 150 <= deg <= 210:
            ranges.append(back)
        else:
            ranges.append(side)
    return _NS(ranges=ranges, angle_min=0.0, angle_increment=2 * math.pi / n, range_min=0.02, range_max=12.0)


def test_sector_min_wraps_around_zero_and_skips_invalid():
    ranges = [float("inf")] * 360
    ranges[355] = 0.22
    ranges[5] = 0.30
    ranges[180] = 0.01  # below range_min
    assert sector_min(ranges, 0.0, math.radians(1), 0.0, math.radians(30), 0.05) == 0.22
    assert sector_min(ranges, 0.0, math.radians(1), math.pi, math.radians(30), 0.05) is None


def test_field_case_home_nose_to_wall_triggers_departure():
    # 21:04:50 HOME arrival: front 0.222, back ~2.0 -> must back out before RPP starts.
    front, back = scan_clearances(_scan(0.222, 2.0), DEP)
    assert needs_departure(DEP, front, back)
    assert departure_command(DEP, 0.0, front, back) == (-0.18, False, "")
    assert departure_command(DEP, 0.05, 0.37, back)[1:] == (True, "front clear")
    assert departure_command(DEP, 0.15, 0.30, back)[1:] == (True, "max distance")
    assert departure_command(DEP, 0.05, 0.30, 0.25)[1:] == (True, "rear too close")


def test_departure_not_triggered_with_free_nose_or_blocked_rear():
    assert not needs_departure(DEP, *scan_clearances(_scan(0.60, 2.0), DEP))
    assert not needs_departure(DEP, *scan_clearances(_scan(0.34, 2.0), DEP))  # 0/22 stuck >= 0.33
    assert needs_departure(DEP, *scan_clearances(_scan(0.29, 2.0), DEP))  # 9/15 stuck at 0.28-0.30
    assert not needs_departure(DEP, *scan_clearances(_scan(0.22, 0.35), DEP))
    assert not needs_departure(DepartureConfig(), 0.22, 2.0)  # disabled by default


def test_departure_config_keeps_wheel_envelope():
    with pytest.raises(ValueError):
        DepartureConfig(enabled=True, speed=0.10).validate()
