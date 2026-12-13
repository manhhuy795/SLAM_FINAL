import math
import pytest

from amr_hardware.imu_calibration import GyroBiasTracker, imu_stream_state


def test_startup_stationary_bias_prevents_ekf_yaw_drift():
    """Reproduces flight_20261210_010024 (bias ~0.0194 rad/s): integrated drift must be 0."""
    tracker = GyroBiasTracker()
    integrated_yaw = 0.0
    dt = 0.05  # 20 Hz IMU
    for i in range(6000):  # 5 minutes parked
        t = i * dt
        noise = 0.002 * math.sin(i * 0.7)
        raw_gz = 0.0194 + noise
        out = tracker.filter(raw_gz, t, wheels_still=True)
        integrated_yaw += out * dt
    assert integrated_yaw == pytest.approx(0.0, abs=1e-9)
    assert tracker.bias == pytest.approx(0.0194, abs=0.002)
    assert tracker.sample_count == 6000


def test_thermal_drift_tracked_while_parked():
    tracker = GyroBiasTracker(ema_alpha=0.05)
    t = 0.0
    for _ in range(30):
        t += 0.05
        assert tracker.filter(0.0194, t, wheels_still=True) == 0.0
    assert tracker.bias == pytest.approx(0.0194, abs=1e-6)

    # Gradual temperature drift down to 0.0086 rad/s while still
    for _ in range(200):
        t += 0.05
        out = tracker.filter(0.0086, t, wheels_still=True)
        assert out == 0.0
    assert tracker.bias == pytest.approx(0.0086, abs=0.001)


def test_motion_freezes_bias_and_passes_exact_corrected_rate():
    tracker = GyroBiasTracker()
    t = 0.0
    for _ in range(25):
        t += 0.05
        tracker.filter(0.015, t, wheels_still=True)
    learned_bias = tracker.bias
    assert learned_bias == pytest.approx(0.015, abs=1e-6)

    # Moving slowly (below stationary deadband): must NOT clamp and must NOT alter bias
    t += 0.05
    out_slow = tracker.filter(0.015 + 0.008, t, wheels_still=False)
    assert out_slow == pytest.approx(0.008, abs=1e-9)
    assert tracker.bias == pytest.approx(learned_bias, abs=1e-12)

    # Spinning at 1.0 rad/s
    t += 0.05
    out_spin = tracker.filter(1.0 + 0.015, t, wheels_still=False)
    assert out_spin == pytest.approx(1.0, abs=1e-9)
    assert tracker.bias == pytest.approx(learned_bias, abs=1e-12)


def test_post_motion_settle_window_preserves_coasting_then_resumes_zupt():
    tracker = GyroBiasTracker(still_confirm_s=0.5)
    t = 0.0
    for _ in range(25):
        t += 0.05
        tracker.filter(0.010, t, wheels_still=True)

    # Move at t = 2.0
    tracker.filter(0.510, 2.0, wheels_still=False)
    # Wheels stop at t = 2.1 (within 0.5 s window): small residual rotation must pass through
    out_coasting = tracker.filter(0.010 + 0.009, 2.1, wheels_still=True)
    assert out_coasting == pytest.approx(0.009, abs=1e-9)
    assert tracker.bias == pytest.approx(0.010, abs=1e-12)

    # At t = 2.55 (>= 0.5 s since last motion at 2.0): ZUPT re-engages
    out_settled = tracker.filter(0.010 + 0.002, 2.55, wheels_still=True)
    assert out_settled == 0.0


def test_external_rotation_while_wheels_still_does_not_corrupt_bias():
    tracker = GyroBiasTracker()
    t = 0.0
    for _ in range(25):
        t += 0.05
        tracker.filter(0.012, t, wheels_still=True)

    # Someone picks up and turns robot while wheels are stationary
    t += 0.05
    out = tracker.filter(0.612, t, wheels_still=True)
    assert out == pytest.approx(0.600, abs=1e-9)
    assert tracker.bias == pytest.approx(0.012, abs=1e-12)


def test_disabled_nonfinite_and_reset():
    raw_tracker = GyroBiasTracker(enabled=False)
    assert raw_tracker.filter(0.019, 1.0, wheels_still=True) == pytest.approx(0.019)
    assert raw_tracker.filter(float("nan"), 1.1, wheels_still=True) == 0.0

    tracker = GyroBiasTracker()
    tracker.filter(0.02, 1.0, wheels_still=True)
    assert tracker.sample_count == 1
    tracker.reset()
    assert tracker.sample_count == 0
    assert tracker.bias == 0.0


def test_imu_stream_state_flags_silent_stream_after_grace():
    # not expected: IMU disabled or serial down
    assert imu_stream_state(False, True, 0.0, None, 10.0) == (None, None)
    assert imu_stream_state(True, False, 0.0, None, 10.0) == (None, None)
    # just connected, nothing yet: still inside the grace period
    online, age = imu_stream_state(True, True, 100.0, None, 101.0)
    assert online is None and age == pytest.approx(1.0)
    # firmware never streamed (MPU6050 calibration failed at ESP32 boot)
    online, age = imu_stream_state(True, True, 100.0, None, 110.0)
    assert online is False and age == pytest.approx(10.0)
    # healthy 50 Hz stream, then the stream stops
    assert imu_stream_state(True, True, 100.0, 109.98, 110.0)[0] is True
    online, age = imu_stream_state(True, True, 100.0, 108.5, 110.0)
    assert online is False and age == pytest.approx(1.5)
