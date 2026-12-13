"""flight_recorder "mot" records: per-wheel firmware telemetry from /hardware/motor_telemetry.

Imports flight_recorder.py with stub ROS modules, so it runs on Windows without ROS 2.
"""
import importlib.util
import json
import sys
import types
from pathlib import Path

BRINGUP = Path(__file__).resolve().parents[1]
NODE_PY = BRINGUP.parent / "ros2_ws/src/amr_hardware/amr_hardware/node.py"


def _load_recorder():
    stubs = {}
    for name in ("rclpy", "rclpy.clock", "rclpy.executors", "rclpy.node", "rclpy.qos", "rclpy.time",
                 "geometry_msgs", "geometry_msgs.msg", "nav_msgs", "nav_msgs.msg",
                 "rcl_interfaces", "rcl_interfaces.msg", "sensor_msgs", "sensor_msgs.msg",
                 "std_msgs", "std_msgs.msg", "tf2_ros"):
        stubs[name] = types.ModuleType(name)
    for mod, attrs in {
        "rclpy.clock": ("Clock", "ClockType"), "rclpy.executors": ("ExternalShutdownException",),
        "rclpy.node": ("Node",), "rclpy.qos": ("qos_profile_sensor_data",), "rclpy.time": ("Time",),
        "geometry_msgs.msg": ("Twist",), "nav_msgs.msg": ("OccupancyGrid", "Odometry", "Path"),
        "rcl_interfaces.msg": ("Log",), "sensor_msgs.msg": ("LaserScan",), "std_msgs.msg": ("String",),
        "tf2_ros": ("Buffer", "TransformException", "TransformListener"),
    }.items():
        for attr in attrs:
            setattr(stubs[mod], attr, type(attr, (Exception,) if "Exception" in attr else (), {}))
    saved = {k: sys.modules.get(k) for k in stubs}
    sys.modules.update(stubs)
    try:
        spec = importlib.util.spec_from_file_location("flight_recorder_under_test", BRINGUP / "flight_recorder.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module
    finally:
        for k, v in saved.items():
            if v is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = v


recorder = _load_recorder()


def test_motor_record_keeps_per_wheel_target_speed_pwm_and_vin():
    payload = json.dumps({
        "sequence": 7, "left_target_mps": 0.125, "right_target_mps": 0.24,
        "left_measured_mps": 0.18123456, "right_measured_mps": 0.2, "left_raw_mps": 0.19,
        "right_raw_mps": 0.21, "left_pwm": 0, "right_pwm": 88, "vin": 12.1, "firmware_fault": "NONE",
        "left_encoder_count": 123,
    })
    rec = recorder.motor_record(payload, 12.4)
    assert rec["type"] == "mot" and rec["t"] == 12.4
    assert rec["left_pwm"] == 0 and rec["left_target_mps"] == 0.125  # coasting wheel is visible
    assert rec["left_measured_mps"] == 0.1812
    assert "left_encoder_count" not in rec and "sequence" not in rec


def test_motor_record_rejects_bad_payloads():
    assert recorder.motor_record("not json", 1.0) is None
    assert recorder.motor_record("[1, 2]", 1.0) is None


def test_recorded_keys_exist_in_amr_hardware_motor_telemetry():
    source = NODE_PY.read_text(encoding="utf-8")
    missing = [k for k in recorder.MOT_KEYS if f'"{k}"' not in source]
    assert not missing, f"/hardware/motor_telemetry no longer publishes {missing}"
