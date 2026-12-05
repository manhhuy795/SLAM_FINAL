from pathlib import Path
root = Path(__file__).parents[1]
src = "\n".join((root / "src" / name).read_text(encoding="utf-8") for name in (
    "firmware_state.h", "firmware_state.cpp", "configuration.cpp", "uart.cpp",
    "control.cpp", "diagnostics.cpp", "safety.cpp", "floor_probe.cpp",
))
hdr = (Path(__file__).parents[1] / "include" / "wheel_control.h").read_text()
assert 'motorBSign = -1' in src
assert 'constexpr uint32_t ROS2_CMD_TIMEOUT_MS = 500;' in src
assert 'ROS2_STALL_STARTUP_GUARD_MS = 2000' in src
assert 'rosMotionStartMs = millis()' in src
assert 'now - rosMotionStartMs) >= ROS2_STALL_STARTUP_GUARD_MS' in src
assert '"BENCH,%lu,%s,%c' in src
assert '"FW,%lu,V2_1_BENCH' in src
assert 'level > ROS2_BENCH_MAX_PWM' in src
assert 'length > ROS2_BENCH_MAX_MS' in src
assert 'bench.state = "DONE"' in src
assert 'rosStop(true);' in src
assert 'ROS2_OVERSPEED_CONFIRM_MS' in src
assert 'overspeedCoast' in hdr
print("PASS static firmware invariants")
