---
paths:
  - "pi_bringup/**"
  - "ros2_ws/**"
  - "logs/**"
---

# Raspberry Pi 5 + ROS 2 Jazzy + LD14 + ESP32-S3 Rules

## 1. ESP32-S3 Firmware Safety Envelope (`firmware/src/control.cpp` — READ-ONLY)
- Differential kinematics: `wheel_radius = 0.0325 m`, `wheel_separation = 0.250 m` (`half_track = 0.125 m`).
- Firmware enforces 4 hardware fault latches (`rosEStop = true`, `NACK: ESTOP_ACTIVE` -> `web_bridge` auto-cancels Nav2 goal):
  1. **`LEFT/RIGHT_OVERSPEED` (NON-ACKABLE — requires physical ESP32 reset!)**: trips if `pidMeasuredMps * sign(target) > max(0.12, 2.0 * |target|)` for `>= 180 ms`. At `minimum = 70` PWM on 12V, a moving wheel naturally rolls at `~0.16–0.21 m/s`, so commanding `0.065..0.115 m/s` during forward curves will trip `OVERSPEED`!
  2. **`LEFT/RIGHT_ENCODER_SIGN` (NON-ACKABLE — requires physical ESP32 reset!)**: trips if `!reversing && pidMeasuredMps * sign(target) < -0.02 m/s` for `> 400 ms`.
  3. **`REVERSAL_NOT_STOPPED` (NON-ACKABLE)**: trips if `reversing && now - stoppedSince > 1200 ms`.
  4. **`LEFT/RIGHT_WHEEL_STALL` (Ackable via `FAULT_ACK`)**: trips if `< 2` ticks in `1200 ms` after `2000 ms` startup guard (`3.2 s` total). Pure spin in place requires `>= 0.125 m/s` wheel speed to overcome sideways caster stiction.
- **Mandatory Host Envelope (`amr_hardware/config/hardware.yaml` & `amr_hardware/node.py`)**:
  - `min_wheel_velocity: 0.125`, `max_wheel_velocity: 0.24`, `spin_floor: 0.125` -> every active wheel command is strictly `{0.0} ∪ [0.125, 0.240] m/s`, guaranteeing `2.0 * min_wheel_velocity (0.250) > max_wheel_velocity (0.240)`.
  - Preserve `_on_cmd_vel` coast-down guard (`0.0` when `max(raw*s, est*s) > max(0.11, 1.45*|target|)`) and zero-crossing guard (`0.0` when `min(raw*s, est*s) < -0.015`).

## 2. Nav2 Invariants (`pi_bringup/nav2_real.yaml`)
- **RPP Closed-Loop Angular Accel**: `controller_frequency: 10.0` (`dt = 0.10 s`) requires `max_angular_accel: 11.0` (`>= 10.5`) so `max_feasible_angular_speed = |odom.wz| + accel * dt` outputs full `rotate_to_heading_angular_vel: 1.05 rad/s` from rest instead of trapping in deadzone.
- **Velocity & Goal Stopping**: `desired_linear_vel: 0.20`, `min_approach_linear_velocity: 0.135` (`>= 0.125`!), `approach_velocity_scaling_dist: 0.40`, `xy_goal_tolerance: 0.13`, `rotate_to_heading_min_angle: 0.52`, `velocity_smoother.deadband_velocity: [0.125, 0.0, 0.20]`, `max_decel: [-1.5, 0.0, -9.0]`.
- **Costmaps & Collision Monitor**:
  - Unpadded physical chassis `footprint: "[[0.15, 0.125], [0.15, -0.125], [-0.06, -0.125], [-0.06, 0.125]]"` (`19.5 cm` corner diagonal) + `inflation_radius: 0.24`, `cost_scaling_factor: 8.0`.
  - 2D `ObstacleLayer` (`resolution: 0.03`) MUST keep `inf_is_valid: True` so `+inf` empty rays clear transient marks.
  - `FootprintApproach` (`action_type: "approach"` requires `footprint_topic` in Jazzy): `time_before_collision: 0.08`, `min_points: 6`.

## 3. SLAM & LiDAR Invariants (`slam_real.yaml`, `slam_localization.yaml`, `scan_fix.py`)
- Prevent `slam_toolbox` crash (`Mapper FATAL ERROR - unable to get pointer in probability search!`): keep `use_scan_barycenter: false`, `coarse_search_angle_offset: 0.349`, `correlation_search_space_resolution: 0.01`, `loop_search_space_dimension: 8.0`, `min_laser_range: 0.16`, `max_laser_range: 5.0`.
- Prevent rotational motion-blur phantom obstacles: keep `minimum_travel_heading: 0.55`, `occupancy_threshold: 0.25`, and `scan_fix.py` 5-beam neighbor agreement (`>= 2` neighbors within `0.12 m`, `min_intensity: 15.0`, nearest-bin rounding `floor(ang/inc + 0.5)`).
- 5 M3 brass standoffs around LD14 were field-verified: 0 false hits `<= 0.35 m`, `> 93%` clear 360° FOV (only narrow 2–5° shadows) -> keep `exclude_sectors` empty by default unless chassis mechanics change.

## 4. Packaging & Deployment Rules
- Raspberry Pi 5 LAN IP: `192.168.1.191` (`huy@192.168.1.191`).
- Enforce LF (`\n`) line endings on all `pi_bringup/*` files (`assert b'\r\n' not in raw`).
- Any edit to `ros2_ws/src/<pkg>` requires `colcon build --packages-select <pkg>` on Pi 5 (`~/SLAM_KLTN_FINAL/ros2_ws`), whereas `pi_bringup/*` edits take effect immediately on `./start_robot.sh http://192.168.1.112:8000`.
