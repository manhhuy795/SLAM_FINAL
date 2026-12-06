---
paths:
  - "pi_bringup/**"
  - "ros2_ws/**"
  - "logs/**"
---

# Raspberry Pi 5 + ROS 2 Jazzy + LD14 + ESP32-S3 Rules

## 1. ESP32-S3 Firmware Safety Envelope (`firmware/src/control.cpp`, `firmware/src/firmware_state.h`)
- Differential kinematics: `wheel_radius = 0.0325 m`, `wheel_separation = 0.250 m` (`half_track = 0.125 m`).
- Firmware enforces 4 hardware fault latches (`rosEStop = true`, `NACK: ESTOP_ACTIVE` -> `web_bridge` auto-cancels Nav2 goal):
  1. **`LEFT/RIGHT_OVERSPEED` (Ackable via `FAULT_ACK`, flashed)**: trips if `pidMeasuredMps * sign(target) > max(0.12, 2.0 * |target|)` for `>= 180 ms`. With NVS `L_MINPWM=62`, `R_MINPWM=68`, `MAXPWM=115` on 12V, a moving wheel naturally rolls well above `0.12 m/s`, so commanding `0.065..0.115 m/s` during forward curves will trip `OVERSPEED`!
  2. **`LEFT/RIGHT_ENCODER_SIGN` (NON-ACKABLE — requires physical ESP32 reset!)**: trips if `!reversing && pidMeasuredMps * sign(target) < -0.02 m/s` for `> 400 ms`.
  3. **`REVERSAL_NOT_STOPPED` (NON-ACKABLE)**: trips if `reversing && now - stoppedSince > 1200 ms` (`ROS2_REVERSAL_STOP_MS = 1200`, deliberately separate from `ROS2_STALL_MS`).
  4. **`LEFT/RIGHT_WHEEL_STALL` (Ackable via `FAULT_ACK`)**: trips if `< 2` ticks in `3000 ms` (`ROS2_STALL_MS = 3000` passed from `control.cpp`; `WheelControl::stalled()` default stays `1200` for host tests) after `2000 ms` startup guard (`5.0 s` total). Pure spin in place requires `>= 0.125 m/s` wheel speed to overcome sideways caster stiction.
- **Mandatory Host Envelope (`amr_hardware/config/hardware.yaml` & `amr_hardware/node.py`)**:
  - `min_wheel_velocity: 0.125`, `max_wheel_velocity: 0.24`, `spin_floor: 0.125` -> every active wheel command is strictly `{0.0} ∪ [0.125, 0.240] m/s`, guaranteeing `2.0 * min_wheel_velocity (0.250) > max_wheel_velocity (0.240)`.
  - Driving curves (`|v| >= min_wheel_velocity`, not a pure spin): `_on_cmd_vel` never zeroes the inner wheel; it lifts it to `0.125`, shifts the outer wheel by the same amount, and clamps both to `[0.125, 0.24]` (one-wheel pivots stalled under the 3rd-tier payload). When the outer wheel saturates at `0.24` the executed yaw rate is lower than commanded (wider arc). Below `min_wheel_velocity` the old zeroing still applies.
  - Preserve `_on_cmd_vel` coast-down guard (`0.0` when `max(raw*s, est*s) > max(0.11, 1.45*|target|)`) and zero-crossing guard (`0.0` when `min(raw*s, est*s) < -0.015`).

## 2. Nav2 Invariants (`pi_bringup/nav2_real.yaml`)
- **RPP Closed-Loop Angular Accel**: `controller_frequency: 10.0` (`dt = 0.10 s`) requires `max_angular_accel: 14.0` (`>= 13.5`) so `max_feasible_angular_speed = |odom.wz| + accel * dt` outputs full `rotate_to_heading_angular_vel: 1.35 rad/s` (wheel `0.169 m/s`; `1.15`/`0.144 m/s` stalled the right wheel with the 3rd-tier payload) from rest instead of trapping in deadzone.
- **Velocity & Goal Stopping**: `desired_linear_vel: 0.20`, `min_approach_linear_velocity: 0.16` + `regulated_linear_scaling_min_speed: 0.16` (`>= 0.125`!; at `0.135` any `|w| > 0.08` zeroed the inner wheel), `approach_velocity_scaling_dist: 0.30`, `regulated_linear_scaling_min_radius: 0.25`, `xy_goal_tolerance: 0.06`, `rotate_to_heading_min_angle: 0.52`, `velocity_smoother.deadband_velocity: [0.125, 0.0, 0.05]` (angular `0.20` zeroed 17% of steering corrections), angular limits `velocity_smoother ±1.40`, `behavior_server.max_rotational_vel: 1.40`, `hardware.yaml max_angular_velocity: 1.45` (wheel `<= 0.181 m/s`), `max_decel: [-1.5, 0.0, -9.0]`.
- **Costmaps & Collision Monitor**:
  - Unpadded physical chassis `footprint: "[[0.15, 0.125], [0.15, -0.125], [-0.06, -0.125], [-0.06, 0.125]]"` (`19.5 cm` corner diagonal) + `inflation_radius: 0.28`, `cost_scaling_factor: 4.5` (both costmaps; RPP `inflation_cost_scaling_factor: 4.5`, `cost_scaling_dist: 0.28`; sized for 1.45×1.62 m arena).
  - 2D `ObstacleLayer` (`resolution: 0.03`) MUST keep `inf_is_valid: True` so `+inf` empty rays clear transient marks.
  - `FootprintApproach` (`action_type: "approach"` requires `footprint_topic` in Jazzy): `time_before_collision: 0.08`, `min_points: 6`.

## 3. SLAM & LiDAR Invariants (`slam_real.yaml`, `slam_localization.yaml`, `scan_fix.py`)
- Prevent `slam_toolbox` crash (`Mapper FATAL ERROR - unable to get pointer in probability search!`): keep `use_scan_barycenter: false`, `coarse_search_angle_offset: 0.349`, `correlation_search_space_resolution: 0.01`, `loop_search_space_dimension: 8.0`, `min_laser_range: 0.16`, `max_laser_range: 5.0`.
- Prevent rotational motion-blur phantom obstacles: keep `minimum_travel_heading: 0.55`, `occupancy_threshold: 0.25`, and `scan_fix.py` 5-beam neighbor agreement (`>= 2` neighbors within `0.12 m`, `min_intensity: 15.0`, nearest-bin rounding `floor(ang/inc + 0.5)`).
- 5 M3 brass standoffs around LD14 were field-verified: 0 false hits `<= 0.35 m`, `> 93%` clear 360° FOV (only narrow 2–5° shadows) -> keep `exclude_sectors` empty by default unless chassis mechanics change.

## 4. Packaging & Deployment Rules
- Raspberry Pi 5 LAN IP: `192.168.1.191` (`huy@192.168.1.191`).
- Enforce LF (`\n`) line endings on all `pi_bringup/*` files (`assert b'\r\n' not in raw`).
- Any edit to `ros2_ws/src/<pkg>` requires `colcon build --packages-select <pkg>` on Pi 5 (`~/SLAM_KLTN_FINAL/ros2_ws`), whereas `pi_bringup/*` edits take effect immediately on `./start_robot.sh http://192.168.1.111:8000` (Windows backend LAN IP).
- Pi autostarts the stack via systemd `amr-robot.service` (`pi_bringup/backend.env`: `BACKEND_URL`, `SLAM_MODE=localization`; git-ignored). NEVER run `./start_robot.sh` by hand while it is active (both stacks grab `/dev/ttyAMA2` + LiDAR and `pkill` each other): `sudo systemctl stop amr-robot.service` first, `sudo systemctl start` afterwards.
- The service runs in `ROS_DOMAIN_ID=0`, but interactive SSH shells export `ROS_DOMAIN_ID=76` (`~/.bashrc`): prefix CLI checks with `ROS_DOMAIN_ID=0` (e.g. `ROS_DOMAIN_ID=0 ros2 topic echo /hardware/motor_telemetry`).
- `.gitattributes` locks LF for everything except `*.ps1`/`*.bat`/`*.cmd` (CRLF).
