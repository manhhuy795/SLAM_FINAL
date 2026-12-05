# AMR-01 read-only validation on Raspberry Pi 5

**Status: READY FOR PI READ-ONLY VALIDATION** (NOT READY FOR MOTOR MOTION).
Use Ubuntu 24.04 **arm64** and ROS 2 Jazzy. This procedure checks encoder/odometry
reliability with the motor output disabled and E-STOP active on bench jack stands.
Physical motor motion on ground and Nav2 remain gated.

## Compatibility and installation

`amr_hardware` is an `ament_python` package with no architecture-specific source
or compiled extension. Jazzy provides Ubuntu 24.04 arm64 packages; a Pi build
and live USB test are still required. The headless hardware node uses `rclpy`,
pyserial, standard ROS messages and TF. `real_lidar.launch.py` additionally uses
`ldlidar_ros2`/RViz and is outside this check.

1. Install Ubuntu Server 24.04 arm64 on the Pi 5. Confirm `uname -m` prints
   `aarch64` and `/etc/os-release` reports 24.04. Verify the Ubuntu apt suites
   include `noble-updates` and `noble-backports`. Follow the official
   [Jazzy Ubuntu apt setup](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
   and [Raspberry Pi notes](https://docs.ros.org/en/jazzy/How-To-Guides/Installing-on-Raspberry-Pi.html).
2. Install the headless packages after configuring the ROS apt source:

   ```bash
   sudo apt update
   sudo apt install ros-jazzy-ros-base python3-colcon-common-extensions \
     python3-pytest python3-serial ros-jazzy-diagnostic-msgs \
     ros-jazzy-geometry-msgs ros-jazzy-nav-msgs ros-jazzy-std-msgs \
     ros-jazzy-tf2-ros ros-jazzy-tf2-msgs ros-jazzy-rcl-interfaces
   ```

3. Backup the existing package on the Pi (outside the source tree) before copying
   `F:\SLAM_KLTN-agent-pilot\ros2_ws\src\amr_hardware` to
   `/home/huy/SLAM_KLTN/ros2_ws/src/amr_hardware/`.
   Do not use `--delete`, `git clean`, or `git reset --hard`. Do not overwrite or
   delete existing Pi-local configurations (`hardware_pi.yaml`) or experiment logs.

## Configuration priority and UART `/dev/ttyAMA2`

Configuration resolution follows a single deterministic priority on the Pi:
1. `/home/huy/SLAM_KLTN/ros2_ws/src/amr_hardware/config/hardware_pi.yaml` (if present on the Pi).
2. `/home/huy/SLAM_KLTN/ros2_ws/src/amr_hardware/config/hardware.yaml` (canonical repository configuration).

Legacy `~/.config/slam_kltn/hardware_pi5.yaml` is not auto-generated or selected by default, avoiding configuration divergence while leaving any existing user files untouched.

Connect ESP32-S3 UART to Raspberry Pi 5 hardware UART `/dev/ttyAMA2` (115200 baud).
Confirm the UART device exists and user has permissions:

```bash
ls -l /dev/ttyAMA2
id -nG
```

If `dialout` is missing, run `sudo usermod -aG dialout "$USER"`, then log out
and back in. Do not use root to hide a permission problem.

Validate the configuration, build, and run the test suite:

```bash
bash /home/huy/SLAM_KLTN/ros2_ws/src/amr_hardware/scripts/pi5_prepare.sh /dev/ttyAMA2
```

The script checks Ubuntu 24.04 arm64, `/dev/ttyAMA2` accessibility, `dialout`
permissions, and ROS 2 Jazzy installation; resolves the active configuration file
without overwriting user configs; strictly validates YAML types and values
(`serial_port=/dev/ttyAMA2`, `baudrate=115200`, `encoder_ticks_per_revolution=897.475`,
`left_encoder_ticks_per_revolution=899.95`, `right_encoder_ticks_per_revolution=895.0`,
`gear_ratio=1.0`,
`left_encoder_sign=1`, `right_encoder_sign=-1`, `wheel_radius=0.0325`,
`wheel_separation=0.25`, `cmd_vel_timeout=0.5`, `encoder_timeout=0.5`); and only
then runs `colcon build` and `colcon test` in `/home/huy/SLAM_KLTN/ros2_ws`.

## Verification sequence (`--profile smoke` initial test, then `--profile reliability`)

Use two terminals with `source /opt/ros/jazzy/setup.bash`,
`source /home/huy/SLAM_KLTN/ros2_ws/install/setup.bash`, and
`export ROS_DOMAIN_ID=76`. Record `date -u` in the log directory.
Never run raw and ROS readers at the same time. Confirm `fuser` has no owner
before the raw test.

Run the initial 30-second `--profile smoke` raw check first (and `--profile reliability --duration 300` for full endurance):

```bash
SERIAL=/dev/ttyAMA2
LOG="$HOME/amr_pi5_logs/$(date -u +%Y%m%dT%H%M%SZ)"
mkdir -p "$LOG"
fuser "$SERIAL" || true
python3 /home/huy/SLAM_KLTN/ros2_ws/src/amr_hardware/scripts/pi5_verify.py raw \
  --profile smoke --serial "$SERIAL" --duration 30 --output "$LOG/raw_smoke" | tee "$LOG/raw_smoke_result.txt"
```

Raw output contains `raw.bin`, host-stamped `chunks.jsonl`/`frames.jsonl`, and
`summary.json`. Startup sync requires three consecutive ENC frames within 5 s;
startup rejects are counted separately. `--profile smoke` checks core stream
health (`>= 15.0 Hz`, loss `<= 5%`, malformed `<= 2%`, no host gap `>= 0.5 s`,
no boot reset) and logs minor single-packet loss or scheduling jitter as `WARN`.
`--profile reliability` (300 s) requires at least 19.5 Hz, zero malformed frames
after sync, zero sequence gaps, duplicates, boot changes and invalid MCU
timestamps, median MCU period 45–55 ms, and **no host gap ≥0.5 s**.
If raw fails, keep ROS test **NOT RUN** and preserve the logs.

Only after raw PASS/WARN, start the existing node with control topics isolated. It
may send safety STOP/ESTOP=1, but the test publishes no `/cmd_vel` or E-STOP
clear. Keep the physical E-STOP active and motors disabled. In terminal A:

```bash
source /opt/ros/jazzy/setup.bash
source /home/huy/SLAM_KLTN/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=76

PKG_DIR="/home/huy/SLAM_KLTN/ros2_ws/src/amr_hardware"
if [ -f "$PKG_DIR/config/hardware_pi.yaml" ]; then
  PARAMS_FILE="$PKG_DIR/config/hardware_pi.yaml"
else
  PARAMS_FILE="$PKG_DIR/config/hardware.yaml"
fi

python3 "$PKG_DIR/scripts/pi5_verify.py" config --config "$PARAMS_FILE" --serial /dev/ttyAMA2

ros2 run amr_hardware hardware_node --ros-args \
  --params-file "$PARAMS_FILE" \
  -p calibrated_vel:=false \
  -r /cmd_vel:=/pi5_test_no_cmd_vel \
  -r /hardware/emergency_stop:=/pi5_test_no_estop_clear \
  2>&1 | tee "$LOG/hardware_node.log"
```

In terminal B, verify the E-STOP and absence of command publishers, then run the initial `--profile smoke` ROS monitor (followed by `--profile reliability --duration 300` for endurance validation):

```bash
source /opt/ros/jazzy/setup.bash
source /home/huy/SLAM_KLTN/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=76

ros2 topic echo --once /hardware/status
ros2 topic info /pi5_test_no_cmd_vel -v
ros2 topic info /pi5_test_no_estop_clear -v
python3 /home/huy/SLAM_KLTN/ros2_ws/src/amr_hardware/scripts/pi5_verify.py ros \
  --profile smoke --duration 30 --output "$LOG/ros_smoke" | tee "$LOG/ros_smoke_result.txt"
```

The ROS monitor only subscribes to `/hardware/status`, `/odom` and `/tf`. It
starts its 300-second clock after connected/online status, aborts on an inactive
E-STOP or command publisher, and writes `telemetry.jsonl`/`summary.json`.
**ROS PASS** requires at least 19.5 Hz odometry, host/stamp gaps <0.5 s,
matching `odom→base_link` TF stamps for ≥99% of odometry, connected/fresh
encoder status, E-STOP active, zero wheel targets, zero strict malformed,
sequence gaps, boot changes and encoder timeouts, and no fault or control
publisher. Stop terminal A with Ctrl-C after the monitor ends; confirm the
serial port is released. Never clear E-STOP as part of this validation.

## Deployment gate

No Raspberry Pi hardware result exists yet. A Pi raw PASS alone is insufficient:
both 300-second runs, the test suite and logs must pass before declaring the
Serial/ROS path validated. Physical motor motion and Nav2 remain separate gates.
If either run fails, retain logs and inspect the measured failure; do not raise
the 0.5 s watchdog or replay stale commands.

## Single-Process 20 Hz Motor Pulse & Telemetry Diagnostic (`ros2_motor_pulse.py`)

When testing on Raspberry Pi 5 with the robot elevated on jack stands:

1. Query status:
   ```bash
   python3 /home/huy/SLAM_KLTN/ros2_ws/src/amr_hardware/scripts/ros2_motor_pulse.py --status
   ```
   Output includes `firmware_estop_confirmed=true|false` indicating whether the ESP32 firmware has confirmed the emergency stop via a matching DIAG sequence.

2. If a recoverable fault (`CMD_TIMEOUT_500MS` or `PROFILE_NOT_STARTED`) is latched:
   ```bash
   python3 /home/huy/SLAM_KLTN/ros2_ws/src/amr_hardware/scripts/ros2_motor_pulse.py \
     --isolated --ack-fault CMD_TIMEOUT_500MS
   ```

3. Run bounded 20 Hz pulse motion trial with 5 Hz telemetry CSV logging:
   ```bash
   # Forward motion trial (0.08 m/s for 1.5s, Left > 0, Right < 0 ticks):
   python3 /home/huy/SLAM_KLTN/ros2_ws/src/amr_hardware/scripts/ros2_motor_pulse.py \
     --isolated --linear 0.08 --duration 1.5 --csv "$HOME/amr_pi5_logs/pulse_fwd_008.csv"

   # Reverse motion trial (-0.08 m/s for 1.5s, Left < 0, Right > 0 ticks):
   python3 /home/huy/SLAM_KLTN/ros2_ws/src/amr_hardware/scripts/ros2_motor_pulse.py \
     --isolated --linear -0.08 --duration 1.5 --csv "$HOME/amr_pi5_logs/pulse_rev_008.csv"
   ```

4. Verification and safety guarantees:
   - **`--wheel-separation` parameter**: Added explicitly to CLI (default 0.25m) so reporting, differential velocity kinematics, and pivot validation use the exact robot track width without AttributeError.
   - **Pre-ARM ESTOP validation**: Before requesting ARM, the tool strictly verifies that `emergency_stop=true`, `firmware_estop=true`, and `firmware_estop_confirmed=true`, with `firmware_fault` in permitted initial states (`NONE`, `STARTUP_ESTOP`). Refuses to ARM if the robot is not starting in confirmed ESTOP.
   - **`firmware_estop_confirmed`**: HardwareBridgeNode queries `GET,<seq>,DIAG` and only sets `firmware_estop_confirmed=true` when the ESP32 replies with matching sequence. Printed in `--status` for direct inspection on Raspberry Pi 5.
   - **20 Hz Command Stream Timing Safety**: Measures publish timestamps, calculating actual gaps and effective frequency. Trips FAIL if `max_publish_gap > 0.25s` (250 ms safety margin against the 500 ms watchdog), or if frame count/rate falls below strict thresholds. Reports exact effective Hz and never falsely claims 20.0 Hz.
   - **Decoupled Stream vs Motion**: `command_stream_pass` measures command publishing timing alone; `motion_pass` strictly evaluates physical wheel movement and fails closed if telemetry or motion is absent.
   - **Ctrl+C / KeyboardInterrupt safety**: Catching `(Exception, KeyboardInterrupt)` guarantees STOP and ESTOP=1 are sent immediately, followed by the mandatory post-stop status wait loop. If unconfirmed within timeout, reports FAIL with root cause preserved without auto-rearming.
   - **Mandatory post-stop confirmation across all exit paths**: Every trial (including runtime exceptions, mid-trial trips, or ARM timeouts) runs `finally:` sending STOP and ESTOP=1 (3x) and awaits a fresh status revision (`status_revision > pre_stop_revision`) with `emergency_stop=true`, `firmware_estop=true`, and `firmware_estop_confirmed=true` within 1.5s. Stale status revisions are rejected.
   - **Exception root cause preservation**: If an exception occurs, the tool preserves the root cause, ensures STOP/ESTOP is latched, executes the status wait loop, and if ESTOP is not confirmed, reports FAIL with both the root exception and the timeout reason without rearming.
   - **Unproven states fail closed**: `build_trial_report()` defaults `command_stream_pass=False`. If command streaming is interrupted or fails, `motion_pass` is strictly `False` even if encoder deltas were observed during partial motion.
   - **Dual-wheel direction verification**: Both wheels must confirm movement in the expected direction according to sign configuration (`LEFT=+1`, `RIGHT=-1`).
   - **Fault latching**: Any latched firmware fault (e.g. `CMD_TIMEOUT_500MS`) marks the trial as FAIL even if motion occurred; auto-rearm is strictly prevented.
   - **Decoupled speed tracking**: `speed_tracking_pass` evaluates target tracking accuracy (0.055 vs 0.08 m/s) independently so directional motion confirmation is never confused with speed tracking.
   - **Watchdog gap protection (last-VEL-to-STOP & mid-stream)**: Measures `last_vel_to_stop_gap_ms` from the final velocity command to the first STOP command, as well as inter-frame gaps during streaming. If any command gap exceeds 250 ms (`MAX_STREAM_INTERVAL_S`), streaming is aborted immediately and `command_stream_pass` fails closed to prevent tripping the ESP32-S3 500 ms hardware watchdog (`CMD_TIMEOUT_500MS`).
   - **Cleanup status revision exception safety**: Capturing status revision before and during cleanup is wrapped in `try...except`. An unhandled exception or status read failure in cleanup can NEVER bypass `publish_twist(0.0, 0.0)` or `publish_estop(True)` emission (flushed 3x with independent guards), and unconfirmed post-stop status strictly fails closed.
   - **CLI parameter validation & differential kinematics overspeed check**: All numeric arguments must be finite (`math.isfinite()`), `rate` constrained to `[10.0, 30.0]` Hz (20.0 Hz standard), `wheel_separation > 0.0`, and commanded individual wheel speeds calculated via differential kinematics ($v_{\text{left}} = v_x - 0.5 \omega_z W$, $v_{\text{right}} = v_x + 0.5 \omega_z W$) must strictly satisfy $|v| \le 0.22$ m/s before ARM, exiting with code 2 on any violation.

