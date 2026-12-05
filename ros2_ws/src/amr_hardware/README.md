# AMR hardware preparation (Phase 5)

Raspberry Pi 5 native read-only deployment and acceptance checks:
[PI5_DEPLOYMENT.md](PI5_DEPLOYMENT.md).

Real mode: /cmd_vel (Twist) -> amr_hardware -> USB Serial -> ESP32-S3 -> motor driver.
Feedback: encoders -> Serial -> amr_hardware -> /odom + TF odom -> base_link.
Gazebo, Nav2, SLAM, Task Executor and Web are unchanged.
**Physical base/motor tests are PENDING.**

Physical LiDAR bench verification is now PASS; physical base/motor tests remain
pending. See [D200_CHECK.md](D200_CHECK.md) for measured results and commands.
Use `ros2 launch amr_hardware real_lidar.launch.py rviz:=true` for the verified
sensor stream (SDK LD14 profile, 115200 baud). This starts no robot base or TF
by default; do not run it alongside Gazebo.

## Serial protocol v1

ASCII, newline terminated, CRLF accepted. Default 115200 baud, 8N1.

| Direction | Packet | Units |
| --- | --- | --- |
| Host -> ESP32 | VEL,seq,left_mps,right_mps | Signed wheel ground speeds in m/s |
| Host -> ESP32 | STOP,seq | Zero PWM |
| Host -> ESP32 | ESTOP,seq,1 | Latch E-stop |
| Host -> ESP32 | ESTOP,seq,0 | Clear; stay stopped until fresh VEL |
| ESP32 -> host | ENC,boot_id,seq,left_count,right_count,timestamp_ms | Counts + MCU uptime |

Every packet ends in newline. Boot ID, sequence and uptime are uint32; counts are
signed int32 with modular wrap. Positive counts mean forward wheel travel.
Firmware generates a random boot ID on startup (reset indicator, not authentication).
Command sequence is diagnostic correlation, not an ACK. Duplicate/out-of-order
encoder sequences are ignored and never refresh the feedback watchdog.

Example feedback: ENC,42,1,0,0,1000 then ENC,42,2,100,100,2000.
These are test values, not measured GA25 specifications.

The host reads USB on a dedicated bounded worker (256 bytes/read, 64 queued
events), reassembles lines up to 128 bytes, and synchronizes on a valid ENC
frame after three consecutive ENC packets with the same boot ID and increasing
sequence/timestamp. Up to 16 rejected startup lines over 5 seconds are reported separately;
after synchronization, strict parsing resumes. Queue overflow, read failure,
missing feedback for 0.5 seconds, or consecutive malformed lines cause STOP,
latched E-stop and reconnect. Boot change, clock
reset or implausible count jump stop the base and re-baseline counts while
preserving accumulated x/y/yaw. Sequence, count and millis wrap are supported.
Firmware must not zero counts without changing boot ID. Motion during connection
loss cannot be reconstructed; verify/relocalize before continuing.

## Geometry, timing and safety

left = v - w*separation/2; right = v + w*separation/2.
Chassis limits apply first, then both wheels scale together if a wheel exceeds
max_wheel_velocity, preserving curvature. Non-finite commands latch STOP.

Each wheel uses metres/tick = 2*pi*wheel_radius/(wheel CPR*gear_ratio). AMR-01 wheel counts already include the gearbox, so its gear_ratio is 1.0.
Odometry uses exact arc integration; speed uses MCU uptime delta. The worker
captures a monotonic host receipt time for each packet. A delayed ROS executor
integrates queued counts in order but publishes only the newest fresh odometry
sample; odom and TF share one ROS stamp derived from that receipt time. MCU
uptime is not an absolute ROS timestamp. A reader gap over 0.5 seconds latches
E-stop even if USB later delivers buffered history. USB latency, OS scheduling,
clock sync and covariance remain unmeasured; verify them before sensor fusion.
Safety timers use monotonic wall time even if /clock is absent. Hardware mode
requires `use_sim_time=false` for this timestamp strategy.

### Ubuntu VMware read-only check (2026-11-05)

On ROS_DOMAIN_ID 77 with E-STOP active and no control publisher, the 300-second
ROS run produced 5,824 `/odom` and 5,823 matching TF samples, but had four
encoder timeouts and a maximum odometry gap of 1.620 seconds. Malformed total
increased from 3 to 11; sequence gap total increased from 2,906 to 2,919.
The bridge latched E-STOP on faults and never emitted nonzero wheel targets.
**Hardware reliability validation FAILS** until the underlying serial loss is
resolved and the 300-second check is repeated. Logs: `ros2_ws/log/phase4d4_live_20261105_final/`
in the Ubuntu team-pilot checkout (`summary.json`, `telemetry.jsonl`, `node.log`).
A separate 12-second read-only capture after stopping the bridge had 260 valid
frames, 3 malformed frames and 206 sequence gaps. This contrasts with the
earlier clean 180-second direct capture and requires USB/VM and firmware-output
investigation; mock ROS tests do not establish live reliability.
Encoder signs (`1` or `-1`) normalize wraparound-safe deltas after plausibility
checks; `/hardware/status` keeps raw ESP32 counts. Leave both signs at `1`
until physical forward directions are verified. This does not change motor B
inversion or E-stop behavior.

Startup and reconnect always latch E-stop and send STOP. Explicit clear is
accepted only with connected serial and fresh encoder data. No velocity is
replayed. Command timeout sends STOP; encoder timeout/reset, invalid command,
serial write failure and malformed feedback latch E-stop. Shutdown attempts STOP.
Stop the command publisher before clearing a fault.

Firmware must independently stop PWM after 500 ms without a valid command:
host STOP cannot be delivered after USB/host power failure.
Software E-stop does not replace physical E-stop or safe motor-enable circuitry.
Diagnostics reflect host latch/feedback state, not proof that physical PWM stopped.

## Topics and parameters

| Topic | Type | Direction |
| --- | --- | --- |
| /cmd_vel | geometry_msgs/msg/Twist | subscribe, depth 1 |
| /hardware/emergency_stop | std_msgs/msg/Bool | true stop / false clear |
| /odom | nav_msgs/msg/Odometry | publish after two valid samples |
| /tf | tf2_msgs/msg/TFMessage | publish odom -> base_link |
| /hardware/status | diagnostic_msgs/msg/DiagnosticArray | publish every 0.5 s |

Status includes serial connection/error, encoder freshness and last device
timestamp/boot ID, command age, host E-stop/fault and raw counts. Cumulative
diagnostics include `malformed_total`, `startup_rejected_total`,
`encoder_timeout_total`, `sequence_gap_total`, `boot_change_total`,
`max_serial_callback_gap_ms`, `max_packet_backlog` and `last_fault_time`.
`last_fault_time` is Unix seconds from the host clock.
`malformed_consecutive` resets after a valid frame; the legacy
`malformed_packets` key remains. Parameters are startup-only; restart after
YAML edits (runtime edits are rejected).

## Phase 4D.4 serial reliability validation

Direct Serial captures reported 899 valid frames on Windows and 3,599 over
180 seconds on Ubuntu VMware, with no malformed frames. Earlier ROS `/odom`
showed 1.126–1.469 second gaps and three startup malformed warnings. The
worker and batch publication address these software paths, but live ROS
results after deployment are **NOT VERIFIED**. A ROS executor pause can still
reduce published `/odom` rate while encoder counts remain integrated; a reader
or device gap over 0.5 seconds must latch E-stop. No motor test is part of this
validation.

On Ubuntu ROS 2 Jazzy, with a mock PTY or an approved stationary setup and
E-stop active:

    source /opt/ros/jazzy/setup.bash
    cd ~/SLAM_KLTN/ros2_ws
    colcon build --packages-select amr_hardware --symlink-install
    source install/setup.bash
    colcon test --packages-select amr_hardware --event-handlers console_direct+
    colcon test-result --verbose
    ros2 launch amr_hardware hardware.launch.py params_file:=$PWD/src/amr_hardware/config/hardware.yaml
    ros2 topic hz /odom
    ros2 topic echo /hardware/status

Before live deployment, keep the 0.5-second encoder watchdog, verify the
configured serial device, and collect a new read-only `/odom`/diagnostic trace.
Rollback: stop the node, restore the prior `node.py` and remove the new
`serial_reader.py`, rebuild `amr_hardware`, and restart with E-stop active.

## Read-only WRMS telemetry (Phase 4D.2)

The Web Bridge forwards `/hardware/status` and `/odom` to FastAPI
`POST /api/ros/hardware-telemetry`. FastAPI publishes
`AMR_HARDWARE_TELEMETRY_UPDATED` on the existing WebSocket; Robot Management >
AMR-01 > Cảm biến reads `GET /api/ros/hardware-telemetry/{robot_id}`. The UI
separates HARDWARE and SIMULATION and marks samples STALE after 2 seconds and
OFFLINE after 5 seconds. Encoder counts require fresh encoder diagnostics.
Odometry (`odom`, not `map`) and velocity remain **UNCALIBRATED**; neither is a
verified warehouse position. This telemetry path has no motor or E-stop control.

Run FastAPI and the existing React frontend as documented in the repository.
On an isolated Ubuntu ROS 2 Jazzy domain, with the existing hardware node
already running in an authorized stationary bench setup, launch only the
read-only bridge:

    source /opt/ros/jazzy/setup.bash
    cd ~/SLAM_KLTN/ros2_ws
    source install/setup.bash
    ros2 launch web_bridge web_bridge.launch.py telemetry_only:=true telemetry_source:=HARDWARE use_sim_time:=false backend_url:=http://127.0.0.1:8000

The normal simulation Web Bridge defaults to SIMULATION and continues the
existing Gazebo/Nav2 path. Do not run simulation and hardware odometry on the
same ROS domain: both publish `/odom`, which has no publisher identity in the
message. `telemetry_only` never polls Nav2 commands or manages maps. Keep the
backend on a trusted network; the bridge ingest endpoint follows the existing
ROS bridge authentication model.

Manual read-only validation: inspect `ros2 topic echo /hardware/status --once`
and `ros2 topic echo /odom --once`, then read the API and AMR Sensors tab.
Confirm ESP32 connectivity, encoder counts, E-stop/fault and the last update;
disconnect the source and observe STALE then OFFLINE. `/odom` requires actual
encoder feedback; without it, the UI shows N/A. Physical validation remains
pending and is not covered by mock tests.

| Parameter | Default | Meaning |
| --- | --- | --- |
| wheel_radius | 0.0325 m | Gazebo prototype, calibrate loaded radius |
| wheel_separation | 0.25 m | Gazebo prototype, calibrate track |
| left_encoder_ticks_per_revolution / right_encoder_ticks_per_revolution | 899.95 / 895.0 | AMR-01 counts per wheel revolution after the gearbox |
| encoder_ticks_per_revolution | 897.475 | Shared parameter for legacy configurations without per-wheel values |
| gear_ratio | 1.0 | Multiply motor-shaft decoded ticks by ratio; use 1 for wheel ticks |
| left_encoder_sign / right_encoder_sign | 1 / -1 | Raw delta multiplier; RIGHT is -1 on AMR-01 physical wiring |
| encoder_counter_bits | 32 | 2..32; match firmware signed width |
| max_encoder_ticks_per_second | 20000 | Calibrate plausibility limit |
| max_linear_velocity | 0.22 m/s | Prototype chassis limit |
| max_angular_velocity | 1.0 rad/s | Prototype chassis limit |
| max_wheel_velocity | 0.35 m/s | Must not exceed firmware limit |
| cmd_vel_timeout / encoder_timeout | 0.5 / 0.5 s | Host watchdogs |
| serial_port / baudrate | /dev/ttyAMA2 / 115200 | Hardware UART on Raspberry Pi 5 |
| reconnect_interval | 1.0 s | Serial retry interval |
| max_malformed_packets | 5 | Consecutive invalid lines |
| cmd_vel_topic / odom_topic | /cmd_vel / /odom | Base topic names |
| odom_frame / base_frame | odom / base_link | Distinct TF frame names |

## Build/test on Ubuntu

    source /opt/ros/jazzy/setup.bash
    cd /home/huy/SLAM_KLTN/ros2_ws
    rosdep install --from-paths src --ignore-src -r -y
    colcon build --packages-select amr_hardware --symlink-install
    source install/setup.bash
    colcon test --packages-select amr_hardware --event-handlers console_direct+
    colcon test-result --verbose

ROS tests use real pyserial over Linux pseudo-terminals, inject mock ENC and
receive real Odometry/TF messages. They create a separate ROS domain automatically;
test /cmd_vel cannot reach Gazebo/hardware in the default domain. Firmware checks
require g++ and compile the .ino against host stubs, not the ESP32 target.

## Existing simulation

    source /opt/ros/jazzy/setup.bash
    source ~/SLAM_KLTN/ros2_ws/install/setup.bash
    ros2 launch amr_sim simulation.launch.py vm_compat:=true

Use existing SLAM/Nav2/Web commands. Do not launch amr_hardware on the same domain.

## Real base mode

Stop Gazebo first, configure measured hardware values and flash the configured
firmware. USB permission usually requires dialout group membership (log out/in
after changing groups). In a sourced Ubuntu terminal:

    ros2 launch amr_hardware hardware.launch.py params_file:=$HOME/SLAM_KLTN/ros2_ws/src/amr_hardware/config/hardware.yaml

Without ESP32, the node stays alive, reports serial_connected=false and retries;
it does not invent odometry. In another sourced terminal:

    ros2 topic echo /hardware/status

Only after encoder feedback is online and wheels are safely lifted:

    ros2 topic pub --once /hardware/emergency_stop std_msgs/msg/Bool '{data: false}'
    ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.05}}'

Ctrl-C stops the command publisher; host and firmware watchdogs must stop wheels.

    ros2 topic pub --once /hardware/emergency_stop std_msgs/msg/Bool '{data: true}'
    ros2 topic echo /odom
    ros2 run tf2_ros tf2_echo odom base_link

This launch starts only the base bridge. Physical LiDAR has a separate bench
launch documented in D200_CHECK.md. Real map -> odom, SLAM/Nav2 tuning and
autonomous navigation on hardware remain PENDING.
