# Motion fix 2026-12-11: deploy, verify, roll back

One deployment, one run of the navigation-page suite **"Trọn bộ 6 bài × 1 lần"** (`SUITE_ALL_X1`,
1/3 of the full `SUITE_ALL_X3` benchmark), one report command.

## What changed and why

| Change | Files | Evidence (flight logs 2026-12-11 20:34 / 21:27) |
|---|---|---|
| Smoother `deadband_velocity [0.0, 0.0, 0.05]`, `max_decel` angular -28, `max_accel` 2.6 | `pi_bringup/nav2_real.yaml` | Replay of the exact Jazzy smoother: with `scale_velocities` the w limit held v under 0.125, the linear deadband zeroed it and the host made a pure spin. Inner wheel driven backward while Nav2 drove forward: 987 (old) / 109 (accel 2.6 only) / 9 (now); false spins at stops 106 -> 10. |
| Spin sync: hold clock starts only when the reversing wheel can get its command (cap 0.8 s, blocked phase <= 1.0 s) | `amr_hardware/node.py` | Coming out of a drive the zero-crossing guard blocks the reversing wheel 0.6-0.9 s: 0/194 such spins engaged within 0.8 s. |
| Firmware wheel ramp 0.40 m/s^2, proportional per wheel, per-wheel floor 0.10, CFG maximum 0.40 | `firmware/`, `hardware.yaml` | Equal 0.20 ramps ran a 0.125/0.24 curve straight for 0.6 s; 0 -> 0.15 m/s took 1.0-1.4 s. Plant sim: 0.60 lagged, so it is refused. |
| RAMP CFG re-sent after an ESP32 reboot; a rejected RAMP keeps ESTOP latched; IMU CFG ACK handled | `amr_hardware/node.py` | A reboot silently returned the firmware to 0.20 / IMU off; old firmware NACKed RAMP but DIAG then reported only STARTUP_ESTOP, so ESTOP could be cleared. |
| `/hardware/status` publishes ramp CFG state + spin-sync counters; flight recorder logs them (`hw_status`), the odom pose and 20 Hz false-spin counts | `node.py`, `pi_bringup/flight_recorder.py` | The recorder starts 15-30 s after amr_hardware: connect-time /rosout lines never reached it. |
| RPP `min_approach_linear_velocity` 0.16 -> 0.13 | `pi_bringup/nav2_real.yaml` | Coast after "Reached the goal" median 3.4 cm. Only straight finals benefit: in a curve the host lifts the inner wheel to 0.125, so v = max(v, 0.125 + 0.125|w|) (31% of final-approach samples). |
| **REVERTED 2026-12-12** (flight 14:06: wheels ran away to 0.33 m/s, 7 cm coast past goals, DE_DO_2 failed; spin sync also set to 0.0). 2026-12-12: driving overspeed guard LIFTS the wheel target to measured/1.45 instead of zeroing it (spins and uncoverable speeds still 0); `coast_guard_lifts_total` in `/hardware/status` | `amr_hardware/node.py`, `flight_recorder.py` | Run 2026-12-12 00:32 (first run with all fixes): when a curve tightened, the inner wheel (still at ~0.20) was above 1.45 x 0.125 and was zeroed: it stopped (30% of established-curve samples, 351 of 564 stops right after the guard), the base pivoted and restarted slowly. Moving time 21.4 s/goal vs 16.9 before. Lifted target keeps measured <= 1.45 x target < 2 x target (firmware OVERSPEED latch). |
| `start_robot.sh` passes `firmware_ramp_*` only when set | `pi_bringup/start_robot.sh` | An empty `firmware_ramp_mps2:=` made `ros2 launch` refuse to start amr_hardware (no /odom, IMU, TF). |
| Navigation page: run state survives page changes, hidden map unmounted, F5 asks to confirm during a run, `SUITE_ALL_X1` | `web/src/App.jsx`, `NavigationPanel.jsx` | Leaving the page unmounted the run; the hidden map kept polling and redrawing. |

## Order (firmware FIRST)

The new `amr_hardware` sends `CFG,RAMP` at connect. Firmware without RAMP rejects it and ESTOP then
stays latched (by design). Flash the firmware before the Pi update, or set
`FW_RAMP_MPS2=0` in `backend.env` to run the new host on old firmware.

1. Flash firmware (Windows, ESP32 on COM5, or OTA):
   ```powershell
   Set-Location F:\SLAM_KLTN_FINAL\firmware
   & $env:USERPROFILE\.platformio\penv\Scripts\pio.exe run -e esp32-s3-devkitc-1 -t upload
   # or OTA: & $env:USERPROFILE\.platformio\penv\Scripts\pio.exe run -e esp32-s3-ota -t upload
   ```
2. Copy the Pi files and build `amr_hardware`:
   ```powershell
   scp F:/SLAM_KLTN_FINAL/pi_bringup/nav2_real.yaml F:/SLAM_KLTN_FINAL/pi_bringup/start_robot.sh F:/SLAM_KLTN_FINAL/pi_bringup/flight_recorder.py huy@192.168.1.192:~/SLAM_KLTN_FINAL/pi_bringup/
   scp F:/SLAM_KLTN_FINAL/ros2_ws/src/amr_hardware/amr_hardware/node.py F:/SLAM_KLTN_FINAL/ros2_ws/src/amr_hardware/amr_hardware/protocol.py F:/SLAM_KLTN_FINAL/ros2_ws/src/amr_hardware/amr_hardware/imu_calibration.py huy@192.168.1.192:~/SLAM_KLTN_FINAL/ros2_ws/src/amr_hardware/amr_hardware/
   scp F:/SLAM_KLTN_FINAL/ros2_ws/src/amr_hardware/config/hardware.yaml huy@192.168.1.192:~/SLAM_KLTN_FINAL/ros2_ws/src/amr_hardware/config/
   scp F:/SLAM_KLTN_FINAL/ros2_ws/src/amr_hardware/launch/hardware.launch.py huy@192.168.1.192:~/SLAM_KLTN_FINAL/ros2_ws/src/amr_hardware/launch/
   ssh -t huy@192.168.1.192 "cd ~/SLAM_KLTN_FINAL/ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build --packages-select amr_hardware && sudo systemctl restart amr-robot.service"
   ```
3. Check the ramp before driving (about 60 s after the restart), in an SSH shell on the Pi:
   ```bash
   source /opt/ros/jazzy/setup.bash
   export ROS_DOMAIN_ID=0 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
   ros2 topic echo --once /hardware/status | grep -A1 -E "firmware_ramp_cfg|spin_sync_max"
   ```
   Expect `firmware_ramp_cfg` = `accepted`. `rejected` = the firmware was not flashed (ESTOP stays
   latched). `pending` = no ACK yet: an ESTOP release is refused and the CFG is re-sent; retry.
4. Web: reload the page once (Vite dev picks up the frontend changes).
5. Run **"Trọn bộ 6 bài × 1 lần"** from the navigation page. Leaving the page is safe now;
   reloading it (F5) during a run still ends the run, and the browser asks first.

## Report

```powershell
scp "huy@192.168.1.192:~/SLAM_KLTN_FINAL/logs/flight_*.jsonl" F:/SLAM_KLTN_FINAL/logs/
Set-Location F:\SLAM_KLTN_FINAL
py -3.11 tools/motion_report.py logs/flight_<new>.jsonl --bench logs/benchmarks/nav_<new run>
```

The report compares against `logs/flight_20261211_212751.jsonl` and prints DAT / KHONG DAT per
change; a required metric without data prints THIEU DU LIEU (also a failure). Time-cost rows:
moving s/goal, spin command -> real rotation, inner wheel stopped in curves.

### Spin-sync A/B inside one run

Run 2026-12-12 00:32: spin sync cut in-place drift (median 3.2 -> 1.6 cm, p90 13.5 -> 5.4 cm vs
the 20:34 run without it) but a spin now starts turning after 1.0 s (was 0.4 s): after the
release the held wheel still has to break away on its own. Spin <-> drive switching then idles
~1 s each way and 23 of 27 "Failed to make progress" came from that loop. To decide with one run,
switch the hold live at the half-way point of `SUITE_ALL_X3` (after the 3rd of 6 suites):

```bash
ros2 param set /amr_hardware spin_sync_max_hold_sec 0.0
```

then `py -3.11 tools/motion_report.py logs/flight_<new>.jsonl --split-spin-sync` prints moving
time, spin dead time, no-progress, drift and backups for each half.

## Live rollback during the run (no build, no flash)

Run these in an SSH shell on the Pi after:
`source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=0 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`

| Symptom | Command |
|---|---|
| Robot stutters or stalls at spin starts | `ros2 param set /amr_hardware spin_sync_max_hold_sec 0.0` |
| Unexpected one-wheel jerks at drive starts | `ros2 param set /velocity_smoother deadband_velocity "[0.125, 0.0, 0.05]"` |
| Spins stop too abruptly | `ros2 param set /velocity_smoother max_decel "[-1.5, 0.0, -9.0]"` |
| Back to the 100% old smoother | the two lines above plus `ros2 param set /velocity_smoother max_accel "[0.8, 0.0, 8.0]"` (re-creates the false spins at drive starts) |
| Robot stops short of goals | `ros2 param set /controller_server FollowPath.min_approach_linear_velocity 0.16` |
| Robot drives jerkily or slips | `FW_RAMP_MPS2=0.20` and `FW_RAMP_PROP=false` in `pi_bringup/backend.env`, then `sudo systemctl restart amr-robot.service` |
| Wheels surge when they break away (assist added 2026-12-12, CFG `BREAKAWAY`, off by default) | `FW_BREAKAWAY=false` in `pi_bringup/backend.env`, then restart the service; `/hardware/status` shows `firmware_breakaway_cfg` (`rejected` = old firmware or NVS `smooth_pi` off) |

Confirm with `ros2 param get` on the same node. If a parameter refuses the live change, edit the YAML
and restart the service instead.

## Open point (not changed here)

Firmware production VEL has two modes chosen by NVS `smooth_pi` (default off). On the test plant
model, without smooth PI the 1.10 x target overspeed-coast guard cycles one wheel at any ramp,
the legacy 0.20 included; with smooth PI every ramp tracks with zero coasts. The robot's current
`smooth_pi` value is not in the logs. Changing it is an NVS write and needs a separate decision.
