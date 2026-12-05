Analyze the latest (or user-specified `$ARGUMENTS`) AMR flight telemetry log in `F:/SLAM_KLTN_FINAL/logs/` using a concise Python script (do NOT `Read` raw `.jsonl` files directly).

Run this diagnostic command via PowerShell `py -3.11 -c`:
1. Select `$ARGUMENTS` if provided, otherwise the newest `F:/SLAM_KLTN_FINAL/logs/flight_*.jsonl`.
2. Print:
   - Total records, duration (`t` range), and every `type == 'event'` or `type == 'plan'` goal change.
   - Count of `Goal succeeded`, `Goal failed`, `Goal canceled`, `detected collision ahead`, `backup`, `spin`, and any `amr_hardware` / `web_bridge` errors (`ESTOP_ACTIVE`, `OVERSPEED`, `WHEEL_STALL`, `ENCODER_SIGN`).
   - Any tick where active wheel targets (`|w| > 0.001`) fell outside `[0.125, 0.240] m/s` or actual wheel speed (`vx ∓ 0.125*wz`) exceeded `max(0.12, 2.0*|target|)` or dropped below `-0.02 m/s` relative to target sign.
   - If a failure/cancel occurred, print the 25 ticks immediately preceding that timestamp (`pose`, `odom_vel`, `cmd_nav`, `cmd_smooth`, `cmd_out`, `wheels`, `heading_err_deg`, `cost_base_nose`, `lidar_m`).
3. Summarize the root cause concisely in Vietnamese with exact timestamps and file references.
