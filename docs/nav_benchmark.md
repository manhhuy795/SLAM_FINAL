# Navigation benchmark output (`logs/benchmarks/<run_id>/`)

`run_id = nav_<YYYYmmdd_HHMMSS>_<route>`, named after the run's **start** time in `+07:00` (`Asia/Ho_Chi_Minh`). All timestamps (`started_at`, `ended_at`, `created_at`, `Wall_Time`) use ISO 8601 with explicit `+07:00` offset.

## What the error means

All poses are **self-estimated** (TF `map->base_link` = `slam_toolbox` `map->odom` ∘ odometry `odom->base_link`). They are not ground truth. Fill `GT_X` / `GT_Y` by hand (tape or overhead camera) to report true accuracy.

When Nav2 returns `SUCCEEDED`, `web_bridge` (`web_bridge/measurement.py`) takes two snapshots of `map->base_link`, `map->odom`, and `odom->base_link`.

**Snapshot consistency (P0, 2026-12-10).** `slam_toolbox` stamps `map->odom` ahead of time
(scan stamp + `transform_timeout`, 0.5 s here). A chain lookup `lookup_transform(map, base_link, Time())`
therefore resolves to an *older* `map->odom` than a direct lookup of `map->odom`; right after a SLAM
correction the two differ by the whole correction. In runs before P0 this showed up as
`Decomp_Residual_cm > 0` (equal to `MapOdom_BaseDrift_2s_cm`) and a `Succ_*` pose one correction
behind. Since P0 each snapshot looks up `map->odom` and `odom->base_link` directly and stores
`map->base_link = map->odom ∘ odom->base_link` (`TF_Pose_Source = composed`; `chain` only if a direct
lookup failed), so `Decomp_Residual_cm` is 0 by construction.

| Snapshot | When |
|---|---|
| `Succ_*` | The instant the `NavigateToPose` result arrives (what the goal checker accepted) |
| `Settled_*` | Once `/odom` shows `|vx| < 0.01 m/s` and `|wz| < 0.02 rad/s` for `0.5 s` (timeout `3.0 s` → `Settle_Timeout = True`) |

**`Err_cm`, `Actual_X/Y`, `dX_cm`, `dY_cm` hold the SETTLED pose** (`= Settled_Err_cm`).

## `arrivals.csv` columns

The first 13 columns are unchanged (`Index, Station, Stage, State, Target_X, Target_Y, Actual_X, Actual_Y, dX_cm, dY_cm, Err_cm, Time_s, Recoveries`).

| Column | Frame / Formula | Time / Note |
|---|---|---|
| `Wall_Time` | ISO 8601 `+07:00` (`Asia/Ho_Chi_Minh`) | `SUCCEEDED` snapshot |
| `Ros_Stamp` | ROS clock (s) | `SUCCEEDED` snapshot |
| `Target_Yaw` | `map` (rad) | Goal yaw |
| `Yaw_Controlled` | `yaw_goal_tolerance < π - 0.01` (`bool`) | Read from `controller_server` (runtime or `nav2_real.yaml`) |
| `Succ_X/Y/Yaw`, `Succ_Err_cm`, `Succ_V` | `map` / `/odom` | At `SUCCEEDED` |
| `Settled_X/Y/Yaw`, `Settled_Err_cm` | `map` | At `SETTLED` |
| `Settled_YawErr_deg` | `|wrap(Settled_Yaw - Target_Yaw)|` (deg) | Blank when `Yaw_Controlled = False` |
| `Settle_YawChange_deg` | `|wrap(Settled_Yaw - Succ_Yaw)|` (deg) | Post-arrival yaw change between `SUCCEEDED` and `SETTLED` |
| `Settle_s`, `Settle_Timeout` | s / bool | Time to reach still window (timeout 3 s) |
| `MapOdom_TfJump_cm`, `MapOdom_TfJump_deg` | SE(2) `T_old^-1 ∘ T_new` (`map->odom` origin) | Legacy TF-origin metric between `SUCCEEDED` and `SETTLED` |
| `MapOdom_TfDrift_2s_cm` | max `||T_i^-1 ∘ T_succ||_xy` over `[t_succ - 2s, t_succ]` | Legacy TF-origin 2 s drift |
| `MapOdom_BaseJump_cm` | `||(T_new ∘ p_odom).xy - (T_old ∘ p_odom).xy|| × 100` | `base_link` displacement in `map` caused solely by `map->odom` between `SUCCEEDED` and `SETTLED` (`p_odom` at `SETTLED`) |
| `MapOdom_BaseJump_deg` | `|wrap(T_new.yaw - T_old.yaw)|` (deg) | Heading change of `map->odom` between `SUCCEEDED` and `SETTLED` |
| `MapOdom_BaseDrift_2s_cm` | max `||(T_succ ∘ p_odom).xy - (T_i ∘ p_odom).xy|| × 100` | Over `[t_succ - 2s, t_succ]` using `p_odom` at `SUCCEEDED` |
| `Odom_Travel_cm` | `||p_odom_settled.xy - p_odom_succ.xy|| × 100` | Physical `base_link` motion in `odom` between `SUCCEEDED` and `SETTLED` |
| `Decomp_Residual_cm` | `||(Settled - Succ)_map - (R(T_old)Δp_odom + ΔJump_Base)|| × 100` | Consistency check. `0` since P0; in older runs `> 0` marks a `Succ_*` pose built from a stale (pre-correction) `map->odom` |
| `Recovery_Reasons` | `/rosout` (`behavior_server`, `bt_navigator`, `controller_server`) | Behaviors (`spin/backup/wait/clear_costmap`) + latest WARN/ERROR (≤ 200 chars) |
| `Pose_Source` | `settled` / `succ` / `fallback` | Source of `Actual_X/Y` |
| `GT_X`, `GT_Y` | `map` (m) | Optional manual ground truth |
| `MapOdom_Stamp_s` | ROS clock (s) | `header.stamp` of `map->odom` at `SUCCEEDED` (P0) |
| `MapOdom_Stamp_Lead_s` | `MapOdom_Stamp_s − stamp(odom->base_link)` | Future-stamp lead of `slam_toolbox` (≈ `transform_timeout`) |
| `MapOdom_LastCorr_Age_s` | s | Time from the newest `map->odom` change (> 0.1 cm or > 0.05° between 10 Hz bridge samples, 5 s buffer) to `SUCCEEDED`; blank = none in buffer |
| `TF_Pose_Source` | `composed` / `chain` | How `map->base_link` was built for the snapshot |

The P0 columns are appended after `GT_Y`, so every older column keeps its position; CSVs written
before P0 load with these fields empty.

## `summary.json` & `run_config`

Includes unified `+07:00` timestamps (`started_at`, `ended_at`, `created_at`), `git_sha` (never `null`, falls back to `"unknown"` + `git_reason`), `git_dirty`, `config_sha256`, `nav2_params`, `slam_params`, `runtime_topics` (`/odom_slip_aware` pub/sub counts and `/localization/health` pub count), `use_ekf_effective`, `slip_aware_effective`, `auto_reloc_effective`, `config_warnings`, and canonical `config_label` (`A_baseline`, `B_ekf`, `C_ekf_slip`, or `custom`).
