// Arrival measurement from the web_bridge terminal status (status.arrival).
// The bridge snapshots map->base_link, map->odom, and odom->base_link at SUCCEEDED ("succ")
// and again once the robot is still ("settled"); Err_cm uses the settled pose. Without a
// bridge measurement we fall back to the last known pose and mark pose_source = "fallback".

const num = (value) => (value === null || value === undefined || value === '' ? NaN : Number(value));
const finiteOrNull = (value) => (Number.isFinite(num(value)) ? num(value) : null);

export function wrapAngle(rad) {
  return Math.atan2(Math.sin(rad), Math.cos(rad));
}

export function isYawControlled(yawGoalTolerance) {
  const v = num(yawGoalTolerance);
  return Number.isFinite(v) && v < Math.PI - 0.01;
}

export function formatIsoHcm(date = new Date()) {
  const d = date instanceof Date ? date : new Date(date);
  const hcmMs = d.getTime() + 7 * 60 * 60 * 1000;
  const h = new Date(hcmMs);
  const pad = (n, w = 2) => String(n).padStart(w, '0');
  return (
    `${h.getUTCFullYear()}-${pad(h.getUTCMonth() + 1)}-${pad(h.getUTCDate())}` +
    `T${pad(h.getUTCHours())}:${pad(h.getUTCMinutes())}:${pad(h.getUTCSeconds())}` +
    `.${pad(h.getUTCMilliseconds(), 3)}+07:00`
  );
}

function poseOf(snapshot) {
  const pose = snapshot?.pose;
  return pose && Number.isFinite(num(pose.x)) && Number.isFinite(num(pose.y)) ? pose : null;
}

function errCm(pose, tx, ty) {
  if (!pose || !Number.isFinite(tx) || !Number.isFinite(ty)) return null;
  return Math.hypot((num(pose.x) - tx) * 100, (num(pose.y) - ty) * 100);
}

function yawDiffDeg(a, b) {
  if (!Number.isFinite(a) || !Number.isFinite(b)) return null;
  return Math.abs((wrapAngle(a - b) * 180) / Math.PI);
}

export function measureArrival(status, fallbackPose) {
  const goal = status?.goal;
  const tx = num(goal?.x);
  const ty = num(goal?.y);
  const arrival = status?.arrival || null;
  const succ = poseOf(arrival?.succ);
  const settled = poseOf(arrival?.settled);

  let pose = settled || succ;
  let poseSource = settled ? 'settled' : (succ ? 'succ' : 'fallback');
  if (!pose) {
    pose = [fallbackPose, status?.current_pose].find(
      (p) => p && Number.isFinite(num(p.x)) && Number.isFinite(num(p.y)),
    ) || null;
  }

  const ax = pose ? num(pose.x) : NaN;
  const ay = pose ? num(pose.y) : NaN;
  const hasBoth = Number.isFinite(tx) && Number.isFinite(ty) && Number.isFinite(ax) && Number.isFinite(ay);
  const dxCm = hasBoth ? (ax - tx) * 100 : null;
  const dyCm = hasBoth ? (ay - ty) * 100 : null;

  const runConfig = arrival?.run_config ?? null;
  const targetYaw = finiteOrNull(goal?.yaw);
  const succYaw = succ ? finiteOrNull(succ.yaw) : null;
  const settledYaw = settled ? finiteOrNull(settled.yaw) : null;

  let yawControlled = null;
  if (typeof runConfig?.yaw_controlled === 'boolean') {
    yawControlled = runConfig.yaw_controlled;
  } else if (runConfig?.yaw_goal_tolerance !== undefined && runConfig?.yaw_goal_tolerance !== null) {
    yawControlled = isYawControlled(runConfig.yaw_goal_tolerance);
  }

  const settleYawChangeDeg =
    finiteOrNull(arrival?.settle_yaw_change_deg) ??
    (succYaw !== null && settledYaw !== null ? yawDiffDeg(settledYaw, succYaw) : null);

  const settledYawErrDeg =
    yawControlled === true && settledYaw !== null && targetYaw !== null
      ? yawDiffDeg(settledYaw, targetYaw)
      : null;

  const tfJumpCm = finiteOrNull(arrival?.map_odom_tf_jump_cm ?? arrival?.map_odom_jump_cm);
  const tfJumpDeg = finiteOrNull(arrival?.map_odom_tf_jump_deg ?? arrival?.map_odom_jump_deg);
  const tfDrift2sCm = finiteOrNull(arrival?.map_odom_tf_drift_2s_cm ?? arrival?.map_odom_drift_2s_cm);

  return {
    tx,
    ty,
    ax,
    ay,
    dxCm,
    dyCm,
    errCm: hasBoth ? Math.hypot(dxCm, dyCm) : null,
    poseSource,
    measurement: {
      wall_time: arrival?.succ?.wall_time ?? null,
      ros_stamp: finiteOrNull(arrival?.succ?.ros_stamp),
      target_yaw: targetYaw,
      yaw_controlled: yawControlled,
      succ_x: succ ? num(succ.x) : null,
      succ_y: succ ? num(succ.y) : null,
      succ_yaw: succYaw,
      succ_err_cm: errCm(succ, tx, ty),
      succ_v: finiteOrNull(arrival?.succ?.vx),
      settled_x: settled ? num(settled.x) : null,
      settled_y: settled ? num(settled.y) : null,
      settled_yaw: settledYaw,
      settled_err_cm: errCm(settled, tx, ty),
      settled_yaw_err_deg: settledYawErrDeg,
      settle_yaw_change_deg: settleYawChangeDeg,
      settle_s: finiteOrNull(arrival?.settle_s),
      settle_timeout: typeof arrival?.settle_timeout === 'boolean' ? arrival.settle_timeout : null,
      map_odom_tf_jump_cm: tfJumpCm,
      map_odom_tf_jump_deg: tfJumpDeg,
      map_odom_tf_drift_2s_cm: tfDrift2sCm,
      map_odom_jump_cm: tfJumpCm,
      map_odom_jump_deg: tfJumpDeg,
      map_odom_drift_2s_cm: tfDrift2sCm,
      map_odom_base_jump_cm: finiteOrNull(arrival?.map_odom_base_jump_cm),
      map_odom_base_jump_deg: finiteOrNull(arrival?.map_odom_base_jump_deg),
      map_odom_base_drift_2s_cm: finiteOrNull(arrival?.map_odom_base_drift_2s_cm),
      odom_travel_cm: finiteOrNull(arrival?.odom_travel_cm),
      decomp_residual_cm: finiteOrNull(arrival?.decomp_residual_cm),
      // P0 TF timing at SUCCEEDED (absent from older bridges -> null).
      map_odom_stamp_s: finiteOrNull(arrival?.map_odom_stamp_s ?? arrival?.succ?.map_odom_stamp_s),
      map_odom_stamp_lead_s: finiteOrNull(arrival?.map_odom_stamp_lead_s ?? arrival?.succ?.map_odom_stamp_lead_s),
      last_map_odom_corr_age_s: finiteOrNull(arrival?.last_map_odom_corr_age_s),
      tf_pose_source: typeof (arrival?.tf_pose_source ?? arrival?.succ?.tf_source) === 'string'
        ? (arrival?.tf_pose_source ?? arrival?.succ?.tf_source)
        : null,
      recovery_reasons: typeof arrival?.recovery_reasons === 'string' && arrival.recovery_reasons.trim()
        ? arrival.recovery_reasons.trim().slice(0, 200)
        : null,
      pose_source: poseSource,
    },
    runConfig,
  };
}

// Rounded copy of the measurement fields for the benchmark-report payload.
export function measurementPayload(measurement) {
  const digits = {
    ros_stamp: 3, target_yaw: 3, succ_x: 3, succ_y: 3, succ_yaw: 3, succ_err_cm: 2, succ_v: 3,
    settled_x: 3, settled_y: 3, settled_yaw: 3, settled_err_cm: 2,
    settled_yaw_err_deg: 2, settle_yaw_change_deg: 2, settle_s: 2,
    map_odom_tf_jump_cm: 2, map_odom_tf_jump_deg: 2, map_odom_tf_drift_2s_cm: 2,
    map_odom_jump_cm: 2, map_odom_jump_deg: 2, map_odom_drift_2s_cm: 2,
    map_odom_base_jump_cm: 2, map_odom_base_jump_deg: 2, map_odom_base_drift_2s_cm: 2,
    odom_travel_cm: 2, decomp_residual_cm: 2,
    map_odom_stamp_s: 3, map_odom_stamp_lead_s: 3, last_map_odom_corr_age_s: 2,
  };
  const out = {};
  for (const [key, value] of Object.entries(measurement || {})) {
    out[key] = key in digits && Number.isFinite(value) ? Number(value.toFixed(digits[key])) : value;
  }
  return out;
}
