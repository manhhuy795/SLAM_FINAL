import assert from 'node:assert/strict';
import { test } from 'node:test';
import { formatIsoHcm, isYawControlled, measureArrival, measurementPayload } from './arrivalMeasurement.js';

const goal = { x: 1.06, y: 0.66, yaw: 1.571 };

const arrival = {
  succ: { pose: { x: 1.08, y: 0.66, yaw: 1.5 }, map_odom: { x: 0, y: 0, yaw: 0 }, vx: 0.16, wz: 0.0,
    ros_stamp: 1765293301.1234, wall_time: '2026-12-09T22:15:01.123+07:00' },
  settled: { pose: { x: 1.10, y: 0.69, yaw: 1.52 }, map_odom: { x: 0.004, y: 0, yaw: 0 }, vx: 0, wz: 0 },
  settle_s: 0.85,
  settle_timeout: false,
  map_odom_tf_jump_cm: 14.0,
  map_odom_tf_jump_deg: 5.5,
  map_odom_tf_drift_2s_cm: 9.3,
  map_odom_base_jump_cm: 0.4,
  map_odom_base_jump_deg: 5.5,
  map_odom_base_drift_2s_cm: 1.2,
  odom_travel_cm: 3.1,
  decomp_residual_cm: 0.02,
  recovery_reasons: 'behaviors=[backup(1)]; last_err=controller_server: collision',
  run_config: { SLAM_MODE: 'localization', USE_EKF: '0', yaw_goal_tolerance: 3.14, yaw_controlled: false },
};

test('error uses settled pose, gates yaw error by yaw_controlled, and maps BaseJump + Recovery_Reasons', () => {
  const m = measureArrival({ goal, arrival, current_pose: { x: 9, y: 9 } }, { x: 8, y: 8 });
  assert.equal(m.poseSource, 'settled');
  assert.equal(m.ax, 1.10);
  assert.ok(Math.abs(m.errCm - 5.0) < 1e-9);
  assert.equal(m.measurement.yaw_controlled, false);
  assert.equal(m.measurement.settled_yaw_err_deg, null);
  assert.ok(m.measurement.settle_yaw_change_deg > 1.0 && m.measurement.settle_yaw_change_deg < 1.2);
  assert.equal(m.measurement.map_odom_tf_jump_cm, 14.0);
  assert.equal(m.measurement.map_odom_base_jump_cm, 0.4);
  assert.equal(m.measurement.odom_travel_cm, 3.1);
  assert.equal(m.measurement.decomp_residual_cm, 0.02);
  assert.equal(m.measurement.recovery_reasons, arrival.recovery_reasons);
  assert.deepEqual(m.runConfig, arrival.run_config);
});

test('yaw error is populated when yaw_controlled is true', () => {
  const controlled = {
    ...arrival,
    run_config: { yaw_goal_tolerance: 0.2, yaw_controlled: true },
  };
  const m = measureArrival({ goal: { x: 1.06, y: 0.66, yaw: 1.52 + Math.PI / 18 }, arrival: controlled }, null);
  assert.equal(m.measurement.yaw_controlled, true);
  assert.ok(Math.abs(m.measurement.settled_yaw_err_deg - 10.0) < 1e-6);
  assert.equal(isYawControlled(3.14), false);
  assert.equal(isYawControlled(0.25), true);
});

test('formatIsoHcm always emits +07:00 offset', () => {
  const formatted = formatIsoHcm(new Date('2026-12-09T17:15:01.963Z'));
  assert.equal(formatted, '2026-12-10T00:15:01.963+07:00');
});

test('FAILED leg without a settled snapshot uses the SUCCEEDED-time snapshot', () => {
  const m = measureArrival({ goal, arrival: { ...arrival, settled: null, settle_s: null } }, null);
  assert.equal(m.poseSource, 'succ');
  assert.equal(m.ax, 1.08);
  assert.equal(m.measurement.settled_x, null);
});

test('no bridge measurement falls back to the last pose and is marked', () => {
  const m = measureArrival({ goal, current_pose: { x: 1.0, y: 0.66 } }, { x: 1.03, y: 0.62 });
  assert.equal(m.poseSource, 'fallback');
  assert.equal(m.ax, 1.03);
  assert.equal(m.measurement.pose_source, 'fallback');
  assert.equal(m.measurement.succ_x, null);
  assert.equal(m.runConfig, null);
});

test('missing pose everywhere gives null error, not NaN', () => {
  const m = measureArrival({ goal }, null);
  assert.equal(m.errCm, null);
  assert.equal(m.dxCm, null);
});

test('payload rounds numbers and leaves text and booleans alone', () => {
  const m = measureArrival({ goal, arrival }, null);
  const p = measurementPayload(m.measurement);
  assert.equal(p.ros_stamp, 1765293301.123);
  assert.equal(p.settle_timeout, false);
  assert.equal(p.yaw_controlled, false);
  assert.equal(p.pose_source, 'settled');
  assert.equal(p.settled_err_cm, 5);
  assert.equal(p.map_odom_base_jump_cm, 0.4);
  assert.equal(p.recovery_reasons, arrival.recovery_reasons);
  assert.equal(measurementPayload(undefined).pose_source, undefined);
});

test('P0 TF timing fields pass through and round, and are null for older bridges', () => {
  const withP0 = {
    ...arrival,
    map_odom_stamp_s: 1765303296.47123,
    map_odom_stamp_lead_s: 0.49871,
    last_map_odom_corr_age_s: 0.3149,
    tf_pose_source: 'composed',
  };
  const p = measurementPayload(measureArrival({ goal, arrival: withP0 }, null).measurement);
  assert.equal(p.map_odom_stamp_s, 1765303296.471);
  assert.equal(p.map_odom_stamp_lead_s, 0.499);
  assert.equal(p.last_map_odom_corr_age_s, 0.31);
  assert.equal(p.tf_pose_source, 'composed');

  const fromSucc = measureArrival({
    goal,
    arrival: { ...arrival, succ: { ...arrival.succ, map_odom_stamp_lead_s: 0.5, tf_source: 'chain' } },
  }, null).measurement;
  assert.equal(fromSucc.map_odom_stamp_lead_s, 0.5);
  assert.equal(fromSucc.tf_pose_source, 'chain');

  const old = measureArrival({ goal, arrival }, null).measurement;
  assert.equal(old.map_odom_stamp_lead_s, null);
  assert.equal(old.last_map_odom_corr_age_s, null);
  assert.equal(old.tf_pose_source, null);
});
