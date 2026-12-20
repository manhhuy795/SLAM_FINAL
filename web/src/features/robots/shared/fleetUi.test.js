import assert from 'node:assert/strict';
import { test } from 'node:test';
import {
  FLEET_STATIONS,
  formatPeerDistance,
  getFleetAlert,
  getFleetQueue,
  getFleetRobotName,
  getRobotDisplayName,
  getStationLocks,
  getStationRole,
  summarizeCommandResult,
} from './fleetUi.js';

test('display names are AMR-01 and LINE-01 (AGV_Ver2) everywhere', () => {
  assert.equal(getRobotDisplayName({ robot_code: 'AMR-01', robot_type: 'AMR' }), 'AMR-01');
  assert.equal(getRobotDisplayName({ robot_code: 'LINE-01', robot_type: 'LINE' }), 'LINE-01 (AGV_Ver2)');
  assert.equal(getFleetRobotName('AGV_Ver2'), 'LINE-01 (AGV_Ver2)');
  assert.equal(getFleetRobotName('LINE-01'), 'LINE-01 (AGV_Ver2)');
  assert.equal(getFleetRobotName('AMR-01'), 'AMR-01');
  assert.equal(getFleetRobotName(''), '');
});

test('banner is never green unless both robots are online', () => {
  assert.equal(getFleetAlert({ amr: { connected: true }, agv: { connected: true }, alert_level: 'ok' }).level, 'ok');
  const offline = getFleetAlert({ amr: {}, agv: {}, alert_level: 'ok' });
  assert.equal(offline.level, 'warning');
  assert.equal(offline.bothOffline, true);
  assert.equal(getFleetAlert({ amr: { connected: true }, agv: {} }).level, 'warning');
  assert.equal(getFleetAlert(null).bothOffline, true);
  const danger = getFleetAlert({ amr: { connected: true }, agv: { connected: true }, alert_level: 'danger', alert_message: 'X' });
  assert.deepEqual([danger.level, danger.text], ['danger', 'X']);
});

test('station locks include a robot physically inside CENTER', () => {
  const locks = getStationLocks({
    station_locks: { DE_DO_1: 'AGV_Ver2' },
    amr: { robot_id: 'AMR-01', in_center: true },
    agv: { robot_id: 'AGV_Ver2', in_center: false },
  });
  assert.deepEqual(locks.map((l) => l.station), FLEET_STATIONS);
  assert.equal(locks.find((l) => l.station === 'DE_DO_1').ownerName, 'LINE-01 (AGV_Ver2)');
  assert.equal(locks.find((l) => l.station === 'CENTER').owner, 'AMR-01');
  assert.equal(locks.find((l) => l.station === 'HOME').owner, '');
});

test('station role prefers target, then queued, then current', () => {
  assert.equal(getStationRole('HOME', { current: 'HOME', target: 'HOME' }), 'target');
  assert.equal(getStationRole('DE_DO_2', { current: 'HOME', queued: 'DE_DO_2' }), 'queued');
  assert.equal(getStationRole('HOME', { current: 'home' }), 'current');
  assert.equal(getStationRole('CENTER', { current: 'HOME' }), null);
});

test('queue lists yield, queued AMR goal and pending AGV command', () => {
  assert.deepEqual(getFleetQueue({}), []);
  const items = getFleetQueue({
    yielding_for_agv: true,
    yield_resume_station: 'DE_DO_1',
    queued_amr_command: { station: 'DE_DO_2', waiting_for: 'AGV_Ver2' },
    pending_agv_command: { cmd: 'GO_TO:HOME', cmd_id: 7, reason: 'operator_goto' },
  });
  assert.deepEqual(items.map((i) => i.key), ['yield', 'queued', 'agv']);
  assert.match(items[1].detail, /LINE-01 \(AGV_Ver2\)/);
  assert.match(items[2].detail, /#7/);
});

test('queue shows AMR-01 detouring or waiting beside LINE-01\'s line', () => {
  const detour = getFleetQueue({
    amr_route: { goal: 'HOME', hold: false, legs: [{ code: 'VIA_DE1_DE3' }, { code: 'VIA_HOME_DE3' }, { code: 'HOME' }] },
  });
  assert.equal(detour[0].key, 'route');
  assert.match(detour[0].label, /vòng ngoài line → HOME/);
  assert.match(detour[0].detail, /2 điểm/);
  const hold = getFleetQueue({ amr_route: { goal: 'DE_DO_3', hold: true, legs: [] } });
  assert.equal(hold[0].level, 'warning');
  assert.match(hold[0].detail, /DE_DO_3/);
  assert.deepEqual(getFleetQueue({ amr_route: { goal: 'HOME', hold: false, legs: [{ code: 'HOME' }] } }), []);
});

test('command results map to feedback levels', () => {
  assert.equal(summarizeCommandResult({ status: 'blocked_conflict', message: 'm' }).level, 'danger');
  assert.equal(summarizeCommandResult({ status: 'blocked_obstacle', message: 'o' }).level, 'danger');
  assert.equal(summarizeCommandResult({ status: 'queued_conflict' }).level, 'warning');
  assert.equal(summarizeCommandResult(undefined).level, 'ok');
  assert.equal(formatPeerDistance(0.456), '0.46 m');
  assert.equal(formatPeerDistance(null), '—');
});

test('queue shows LINE-01 AGV detour route around shared LiDAR obstacle', () => {
  const items = getFleetQueue({
    agv_detour_route: {
      goal: 'DE_DO_1',
      full_path: ['HOME', 'DE_DO_2', 'DE_DO_1'],
      waypoints: ['DE_DO_2', 'DE_DO_1'],
    },
  });
  assert.equal(items.length, 1);
  assert.equal(items[0].key, 'agv_detour');
  assert.match(items[0].label, /vòng né vật cản LiDAR → DE_DO_1/);
  assert.match(items[0].detail, /HOME → DE_DO_2 → DE_DO_1/);
});
