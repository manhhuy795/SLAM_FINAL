import assert from 'node:assert/strict';
import { test } from 'node:test';
import {
  FLEET_TEST_PLANS,
  PLAN_ORDER,
  PLAN_POINTS,
  activeScenarioOf,
  movePoints,
  parseSplitRoutes,
  phaseMoves,
  planProgress,
} from './fleetTestScenarios.js';

const step = (label, detail, status = 'INFO') => ({ ts: '00:00:00', step: label, detail, status });

test('every plan phase draws only known points', () => {
  for (const id of PLAN_ORDER) {
    FLEET_TEST_PLANS[id].phases.forEach((phase, idx) => {
      for (const move of phaseMoves(id, idx)) {
        for (const stop of move.path) assert.ok(PLAN_POINTS[stop], `${id}#${idx}: ${stop}`);
      }
    });
  }
});

test('LINE-01 turns through CENTER, AMR-01 goes straight', () => {
  assert.deepEqual(movePoints({ robot: 'agv', path: ['HOME', 'DE_DO_2'] }).map((p) => p.id), ['HOME', 'CENTER', 'DE_DO_2']);
  assert.deepEqual(movePoints({ robot: 'agv', path: ['CENTER', 'DE_DO_1'] }).map((p) => p.id), ['CENTER', 'DE_DO_1']);
  assert.deepEqual(movePoints({ robot: 'amr', path: ['DE_DO_1', 'HOME_STANDBY'] }).map((p) => p.id), ['DE_DO_1', 'HOME_STANDBY']);
  assert.deepEqual(movePoints({ robot: 'agv', path: ['HOME'] }).map((p) => p.id), ['HOME']);
});

test('progress follows the runner log of the parallel Bài 3 swap', () => {
  const run = {
    scenario: 'proximity_yield',
    steps: [
      step('Bài 3', 'Chuẩn bị đối đầu: đưa LINE-01 → HOME và AMR-01 → DE_DO_1.'),
      step('Bài 3', 'Cho 2 xe đổi chỗ cùng lúc: LINE-01 → DE_DO_1 chạy thẳng, AMR-01 → HOME né khỏi line và đi vòng ngoài.'),
    ],
  };
  assert.deepEqual(planProgress('proximity_yield', run), { current: 1, done: false, failed: false, failReason: '' });
  run.steps.push(step('Bài 3', 'LINE-01 đã tới DE_DO_1 — AMR-01 đang vòng ngoài về HOME.'));
  assert.equal(planProgress('proximity_yield', run).current, 2);
  run.steps.push(step('Bài 3', 'Hoàn tất Bài 3 (ĐẠT) · yields=0, min_dist=0.55 m', 'PASS'));
  const p = planProgress('proximity_yield', run);
  assert.equal(p.current, 3);
  assert.equal(p.done, true);
  // AMR-01's detour is drawn through the corner pockets, LINE-01 straight through CENTER
  const [agvMove, amrMove] = FLEET_TEST_PLANS.proximity_yield.phases[1].moves;
  assert.deepEqual(movePoints(agvMove).map((pt) => pt.id), ['HOME', 'CENTER', 'DE_DO_1']);
  assert.deepEqual(movePoints(amrMove).map((pt) => pt.id), ['DE_DO_1', 'VIA_DE1_DE3', 'VIA_HOME_DE3', 'HOME']);
});

test('full suite: active scenario and timeout belong to the right Bài', () => {
  const run = {
    scenario: 'all_suite',
    steps: [
      step('Bài 1', 'Gửi LINE-01 tới DE_DO_1 để giữ khóa trạm.'),
      step('Bài 1', 'Hoàn tất Bài 1 (ĐẠT) · min_dist=0.46 m', 'PASS'),
      step('Bài 3', 'Chuẩn bị đối đầu: đưa LINE-01 → HOME và AMR-01 → DE_DO_1.'),
      step('Timeout', 'Quá thời gian (45s) khi chờ: LINE-01 ở HOME và AMR-01 ở DE_DO_1', 'FAIL'),
    ],
  };
  assert.equal(activeScenarioOf(run), 'proximity_yield');
  assert.deepEqual(
    [planProgress('station_lock', run).done, planProgress('station_lock', run).failed],
    [true, false],
  );
  const bai3 = planProgress('proximity_yield', run);
  assert.deepEqual([bai3.current, bai3.failed], [0, true]);
  assert.match(bai3.failReason, /Quá thời gian/);
  assert.equal(planProgress('center_mutex', run).current, -1);
  assert.equal(activeScenarioOf(null), null);
});

test('Bài 4 draws the real auto-split routes once logged', () => {
  const steps = [
    step('Bài 4A · Nhập kệ song song', 'Phát cùng lúc 2 chuyến nhập kệ (Hình trụ + Hộp chữ nhật) cho LINE-01 và AMR-01.'),
    step('Bài 4A', 'Lộ trình tự chia kệ: LINE-01=HOME→DE_DO_1→HOME | AMR-01=HOME→DE_DO_2→HOME_STANDBY', 'PASS'),
  ];
  assert.deepEqual(parseSplitRoutes(steps), {
    agv: ['HOME', 'DE_DO_1', 'HOME'],
    amr: ['HOME', 'DE_DO_2', 'HOME_STANDBY'],
  });
  assert.deepEqual(phaseMoves('full_rotation_2robot', 1, steps).map((m) => m.robot), ['agv', 'amr']);
  assert.deepEqual(phaseMoves('full_rotation_2robot', 1, []), FLEET_TEST_PLANS.full_rotation_2robot.phases[0].moves);
  assert.equal(parseSplitRoutes([]), null);
  assert.equal(planProgress('full_rotation_2robot', { steps }).current, 1);
});

test('Bài 5 (90-deg swap) and Bài 6 (reverse CENTER lock) track progress in collision_suite', () => {
  const run = {
    scenario: 'collision_suite',
    steps: [
      step('Bài 5', 'Chuẩn bị rẽ 90°: đưa AMR-01 → DE_DO_1 và LINE-01 → DE_DO_3.'),
      step('Bài 5', 'Cho 2 xe đổi chỗ rẽ 90° qua CENTER: LINE-01 (DE_DO_3 → CENTER → DE_DO_1) và AMR-01 (DE_DO_1 → DE_DO_3).'),
      step('Bài 5', 'LINE-01 đã qua khúc rẽ CENTER tới DE_DO_1 — AMR-01 đang vòng sang DE_DO_3.'),
      step('Bài 5', 'Hoàn tất Bài 5 (ĐẠT) · min_dist=0.45 m', 'PASS'),
      step('Bài 6', 'Chuẩn bị khóa chiều ngược: đưa LINE-01 → HOME và AMR-01 → CENTER.'),
      step('Bài 6', 'ĐẠT khóa CENTER chiều ngược: chặn lệnh rẽ 90° của LINE-01 (blocked_conflict).', 'PASS'),
    ],
  };
  assert.equal(activeScenarioOf(run), 'center_block_reverse');
  assert.deepEqual(planProgress('bent_swap_90', run), { current: 3, done: true, failed: false, failReason: '' });
  assert.deepEqual(planProgress('center_block_reverse', run), { current: 1, done: false, failed: false, failReason: '' });
});
