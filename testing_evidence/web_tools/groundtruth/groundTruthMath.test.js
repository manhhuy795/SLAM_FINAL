import assert from 'node:assert/strict';
import { test } from 'node:test';
import {
  CSV_HEADERS,
  TAPE_CALIBRATED_STATIONS,
  computeMeasurementRow,
  exportRowsToCsv,
  exportSummaryToMarkdown,
  slotsToMeasurementRows,
  summarizeMeasurements,
} from './groundTruthMath.js';

test('computes e_GT = sqrt(dx^2 + dy^2), GT_X/GT_Y, and SLAM diff from mm inputs', () => {
  const row = computeMeasurementRow({
    station: 'DE_DO_1',
    payloadKg: 1.3,
    repeatIdx: 1,
    mode: 'xy',
    dxInput: '30',
    dyInput: '-40',
    unit: 'mm',
    slamX: '1.80',
    slamY: '-0.15',
    runId: 'GT_TEST',
  });
  assert.equal(row.dxCm, 3);
  assert.equal(row.dyCm, -4);
  assert.equal(row.gtErrCm, 5);
  assert.equal(row.gtX, 1.81);
  assert.equal(row.gtY, -0.16);
  // SLAM delta from (1.78, -0.12): (0.02, -0.03) m = sqrt(4 + 9) = 3.606 cm
  assert.equal(row.slamErrCm, 3.606);
  assert.equal(row.diffCm, -1.394);
});

test('supports direct single-ruler e_GT mode in cm', () => {
  const row = computeMeasurementRow({
    station: 'HOME',
    payloadKg: 0,
    mode: 'direct',
    directDistInput: '2.4',
    unit: 'cm',
    slamErrCmManual: '2.9',
  });
  assert.equal(row.gtErrCm, 2.4);
  assert.equal(row.gtX, null);
  assert.equal(row.slamErrCm, 2.9);
  assert.equal(row.diffCm, 0.5);
});

test('summarizes payload groups and exports 17-column thesis CSV and Markdown', () => {
  const rows = [
    computeMeasurementRow({ station: 'HOME', payloadKg: 0, mode: 'direct', directDistInput: '20', unit: 'mm', slamErrCmManual: '2.5', runId: 'R1' }),
    computeMeasurementRow({ station: 'CENTER', payloadKg: 0, mode: 'direct', directDistInput: '40', unit: 'mm', slamErrCmManual: '3.5', runId: 'R1' }),
    computeMeasurementRow({ station: 'DE_DO_1', payloadKg: 1.3, mode: 'xy', dxInput: '30', dyInput: '40', unit: 'mm', slamErrCmManual: '4.2', runId: 'R2' }),
  ];
  const sum = summarizeMeasurements(rows);
  assert.equal(sum.all.count, 3);
  assert.equal(sum.noLoad.gt.mean, 3);
  assert.equal(sum.loaded.gt.mean, 5);
  assert.equal(sum.all.gt.within6cmPct, 100);

  const csv = exportRowsToCsv(rows);
  const lines = csv.trim().split('\n');
  assert.equal(lines[0], CSV_HEADERS.join(','));
  assert.equal(lines.length, 4);

  const md = exportSummaryToMarkdown(rows);
  assert.match(md, /Không tải \(0 kg\)/);
  assert.match(md, /Có tải \(1,3 kg\)/);
});

test('supports calibrated tape target coordinates without altering default fleet stations', () => {
  const centerTape = TAPE_CALIBRATED_STATIONS.find((s) => s.code === 'CENTER');
  assert.deepEqual({ x: centerTape.x, y: centerTape.y }, { x: 0.91, y: -0.09 });
  const row = computeMeasurementRow({
    station: 'CENTER',
    targetX: centerTape.x,
    targetY: centerTape.y,
    mode: 'direct',
    directDistInput: '3.2',
    unit: 'cm',
    slamX: '0.93',
    slamY: '-0.11',
  });
  assert.equal(row.targetX, 0.91);
  assert.equal(row.targetY, -0.09);
  assert.equal(row.gtErrCm, 3.2);
  // SLAM delta: (0.02, -0.02) m = 2.828 cm
  assert.equal(row.slamErrCm, 2.828);
  assert.equal(row.diffCm, -0.372);
});

test('converts 4-round x 5-station slot board cleanly without cross-round overwriting', () => {
  const slots = {
    '0_1': {
      DE_DO_2: { gtCm: '3.1', slamX: 1.04, slamY: 0.68, targetX: 1.06, targetY: 0.66, navState: 'SUCCEEDED', tfJumpCm: 0.6 },
      HOME: { gtCm: '2.0', slamX: 0.01, slamY: -0.02, targetX: 0.0, targetY: 0.0, navState: 'SUCCEEDED', tfJumpCm: 0.4 },
    },
    '0_2': {
      DE_DO_2: { gtCm: '2.5', slamX: 1.07, slamY: 0.64, targetX: 1.06, targetY: 0.66, navState: 'SUCCEEDED', tfJumpCm: 0.5 },
    },
    '1.3_1': {
      CENTER: { dxCm: '3', dyCm: '4', slamX: 0.82, slamY: 0.09, targetX: 0.8, targetY: 0.06, navState: 'SUCCEEDED', tfJumpCm: 1.1 },
    },
  };
  const rows = slotsToMeasurementRows(slots, undefined, '20261220');
  assert.equal(rows.length, 4);
  assert.equal(rows[0].runId, 'GT_20261220_0KG_R1');
  assert.equal(rows[0].station, 'DE_DO_2');
  assert.equal(rows[0].repeatIdx, 1);
  assert.equal(rows[0].slamErrCm, 2.828);
  assert.equal(rows[2].runId, 'GT_20261220_0KG_R2');
  assert.equal(rows[2].repeatIdx, 2);
  assert.equal(rows[2].slamErrCm, 2.236);
  assert.equal(rows[3].payloadKg, 1.3);
  assert.equal(rows[3].gtErrCm, 5);
  assert.match(rows[3].notes, /TF_jump=1\.10cm/);
  assert.match(rows[3].notes, /dx=3cm, dy=4cm/);
});
