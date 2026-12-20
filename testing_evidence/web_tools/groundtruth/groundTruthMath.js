// Pure math, CSV, and thesis-summary helpers for manual AMR-01 Ground Truth measurement.
// Zero React dependencies so everything is unit-tested directly with `node --test`.

export const AMR_ARENA_STATIONS = [
  { code: 'HOME', label: 'HOME', x: 0.06, y: -0.04, yaw: 0.0 },
  { code: 'CENTER', label: 'CENTER', x: 0.91, y: -0.09, yaw: 0.0 },
  { code: 'DE_DO_1', label: 'DE_DO_1', x: 1.78, y: -0.12, yaw: 0.0 },
  { code: 'DE_DO_2', label: 'DE_DO_2', x: 0.99, y: 0.69, yaw: 1.57 },
  { code: 'DE_DO_3', label: 'DE_DO_3', x: 0.87, y: -0.87, yaw: -1.57 },
];

// Physical tape '+' center coordinates measured in warehouse_arena map frame (2026-12-20, post LIDAR_FIX=-1.7 deg)
export const TAPE_CALIBRATED_STATIONS = [
  { code: 'HOME', label: 'HOME', x: 0.06, y: -0.04, yaw: 0.0 },
  { code: 'CENTER', label: 'CENTER', x: 0.91, y: -0.09, yaw: 0.0 },
  { code: 'DE_DO_1', label: 'DE_DO_1', x: 1.78, y: -0.12, yaw: 0.0 },
  { code: 'DE_DO_2', label: 'DE_DO_2', x: 0.99, y: 0.69, yaw: 1.57 },
  { code: 'DE_DO_3', label: 'DE_DO_3', x: 0.87, y: -0.87, yaw: -1.57 },
];

export const STATION_PRESETS = {
  tape_20261220: TAPE_CALIBRATED_STATIONS,
  fleet_default: AMR_ARENA_STATIONS,
};

export const STATION_BY_CODE = Object.fromEntries(
  AMR_ARENA_STATIONS.map((s) => [s.code, s]),
);

export const CSV_HEADERS = [
  'Run_ID',
  'Station',
  'Payload_kg',
  'Repeat_Idx',
  'Target_X_m',
  'Target_Y_m',
  'SLAM_X_m',
  'SLAM_Y_m',
  'SLAM_Err_cm',
  'GT_X_m',
  'GT_Y_m',
  'GT_Err_cm',
  'Diff_SLAM_minus_GT_cm',
  'Measurement_Method',
  'Instrument_Resolution_mm',
  'Uncertainty_mm',
  'Notes',
];

function toNum(v) {
  if (v === '' || v === null || v === undefined) return null;
  const n = Number(v);
  return Number.isFinite(n) ? n : null;
}

function round(v, digits = 3) {
  if (!Number.isFinite(v)) return null;
  const f = 10 ** digits;
  return Math.round(v * f) / f;
}

export function computeMeasurementRow({
  station,
  targetX = null,
  targetY = null,
  payloadKg = 0,
  repeatIdx = 1,
  mode = 'xy', // 'xy' | 'direct'
  dxInput = '',
  dyInput = '',
  directDistInput = '',
  unit = 'mm', // 'mm' | 'cm'
  slamX = '',
  slamY = '',
  slamErrCmManual = '',
  method = 'Steel tape (wheel-axle base_link)',
  resolutionMm = 1,
  uncertaintyMm = 2,
  runId = '',
  notes = '',
}) {
  const st = STATION_BY_CODE[String(station || '').toUpperCase()];
  if (!st) throw new Error(`Trạm không hợp lệ: ${station}`);
  const tx = toNum(targetX) ?? st.x;
  const ty = toNum(targetY) ?? st.y;

  const scaleToCm = unit === 'mm' ? 0.1 : 1.0;
  let gtErrCm = null;
  let gtX = null;
  let gtY = null;
  let dxCm = null;
  let dyCm = null;

  if (mode === 'direct') {
    const raw = toNum(directDistInput);
    if (raw === null || raw < 0) {
      throw new Error('Vui lòng nhập khoảng cách đo thẳng e_GT hợp lệ (≥ 0).');
    }
    gtErrCm = round(raw * scaleToCm, 3);
  } else {
    const rawDx = toNum(dxInput);
    const rawDy = toNum(dyInput);
    if (rawDx === null || rawDy === null) {
      throw new Error('Vui lòng nhập đủ cả Δx và Δy.');
    }
    dxCm = round(rawDx * scaleToCm, 3);
    dyCm = round(rawDy * scaleToCm, 3);
    gtErrCm = round(Math.hypot(dxCm, dyCm), 3);
    gtX = round(tx + dxCm / 100.0, 4);
    gtY = round(ty + dyCm / 100.0, 4);
  }

  const sx = toNum(slamX);
  const sy = toNum(slamY);
  let slamErrCm = toNum(slamErrCmManual);
  if (slamErrCm === null && sx !== null && sy !== null) {
    slamErrCm = round(Math.hypot(sx - tx, sy - ty) * 100.0, 3);
  } else if (slamErrCm !== null) {
    slamErrCm = round(slamErrCm, 3);
  }

  const diffCm = slamErrCm !== null && gtErrCm !== null
    ? round(slamErrCm - gtErrCm, 3)
    : null;

  return {
    id: `${Date.now()}_${Math.random().toString(36).slice(2, 7)}`,
    runId: String(runId || `GT_${new Date().toISOString().slice(0, 10).replace(/-/g, '')}`),
    station: st.code,
    payloadKg: Number(payloadKg) || 0,
    repeatIdx: Number(repeatIdx) || 1,
    targetX: tx,
    targetY: ty,
    slamX: sx !== null ? round(sx, 4) : null,
    slamY: sy !== null ? round(sy, 4) : null,
    slamErrCm,
    gtX,
    gtY,
    dxCm,
    dyCm,
    gtErrCm,
    diffCm,
    method: String(method || 'Steel tape'),
    resolutionMm: toNum(resolutionMm) ?? 1,
    uncertaintyMm: toNum(uncertaintyMm) ?? 2,
    notes: String(notes || '').trim(),
  };
}

function calcStats(values) {
  const arr = values.filter((v) => Number.isFinite(v));
  const n = arr.length;
  if (n === 0) {
    return { n: 0, mean: null, median: null, std: null, rmse: null, p95: null, max: null, within6cmPct: null };
  }
  const sorted = [...arr].sort((a, b) => a - b);
  const mean = arr.reduce((s, v) => s + v, 0) / n;
  const mid = Math.floor(n / 2);
  const median = n % 2 === 1 ? sorted[mid] : (sorted[mid - 1] + sorted[mid]) / 2;
  const variance = n > 1
    ? arr.reduce((s, v) => s + (v - mean) ** 2, 0) / (n - 1)
    : 0;
  const std = Math.sqrt(variance);
  const rmse = Math.sqrt(arr.reduce((s, v) => s + v * v, 0) / n);
  const p95Idx = Math.min(n - 1, Math.max(0, Math.ceil(0.95 * n) - 1));
  const p95 = sorted[p95Idx];
  const max = sorted[n - 1];
  const within6cmPct = (arr.filter((v) => v <= 6.0).length / n) * 100;
  return {
    n,
    mean: round(mean, 2),
    median: round(median, 2),
    std: round(std, 2),
    rmse: round(rmse, 2),
    p95: round(p95, 2),
    max: round(max, 2),
    within6cmPct: round(within6cmPct, 1),
  };
}

export function summarizeGroup(rows) {
  const gt = calcStats(rows.map((r) => r.gtErrCm));
  const slam = calcStats(rows.map((r) => r.slamErrCm));
  const absDiffs = rows
    .map((r) => (Number.isFinite(r.diffCm) ? Math.abs(r.diffCm) : null))
    .filter((v) => v !== null);
  const absDiffMean = absDiffs.length
    ? round(absDiffs.reduce((s, v) => s + v, 0) / absDiffs.length, 2)
    : null;
  return { count: rows.length, gt, slam, absDiffMean };
}

export function summarizeMeasurements(rows) {
  const noLoad = rows.filter((r) => Number(r.payloadKg) === 0);
  const loaded = rows.filter((r) => Number(r.payloadKg) > 0);
  const byStation = AMR_ARENA_STATIONS.map((st) => ({
    station: st.code,
    ...summarizeGroup(rows.filter((r) => r.station === st.code)),
  }));
  return {
    all: summarizeGroup(rows),
    noLoad: summarizeGroup(noLoad),
    loaded: summarizeGroup(loaded),
    byStation,
  };
}

function csvCell(v) {
  if (v === null || v === undefined) return '';
  const s = String(v);
  return /[",\n]/.test(s) ? `"${s.replace(/"/g, '""')}"` : s;
}

export function exportRowsToCsv(rows) {
  const lines = [CSV_HEADERS.join(',')];
  for (const r of rows) {
    lines.push([
      r.runId,
      r.station,
      r.payloadKg,
      r.repeatIdx,
      r.targetX,
      r.targetY,
      r.slamX,
      r.slamY,
      r.slamErrCm,
      r.gtX,
      r.gtY,
      r.gtErrCm,
      r.diffCm,
      r.method,
      r.resolutionMm,
      r.uncertaintyMm,
      r.notes,
    ].map(csvCell).join(','));
  }
  return `${lines.join('\n')}\n`;
}

export function exportSummaryToMarkdown(rows) {
  const s = summarizeMeasurements(rows);
  const fmt = (v, suffix = '') => (v === null || v === undefined ? '—' : `${v}${suffix}`);
  const lines = [
    `## Kết quả đo đối chứng Ground Truth vật lý AMR-01 (${rows.length} điểm)`,
    '',
    '| Điều kiện | Số điểm | SLAM TB ± Std (cm) | GT TB ± Std (cm) | GT Median (cm) | GT RMSE (cm) | GT P95 (cm) | GT Max (cm) | Lệch TB \\|SLAM−GT\\| (cm) | Đạt ≤ 6 cm |',
    '|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|',
  ];
  for (const [label, g] of [
    ['Không tải (0 kg)', s.noLoad],
    ['Có tải (1,3 kg)', s.loaded],
    ['**Tổng hợp**', s.all],
  ]) {
    lines.push(
      `| ${label} | ${g.count} | ${g.slam.mean !== null ? `${g.slam.mean} ± ${g.slam.std}` : '—'} | `
      + `${g.gt.mean !== null ? `${g.gt.mean} ± ${g.gt.std}` : '—'} | ${fmt(g.gt.median)} | `
      + `${fmt(g.gt.rmse)} | ${fmt(g.gt.p95)} | ${fmt(g.gt.max)} | ${fmt(g.absDiffMean)} | ${fmt(g.gt.within6cmPct, '%')} |`,
    );
  }
  return lines.join('\n');
}

export const GT_STATION_ORDER = ['DE_DO_2', 'DE_DO_1', 'DE_DO_3', 'CENTER', 'HOME'];

export const GT_ROUNDS = [
  { key: '0_1', label: '0 kg · Vòng 1', payloadKg: 0, repeatIdx: 1, runSuffix: '0KG_R1' },
  { key: '0_2', label: '0 kg · Vòng 2', payloadKg: 0, repeatIdx: 2, runSuffix: '0KG_R2' },
  { key: '1.3_1', label: '1,3 kg · Vòng 1', payloadKg: 1.3, repeatIdx: 1, runSuffix: '13KG_R1' },
  { key: '1.3_2', label: '1,3 kg · Vòng 2', payloadKg: 1.3, repeatIdx: 2, runSuffix: '13KG_R2' },
];

export function slotsToMeasurementRows(slots = {}, stations = AMR_ARENA_STATIONS, dateTag = '') {
  const byCode = Object.fromEntries(stations.map((s) => [s.code, s]));
  const day = dateTag || new Date().toISOString().slice(0, 10).replace(/-/g, '');
  const out = [];
  for (const rd of GT_ROUNDS) {
    const roundSlots = slots?.[rd.key] || {};
    for (const code of GT_STATION_ORDER) {
      const cell = roundSlots[code];
      if (!cell) continue;
      const dxVal = toNum(cell.dxCm);
      const dyVal = toNum(cell.dyCm);
      let gtVal = toNum(cell.gtCm);
      if (dxVal !== null || dyVal !== null) {
        gtVal = round(Math.hypot(dxVal ?? 0, dyVal ?? 0), 3);
      }
      if (gtVal === null || gtVal < 0) continue;
      const st = byCode[code] || STATION_BY_CODE[code];
      if (!st) continue;
      const tx = toNum(cell.targetX) ?? st.x;
      const ty = toNum(cell.targetY) ?? st.y;
      const noteParts = [];
      if (cell.navState) noteParts.push(cell.navState);
      if (Number.isFinite(cell.tfJumpCm)) noteParts.push(`TF_jump=${Number(cell.tfJumpCm).toFixed(2)}cm`);
      if (dxVal !== null || dyVal !== null) noteParts.push(`dx=${dxVal ?? 0}cm, dy=${dyVal ?? 0}cm`);
      if (cell.notes) noteParts.push(String(cell.notes).trim());
      out.push(computeMeasurementRow({
        station: code,
        targetX: tx,
        targetY: ty,
        payloadKg: rd.payloadKg,
        repeatIdx: rd.repeatIdx,
        mode: 'direct',
        directDistInput: gtVal,
        unit: 'cm',
        slamX: cell.slamX ?? '',
        slamY: cell.slamY ?? '',
        runId: `GT_${day}_${rd.runSuffix}`,
        notes: noteParts.join('; '),
      }));
    }
  }
  return out;
}
