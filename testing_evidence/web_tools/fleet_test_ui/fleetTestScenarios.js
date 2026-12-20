// Planned workflow of each 2-robot fleet test, mirrored from web/backend/app/services/fleet_test_runner.py.
// Pure data + helpers (no React) so the plan, the arena geometry and the "which step are we on"
// logic stay unit-testable with `node --test`.

// Schematic arena, same orientation as the live map: HOME left, DE_DO_1 right, DE_DO_2 top, DE_DO_3 bottom.
// Built from the AGV arena frame (1.455 m x 1.625 m): screen x = AGV y, screen y = AGV x (metres).
export const ARENA = { width: 1.625, height: 1.455, cornerRadius: 0.17 };

export const PLAN_POINTS = {
  HOME: { x: 0.0, y: 0.728 },
  CENTER: { x: 0.812, y: 0.728 },
  DE_DO_1: { x: 1.625, y: 0.728 },
  DE_DO_2: { x: 0.812, y: 0.0 },
  DE_DO_3: { x: 0.812, y: 1.455 },
  // AMR_HOME_STANDBY_COORDS (0.35, 0.60) in the AMR map ~ AGV arena (0.18, 0.24)
  HOME_STANDBY: { x: 0.24, y: 0.18 },
  // Corner pockets AMR-01 detours through to stay >= 0.45 m off LINE-01's line
  // (web/backend/app/services/fleet_routing.py POCKETS, AGV frame (x, y) -> screen (y, x)).
  VIA_HOME_DE2: { x: 0.24, y: 0.18 },
  VIA_DE1_DE2: { x: 1.385, y: 0.18 },
  VIA_HOME_DE3: { x: 0.24, y: 1.275 },
  VIA_DE1_DE3: { x: 1.385, y: 1.275 },
};

export const POINT_LABELS = { HOME_STANDBY: 'Chỗ đỗ chờ' };

const SAFE_FLOOR = '0.32 m'; // = SAFE_COLLISION_FLOOR_M in fleet_test_runner.py

// robot: 'amr' (free Nav2 path, drawn straight), 'agv' (follows the "+" line through CENTER),
// 'auto' (system picks the free robot). wait: the robot holds at the first stop of its path.
export const FLEET_TEST_PLANS = {
  station_lock: {
    label: 'Bài 1',
    title: 'Khóa trạm cùng đích',
    goal: 'Hai xe cùng gọi DE_DO_1: xe đến sau phải tự xếp hàng chờ, không lao vào trạm đang có xe.',
    prefix: 'Bài 1',
    phases: [
      {
        title: 'LINE-01 lên DE_DO_1 và giữ khóa trạm',
        moves: [{ robot: 'agv', path: ['HOME', 'DE_DO_1'] }],
        expect: 'DE_DO_1 bị khóa cho LINE-01. Nếu AMR-01 đang đứng ở DE_DO_1, nó ra chỗ đỗ chờ trước.',
        match: 'Gửi LINE-01 tới DE_DO_1',
      },
      {
        title: 'AMR-01 cũng gọi DE_DO_1 → phải xếp hàng',
        moves: [
          { robot: 'agv', path: ['HOME', 'DE_DO_1'] },
          { robot: 'amr', path: ['HOME_STANDBY', 'DE_DO_1'], wait: true },
        ],
        expect: 'AMR-01 đứng yên chờ (xếp hàng), không đi vào DE_DO_1.',
        match: 'Cùng lúc gửi AMR-01',
      },
      {
        title: 'LINE-01 về HOME, nhả khóa DE_DO_1',
        moves: [{ robot: 'agv', path: ['DE_DO_1', 'HOME'] }],
        expect: 'Ngay khi LINE-01 rời trạm, AMR-01 tự được cho đi.',
        match: 'cho LINE-01 quay về HOME',
      },
      {
        title: 'AMR-01 tự vào DE_DO_1',
        moves: [{ robot: 'amr', path: ['HOME_STANDBY', 'DE_DO_1'] }],
        expect: `ĐẠT khi khóa trạm có kích hoạt và 2 xe luôn cách nhau ≥ ${SAFE_FLOOR}.`,
        match: 'Hoàn tất Bài 1',
        final: true,
      },
    ],
  },
  center_mutex: {
    label: 'Bài 2',
    title: 'Cắt mặt ngã tư CENTER',
    goal: 'Hai xe cùng muốn đi qua CENTER: chỉ một xe được vào ngã tư, xe kia chờ.',
    prefix: 'Bài 2',
    phases: [
      {
        title: 'Chuẩn bị: AMR-01 → DE_DO_2, LINE-01 → HOME',
        moves: [
          { robot: 'amr', path: ['DE_DO_1', 'DE_DO_2'] },
          { robot: 'agv', path: ['HOME'] },
        ],
        expect: 'Hai xe đứng ở 2 đầu đường cắt nhau.',
        match: 'Chuẩn bị vị trí',
      },
      {
        title: 'Cùng ra lệnh đi qua CENTER',
        moves: [
          { robot: 'agv', path: ['HOME', 'DE_DO_1'] },
          { robot: 'amr', path: ['DE_DO_2', 'CENTER', 'DE_DO_3'] },
        ],
        expect: 'LINE-01 chạy HOME → DE_DO_1, AMR-01 chạy DE_DO_2 → DE_DO_3; hai đường cắt nhau ở CENTER.',
        match: 'Phát lệnh cắt mặt',
      },
      {
        title: 'Chống cắt mặt: AMR-01 chờ cạnh line hoặc đi vòng ngoài',
        moves: [
          { robot: 'agv', path: ['HOME', 'DE_DO_1'] },
          { robot: 'amr', path: ['DE_DO_2', 'CENTER', 'DE_DO_3'], wait: true },
        ],
        expect: 'LINE-01 đi thẳng qua CENTER; AMR-01 tự dừng chờ sát mép line (cách ≥ 0.45 m) hoặc đi vòng ngoài, rồi đi tiếp ngay khi LINE-01 qua.',
        match: 'Bộ chống cắt mặt CENTER',
      },
      {
        title: 'Xe còn lại qua CENTER, cả 2 về đích',
        moves: [
          { robot: 'agv', path: ['DE_DO_1'] },
          { robot: 'amr', path: ['DE_DO_2', 'CENTER', 'DE_DO_3'] },
        ],
        expect: `ĐẠT khi LINE-01 ở DE_DO_1, AMR-01 ở DE_DO_3 và 2 xe luôn cách nhau ≥ ${SAFE_FLOOR}.`,
        match: 'Hoàn tất Bài 2',
        final: true,
      },
    ],
  },
  proximity_yield: {
    label: 'Bài 3',
    title: 'Đổi chỗ HOME ↔ DE_DO_1 (song song)',
    goal: 'Hai xe đổi chỗ cùng lúc. LINE-01 chỉ đi được trên line nên được ưu tiên, chạy thẳng không phải chờ; AMR-01 (xe duy nhất né được vật cản) tránh khỏi line và đi vòng ngoài về HOME.',
    prefix: 'Bài 3',
    phases: [
      {
        title: 'Chuẩn bị: AMR-01 → DE_DO_1, LINE-01 → HOME',
        moves: [
          { robot: 'amr', path: ['DE_DO_3', 'DE_DO_1'] },
          { robot: 'agv', path: ['DE_DO_1', 'HOME'] },
        ],
        expect: 'Hai xe đứng ở 2 đầu đối diện của sa bàn.',
        match: 'Chuẩn bị đối đầu',
      },
      {
        title: 'Hai xe chạy cùng lúc',
        moves: [
          { robot: 'agv', path: ['HOME', 'DE_DO_1'] },
          { robot: 'amr', path: ['DE_DO_1', 'VIA_DE1_DE3', 'VIA_HOME_DE3', 'HOME'] },
        ],
        expect: 'LINE-01 xuất phát ngay. AMR-01 né sang góc trống bên cạnh, đi dọc mép sa bàn (cách line ≥ 0.45 m) — 2 xe vượt qua nhau mà không ai phải dừng. Góc AMR-01 chọn có thể là bên trái hoặc phải.',
        match: 'Cho 2 xe đổi chỗ cùng lúc',
      },
      {
        title: 'LINE-01 tới DE_DO_1, AMR-01 về HOME',
        moves: [
          { robot: 'agv', path: ['DE_DO_1'] },
          { robot: 'amr', path: ['VIA_HOME_DE3', 'HOME'] },
        ],
        expect: 'HOME đã trống nên AMR-01 vào thẳng HOME.',
        match: 'LINE-01 đã tới DE_DO_1',
      },
      {
        title: 'Đổi chỗ xong',
        moves: [
          { robot: 'amr', path: ['HOME'] },
          { robot: 'agv', path: ['DE_DO_1'] },
        ],
        expect: `ĐẠT khi LINE-01 ở DE_DO_1, AMR-01 ở HOME và 2 xe luôn cách nhau ≥ ${SAFE_FLOOR}.`,
        match: 'Hoàn tất Bài 3',
        final: true,
      },
    ],
  },
  bent_swap_90: {
    label: 'Bài 5',
    title: 'Đổi chỗ rẽ 90° qua CENTER (DE_DO_1 ↔ DE_DO_3)',
    goal: 'LINE-01 rẽ vuông góc DE_DO_3 → CENTER → DE_DO_1 cùng lúc AMR-01 đi DE_DO_1 → DE_DO_3; kiểm tra né hành lang gập góc 90° không kẹt góc khuỷu và không va chạm.',
    prefix: 'Bài 5',
    phases: [
      {
        title: 'Chuẩn bị: AMR-01 → DE_DO_1, LINE-01 → DE_DO_3',
        moves: [
          { robot: 'amr', path: ['HOME', 'DE_DO_1'] },
          { robot: 'agv', path: ['DE_DO_1', 'DE_DO_3'] },
        ],
        expect: 'Hai xe đứng ở 2 nhánh vuông góc của đường line dấu +.',
        match: 'Chuẩn bị rẽ 90°',
      },
      {
        title: 'Đổi chỗ rẽ 90° đồng thời qua CENTER',
        moves: [
          { robot: 'agv', path: ['DE_DO_3', 'DE_DO_1'] },
          { robot: 'amr', path: ['DE_DO_1', 'VIA_DE1_DE2', 'VIA_HOME_DE2', 'DE_DO_3'] },
        ],
        expect: 'LINE-01 đi DE_DO_3 → CENTER → DE_DO_1 (tự phanh sớm ở ≤ 0.72 m nếu AMR chưa kịp rời làn); AMR-01 né ra góc trống tránh khúc rẽ.',
        match: 'đổi chỗ rẽ 90° qua CENTER',
      },
      {
        title: 'LINE-01 qua CENTER tới DE_DO_1, AMR-01 vào DE_DO_3',
        moves: [
          { robot: 'agv', path: ['DE_DO_1'] },
          { robot: 'amr', path: ['VIA_DE1_DE2', 'DE_DO_3'] },
        ],
        expect: 'DE_DO_3 đã trống nên AMR-01 vào thẳng DE_DO_3.',
        match: 'LINE-01 đã qua khúc rẽ CENTER tới DE_DO_1',
      },
      {
        title: 'Hoàn tất đổi chỗ rẽ 90°',
        moves: [
          { robot: 'amr', path: ['DE_DO_3'] },
          { robot: 'agv', path: ['DE_DO_1'] },
        ],
        expect: `ĐẠT khi LINE-01 ở DE_DO_1, AMR-01 ở DE_DO_3 và 2 xe luôn cách nhau ≥ ${SAFE_FLOOR}.`,
        match: 'Hoàn tất Bài 5',
        final: true,
      },
    ],
  },
  center_block_reverse: {
    label: 'Bài 6',
    title: 'Khóa CENTER chiều ngược (chặn rẽ 90°)',
    goal: 'AMR-01 đỗ yên tại CENTER: thử gửi LINE-01 đi HOME → DE_DO_2 phải bị chặn blocked_conflict; khi AMR-01 rời CENTER sang DE_DO_3 thì LINE-01 tự mở khóa đi tiếp.',
    prefix: 'Bài 6',
    phases: [
      {
        title: 'Chuẩn bị: LINE-01 → HOME, AMR-01 đỗ yên tại CENTER',
        moves: [
          { robot: 'agv', path: ['DE_DO_1', 'HOME'] },
          { robot: 'amr', path: ['DE_DO_3', 'CENTER'] },
        ],
        expect: 'AMR-01 đứng yên ngay trong ngã tư CENTER, LINE-01 đứng tại HOME.',
        match: 'Chuẩn bị khóa chiều ngược',
      },
      {
        title: 'Thử gửi LINE-01 rẽ 90° HOME → DE_DO_2 → phải bị chặn',
        moves: [
          { robot: 'amr', path: ['CENTER'] },
          { robot: 'agv', path: ['HOME', 'DE_DO_2'], wait: true },
        ],
        expect: 'Hệ thống phải trả blocked_conflict giữ LINE-01 đứng yên tại HOME (không lao vào AMR-01 ở CENTER).',
        match: 'ĐẠT khóa CENTER chiều ngược',
      },
      {
        title: 'AMR-01 rời CENTER ra DE_DO_3 → LINE-01 tự đi DE_DO_2',
        moves: [
          { robot: 'amr', path: ['CENTER', 'DE_DO_3'] },
          { robot: 'agv', path: ['HOME', 'DE_DO_2'] },
        ],
        expect: 'Khi AMR-01 rời CENTER sang DE_DO_3 (thoáng hẳn góc trái dưới), LINE-01 được mở khóa đi DE_DO_2.',
        match: 'Đưa AMR-01 rời CENTER ra DE_DO_3',
      },
      {
        title: 'Hoàn tất khóa chiều ngược',
        moves: [
          { robot: 'amr', path: ['DE_DO_3'] },
          { robot: 'agv', path: ['DE_DO_2'] },
        ],
        expect: `ĐẠT khi lệnh rẽ 90° bị chặn đúng và sau khi mở khóa 2 xe luôn cách nhau ≥ ${SAFE_FLOOR}.`,
        match: 'Hoàn tất Bài 6',
        final: true,
      },
    ],
  },
  full_rotation_2robot: {
    label: 'Bài 4',
    title: 'Giao nhận 2 chiều (Full Rotation)',
    goal: 'Hai xe cùng nhập kệ song song (hệ thống tự chia kệ), sau đó chạy một đơn lấy hàng đa kệ.',
    prefix: 'Bài 4',
    phases: [
      {
        title: 'Phát 2 chuyến nhập kệ cùng lúc',
        moves: [
          { robot: 'agv', path: ['HOME', 'DE_DO_1', 'DE_DO_2', 'HOME'] },
          { robot: 'amr', path: ['HOME_STANDBY', 'DE_DO_2', 'DE_DO_1', 'HOME_STANDBY'] },
        ],
        expect: 'Mỗi xe chở Hình trụ + Hộp chữ nhật. Kệ do hệ thống tự chia — đường vẽ là ví dụ cho tới khi có lộ trình thật.',
        match: 'Phát cùng lúc 2 chuyến nhập kệ',
      },
      {
        title: 'Chạy chuyến nhập kệ theo lộ trình đã chia',
        moves: 'routes',
        expect: 'Mỗi trạm dừng: Camera AI xác nhận hàng rồi đi tiếp. AMR-01 về chỗ đỗ chờ nếu LINE-01 đang ở HOME.',
        match: 'Lộ trình tự chia kệ',
      },
      {
        title: 'Lấy hàng đa kệ DE_DO_1 → DE_DO_3 → HOME',
        moves: [{ robot: 'auto', path: ['HOME', 'DE_DO_1', 'DE_DO_3', 'HOME'] }],
        expect: 'Hệ thống tự chọn xe rảnh; lấy hàng ở 2 kệ rồi mang về HOME.',
        match: 'Phát đơn lấy hàng',
      },
      {
        title: 'Hoàn tất giao nhận 2 chiều',
        moves: [],
        expect: `ĐẠT khi 2 xe được chia 2 kệ khác nhau và luôn cách nhau ≥ ${SAFE_FLOOR}.`,
        match: 'Hoàn tất Full Rotation',
        final: true,
      },
    ],
  },
};

export const PLAN_ORDER = [
  'station_lock',
  'center_mutex',
  'proximity_yield',
  'bent_swap_90',
  'center_block_reverse',
  'full_rotation_2robot',
];

const PREFIX_TO_SCENARIO = PLAN_ORDER.map((id) => [FLEET_TEST_PLANS[id].prefix, id]);


export function scenarioForStep(stepLabel) {
  const label = String(stepLabel || '');
  const hit = PREFIX_TO_SCENARIO.find(([prefix]) => label.startsWith(prefix));
  return hit ? hit[1] : null;
}


// Which scenario a run is on now: its own id, or for the full suite the last "Bài N" seen in the log.
export function activeScenarioOf(run) {
  if (!run) return null;
  if (FLEET_TEST_PLANS[run.scenario]) return run.scenario;
  const steps = run.steps || [];
  for (let i = steps.length - 1; i >= 0; i -= 1) {
    const id = scenarioForStep(steps[i].step);
    if (id) return id;
  }
  return null;
}


// Progress of one scenario in a run: index of the phase reached, whether it finished, and whether it failed.
export function planProgress(scenarioId, run) {
  const plan = FLEET_TEST_PLANS[scenarioId];
  const empty = { current: -1, done: false, failed: false, failReason: '' };
  if (!plan || !run) return empty;

  const steps = run.steps || [];
  const first = steps.findIndex((s) => scenarioForStep(s.step) === scenarioId);
  if (first < 0) return empty;
  let end = steps.length;
  for (let i = first; i < steps.length; i += 1) {
    const id = scenarioForStep(steps[i].step);
    if (id && id !== scenarioId) { end = i; break; }
  }
  const own = steps.slice(first, end);

  let current = 0;
  own.forEach((s) => {
    plan.phases.forEach((phase, idx) => {
      if (idx > current && String(s.detail || '').includes(phase.match)) current = idx;
    });
  });
  // A timeout is logged under its own "Timeout" label, so it already sits inside `own`.
  const finalStep = own.find((s) => String(s.detail || '').includes(plan.phases[plan.phases.length - 1].match));
  const failStep = own.find((s) => s.status === 'FAIL');
  return {
    current,
    done: Boolean(finalStep),
    failed: Boolean(failStep),
    failReason: failStep?.detail || '',
  };
}


// "Lộ trình tự chia kệ: LINE-01=HOME→DE_DO_1→HOME | AMR-01=HOME→DE_DO_2→HOME_STANDBY"
export function parseSplitRoutes(steps) {
  const step = [...(steps || [])].reverse().find((s) => String(s.detail || '').includes('Lộ trình tự chia kệ'));
  if (!step) return null;
  const routes = {};
  String(step.detail).split(':').slice(1).join(':').split('|').forEach((part) => {
    const [who, path] = part.split('=').map((v) => (v || '').trim());
    if (!who || !path) return;
    const stops = path.split('→').map((v) => v.trim().toUpperCase()).filter((v) => PLAN_POINTS[v]);
    if (stops.length === 0) return;
    if (who.startsWith('LINE')) routes.agv = stops;
    if (who.startsWith('AMR')) routes.amr = stops;
  });
  return routes.agv || routes.amr ? routes : null;
}


// Moves of a phase, with the "routes" placeholder replaced by the real split (or the example of phase 1).
export function phaseMoves(scenarioId, phaseIndex, steps = []) {
  const plan = FLEET_TEST_PLANS[scenarioId];
  const phase = plan?.phases[phaseIndex];
  if (!phase) return [];
  if (phase.moves !== 'routes') return phase.moves;
  const routes = parseSplitRoutes(steps);
  if (!routes) return plan.phases[0].moves;
  return [
    routes.agv && { robot: 'agv', path: routes.agv },
    routes.amr && { robot: 'amr', path: routes.amr },
  ].filter(Boolean);
}


// Points to draw for a move. LINE-01 cannot cut corners: it goes through CENTER between two arms.
export function movePoints(move) {
  const stops = (move?.path || []).filter((s) => PLAN_POINTS[s]);
  const out = [];
  stops.forEach((stop, idx) => {
    const prev = stops[idx - 1];
    if (
      move.robot === 'agv' && prev && prev !== stop
      && prev !== 'CENTER' && stop !== 'CENTER'
    ) {
      out.push('CENTER');
    }
    if (out[out.length - 1] !== stop) out.push(stop);
  });
  return out.map((s) => ({ id: s, ...PLAN_POINTS[s] }));
}
