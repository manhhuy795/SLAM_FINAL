import { useEffect, useState } from 'react';
import {
  CheckCircle2,
  Download,
  FlaskConical,
  OctagonAlert,
  Play,
  XCircle,
} from 'lucide-react';

import {
  getFleetState,
  getFleetTestCsvUrl,
  getFleetTestState,
  startFleetTest,
  stopFleetTest,
} from '../../../services/api';
import { subscribeRealtime } from '../../../services/realtime';
import FleetTestPlan from './FleetTestPlan';

const DEFAULT_SCENARIOS = [
  {
    id: 'station_lock',
    title: 'Bài 1 · Khóa trạm cùng đích (DE_DO_1)',
    description: 'LINE-01 vào DE_DO_1 trước, AMR-01 cùng gọi DE_DO_1 phải tự xếp hàng chờ.',
  },
  {
    id: 'center_mutex',
    title: 'Bài 2 · Cắt mặt ngã tư CENTER',
    description: 'LINE-01 (HOME → DE_DO_1) cắt mặt AMR-01 (DE_DO_2 → DE_DO_3).',
  },
  {
    id: 'proximity_yield',
    title: 'Bài 3 · Đổi chỗ thẳng HOME ↔ DE_DO_1',
    description: '2 xe đổi chỗ cùng lúc: LINE-01 chạy thẳng HOME → DE_DO_1, AMR-01 né khỏi line và đi vòng ngoài về HOME.',
  },
  {
    id: 'bent_swap_90',
    title: 'Bài 5 · Đổi chỗ rẽ 90° qua CENTER (DE_DO_1 ↔ DE_DO_3)',
    description: 'LINE-01 chạy gập góc DE_DO_3 → CENTER → DE_DO_1 cùng lúc AMR-01 đi DE_DO_1 → DE_DO_3.',
  },
  {
    id: 'center_block_reverse',
    title: 'Bài 6 · Khóa CENTER chiều ngược (chặn rẽ 90°)',
    description: 'AMR-01 đỗ yên tại CENTER → gửi LINE-01 rẽ 90° HOME → DE_DO_2 phải bị chặn blocked_conflict.',
  },
  {
    id: 'full_rotation_2robot',
    title: 'Bài 4 · Full Rotation 2 Robot (2 chiều)',
    description: 'Nhập kệ song song tự chia kệ + Lấy hàng đa kệ + đỗ chờ HOME_STANDBY.',
  },
];

const SUITE_IDS = new Set(['all_suite', 'collision_suite']);

/**
 * Calm collapsible 1-Click Automated 2-Robot Test Suite card.
 * Works both on the Fleet page (passing ``bothOnline``) and standalone on the Navigation page.
 */
export default function FleetTestSuiteCard({ bothOnline = undefined, defaultOpen = false }) {
  const [testState, setTestState] = useState(null);
  const [selfBothOnline, setSelfBothOnline] = useState(false);
  const [autoConfirmAi, setAutoConfirmAi] = useState(true);
  const [busy, setBusy] = useState(false);
  const [errMsg, setErrMsg] = useState('');

  useEffect(() => {
    let active = true;
    const load = () => {
      getFleetTestState()
        .then((d) => { if (active && d) setTestState(d); })
        .catch(() => {});
      if (bothOnline === undefined) {
        getFleetState()
          .then((f) => {
            if (active && f) {
              setSelfBothOnline(Boolean(f.amr?.nav2_online && f.agv?.connected));
            }
          })
          .catch(() => {});
      }
    };
    load();
    const timer = window.setInterval(load, 1500);
    const unsub = subscribeRealtime((msg) => {
      if (!active) return;
      if (msg.type === 'FLEET_TEST_UPDATED' && msg.data) {
        setTestState(msg.data);
      }
      if (bothOnline === undefined && msg.type === 'FLEET_STATUS_UPDATED' && msg.data) {
        setSelfBothOnline(Boolean(msg.data.amr?.nav2_online && msg.data.agv?.connected));
      }
    });
    return () => {
      active = false;
      window.clearInterval(timer);
      unsub();
    };
  }, [bothOnline]);

  const effectiveBothOnline = bothOnline === undefined ? selfBothOnline : Boolean(bothOnline);
  const running = Boolean(testState?.running);
  const activeRun = testState?.active_run || null;
  const recent = testState?.recent_reports || [];
  const scenarios = (testState?.scenarios || DEFAULT_SCENARIOS).filter((s) => !SUITE_IDS.has(s.id));

  async function handleStart(scenarioId) {
    setBusy(true);
    setErrMsg('');
    try {
      const res = await startFleetTest({
        scenario: scenarioId,
        auto_confirm_ai: autoConfirmAi,
        step_timeout_sec: 45.0,
      });
      if (res?.state) setTestState(res.state);
    } catch (err) {
      setErrMsg(err?.message || 'Không thể khởi chạy bài test.');
    } finally {
      setBusy(false);
    }
  }

  async function handleStop() {
    setBusy(true);
    setErrMsg('');
    try {
      const res = await stopFleetTest(true);
      if (res?.state) setTestState(res.state);
    } catch (err) {
      setErrMsg(err?.message || 'Không thể dừng bài test.');
    } finally {
      setBusy(false);
    }
  }

  const metrics = activeRun?.metrics || {};
  const statusTone = activeRun?.status === 'PASSED'
    ? 'ok'
    : (activeRun?.status === 'FAILED' || activeRun?.status === 'ABORTED' ? 'bad' : 'brand');

  return (
    <details className="fleet-tech ops-test-drawer" open={defaultOpen || running || Boolean(activeRun)}>
      <summary className="ops-test-summary">
        <span className="ops-test-summary-left">
          <FlaskConical size={15} aria-hidden="true" />
          <span>Kiểm thử tự động 2 Robot (1-Click · Chống va chạm & Full Rotation)</span>
        </span>
        {running && <span className="ops-meta-tag">Đang chạy…</span>}
      </summary>

      <div className="ops-test-body">
        {!effectiveBothOnline && !running && (
          <p className="fleet-muted">
            Cần cả <strong>AMR-01 (Nav2)</strong> và <strong>LINE-01 (AGV_Ver2)</strong> cùng trực tuyến để bấm chạy tự động.
          </p>
        )}

        <label className="ops-autopoll-toggle">
          <input
            type="checkbox"
            checked={autoConfirmAi}
            disabled={running}
            onChange={(e) => setAutoConfirmAi(e.target.checked)}
          />
          <span>Tự xác nhận qua bước quét Camera AI ở Bài 4 (chạy nhanh 1 nút bấm, không cần đứng đặt hàng)</span>
        </label>

        {/* Individual scenario 1-click buttons */}
        <div className="ops-test-grid">
          {scenarios.map((sc) => (
            <button
              key={sc.id}
              type="button"
              className="ops-test-tile"
              disabled={busy || running || !effectiveBothOnline}
              title={!effectiveBothOnline ? 'Cần cả 2 robot trực tuyến' : sc.description}
              onClick={() => handleStart(sc.id)}
            >
              <div className="ops-test-tile-head">
                <strong>{sc.title}</strong>
                <Play size={13} aria-hidden="true" />
              </div>
              <span>{sc.description}</span>
            </button>
          ))}
        </div>

        {/* Collision Suite + Full Suite 1-Click + Emergency Stop */}
        <div className="ops-test-controls">
          <button
            type="button"
            className="primary-button"
            disabled={busy || running || !effectiveBothOnline}
            onClick={() => handleStart('collision_suite')}
          >
            <Play size={14} aria-hidden="true" />
            Chạy bộ chống va chạm (5 bài: 1→2→3→5→6)
          </button>

          <button
            type="button"
            className="secondary-button"
            disabled={busy || running || !effectiveBothOnline}
            onClick={() => handleStart('all_suite')}
          >
            <Play size={14} aria-hidden="true" />
            Chạy trọn bộ 6 bài (Full Suite)
          </button>

          {running && (
            <button
              type="button"
              className="fleet-estop-button"
              disabled={busy}
              onClick={handleStop}
            >
              <OctagonAlert size={15} aria-hidden="true" />
              Dừng bài test & E-STOP
            </button>
          )}
        </div>

        {errMsg && (
          <div className="ops-inline-msg ops-inline-msg--bad">
            <span>{errMsg}</span>
          </div>
        )}

        {/* Planned robot moves for each Bài, following the live run */}
        <FleetTestPlan run={activeRun} running={running} />

        {/* Active / latest run telemetry & step log */}
        {activeRun && (
          <div className={`ops-lock-card ops-lock-card--${statusTone}`}>
            <div className="ops-lock-head">
              <div className="ops-lock-title-wrap">
                {activeRun.status === 'PASSED'
                  ? <CheckCircle2 size={16} color="var(--ok)" aria-hidden="true" />
                  : (activeRun.status === 'FAILED' || activeRun.status === 'ABORTED'
                    ? <XCircle size={16} color="var(--bad)" aria-hidden="true" />
                    : <span className="ops-dot ops-dot--brand" aria-hidden="true" />)}
                <strong>{activeRun.title} — {activeRun.status}</strong>
              </div>
              <div className="phone-cam-actions">
                <span className="ops-meta-tag">{activeRun.duration_sec}s</span>
                {activeRun.status !== 'RUNNING' && (
                  <a
                    className="secondary-button ops-csv-link"
                    href={getFleetTestCsvUrl(activeRun.run_id)}
                    download
                  >
                    <Download size={13} aria-hidden="true" />
                    Tải CSV
                  </a>
                )}
              </div>
            </div>

            <div className="ops-test-kpis">
              <span>Min khoảng cách: <strong>{metrics.min_peer_distance_m != null ? `${metrics.min_peer_distance_m} m` : '—'}</strong></span>
              <span>Nhường đường: <strong>{metrics.yield_events ?? 0}</strong></span>
              <span>Khóa trạm: <strong>{metrics.station_lock_events ?? 0}</strong></span>
              <span>Phanh AGV: <strong>{metrics.agv_brake_events ?? 0}</strong></span>
            </div>

            {activeRun.steps?.length > 0 && (
              <ul className="ops-test-log">
                {activeRun.steps.slice(-8).map((s, idx) => (
                  <li key={`${s.ts}-${idx}`}>
                    <span className="ops-test-ts">{s.ts}</span>
                    <span className={`ops-dot ops-dot--${s.status === 'PASS' ? 'ok' : (s.status === 'FAIL' ? 'bad' : (s.status === 'WARN' ? 'warn' : 'neutral'))}`} />
                    <span><strong>{s.step}:</strong> {s.detail}</span>
                  </li>
                ))}
              </ul>
            )}
          </div>
        )}

        {/* Recent saved CSV reports */}
        {recent.length > 0 && (
          <div className="ops-test-history">
            <span className="ops-field-label">Báo cáo kiểm thử gần đây ({recent.length}):</span>
            <ul>
              {recent.slice(0, 4).map((rep) => (
                <li key={rep.run_id} className="ops-test-hist-row">
                  <span className={`ops-dot ops-dot--${rep.passed ? 'ok' : 'bad'}`} />
                  <span>{rep.title}</span>
                  <span className="ops-meta-tag">
                    {rep.status} · min {rep.metrics?.min_peer_distance_m ?? '—'} m · {rep.duration_sec}s
                  </span>
                  <a className="ops-link-btn" href={getFleetTestCsvUrl(rep.run_id)} download>
                    CSV
                  </a>
                </li>
              ))}
            </ul>
          </div>
        )}
      </div>
    </details>
  );
}
