import { useCallback, useEffect, useState } from 'react';
import {
  AlertTriangle,
  Bot,
  Lock,
  OctagonAlert,
  Radio,
  ShieldCheck,
  Square,
  Unlock,
} from 'lucide-react';

import {
  getFleetState,
  sendFleetAmrCommand,
  triggerFleetEstop,
} from '../../../services/api';
import { subscribeRealtime } from '../../../services/realtime';
import AgvQuickControls from '../agv/AgvQuickControls';
import {
  AGV_CODE,
  AGV_DEVICE_ID,
  AMR_CODE,
  formatPeerDistance,
  getFleetAlert,
  getFleetQueue,
  getStationLocks,
} from './fleetUi';
import StationButtons from './StationButtons';
import useFleetCommand from './useFleetCommand';


// Control column of the "Điều phối 2 Robot" page: 4-layer safety status, fleet E-STOP,
// and one compact card per robot. Every command goes through FleetCoordinator.
export default function FleetCoordinationPanel() {
  const [fleet, setFleet] = useState(null);
  const [loadError, setLoadError] = useState('');

  const refresh = useCallback(async () => {
    try {
      setFleet(await getFleetState());
      setLoadError('');
    } catch (err) {
      setLoadError(err?.message || 'Không tải được trạng thái điều phối.');
    }
  }, []);
  const { busyKey, feedback, run } = useFleetCommand(refresh);

  useEffect(() => {
    let active = true;
    const load = () => getFleetState()
      .then((data) => { if (active) { setFleet(data); setLoadError(''); } })
      .catch((err) => { if (active) setLoadError(err?.message || 'Không tải được trạng thái điều phối.'); });
    load();
    const timer = window.setInterval(load, 1200);
    const unsubscribe = subscribeRealtime((msg) => {
      if (active && msg.type === 'FLEET_STATUS_UPDATED' && msg.data) setFleet(msg.data);
    });
    return () => {
      active = false;
      window.clearInterval(timer);
      unsubscribe();
    };
  }, []);

  if (!fleet) {
    return (
      <section className="panel fleet-panel">
        <p className="fleet-muted">
          {loadError ? `Không tải được trạng thái điều phối: ${loadError}` : 'Đang tải trạng thái điều phối 2 robot…'}
        </p>
      </section>
    );
  }

  const amr = fleet.amr || {};
  const agv = fleet.agv || {};
  const alert = getFleetAlert(fleet);
  const locks = getStationLocks(fleet);
  const queue = getFleetQueue(fleet);
  const thresholds = fleet.thresholds || {};
  const amrQueued = fleet.queued_amr_command?.station || '';
  const amrOffline = !amr.connected;
  const amrReason = `${AMR_CODE} đang ngoại tuyến`;

  return (
    <div className="fleet-panel-stack">
      {/* Layer status + fleet E-STOP */}
      <section className={`fleet-status fleet-status--${alert.level}`} aria-live="polite">
        <div className="fleet-status-main">
          {alert.level === 'ok'
            ? <ShieldCheck size={20} aria-hidden="true" />
            : <AlertTriangle size={20} aria-hidden="true" />}
          <div>
            <span className="fleet-status-label">Khoảng cách 2 xe</span>
            <strong className="fleet-status-distance mono">{formatPeerDistance(fleet.peer_distance_m)}</strong>
          </div>
          <button
            type="button"
            className="fleet-estop-button"
            disabled={Boolean(busyKey) || alert.bothOffline}
            title={alert.bothOffline ? 'Cả 2 xe đều ngoại tuyến' : 'Dừng khẩn cấp cả AMR-01 và LINE-01'}
            onClick={() => run('fleet_estop', () => triggerFleetEstop())}
          >
            <OctagonAlert size={16} aria-hidden="true" />
            {busyKey === 'fleet_estop' ? 'Đang dừng…' : 'E-STOP toàn đội'}
          </button>
        </div>
        <p className="fleet-status-text">{alert.text}</p>

        <div className="fleet-locks" aria-label="Khóa trạm và ngã tư CENTER">
          {locks.map(({ station, owner, ownerName }) => (
            <span
              key={station}
              className={`fleet-lock${owner ? ' fleet-lock--held' : ''}`}
              title={owner ? `${station} đang bị ${ownerName} giữ` : `${station} trống`}
            >
              {owner ? <Lock size={12} aria-hidden="true" /> : <Unlock size={12} aria-hidden="true" />}
              <span className="mono">{station}</span>
              <small>{owner ? (owner === amr.robot_id || owner === AMR_CODE ? AMR_CODE : AGV_CODE) : 'trống'}</small>
            </span>
          ))}
        </div>
      </section>

      {(feedback || loadError) && (
        <div className={`fleet-feedback fleet-feedback--${loadError && !feedback ? 'warning' : feedback.level}`} role="status">
          {feedback?.text || `Mất kết nối trạng thái điều phối: ${loadError}`}
        </div>
      )}

      {/* What the coordinator is holding back — the thing to watch during a two-robot test */}
      <section className="panel fleet-queue">
        <h3>Hàng đợi điều phối</h3>
        {queue.length === 0 ? (
          <p className="fleet-muted">Không có lệnh nào đang chờ — 2 xe chạy tự do.</p>
        ) : (
          <ul>
            {queue.map((item) => (
              <li key={item.key} className={`fleet-queue-item fleet-queue-item--${item.level}`}>
                <strong>{item.label}</strong>
                {item.detail && <span>{item.detail}</span>}
              </li>
            ))}
          </ul>
        )}
      </section>

      {/* AMR-01 */}
      <section className="panel fleet-robot-card fleet-robot-card--amr">
        <header className="fleet-robot-header">
          <h3><Bot size={16} aria-hidden="true" />{AMR_CODE}</h3>
          <span className={`online-badge ${amr.connected ? '' : 'online-badge--offline'}`}>
            {amr.connected ? 'Trực tuyến' : 'Ngoại tuyến'}
          </span>
        </header>
        <dl className="fleet-robot-facts">
          <div><dt>Trạm → đích</dt><dd className="mono">{amr.station || '—'} → {amr.target_station || amrQueued || '—'}</dd></div>
          <div><dt>Nav2</dt><dd className="mono">{amr.nav_state || 'OFFLINE'}</dd></div>
          <div><dt>Tốc độ</dt><dd className="mono">{amr.connected ? `${Number(amr.linear_mps || 0).toFixed(2)} m/s` : '—'}</dd></div>
          <div>
            <dt>Vật cản LiDAR</dt>
            <dd className="mono">{Number.isFinite(amr.nearest_obstacle_m) ? `${amr.nearest_obstacle_m.toFixed(2)} m` : '—'}</dd>
          </div>
        </dl>
        <div className="fleet-controls">
          <StationButtons
            robotName={AMR_CODE}
            current={amr.station}
            target={amr.target_station}
            queued={amrQueued}
            disabled={amrOffline}
            disabledReason={amrReason}
            busyKey={busyKey}
            keyPrefix="amr"
            onSelect={(st) => run(`amr_${st}`, () => sendFleetAmrCommand({ action: 'goto_station', station: st }))}
          />
          <div className="fleet-actions">
            <button
              type="button"
              className="secondary-button"
              disabled={amrOffline || Boolean(busyKey)}
              title={amrOffline ? amrReason : 'Hủy mục tiêu Nav2 hiện tại'}
              onClick={() => run('amr_cancel', () => sendFleetAmrCommand({ action: 'cancel' }))}
            >
              <Square size={14} aria-hidden="true" />
              Hủy đi
            </button>
            {amr.estop_active ? (
              <button
                type="button"
                className="primary-button"
                disabled={amrOffline || Boolean(busyKey)}
                onClick={() => run('amr_unlock', () => sendFleetAmrCommand({ action: 'release_estop' }))}
              >
                <Unlock size={14} aria-hidden="true" />
                Mở E-STOP
              </button>
            ) : (
              <button
                type="button"
                className="danger-outline-button"
                disabled={amrOffline || Boolean(busyKey)}
                onClick={() => run('amr_estop', () => sendFleetAmrCommand({ action: 'estop' }))}
              >
                <Lock size={14} aria-hidden="true" />
                Khóa E-STOP
              </button>
            )}
          </div>
        </div>
      </section>

      {/* LINE-01 (AGV_Ver2) */}
      <section className="panel fleet-robot-card fleet-robot-card--agv">
        <header className="fleet-robot-header">
          <h3><Radio size={16} aria-hidden="true" />{AGV_CODE} <small>({agv.robot_id || AGV_DEVICE_ID})</small></h3>
          <span className={`online-badge ${agv.connected ? '' : 'online-badge--offline'}`}>
            {agv.connected ? 'Trực tuyến' : 'Ngoại tuyến'}
          </span>
        </header>
        <dl className="fleet-robot-facts">
          <div><dt>Trạm → đích</dt><dd className="mono">{agv.station || '—'} → {agv.target_station || '—'}</dd></div>
          <div><dt>Trạng thái</dt><dd className="mono">{agv.state || 'OFFLINE'}</dd></div>
          <div><dt>Tốc độ</dt><dd className="mono">{agv.connected ? `${Number(agv.speed || 0).toFixed(1)} cm/s` : '—'}</dd></div>
          <div>
            <dt>Pin</dt>
            <dd className="mono">{agv.connected && Number(agv.voltage) > 0 ? `${agv.battery_pct ?? '—'}% · ${agv.voltage} V` : '—'}</dd>
          </div>
        </dl>
        <AgvQuickControls
          connected={Boolean(agv.connected)}
          station={agv.station}
          target={agv.target_station}
          busyKey={busyKey}
          onRun={run}
        />
      </section>

      <details className="fleet-tech">
        <summary>Thông số kỹ thuật (ngưỡng an toàn & kết nối)</summary>
        <dl>
          <div><dt>Nhường đường (AMR dừng)</dt><dd className="mono">≤ {thresholds.yield_m ?? 0.46} m</dd></div>
          <div><dt>Nguy hiểm</dt><dd className="mono">≤ {thresholds.critical_m ?? 0.4} m</dd></div>
          <div><dt>AGV dừng ngay</dt><dd className="mono">≤ {thresholds.agv_immediate_stop_m ?? 0.36} m</dd></div>
          <div><dt>Chạy tiếp</dt><dd className="mono">≥ {thresholds.resume_m ?? 0.54} m</dd></div>
          <div><dt>Bán kính ngã tư CENTER</dt><dd className="mono">{thresholds.center_mutex_m ?? 0.35} m</dd></div>
          <div><dt>Vật cản LiDAR tối thiểu</dt><dd className="mono">{thresholds.lidar_min_obstacle_m ?? 0.17} m</dd></div>
          <div><dt>Kết nối AGV</dt><dd className="mono">WS /ws/agv · POST /api/telemetry</dd></div>
        </dl>
      </details>
    </div>
  );
}
