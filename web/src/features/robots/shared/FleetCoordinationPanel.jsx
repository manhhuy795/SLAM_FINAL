import { useEffect, useState } from 'react';
import {
  AlertTriangle,
  Bot,
  Lock,
  Navigation,
  OctagonAlert,
  Radio,
  ShieldCheck,
  Square,
  Unlock,
} from 'lucide-react';

import {
  getFleetState,
  sendFleetAgvCommand,
  sendFleetAmrCommand,
  triggerFleetEstop,
} from '../../../services/api';
import { subscribeRealtime } from '../../../services/realtime';

const STATIONS = ['HOME', 'CENTER', 'DE_DO_1', 'DE_DO_2', 'DE_DO_3'];

const STATION_LABELS = {
  HOME: 'HOME',
  CENTER: 'CENTER (+)',
  DE_DO_1: 'DE_DO_1',
  DE_DO_2: 'DE_DO_2',
  DE_DO_3: 'DE_DO_3',
};

const ALERT_STYLES = {
  ok: {
    border: '1px solid rgba(34, 197, 94, 0.35)',
    background: 'rgba(34, 197, 94, 0.08)',
    color: '#166534',
  },
  warning: {
    border: '1px solid rgba(245, 158, 11, 0.45)',
    background: 'rgba(245, 158, 11, 0.12)',
    color: '#92400e',
  },
  danger: {
    border: '1px solid rgba(239, 68, 68, 0.45)',
    background: 'rgba(239, 68, 68, 0.12)',
    color: '#991b1b',
  },
};

export default function FleetCoordinationPanel() {
  const [fleet, setFleet] = useState(null);
  const [loading, setLoading] = useState(true);
  const [busyKey, setBusyKey] = useState('');
  const [feedback, setFeedback] = useState(null);

  useEffect(() => {
    let active = true;
    const load = () => {
      getFleetState()
        .then((data) => {
          if (active) {
            setFleet(data);
            setLoading(false);
          }
        })
        .catch((err) => {
          if (active) {
            setLoading(false);
            setFeedback({ level: 'danger', text: `Không tải được trạng thái đội xe: ${err.message}` });
          }
        });
    };

    load();
    const timer = window.setInterval(load, 1200);
    const unsubscribe = subscribeRealtime((msg) => {
      if (active && msg.type === 'FLEET_STATUS_UPDATED' && msg.data) {
        setFleet(msg.data);
      }
    });

    return () => {
      active = false;
      window.clearInterval(timer);
      unsubscribe();
    };
  }, []);

  async function runAction(key, fn) {
    setBusyKey(key);
    try {
      const res = await fn();
      const status = res?.status || 'success';
      const level = status === 'blocked_conflict'
        ? 'danger'
        : (status === 'queued_conflict' ? 'warning' : 'ok');
      setFeedback({ level, text: res?.message || 'Đã gửi lệnh thành công.' });
      const fresh = await getFleetState();
      setFleet(fresh);
    } catch (err) {
      setFeedback({ level: 'danger', text: err.message || 'Gửi lệnh thất bại.' });
    } finally {
      setBusyKey('');
    }
  }

  if (loading && !fleet) {
    return (
      <div className="robot-detail-content">
        <p>Đang tải hệ thống điều phối 2 robot...</p>
      </div>
    );
  }

  const amr = fleet?.amr || {};
  const agv = fleet?.agv || {};
  const locks = fleet?.station_locks || {};
  const thresholds = fleet?.thresholds || {};
  const alertLevel = fleet?.alert_level || 'ok';
  const alertStyle = ALERT_STYLES[alertLevel] || ALERT_STYLES.ok;
  const distText = typeof fleet?.peer_distance_m === 'number'
    ? `${fleet.peer_distance_m.toFixed(2)} m`
    : 'N/A';

  return (
    <div className="robot-detail-content" style={{ display: 'grid', gap: '16px' }}>
      {/* Top 4-layer safety banner + Global Fleet E-STOP */}
      <div
        style={{
          display: 'flex',
          alignItems: 'center',
          justifyContent: 'space-between',
          gap: '12px',
          flexWrap: 'wrap',
          padding: '14px 16px',
          borderRadius: '12px',
          ...alertStyle,
        }}
      >
        <div style={{ display: 'flex', alignItems: 'center', gap: '10px', flex: 1, minWidth: '240px' }}>
          {alertLevel === 'ok' ? <ShieldCheck size={20} /> : <AlertTriangle size={20} />}
          <div>
            <strong style={{ display: 'block', fontSize: '14px' }}>
              Điều phối 4 lớp chống va chạm (AMR-01 ↔ {agv.robot_id || 'AGV_Ver2'}) — Khoảng cách: {distText}
            </strong>
            <span style={{ fontSize: '13px' }}>
              {fleet?.alert_message || (
                amr.connected && agv.connected
                  ? 'Cả 2 robot đang trực tuyến — Bảo vệ khoảng cách & khóa trạm/CENTER đang hoạt động.'
                  : 'Chế độ chờ đồng bộ — Khi AGV_Ver2 ngoại tuyến, AMR-01 vận hành độc lập bình thường.'
              )}
            </span>
          </div>
        </div>

        <button
          type="button"
          className="danger-outline-button"
          disabled={Boolean(busyKey)}
          onClick={() => runAction('fleet_estop', () => triggerFleetEstop())}
          style={{
            display: 'inline-flex',
            alignItems: 'center',
            gap: '6px',
            fontWeight: 700,
            background: '#dc2626',
            color: '#fff',
            borderColor: '#b91c1c',
          }}
        >
          <OctagonAlert size={16} />
          {busyKey === 'fleet_estop' ? 'Đang dừng...' : 'E-STOP toàn đội'}
        </button>
      </div>

      {/* Action feedback */}
      {feedback && (
        <div
          style={{
            padding: '10px 14px',
            borderRadius: '10px',
            fontSize: '13px',
            ...(ALERT_STYLES[feedback.level] || ALERT_STYLES.ok),
          }}
        >
          {feedback.text}
        </div>
      )}

      {/* Station locks (Layers 1 & 2) */}
      <section className="robot-info-section">
        <h3>TRẠNG THÁI KHÓA TRẠM &amp; NGÃ TƯ CENTER (TẦNG 1 &amp; 2)</h3>
        <div style={{ display: 'flex', flexWrap: 'wrap', gap: '8px', marginTop: '8px' }}>
          {STATIONS.map((st) => {
            const owner = locks[st];
            const isCenterBusy = st === 'CENTER' && (amr.in_center || agv.in_center);
            const lockedBy = owner || (isCenterBusy ? (amr.in_center ? amr.robot_id : agv.robot_id) : '');
            return (
              <div
                key={st}
                style={{
                  display: 'inline-flex',
                  alignItems: 'center',
                  gap: '6px',
                  padding: '6px 12px',
                  borderRadius: '999px',
                  fontSize: '12px',
                  fontWeight: 600,
                  border: lockedBy ? '1px solid rgba(245, 158, 11, 0.5)' : '1px solid rgba(148, 163, 184, 0.35)',
                  background: lockedBy ? 'rgba(245, 158, 11, 0.12)' : 'rgba(148, 163, 184, 0.08)',
                }}
              >
                {lockedBy ? <Lock size={13} /> : <Unlock size={13} />}
                <span>{STATION_LABELS[st]}</span>
                <span className="mono" style={{ opacity: 0.85 }}>
                  {lockedBy || 'TRỐNG'}
                </span>
              </div>
            );
          })}
        </div>
      </section>

      {/* Two-robot control columns */}
      <div
        style={{
          display: 'grid',
          gridTemplateColumns: 'repeat(auto-fit, minmax(300px, 1fr))',
          gap: '16px',
        }}
      >
        {/* AMR-01 card */}
        <section className="robot-info-section" style={{ margin: 0 }}>
          <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', marginBottom: '10px' }}>
            <h3 style={{ margin: 0, display: 'inline-flex', alignItems: 'center', gap: '6px' }}>
              <Bot size={16} />
              {amr.robot_id || 'AMR-01'} (Nav2 / SLAM)
            </h3>
            <span className={`online-badge ${amr.connected ? '' : 'online-badge--offline'}`}>
              {amr.connected ? 'Trực tuyến' : 'Ngoại tuyến'}
            </span>
          </div>

          <div className="robot-info-table" style={{ marginBottom: '12px' }}>
            <div className="robot-info-row">
              <span>Trạng thái Nav2</span>
              <strong className="mono">{amr.nav_state || 'OFFLINE'}</strong>
            </div>
            <div className="robot-info-row">
              <span>Trạm hiện tại / Đích</span>
              <strong className="mono">
                {amr.station || '—'} → {amr.target_station || fleet?.queued_amr_command?.station || '—'}
              </strong>
            </div>
            <div className="robot-info-row">
              <span>Tọa độ sa bàn (AGV frame)</span>
              <strong className="mono">
                {amr.connected ? `(${amr.map_x}, ${amr.map_y}) m` : '—'}
              </strong>
            </div>
            <div className="robot-info-row">
              <span>Vật cản LiDAR / Tốc độ</span>
              <strong className="mono">
                {amr.nearest_obstacle_m != null ? `${Number(amr.nearest_obstacle_m).toFixed(2)} m` : '—'} / {Number(amr.linear_mps || 0).toFixed(2)} m/s
              </strong>
            </div>
          </div>

          <div style={{ display: 'flex', flexWrap: 'wrap', gap: '6px', marginBottom: '10px' }}>
            {STATIONS.map((st) => (
              <button
                key={`amr-${st}`}
                type="button"
                className="secondary-button"
                disabled={Boolean(busyKey)}
                onClick={() => runAction(`amr_${st}`, () => sendFleetAmrCommand({ action: 'goto_station', station: st }))}
                style={{ fontSize: '12px', padding: '6px 10px' }}
              >
                <Navigation size={12} style={{ marginRight: '4px' }} />
                {st}
              </button>
            ))}
          </div>

          <div style={{ display: 'flex', flexWrap: 'wrap', gap: '8px' }}>
            <button
              type="button"
              className="secondary-button"
              disabled={Boolean(busyKey)}
              onClick={() => runAction('amr_cancel', () => sendFleetAmrCommand({ action: 'cancel' }))}
            >
              <Square size={13} style={{ marginRight: '4px' }} />
              Hủy đi
            </button>
            <button
              type="button"
              className="primary-button"
              disabled={Boolean(busyKey)}
              onClick={() => runAction('amr_unlock', () => sendFleetAmrCommand({ action: 'release_estop' }))}
            >
              Mở E-STOP
            </button>
            <button
              type="button"
              className="danger-outline-button"
              disabled={Boolean(busyKey)}
              onClick={() => runAction('amr_estop', () => sendFleetAmrCommand({ action: 'estop' }))}
            >
              Khóa E-STOP
            </button>
          </div>
        </section>

        {/* AGV_Ver2 card */}
        <section className="robot-info-section" style={{ margin: 0 }}>
          <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', marginBottom: '10px' }}>
            <h3 style={{ margin: 0, display: 'inline-flex', alignItems: 'center', gap: '6px' }}>
              <Radio size={16} />
              {agv.robot_id || 'AGV_Ver2'} (Dò line ESP32-S3)
            </h3>
            <span className={`online-badge ${agv.connected ? '' : 'online-badge--offline'}`}>
              {agv.connected ? 'Trực tuyến' : 'Ngoại tuyến'}
            </span>
          </div>

          <div className="robot-info-table" style={{ marginBottom: '12px' }}>
            <div className="robot-info-row">
              <span>Trạng thái AGV</span>
              <strong className="mono">{agv.state || 'OFFLINE'}</strong>
            </div>
            <div className="robot-info-row">
              <span>Trạm hiện tại / Đích</span>
              <strong className="mono">
                {agv.station || '—'} → {agv.target_station || '—'}
              </strong>
            </div>
            <div className="robot-info-row">
              <span>Tọa độ sa bàn</span>
              <strong className="mono">
                {agv.connected ? `(${agv.x}, ${agv.y}) m` : '—'}
              </strong>
            </div>
            <div className="robot-info-row">
              <span>Tốc độ / Chặng</span>
              <strong className="mono">
                {agv.connected ? `${Number(agv.speed || 0).toFixed(1)} cm/s · ${agv.leg || '—'}` : '—'}
              </strong>
            </div>
            <div className="robot-info-row">
              <span>Pin / Điện áp / Dòng</span>
              <strong className="mono">
                {agv.connected
                  ? `${agv.battery_pct}% (${agv.voltage} V${agv.current ? ` · ${agv.current} A` : ''})`
                  : '—'}
              </strong>
            </div>
          </div>

          <div style={{ display: 'flex', flexWrap: 'wrap', gap: '6px', marginBottom: '10px' }}>
            {STATIONS.map((st) => (
              <button
                key={`agv-${st}`}
                type="button"
                className="secondary-button"
                disabled={Boolean(busyKey)}
                onClick={() => runAction(`agv_${st}`, () => sendFleetAgvCommand({ action: 'go_to', station: st }))}
                style={{ fontSize: '12px', padding: '6px 10px' }}
              >
                <Navigation size={12} style={{ marginRight: '4px' }} />
                {st}
              </button>
            ))}
          </div>

          <div style={{ display: 'flex', flexWrap: 'wrap', gap: '8px' }}>
            <button
              type="button"
              className="danger-outline-button"
              disabled={Boolean(busyKey)}
              onClick={() => runAction('agv_stop', () => sendFleetAgvCommand({ action: 'stop' }))}
            >
              <Square size={13} style={{ marginRight: '4px' }} />
              Dừng AGV
            </button>
            <button
              type="button"
              className="secondary-button"
              disabled={Boolean(busyKey)}
              onClick={() => runAction('agv_reset_odom', () => sendFleetAgvCommand({ action: 'reset_odom' }))}
            >
              Đặt lại gốc
            </button>
            <button
              type="button"
              className="secondary-button"
              disabled={Boolean(busyKey)}
              onClick={() => runAction('agv_calib_gyro', () => sendFleetAgvCommand({ action: 'calibrate_gyro' }))}
            >
              Hiệu chuẩn Gyro
            </button>
          </div>
        </section>
      </div>

      {/* Threshold summary & AGV endpoint info */}
      <div
        className="mono"
        style={{
          fontSize: '12px',
          opacity: 0.8,
          display: 'flex',
          flexWrap: 'wrap',
          gap: '12px',
          justifyContent: 'space-between',
          paddingTop: '4px',
        }}
      >
        <span>
          Ngưỡng an toàn: Yield ≤ {thresholds.yield_m ?? 0.46}m | Critical ≤ {thresholds.critical_m ?? 0.4}m | AGV Stop ≤ {thresholds.agv_immediate_stop_m ?? 0.36}m | Resume ≥ {thresholds.resume_m ?? 0.54}m | CENTER R={thresholds.center_mutex_m ?? 0.35}m | LiDAR &gt; {thresholds.lidar_min_obstacle_m ?? 0.17}m
        </span>
        <span>
          AGV ESP32-S3: WS /ws/agv · POST /api/telemetry (HMAC-SHA256) · Legacy: /ws/fleet/agv
        </span>
      </div>
    </div>
  );
}
