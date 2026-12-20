import { useCallback, useEffect, useMemo, useState } from 'react';
import {
  AlertTriangle,
  ArrowRight,
  Bot,
  Camera,
  Check,
  Lock,
  OctagonAlert,
  PackageMinus,
  PackagePlus,
  Radio,
  ShieldCheck,
  Square,
  Unlock,
  XCircle,
} from 'lucide-react';

import {
  cancelOpsTrip,
  getFleetState,
  getInventory,
  getOpsState,
  releaseFleetEstop,
  sendFleetAmrCommand,
  startPickingTrip,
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
import SharedLidarMapCard from './SharedLidarMapCard';
import useFleetCommand from './useFleetCommand';

const PICKING_RACKS = [
  { code: 'DE_DO_1', label: 'Hình trụ', category: 'Điện tử' },
  { code: 'DE_DO_2', label: 'Hộp chữ nhật', category: 'Cơ khí' },
  { code: 'DE_DO_3', label: 'Lăng trụ tam giác', category: 'Dụng cụ' },
];

const PHASE_LABEL = {
  DRIVING_TO_STOP: 'Đang chạy tới kệ',
  WAITING_PICK_VERIFY: 'Chờ Camera AI xác nhận lấy hàng',
  WAITING_UNLOAD_VERIFY: 'Chờ Camera AI xác nhận dỡ hàng',
  RETURNING_HOME: 'Đang quay về HOME',
  WAITING_HOME_UNLOAD: 'Đã về HOME — chờ dỡ khay',
};

// Operations Center column of "Điều phối 2 Robot":
// 1. Calm 4-layer anti-collision strip + Fleet E-STOP
// 2. 2-way Warehouse Operations (Order Picking multi-stop + Put-away via Camera AI)
// 3. Live active trips of AMR-01 & LINE-01
// 4. Manual 5-station controls collapsed under Technical / Testing mode
export default function FleetCoordinationPanel({ onOpenCamera = null }) {
  const [fleet, setFleet] = useState(null);
  const [opsState, setOpsState] = useState(null);
  const [inventory, setInventory] = useState(null);
  const [loadError, setLoadError] = useState('');

  // Operations Center form state
  const [opMode, setOpMode] = useState('picking'); // 'picking' | 'putaway'
  const [selectedRacks, setSelectedRacks] = useState(['DE_DO_1']);
  const [robotChoice, setRobotChoice] = useState('auto'); // 'auto' | 'AMR-01' | 'LINE-01'
  const [opsBusy, setOpsBusy] = useState(false);
  const [opsFeedback, setOpsFeedback] = useState(null);
  const [confirmEstopRelease, setConfirmEstopRelease] = useState(false);

  const refresh = useCallback(async () => {
    try {
      const [fleetData, opsData] = await Promise.all([
        getFleetState(),
        getOpsState().catch(() => null),
      ]);
      setFleet(fleetData);
      if (opsData) setOpsState(opsData);
      setLoadError('');
    } catch (err) {
      setLoadError(err?.message || 'Không tải được trạng thái điều phối.');
    }
  }, []);
  const { busyKey, urgentBusyKey, feedback, run, runUrgent } = useFleetCommand(refresh);

  useEffect(() => {
    let active = true;
    const load = () => {
      getFleetState()
        .then((data) => { if (active) { setFleet(data); setLoadError(''); } })
        .catch((err) => { if (active) setLoadError(err?.message || 'Không tải được trạng thái điều phối.'); });
      getOpsState()
        .then((data) => { if (active && data) setOpsState(data); })
        .catch(() => {});
    };
    load();
    getInventory().then((inv) => { if (active && inv) setInventory(inv); }).catch(() => {});

    const timer = window.setInterval(load, 1500);
    const unsubscribe = subscribeRealtime((msg) => {
      if (!active) return;
      if (msg.type === 'FLEET_STATUS_UPDATED' && msg.data) setFleet(msg.data);
      if (msg.type === 'OPS_STATE_UPDATED' && msg.data) setOpsState(msg.data);
      if (msg.type === 'INVENTORY_UPDATED' && msg.data) setInventory(msg.data);
    });
    return () => {
      active = false;
      window.clearInterval(timer);
      unsubscribe();
    };
  }, []);

  useEffect(() => {
    if (!fleet?.estop_status?.active && confirmEstopRelease) {
      setConfirmEstopRelease(false);
    }
  }, [fleet?.estop_status?.active, confirmEstopRelease]);

  const stockByRack = useMemo(() => {
    const map = {};
    for (const item of inventory?.racks || inventory?.items || []) {
      if (item?.code) map[item.code] = Number(item.stock_qty ?? 0);
    }
    return map;
  }, [inventory]);

  function toggleRack(code) {
    setSelectedRacks((prev) => (
      prev.includes(code) ? prev.filter((c) => c !== code) : [...prev, code]
    ));
  }

  async function handleStartPicking() {
    if (selectedRacks.length === 0 || opsBusy) return;
    setOpsBusy(true);
    setOpsFeedback(null);
    try {
      const res = await startPickingTrip({
        stations: selectedRacks,
        robot: robotChoice,
      });
      if (res?.state) setOpsState(res.state);
      const trip = res?.trip;
      setOpsFeedback({
        tone: 'ok',
        text: trip
          ? `Đã phát đơn lấy hàng ${trip.trip_id} cho ${trip.robot_code}: ${trip.route_stations.join(' → ')}`
          : 'Đã phát đơn lấy hàng.',
      });
      refresh();
    } catch (err) {
      setOpsFeedback({ tone: 'bad', text: err?.message || 'Không thể phát đơn lấy hàng.' });
    } finally {
      setOpsBusy(false);
    }
  }

  async function handleCancelTrip(tripId) {
    if (!tripId || opsBusy) return;
    setOpsBusy(true);
    try {
      const res = await cancelOpsTrip(tripId, { reason: 'operator_cancel_from_fleet' });
      setOpsFeedback({ tone: 'warn', text: res?.message || `Đã hủy chuyến ${tripId}.` });
      refresh();
    } catch (err) {
      setOpsFeedback({ tone: 'bad', text: err?.message || 'Không hủy chuyến được.' });
    } finally {
      setOpsBusy(false);
    }
  }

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
  const agvSpeedMps = agv.connected ? (Number(agv.speed || 0) / 100).toFixed(2) : null;

  const activeTrips = opsState?.active_trips || [];
  const routePreview = ['HOME', ...selectedRacks, 'HOME'];

  return (
    <div className="fleet-panel-stack">
      {/* 1. Calm 4-layer safety status + Fleet E-STOP */}
      <section className={`fleet-status fleet-status--${alert.level}`} aria-live="polite">
        <div className="fleet-status-main">
          <span className={`fleet-status-icon fleet-status-icon--${alert.level}`}>
            {alert.level === 'ok'
              ? <ShieldCheck size={18} aria-hidden="true" />
              : <AlertTriangle size={18} aria-hidden="true" />}
          </span>
          <div>
            <span className="fleet-status-label">Khoảng cách 2 xe · Chống va chạm 4 lớp</span>
            <strong className="fleet-status-distance mono">{formatPeerDistance(fleet.peer_distance_m)}</strong>
          </div>
          <button
            type="button"
            className="fleet-estop-button"
            disabled={urgentBusyKey === 'fleet_estop'}
            title="Dừng khẩn cấp cả AMR-01 và LINE-01 (luôn giữ cố định vị trí; bấm nhiều lần chỉ tái kích hoạt E-STOP, không bao giờ tự mở khóa)"
            onClick={() => {
              setConfirmEstopRelease(false);
              runUrgent('fleet_estop', () => triggerFleetEstop());
            }}
          >
            <OctagonAlert size={16} aria-hidden="true" />
            {urgentBusyKey === 'fleet_estop'
              ? 'Đang dừng…'
              : (fleet.estop_status?.active ? 'E-STOP đang chốt' : 'E-STOP toàn đội')}
          </button>
        </div>
        <p className="fleet-status-text">{alert.text}</p>

        {fleet.estop_status?.active && (
          <div
            role="alert"
            style={{
              display: 'flex',
              flexWrap: 'wrap',
              alignItems: 'center',
              justifyContent: 'space-between',
              gap: 8,
              padding: '8px 10px',
              borderRadius: 8,
              background: '#fef2f2',
              border: '1px solid #fecaca',
              marginBottom: 8,
            }}
          >
            <span style={{ fontSize: 12.5, color: '#991b1b', fontWeight: 600 }}>
              {confirmEstopRelease
                ? 'Xác nhận đã kiểm tra sa bàn an toàn trước khi mở khóa E-STOP toàn đội?'
                : 'Chốt E-STOP toàn đội đang khóa mọi lệnh di chuyển (AMR-01 & LINE-01).'}
            </span>
            <div style={{ display: 'flex', gap: 6, flexWrap: 'wrap' }}>
              {!confirmEstopRelease ? (
                <button
                  type="button"
                  className="secondary-button"
                  disabled={urgentBusyKey === 'fleet_estop_release'}
                  onClick={() => setConfirmEstopRelease(true)}
                >
                  <Unlock size={14} aria-hidden="true" />
                  Mở khóa E-STOP…
                </button>
              ) : (
                <>
                  <button
                    type="button"
                    className="secondary-button"
                    disabled={urgentBusyKey === 'fleet_estop_release'}
                    onClick={() => setConfirmEstopRelease(false)}
                  >
                    Hủy
                  </button>
                  <button
                    type="button"
                    className="primary-button"
                    disabled={urgentBusyKey === 'fleet_estop_release'}
                    onClick={() => {
                      setConfirmEstopRelease(false);
                      runUrgent('fleet_estop_release', () => releaseFleetEstop());
                    }}
                  >
                    <Unlock size={14} aria-hidden="true" />
                    {urgentBusyKey === 'fleet_estop_release' ? 'Đang mở khóa…' : 'Xác nhận mở khóa'}
                  </button>
                </>
              )}
            </div>
          </div>
        )}

        <div className="fleet-locks" aria-label="Khóa trạm và ngã tư CENTER">
          {locks.map(({ station, owner, ownerName }) => (
            <span
              key={station}
              className={`fleet-lock${owner ? ' fleet-lock--held' : ''}`}
              title={owner ? `${station} đang bị ${ownerName} giữ` : `${station} trống`}
            >
              {owner ? <Lock size={11} aria-hidden="true" /> : <Unlock size={11} aria-hidden="true" />}
              <span className="mono">{station}</span>
              <small>{owner ? (owner === amr.robot_id || owner === AMR_CODE ? AMR_CODE : AGV_CODE) : 'trống'}</small>
            </span>
          ))}
        </div>
      </section>

      {(feedback || loadError || opsFeedback) && (
        <div
          className={`ops-inline-msg ops-inline-msg--${
            opsFeedback
              ? opsFeedback.tone
              : (loadError && !feedback ? 'warn' : (feedback?.level === 'danger' ? 'bad' : (feedback?.level === 'warning' ? 'warn' : 'ok')))
          }`}
          role="status"
        >
          <span>{opsFeedback?.text || feedback?.text || `Mất kết nối trạng thái điều phối: ${loadError}`}</span>
        </div>
      )}

      {/* 2. Primary 2-Way Warehouse Operations Center */}
      <section className="ops-card ops-creator-card">
        <div className="ops-card-head">
          <h3>Tạo chuyến vận hành kho</h3>
          <span className="ops-meta-tag">2 chiều · Camera AI</span>
        </div>

        <div className="ops-seg" role="tablist" aria-label="Chọn quy trình vận hành kho">
          <button
            type="button"
            role="tab"
            aria-selected={opMode === 'picking'}
            className={`ops-seg-btn${opMode === 'picking' ? ' ops-seg-btn--active' : ''}`}
            onClick={() => setOpMode('picking')}
          >
            <PackageMinus size={14} aria-hidden="true" />
            Lấy hàng về HOME (Kệ → HOME)
          </button>
          <button
            type="button"
            role="tab"
            aria-selected={opMode === 'putaway'}
            className={`ops-seg-btn${opMode === 'putaway' ? ' ops-seg-btn--active' : ''}`}
            onClick={() => setOpMode('putaway')}
          >
            <PackagePlus size={14} aria-hidden="true" />
            Nhập kệ từ HOME (AI phân loại)
          </button>
        </div>

        {opMode === 'picking' ? (
          <div className="ops-form-body">
            <div className="ops-field-label">Chọn 1 hoặc nhiều kệ cần gom hàng (theo thứ tự ghé):</div>
            <div className="ops-rack-grid">
              {PICKING_RACKS.map((rack) => {
                const checked = selectedRacks.includes(rack.code);
                const orderIdx = selectedRacks.indexOf(rack.code);
                const qty = stockByRack[rack.code];
                return (
                  <button
                    key={rack.code}
                    type="button"
                    className={`ops-rack-tile${checked ? ' ops-rack-tile--selected' : ''}`}
                    aria-pressed={checked}
                    onClick={() => toggleRack(rack.code)}
                  >
                    <div className="ops-rack-tile-top">
                      <span className="ops-rack-code">{rack.code}</span>
                      <span className={`ops-rack-check${checked ? ' ops-rack-check--on' : ''}`}>
                        {checked ? (orderIdx + 1) : <Check size={11} aria-hidden="true" />}
                      </span>
                    </div>
                    <strong>{rack.label}</strong>
                    <span className="ops-rack-sub">
                      {rack.category}{qty != null ? ` · tồn: ${qty}` : ''}
                    </span>
                  </button>
                );
              })}
            </div>

            <div className="ops-route-preview">
              <span className="ops-field-label">Lộ trình dự kiến</span>
              <div className="ops-route-strip">
                {routePreview.map((st, idx) => (
                  <span key={`${st}-${idx}`} className="ops-route-node-wrap">
                    {idx > 0 && <ArrowRight size={12} className="ops-route-arrow" aria-hidden="true" />}
                    <span className={`ops-route-node${idx > 0 && idx < routePreview.length - 1 ? ' ops-route-node--active' : ''}`}>
                      {st}
                    </span>
                  </span>
                ))}
              </div>
            </div>

            <div className="ops-robot-select-row">
              <span className="ops-field-label">Phân công robot</span>
              <div className="ops-seg ops-seg--compact">
                {[
                  { id: 'auto', label: 'Tự động chọn xe rảnh' },
                  { id: 'AMR-01', label: 'AMR-01' },
                  { id: 'LINE-01', label: 'LINE-01' },
                ].map((opt) => (
                  <button
                    key={opt.id}
                    type="button"
                    className={`ops-seg-btn${robotChoice === opt.id ? ' ops-seg-btn--active' : ''}`}
                    onClick={() => setRobotChoice(opt.id)}
                  >
                    {opt.label}
                  </button>
                ))}
              </div>
            </div>

            <button
              type="button"
              className="primary-button ops-submit-btn"
              disabled={opsBusy || selectedRacks.length === 0 || alert.bothOffline}
              title={alert.bothOffline ? 'Cả 2 robot đang ngoại tuyến' : 'Gửi robot đi gom hàng theo lộ trình đã chọn'}
              onClick={handleStartPicking}
            >
              <PackageMinus size={15} aria-hidden="true" />
              {opsBusy ? 'Đang gửi lệnh…' : `Bắt đầu chuyến lấy hàng (${selectedRacks.length} kệ)`}
            </button>
          </div>
        ) : (
          <div className="ops-form-body">
            <p className="fleet-muted">
              Đặt 1–2 kiện hàng lên khay robot tại trạm <strong>HOME</strong>. Camera AI sẽ tự phân loại
              (<code>Hình trụ → DE_DO_1</code>, <code>Hộp chữ nhật → DE_DO_2</code>, <code>Lăng trụ → DE_DO_3</code>),
              chặn vật thể lạ (OOD) và khóa tại kệ chờ xác nhận đã dỡ đúng hàng trước khi tự về HOME.
            </p>
            <div className="ops-putaway-links">
              <button
                type="button"
                className="primary-button"
                onClick={() => onOpenCamera?.('AMR-01')}
              >
                <Camera size={15} aria-hidden="true" />
                Mở Camera AI — AMR-01 (Pi 5)
              </button>
              <button
                type="button"
                className="secondary-button"
                onClick={() => onOpenCamera?.('LINE-01')}
              >
                <Camera size={15} aria-hidden="true" />
                Mở Camera AI — LINE-01 (PhoneCameraAGV)
              </button>
            </div>
          </div>
        )}
      </section>

      {/* 3. Live status & active trips of both robots */}
      <section className="ops-card ops-active-card">
        <div className="ops-card-head">
          <h3>Trạng thái & Chuyến đang chạy</h3>
          <span className="ops-meta-tag">{activeTrips.length} chuyến đang mở</span>
        </div>

        {/* Compact unified robot summary rows */}
        <div className="ops-robot-rows">
          <div className="ops-robot-row">
            <div className="ops-robot-row-id">
              <span className={`ops-dot ops-dot--${amr.connected ? 'ok' : 'neutral'}`} aria-hidden="true" />
              <Bot size={15} aria-hidden="true" />
              <strong>{AMR_CODE}</strong>
              <span className="ops-robot-chip">{amr.station || '—'} → {amr.target_station || amrQueued || '—'}</span>
            </div>
            <div className="ops-robot-row-meta">
              <span>{amr.connected ? `${Number(amr.linear_mps || 0).toFixed(2)} m/s` : 'Ngoại tuyến'}</span>
              {onOpenCamera && (
                <button type="button" className="ops-link-btn" onClick={() => onOpenCamera('AMR-01')}>
                  Camera AI
                </button>
              )}
            </div>
          </div>

          <div className="ops-robot-row">
            <div className="ops-robot-row-id">
              <span className={`ops-dot ops-dot--${agv.connected ? 'ok' : 'neutral'}`} aria-hidden="true" />
              <Radio size={15} aria-hidden="true" />
              <strong>{AGV_CODE}</strong>
              <span className="ops-robot-chip">{agv.station || '—'} → {agv.target_station || '—'}</span>
            </div>
            <div className="ops-robot-row-meta">
              <span>
                {agv.connected
                  ? `${agvSpeedMps} m/s${Number(agv.voltage) > 0 ? ` · ${agv.battery_pct ?? '—'}%` : ''}`
                  : 'Ngoại tuyến'}
              </span>
              {onOpenCamera && (
                <button type="button" className="ops-link-btn" onClick={() => onOpenCamera('LINE-01')}>
                  Camera AI
                </button>
              )}
            </div>
          </div>
        </div>

        {/* Active 2-way trips */}
        {activeTrips.length === 0 ? (
          <p className="fleet-muted">Chưa có chuyến vận hành nào đang chạy — chọn kệ ở trên để bắt đầu.</p>
        ) : (
          <div className="ops-trip-list">
            {activeTrips.map((trip) => (
              <div
                key={trip.trip_id}
                className={`ops-trip-item${trip.waiting_verify ? ' ops-trip-item--waiting' : ''}`}
              >
                <div className="ops-trip-item-head">
                  <strong>
                    {trip.trip_id} · {trip.robot_code} · {trip.mode === 'PICKING' ? 'Lấy hàng' : 'Nhập kệ'}
                  </strong>
                  <span className="ops-meta-tag">{PHASE_LABEL[trip.phase] || trip.phase}</span>
                </div>
                <div className="ops-route-strip">
                  {(trip.route_stations || []).map((st, idx) => (
                    <span key={`${trip.trip_id}-${st}-${idx}`} className="ops-route-node-wrap">
                      {idx > 0 && <span className="ops-route-arrow">→</span>}
                      <span className={`ops-route-node${st === trip.target_station && idx > 0 ? ' ops-route-node--active' : ''}`}>
                        {st}
                      </span>
                    </span>
                  ))}
                </div>
                <div className="ops-trip-item-actions">
                  <button
                    type="button"
                    className={trip.waiting_verify ? 'primary-button' : 'secondary-button'}
                    onClick={() => onOpenCamera?.(trip.robot_code)}
                  >
                    <Camera size={14} aria-hidden="true" />
                    {trip.waiting_verify ? 'Mở Camera AI xác nhận' : 'Xem Camera AI'}
                  </button>
                  <button
                    type="button"
                    className="danger-outline-button"
                    disabled={opsBusy}
                    onClick={() => handleCancelTrip(trip.trip_id)}
                  >
                    <XCircle size={14} aria-hidden="true" />
                    Hủy chuyến
                  </button>
                </div>
              </div>
            ))}
          </div>
        )}

        {/* Coordinator anti-collision queue (only highlighted when active) */}
        {queue.length > 0 && (
          <div className="ops-queue-box">
            <strong>Đang nhường / hàng đợi chống va chạm</strong>
            <ul>
              {queue.map((item) => (
                <li key={item.key} className={`fleet-queue-item fleet-queue-item--${item.level}`}>
                  <strong>{item.label}</strong>
                  {item.detail && <span>{item.detail}</span>}
                </li>
              ))}
            </ul>
          </div>
        )}
      </section>

      {/* 4. Cooperative Shared LiDAR Static Obstacle Map (always auto-enabled) */}
      <SharedLidarMapCard
        sharedMap={fleet.shared_lidar_map}
        agvDetourRoute={fleet.agv_detour_route}
        onRefresh={refresh}
      />

      {/* 5. Direct station dispatch collapsed for manual operator overrides */}
      <details className="fleet-tech ops-manual-drawer">
        <summary>Điều khiển di chuyển trực tiếp theo trạm</summary>
        <div className="ops-manual-stack">
          <div className="ops-manual-block">
            <header className="fleet-robot-header">
              <h4><Bot size={15} aria-hidden="true" /> {AMR_CODE}</h4>
              <span className="ops-meta-tag">
                {amr.connected ? `${amr.nav_state || 'IDLE'} · ${Number(amr.linear_mps || 0).toFixed(2)} m/s` : 'Ngoại tuyến'}
              </span>
            </header>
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
                  disabled={urgentBusyKey === 'amr_estop'}
                  onClick={() => runUrgent('amr_estop', () => sendFleetAmrCommand({ action: 'estop' }))}
                >
                  <Lock size={14} aria-hidden="true" />
                  {urgentBusyKey === 'amr_estop' ? 'Đang khóa…' : 'Khóa E-STOP'}
                </button>
              )}
            </div>
          </div>

          <div className="ops-manual-block">
            <header className="fleet-robot-header">
              <h4><Radio size={15} aria-hidden="true" /> {AGV_CODE} <small>({agv.robot_id || AGV_DEVICE_ID})</small></h4>
              <span className="ops-meta-tag">
                {agv.connected
                  ? `${agv.state || 'IDLE'} · ${agvSpeedMps} m/s${Number(agv.voltage) > 0 ? ` · ${agv.battery_pct ?? '—'}%` : ''}`
                  : 'Ngoại tuyến'}
              </span>
            </header>
            <AgvQuickControls
              connected={Boolean(agv.connected)}
              station={agv.station}
              target={agv.target_station}
              busyKey={busyKey}
              onRun={run}
            />
          </div>
        </div>
      </details>

      {/* 5. Safety thresholds */}
      <details className="fleet-tech">
        <summary>Thông số kỹ thuật (ngưỡng chống va chạm & kết nối)</summary>
        <dl>
          <div><dt>Nhường đường (AMR dừng)</dt><dd className="mono">≤ {thresholds.yield_m ?? 0.46} m</dd></div>
          <div><dt>Nguy hiểm</dt><dd className="mono">≤ {thresholds.critical_m ?? 0.4} m</dd></div>
          <div><dt>AGV phanh sớm làn trước</dt><dd className="mono">≤ {thresholds.agv_lane_stop_m ?? 0.72} m</dd></div>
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
