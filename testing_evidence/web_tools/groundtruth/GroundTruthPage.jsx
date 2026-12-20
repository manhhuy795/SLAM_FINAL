import { useCallback, useEffect, useMemo, useState } from 'react';
import {
  Check,
  CheckCircle2,
  Copy,
  Crosshair,
  Download,
  Navigation,
  OctagonAlert,
  RotateCcw,
  SlidersHorizontal,
  Trash2,
} from 'lucide-react';

import PageHeader from '../../shared/ui/PageHeader';
import {
  getNavigationStatus,
  getRosPose,
  getRosState,
  sendFleetAmrCommand,
  sendNavigationGoal,
  triggerFleetEstop,
} from '../../services/api';
import { subscribeRealtime } from '../../services/realtime';
import {
  AMR_ARENA_STATIONS,
  GT_ROUNDS,
  GT_STATION_ORDER,
  TAPE_CALIBRATED_STATIONS,
  exportRowsToCsv,
  exportSummaryToMarkdown,
  slotsToMeasurementRows,
  summarizeMeasurements,
} from './groundTruthMath';

const SLOTS_STORAGE_KEY = 'wrms_amr01_gt_slots_v2';
const CUSTOM_STATIONS_KEY = 'wrms_amr01_gt_custom_stations_v3';

function loadSlots() {
  try {
    const raw = window.localStorage.getItem(SLOTS_STORAGE_KEY);
    if (!raw) return {};
    const parsed = JSON.parse(raw);
    return parsed && typeof parsed === 'object' ? parsed : {};
  } catch {
    return {};
  }
}

function loadCustomStations() {
  try {
    const raw = window.localStorage.getItem(CUSTOM_STATIONS_KEY);
    if (!raw) return TAPE_CALIBRATED_STATIONS.map((s) => ({ ...s }));
    const parsed = JSON.parse(raw);
    if (Array.isArray(parsed) && parsed.length === TAPE_CALIBRATED_STATIONS.length) return parsed;
  } catch {
    // ignore
  }
  return TAPE_CALIBRATED_STATIONS.map((s) => ({ ...s }));
}

function fmtNum(v, digits = 2) {
  return Number.isFinite(v) ? Number(v).toFixed(digits) : '—';
}

export default function GroundTruthPage() {
  const [slots, setSlots] = useState(loadSlots);
  const [roundKey, setRoundKey] = useState('0_1');
  const [useCustomTargets, setUseCustomTargets] = useState(true);
  const [showCalibration, setShowCalibration] = useState(false);
  const [customStations, setCustomStations] = useState(loadCustomStations);

  const [livePose, setLivePose] = useState(null);
  const [rosState, setRosState] = useState(null);
  const [navStatus, setNavStatus] = useState(null);

  // Tracks which (roundKey, stationCode) is currently waiting for Nav2 completion so SLAM auto-locks into THAT exact slot
  const [activeLeg, setActiveLeg] = useState(null); // { roundKey, stationCode, targetX, targetY, prevCmdId }
  const [busyStation, setBusyStation] = useState(null);
  const [banner, setBanner] = useState(null);
  const [copiedMd, setCopiedMd] = useState(false);

  useEffect(() => {
    try {
      window.localStorage.setItem(SLOTS_STORAGE_KEY, JSON.stringify(slots));
    } catch {
      // ignore quota errors
    }
  }, [slots]);

  useEffect(() => {
    try {
      window.localStorage.setItem(CUSTOM_STATIONS_KEY, JSON.stringify(customStations));
    } catch {
      // ignore quota errors
    }
  }, [customStations]);

  const refreshRos = useCallback(() => {
    getRosPose().then((p) => { if (p) setLivePose(p); }).catch(() => {});
    getRosState().then((s) => { if (s) setRosState(s); }).catch(() => {});
    getNavigationStatus().then((n) => { if (n) setNavStatus(n); }).catch(() => {});
  }, []);

  useEffect(() => {
    refreshRos();
    const timer = window.setInterval(refreshRos, 1000);
    const unsub = subscribeRealtime((msg) => {
      if (msg.type === 'ROBOT_POSE_UPDATED' && msg.data) setLivePose(msg.data);
      if (msg.type === 'SLAM_STATUS_UPDATED' && msg.data) setRosState(msg.data);
      if (msg.type === 'NAVIGATION_STATUS_UPDATED' && msg.data) setNavStatus(msg.data);
    });
    return () => {
      window.clearInterval(timer);
      unsub();
    };
  }, [refreshRos]);

  const activeStations = useCustomTargets ? customStations : AMR_ARENA_STATIONS;
  const stationByCode = useMemo(
    () => Object.fromEntries(activeStations.map((s) => [s.code, s])),
    [activeStations],
  );
  const orderedStations = useMemo(
    () => GT_STATION_ORDER.map((code) => stationByCode[code]).filter(Boolean),
    [stationByCode],
  );
  const currentRound = GT_ROUNDS.find((r) => r.key === roundKey) || GT_ROUNDS[0];

  // Auto-capture Nav2 Settled SLAM pose into the exact (roundKey, stationCode) slot when the leg finishes!
  useEffect(() => {
    if (!activeLeg || !navStatus) return;
    const cmdId = navStatus.command_id;
    const isNewCmd = cmdId !== null && cmdId !== undefined && cmdId !== activeLeg.prevCmdId;
    const terminal = navStatus.state === 'SUCCEEDED' || navStatus.state === 'FAILED';
    if (!isNewCmd || !terminal) return;

    const settledPose = navStatus.arrival?.settled?.pose || navStatus.arrival?.succ?.pose;
    const pose = settledPose || navStatus.current_pose;
    if (!pose || !Number.isFinite(pose.x) || !Number.isFinite(pose.y)) return;

    const sx = Number(pose.x);
    const sy = Number(pose.y);
    const slamErr = +(Math.hypot(sx - activeLeg.targetX, sy - activeLeg.targetY) * 100).toFixed(2);
    const tfJump = Number.isFinite(navStatus.arrival?.map_odom_tf_jump_cm)
      ? Number(navStatus.arrival.map_odom_tf_jump_cm)
      : null;

    setSlots((prev) => {
      const roundMap = prev[activeLeg.roundKey] || {};
      const existing = roundMap[activeLeg.stationCode] || {};
      return {
        ...prev,
        [activeLeg.roundKey]: {
          ...roundMap,
          [activeLeg.stationCode]: {
            ...existing,
            slamX: Number(sx.toFixed(4)),
            slamY: Number(sy.toFixed(4)),
            targetX: activeLeg.targetX,
            targetY: activeLeg.targetY,
            navState: navStatus.state,
            tfJumpCm: tfJump,
            commandId: cmdId,
          },
        },
      };
    });

    setBanner({
      tone: navStatus.state === 'SUCCEEDED' ? 'ok' : 'warn',
      text: `${activeLeg.stationCode} (${GT_ROUNDS.find((r) => r.key === activeLeg.roundKey)?.label || ''}): ${navStatus.state} · Đã tự khóa Settled SLAM = ${slamErr.toFixed(2)} cm${tfJump !== null ? ` · TF jump ${tfJump.toFixed(2)} cm` : ''}. Mời bạn đo thước nhập vào ô e_GT!`,
    });
    setActiveLeg(null);
  }, [activeLeg, navStatus]);

  async function handleRunStation(st) {
    setBusyStation(st.code);
    setBanner(null);
    const prevCmdId = navStatus?.command_id ?? null;
    try {
      if (useCustomTargets) {
        await sendNavigationGoal({ x: st.x, y: st.y, yaw: st.yaw });
      } else {
        await sendFleetAmrCommand({ action: 'goto_station', station: st.code });
      }
      // Clear old SLAM on this specific slot of THIS round so it fills cleanly upon arrival
      setSlots((prev) => {
        const roundMap = prev[roundKey] || {};
        const existing = roundMap[st.code] || {};
        return {
          ...prev,
          [roundKey]: {
            ...roundMap,
            [st.code]: {
              dxCm: existing.dxCm ?? '',
              dyCm: existing.dyCm ?? '',
              targetX: st.x,
              targetY: st.y,
            },
          },
        };
      });
      setActiveLeg({
        roundKey,
        stationCode: st.code,
        targetX: st.x,
        targetY: st.y,
        prevCmdId,
      });
      setBanner({
        tone: 'ok',
        text: `AMR-01 đang chạy tới ${st.code} (${currentRound.label}). Đứng cách xe > 1 m, đợi hiện "Đã khóa SLAM" rồi đo thước.`,
      });
    } catch (err) {
      setBanner({ tone: 'bad', text: err?.message || `Không gửi được AMR-01 tới ${st.code}.` });
    } finally {
      setBusyStation(null);
    }
  }

  function handleAxisInputChange(code, field, value) {
    const st = stationByCode[code];
    setSlots((prev) => {
      const roundMap = prev[roundKey] || {};
      const existing = roundMap[code] || {};
      return {
        ...prev,
        [roundKey]: {
          ...roundMap,
          [code]: {
            ...existing,
            targetX: existing.targetX ?? st?.x ?? 0,
            targetY: existing.targetY ?? st?.y ?? 0,
            [field]: value,
          },
        },
      };
    });
  }

  function cellGtErrCm(cell) {
    if (!cell) return null;
    const hasDx = cell.dxCm !== '' && cell.dxCm !== null && cell.dxCm !== undefined && Number.isFinite(Number(cell.dxCm));
    const hasDy = cell.dyCm !== '' && cell.dyCm !== null && cell.dyCm !== undefined && Number.isFinite(Number(cell.dyCm));
    if (hasDx || hasDy) {
      return Math.hypot(hasDx ? Number(cell.dxCm) : 0, hasDy ? Number(cell.dyCm) : 0);
    }
    if (cell.gtCm !== '' && cell.gtCm !== null && cell.gtCm !== undefined && Number.isFinite(Number(cell.gtCm))) {
      return Number(cell.gtCm);
    }
    return null;
  }

  function handleGrabLiveSlam(st) {
    if (!livePose || !Number.isFinite(livePose.x) || !Number.isFinite(livePose.y)) {
      setBanner({ tone: 'warn', text: 'Chưa có tọa độ SLAM live từ AMR-01.' });
      return;
    }
    const sx = Number(livePose.x);
    const sy = Number(livePose.y);
    const slamErr = Math.hypot(sx - st.x, sy - st.y) * 100;
    setSlots((prev) => {
      const roundMap = prev[roundKey] || {};
      const existing = roundMap[st.code] || {};
      return {
        ...prev,
        [roundKey]: {
          ...roundMap,
          [st.code]: {
            ...existing,
            slamX: Number(sx.toFixed(4)),
            slamY: Number(sy.toFixed(4)),
            targetX: st.x,
            targetY: st.y,
            navState: 'MANUAL_CAPTURE',
          },
        },
      };
    });
    setBanner({
      tone: 'ok',
      text: `Đã chụp SLAM live cho ${st.code} (${currentRound.label}): ${slamErr.toFixed(2)} cm.`,
    });
  }

  function handleCalibrateStationToLive(st) {
    if (!livePose || !Number.isFinite(livePose.x) || !Number.isFinite(livePose.y)) {
      setBanner({ tone: 'warn', text: 'Chưa có tọa độ SLAM live để gán mốc.' });
      return;
    }
    const nx = Number(Number(livePose.x).toFixed(3));
    const ny = Number(Number(livePose.y).toFixed(3));
    setCustomStations((prev) => prev.map((s) => (s.code === st.code ? { ...s, x: nx, y: ny } : s)));
    setUseCustomTargets(true);
    setBanner({ tone: 'ok', text: `Đã lưu mốc băng keo ${st.code} = (${nx.toFixed(3)}, ${ny.toFixed(3)}) m.` });
  }

  async function handleEstop() {
    try {
      await triggerFleetEstop();
      setActiveLeg(null);
      setBanner({ tone: 'warn', text: 'Đã kích hoạt E-STOP khẩn cấp.' });
    } catch (err) {
      setBanner({ tone: 'bad', text: err?.message || 'Gửi E-STOP thất bại.' });
    }
  }

  function handleClearRound() {
    setSlots((prev) => {
      const next = { ...prev };
      delete next[roundKey];
      return next;
    });
    if (activeLeg?.roundKey === roundKey) setActiveLeg(null);
    setBanner({ tone: 'ok', text: `Đã xóa trắng 5 trạm của ${currentRound.label}.` });
  }

  const allRows = useMemo(
    () => slotsToMeasurementRows(slots, activeStations),
    [slots, activeStations],
  );
  const summary = useMemo(() => summarizeMeasurements(allRows), [allRows]);

  function countRoundDone(rk) {
    const rm = slots?.[rk] || {};
    return GT_STATION_ORDER.filter((code) => {
      const v = cellGtErrCm(rm[code]);
      return v !== null && v >= 0;
    }).length;
  }

  const nextPendingStation = useMemo(() => {
    const rm = slots?.[roundKey] || {};
    return orderedStations.find((st) => {
      const c = rm[st.code];
      return !(c && Number.isFinite(c.slamX) && Number.isFinite(c.slamY));
    }) || null;
  }, [slots, roundKey, orderedStations]);

  function handleDownloadCsv() {
    const csv = exportRowsToCsv(allRows);
    const blob = new Blob([csv], { type: 'text/csv;charset=utf-8;' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = `amr01_ground_truth_20pts_${new Date().toISOString().slice(0, 10)}.csv`;
    a.click();
    URL.revokeObjectURL(url);
  }

  async function handleCopyMarkdown() {
    try {
      await navigator.clipboard.writeText(exportSummaryToMarkdown(allRows));
      setCopiedMd(true);
      window.setTimeout(() => setCopiedMd(false), 2000);
    } catch {
      setBanner({ tone: 'warn', text: 'Trình duyệt chặn copy tự động.' });
    }
  }

  const amrOnline = Boolean(rosState?.bridge_online);
  const currentRoundSlots = slots?.[roundKey] || {};

  return (
    <div className="page-shell" style={{ display: 'flex', flexDirection: 'column', gap: 16 }}>
      <PageHeader
        title="Đo Ground Truth AMR-01 (4 Vòng × 5 Trạm)"
        description="Chọn vòng đo → Bấm chạy từng trạm (robot tự dừng chờ bạn đo tay, SLAM tự khóa cố định) → Gõ Δx, Δy (cm) để tự tính e_GT."
      />

      {/* 1. Round selector + E-STOP + Live badge */}
      <section className="ops-card">
        <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', flexWrap: 'wrap', gap: 10 }}>
          <div style={{ display: 'flex', gap: 8, flexWrap: 'wrap' }}>
            {GT_ROUNDS.map((r) => {
              const done = countRoundDone(r.key);
              const active = r.key === roundKey;
              return (
                <button
                  key={r.key}
                  type="button"
                  className={active ? 'primary-button' : 'secondary-button'}
                  onClick={() => setRoundKey(r.key)}
                  style={{ fontWeight: active ? 700 : 500 }}
                >
                  <span>{r.label}</span>
                  <span
                    className="mono"
                    style={{
                      marginLeft: 6,
                      padding: '1px 6px',
                      borderRadius: 99,
                      fontSize: 11,
                      background: done === 5 ? '#16a34a' : active ? 'rgba(255,255,255,0.22)' : '#e2e8f0',
                      color: done === 5 || active ? '#fff' : '#334155',
                    }}
                  >
                    {done}/5
                  </span>
                </button>
              );
            })}
          </div>

          <div style={{ display: 'flex', alignItems: 'center', gap: 10, flexWrap: 'wrap' }}>
            <span className="ops-meta-tag mono">
              {amrOnline
                ? `AMR-01 Online · Live (${livePose ? `${Number(livePose.x).toFixed(2)}, ${Number(livePose.y).toFixed(2)}` : '—'})`
                : 'AMR-01 Ngoại tuyến'}
            </span>
            <button type="button" className="fleet-estop-button" onClick={handleEstop} style={{ padding: '7px 14px' }}>
              <OctagonAlert size={15} aria-hidden="true" />
              E-STOP
            </button>
          </div>
        </div>

        {banner && (
          <div className={`ops-inline-msg ops-inline-msg--${banner.tone}`} style={{ marginTop: 12, marginBottom: 0 }}>
            <span>{banner.text}</span>
          </div>
        )}
      </section>

      {/* 2. Simple 5-station board for the selected round */}
      <section className="ops-card">
        <div className="ops-card-head">
          <h3>
            Bảng đo: <strong>{currentRound.label}</strong>
            <span className="fleet-muted" style={{ fontWeight: 400, fontSize: 13, marginLeft: 8 }}>
              (Bấm từng trạm để robot chờ bạn đo thước — chuyển Vòng 2 sẽ tự có 5 ô mới sạch)
            </span>
          </h3>
          <div style={{ display: 'flex', gap: 8, flexWrap: 'wrap' }}>
            {nextPendingStation && (
              <button
                type="button"
                className="primary-button"
                disabled={busyStation !== null || activeLeg !== null}
                onClick={() => handleRunStation(nextPendingStation)}
              >
                <Navigation size={14} aria-hidden="true" />
                Chạy trạm kế tiếp: {nextPendingStation.code}
              </button>
            )}
            <button
              type="button"
              className={showCalibration ? 'primary-button' : 'secondary-button'}
              onClick={() => setShowCalibration((v) => !v)}
              title="Mở bảng đặt tay xe lên 5 dấu '+' băng keo để gán tọa độ đích chuẩn"
            >
              <SlidersHorizontal size={14} aria-hidden="true" />
              Hiệu chuẩn mốc băng keo {useCustomTargets ? '(Đang bật)' : ''}
            </button>
            <button type="button" className="secondary-button" onClick={handleClearRound} title="Xóa dữ liệu của riêng vòng đang mở">
              <RotateCcw size={14} aria-hidden="true" />
              Làm mới vòng này
            </button>
          </div>
        </div>

        <div style={{ overflowX: 'auto' }}>
          <table className="data-table" style={{ width: '100%', fontSize: 13.5 }}>
            <thead>
              <tr>
                <th>Trạm</th>
                <th>1. Điều khiển</th>
                <th>2. SLAM tự lưu (cố định cho vòng này)</th>
                <th style={{ width: 240 }}>3. Nhập thước Δx, Δy (cm) → tự tính e_GT</th>
                <th>Lệch (SLAM−GT)</th>
                <th>Trạng thái</th>
              </tr>
            </thead>
            <tbody>
              {orderedStations.map((st) => {
                const cell = currentRoundSlots[st.code] || {};
                const isRunningThis = activeLeg?.roundKey === roundKey && activeLeg?.stationCode === st.code;
                const hasSlam = Number.isFinite(cell.slamX) && Number.isFinite(cell.slamY);
                const tx = Number.isFinite(cell.targetX) ? cell.targetX : st.x;
                const ty = Number.isFinite(cell.targetY) ? cell.targetY : st.y;
                const slamErrCm = hasSlam ? Math.hypot(cell.slamX - tx, cell.slamY - ty) * 100 : null;
                const gtNum = cellGtErrCm(cell);
                const diffCm = slamErrCm !== null && gtNum !== null ? slamErrCm - gtNum : null;

                return (
                  <tr key={st.code} style={{ background: isRunningThis ? '#fff7ed' : undefined }}>
                    <td>
                      <div style={{ fontWeight: 700 }}>{st.code}</div>
                      <div className="mono fleet-muted" style={{ fontSize: 11.5 }}>
                        ({st.x.toFixed(2)}, {st.y.toFixed(2)}) m
                      </div>
                    </td>

                    <td>
                      <div style={{ display: 'flex', gap: 6, alignItems: 'center' }}>
                        <button
                          type="button"
                          className={isRunningThis ? 'primary-button' : 'secondary-button'}
                          disabled={busyStation !== null}
                          onClick={() => handleRunStation(st)}
                        >
                          <Navigation size={14} aria-hidden="true" />
                          {isRunningThis ? 'Đang chạy...' : 'Chạy tới'}
                        </button>
                        <button
                          type="button"
                          className="secondary-button"
                          onClick={() => handleGrabLiveSlam(st)}
                          title="Chụp thủ công tọa độ SLAM hiện tại vào ô này (chỉ dùng nếu xe đã đứng sẵn ở trạm)"
                          style={{ padding: '6px 8px' }}
                        >
                          <Crosshair size={14} aria-hidden="true" />
                        </button>
                      </div>
                    </td>

                    <td className="mono" style={{ fontSize: 12.5 }}>
                      {isRunningThis ? (
                        <span style={{ color: '#c2410c', fontWeight: 600 }}>
                          Đang di chuyển ({navStatus?.state || 'NAVIGATING'})...
                        </span>
                      ) : hasSlam ? (
                        <div>
                          <strong>{slamErrCm.toFixed(2)} cm</strong>{' '}
                          <span className="fleet-muted">({cell.slamX.toFixed(3)}, {cell.slamY.toFixed(3)})</span>
                          {Number.isFinite(cell.tfJumpCm) && (
                            <span
                              style={{
                                marginLeft: 6,
                                fontSize: 11.5,
                                color: cell.tfJumpCm >= 2.5 ? '#dc2626' : '#15803d',
                              }}
                            >
                              · TF {cell.tfJumpCm.toFixed(1)}cm
                            </span>
                          )}
                        </div>
                      ) : (
                        <span className="fleet-muted">Chưa chạy (sẽ tự lưu khi xe dừng)</span>
                      )}
                    </td>

                    <td>
                      <div style={{ display: 'flex', gap: 6, alignItems: 'center' }}>
                        <input
                          type="number"
                          step="0.1"
                          placeholder="Δx (cm)"
                          aria-label={`Đo Δx ${st.code} (${currentRound.label})`}
                          value={cell.dxCm ?? ''}
                          onChange={(e) => handleAxisInputChange(st.code, 'dxCm', e.target.value)}
                          style={{
                            width: '50%',
                            padding: '7px 8px',
                            borderRadius: 8,
                            border: gtNum !== null ? '1.5px solid #16a34a' : '1px solid #cbd5e1',
                            fontWeight: 600,
                            fontSize: 13.5,
                          }}
                        />
                        <input
                          type="number"
                          step="0.1"
                          placeholder="Δy (cm)"
                          aria-label={`Đo Δy ${st.code} (${currentRound.label})`}
                          value={cell.dyCm ?? ''}
                          onChange={(e) => handleAxisInputChange(st.code, 'dyCm', e.target.value)}
                          style={{
                            width: '50%',
                            padding: '7px 8px',
                            borderRadius: 8,
                            border: gtNum !== null ? '1.5px solid #16a34a' : '1px solid #cbd5e1',
                            fontWeight: 600,
                            fontSize: 13.5,
                          }}
                        />
                      </div>
                      {gtNum !== null && (
                        <div className="mono" style={{ fontSize: 11.5, color: '#15803d', marginTop: 3 }}>
                          e_GT = <strong>{gtNum.toFixed(2)} cm</strong>
                        </div>
                      )}
                    </td>

                    <td className="mono" style={{ fontSize: 13 }}>
                      {diffCm !== null ? `${diffCm >= 0 ? '+' : ''}${diffCm.toFixed(2)} cm` : '—'}
                    </td>

                    <td>
                      {gtNum !== null && hasSlam ? (
                        <span style={{ display: 'inline-flex', alignItems: 'center', gap: 4, color: '#15803d', fontWeight: 600 }}>
                          <CheckCircle2 size={15} aria-hidden="true" />
                          Xong
                        </span>
                      ) : gtNum !== null ? (
                        <span style={{ color: '#b45309', fontSize: 12 }}>Thiếu SLAM</span>
                      ) : hasSlam ? (
                        <span style={{ color: '#2563eb', fontSize: 12, fontWeight: 600 }}>Chờ nhập thước</span>
                      ) : (
                        <span className="fleet-muted" style={{ fontSize: 12 }}>Chưa đo</span>
                      )}
                    </td>
                  </tr>
                );
              })}
            </tbody>
          </table>
        </div>

        {showCalibration && (
          <div style={{ marginTop: 14, padding: 12, borderRadius: 10, background: '#f8fafc', border: '1px solid #cbd5e1', display: 'flex', flexDirection: 'column', gap: 10 }}>
            <div style={{ display: 'flex', gap: 8, flexWrap: 'wrap', alignItems: 'center' }}>
              <strong style={{ fontSize: 13 }}>Chế độ tọa độ đích:</strong>
              <button
                type="button"
                className={!useCustomTargets ? 'primary-button' : 'secondary-button'}
                onClick={() => setUseCustomTargets(false)}
              >
                Mốc chuẩn đội xe (mặc định)
              </button>
              <button
                type="button"
                className={useCustomTargets ? 'primary-button' : 'secondary-button'}
                onClick={() => setUseCustomTargets(true)}
              >
                Mốc băng keo tự gán (khớp dấu +)
              </button>
            </div>
            <div className="fleet-muted" style={{ fontSize: 12.5 }}>
              Đặt tay robot đúng tâm dấu <code>+</code> băng keo của từng trạm (đứng cách LiDAR &gt; 1 m) rồi bấm nút gán tương ứng:
            </div>
            <div style={{ display: 'flex', gap: 8, flexWrap: 'wrap' }}>
              {orderedStations.map((st) => (
                <button
                  key={st.code}
                  type="button"
                  className="secondary-button"
                  onClick={() => handleCalibrateStationToLive(st)}
                  style={{ fontSize: 12.5 }}
                >
                  Gán {st.code} = Live SLAM ({st.x.toFixed(2)}, {st.y.toFixed(2)})
                </button>
              ))}
            </div>
          </div>
        )}
      </section>

      {/* 3. Auto-computed Thesis Summary + Export */}
      <section className="ops-card">
        <div className="ops-card-head">
          <h3>
            Tổng hợp tự động cho Khóa luận ({allRows.length} / 20 điểm)
          </h3>
          <div style={{ display: 'flex', gap: 8, flexWrap: 'wrap' }}>
            <button type="button" className="primary-button" disabled={allRows.length === 0} onClick={handleDownloadCsv}>
              <Download size={14} aria-hidden="true" />
              Tải CSV chuẩn ({allRows.length} điểm)
            </button>
            <button type="button" className="secondary-button" disabled={allRows.length === 0} onClick={handleCopyMarkdown}>
              {copiedMd ? <Check size={14} aria-hidden="true" /> : <Copy size={14} aria-hidden="true" />}
              {copiedMd ? 'Đã copy Markdown' : 'Copy bảng Markdown'}
            </button>
            <button
              type="button"
              className="secondary-button"
              disabled={allRows.length === 0}
              onClick={() => {
                setSlots({});
                setActiveLeg(null);
              }}
            >
              <Trash2 size={14} aria-hidden="true" />
              Xóa cả 4 vòng
            </button>
          </div>
        </div>

        <div style={{ overflowX: 'auto' }}>
          <table className="data-table" style={{ width: '100%', fontSize: 13 }}>
            <thead>
              <tr>
                <th>Nhóm tải</th>
                <th>Số điểm</th>
                <th>SLAM TB ± SD (cm)</th>
                <th>GT TB ± SD (cm)</th>
                <th>GT Median</th>
                <th>GT RMSE</th>
                <th>GT Max</th>
                <th>Lệch |SLAM−GT|</th>
                <th>Đạt ≤ 6 cm</th>
              </tr>
            </thead>
            <tbody>
              {[
                { label: 'Không tải (0 kg)', g: summary.noLoad },
                { label: 'Có tải (1,3 kg)', g: summary.loaded },
                { label: 'Tổng hợp', g: summary.all, bold: true },
              ].map(({ label, g, bold }) => (
                <tr key={label} style={{ fontWeight: bold ? 700 : 400 }}>
                  <td>{label}</td>
                  <td className="mono">{g.count}</td>
                  <td className="mono">{g.slam.mean !== null ? `${fmtNum(g.slam.mean)} ± ${fmtNum(g.slam.std)}` : '—'}</td>
                  <td className="mono">{g.gt.mean !== null ? `${fmtNum(g.gt.mean)} ± ${fmtNum(g.gt.std)}` : '—'}</td>
                  <td className="mono">{fmtNum(g.gt.median)}</td>
                  <td className="mono">{fmtNum(g.gt.rmse)}</td>
                  <td className="mono">{fmtNum(g.gt.max)}</td>
                  <td className="mono">{fmtNum(g.absDiffMean)}</td>
                  <td className="mono">{g.gt.within6cmPct !== null ? `${fmtNum(g.gt.within6cmPct, 1)}%` : '—'}</td>
                </tr>
              ))}
            </tbody>
          </table>
        </div>
      </section>
    </div>
  );
}
