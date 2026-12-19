import { useCallback, useEffect, useRef, useState } from 'react';
import {
  AlertTriangle,
  CheckCircle2,
  Clock,
  Lock,
  ScanSearch,
  XCircle,
} from 'lucide-react';

import {
  cancelOpsTrip,
  overrideOpsTripStep,
  verifyOpsTripStep,
} from '../../../services/api';

const PHASE_COPY = {
  DRIVING_TO_STOP: 'Đang di chuyển tới kệ',
  WAITING_PICK_VERIFY: 'Khóa chờ đặt đúng hàng lên khay',
  WAITING_UNLOAD_VERIFY: 'Khóa chờ dỡ đúng hàng xuống kệ',
  RETURNING_HOME: 'Đang quay về trạm HOME',
  WAITING_HOME_UNLOAD: 'Đã về HOME — khóa chờ dỡ hết hàng khỏi khay',
};

function getCheckTone(status) {
  if (status === 'present') return 'ok';
  if (status === 'error' || status === 'missing') return 'bad';
  return 'warn';
}

/**
 * Calm neutral lock/status banner for an active 2-way warehouse ops trip (PUTAWAY or PICKING).
 * Styled with a crisp white card, subtle 1px neutral border, and a 3px left accent stripe
 * (never a loud colored full-box border).
 */
export default function OpsTripVerifyBanner({
  trip,
  captureBrowserFrame = null,
  onTripUpdated = null,
  onSnapshot = null,
}) {
  const [autoPoll, setAutoPoll] = useState(true);
  const [busy, setBusy] = useState(false);
  const [feedback, setFeedback] = useState(null);
  const busyRef = useRef(false);

  const waiting = Boolean(trip?.waiting_verify);
  const tripId = trip?.trip_id || '';

  const runVerify = useCallback(async () => {
    if (!tripId || !waiting || busyRef.current) return;
    busyRef.current = true;
    setBusy(true);
    try {
      let formData = null;
      if (typeof captureBrowserFrame === 'function') {
        const blob = await captureBrowserFrame();
        if (blob) {
          formData = new FormData();
          formData.append('file', blob, 'tray_verify.jpg');
        }
      }
      const res = await verifyOpsTripStep(tripId, formData);
      if (res?.snapshot_data_url && typeof onSnapshot === 'function') {
        onSnapshot(res.snapshot_data_url, res.recognition);
      }
      setFeedback({
        tone: res?.verified ? 'ok' : (res?.evaluation?.reason_code === 'OOD_DETECTED' || res?.evaluation?.reason_code === 'WRONG_ITEM' || res?.evaluation?.reason_code === 'WRONG_ITEM_REMOVED' ? 'bad' : 'warn'),
        text: res?.message || 'Đã kiểm tra khung hình.',
      });
      if (typeof onTripUpdated === 'function') onTripUpdated(res?.trip);
    } catch (err) {
      setFeedback({
        tone: 'bad',
        text: err?.message || 'Không quét được camera để xác nhận.',
      });
    } finally {
      busyRef.current = false;
      setBusy(false);
    }
  }, [tripId, waiting, captureBrowserFrame, onSnapshot, onTripUpdated]);

  // Hands-free auto-scan every 2.5s while locked waiting for AI verification
  useEffect(() => {
    if (!waiting || !autoPoll || !tripId) return undefined;
    const timer = window.setInterval(() => {
      runVerify();
    }, 2500);
    return () => window.clearInterval(timer);
  }, [waiting, autoPoll, tripId, runVerify]);

  useEffect(() => {
    setFeedback(null);
  }, [tripId, trip?.phase, trip?.current_stop_index]);

  if (!trip) return null;

  const isErrorTone = feedback?.tone === 'bad'
    || trip.last_verify?.reason_code === 'OOD_DETECTED'
    || trip.last_verify?.reason_code === 'WRONG_ITEM'
    || trip.last_verify?.reason_code === 'WRONG_ITEM_REMOVED'
    || trip.last_verify?.reason_code === 'MISSING_COLLECTED_ITEM';

  const accentClass = !waiting
    ? 'ops-lock-card--neutral'
    : (isErrorTone ? 'ops-lock-card--bad' : 'ops-lock-card--brand');

  const checklist = trip.last_verify?.checklist || [];
  const modeLabel = trip.mode === 'PICKING' ? 'Đơn lấy hàng' : 'Chuyến nhập kệ';
  const stopCaption = trip.phase === 'WAITING_HOME_UNLOAD'
    ? 'Trạm HOME'
    : `Chặng ${Math.min((trip.current_stop_index || 0) + 1, trip.total_stops || 1)}/${trip.total_stops || 1} — ${trip.target_station}`;

  async function handleOverride() {
    if (!tripId || busy) return;
    setBusy(true);
    try {
      const res = await overrideOpsTripStep(tripId, { reason: 'operator_manual_confirm' });
      setFeedback({ tone: 'ok', text: res?.message || 'Đã xác nhận thủ công.' });
      if (typeof onTripUpdated === 'function') onTripUpdated(res?.trip);
    } catch (err) {
      setFeedback({ tone: 'bad', text: err?.message || 'Không xác nhận thủ công được.' });
    } finally {
      setBusy(false);
    }
  }

  async function handleCancel() {
    if (!tripId || busy) return;
    setBusy(true);
    try {
      const res = await cancelOpsTrip(tripId, { reason: 'operator_cancel' });
      setFeedback({ tone: 'warn', text: res?.message || 'Đã hủy chuyến.' });
      if (typeof onTripUpdated === 'function') onTripUpdated(null);
    } catch (err) {
      setFeedback({ tone: 'bad', text: err?.message || 'Không hủy chuyến được.' });
    } finally {
      setBusy(false);
    }
  }

  return (
    <section className={`ops-lock-card ${accentClass}`} aria-live="polite">
      <div className="ops-lock-head">
        <div className="ops-lock-title-wrap">
          {waiting ? <Lock size={16} aria-hidden="true" /> : <Clock size={16} aria-hidden="true" />}
          <strong>
            {stopCaption} ({modeLabel} {trip.trip_id}) — {PHASE_COPY[trip.phase] || trip.phase}
          </strong>
        </div>
        <span className="ops-streak-pill">
          {waiting
            ? `Khung khớp: ${trip.verify_streak || 0}/${trip.required_verify_frames || 2}`
            : `Đích: ${trip.target_station}`}
        </span>
      </div>

      {/* Route progress pills */}
      <div className="ops-route-strip" aria-label="Lộ trình chuyến">
        {(trip.route_stations || []).map((st, idx) => {
          const isTarget = st === trip.target_station && (
            (trip.phase === 'RETURNING_HOME' || trip.phase === 'WAITING_HOME_UNLOAD')
              ? idx === trip.route_stations.length - 1
              : idx === (trip.current_stop_index || 0) + 1
          );
          const stopObj = idx > 0 && idx <= (trip.stops?.length || 0) ? trip.stops[idx - 1] : null;
          const isDone = idx === 0 || stopObj?.status === 'DONE';
          return (
            <span key={`${st}-${idx}`} className="ops-route-node-wrap">
              {idx > 0 && <span className="ops-route-arrow" aria-hidden="true">→</span>}
              <span className={`ops-route-node${isTarget ? ' ops-route-node--active' : (isDone ? ' ops-route-node--done' : '')}`}>
                {st}
              </span>
            </span>
          );
        })}
      </div>

      {/* Calm neutral checklist pills with crisp colored dots */}
      {waiting && checklist.length > 0 && (
        <div className="ops-checklist">
          {checklist.map((item, idx) => {
            const tone = getCheckTone(item.status);
            return (
              <span key={`${item.class_name}-${idx}`} className="ops-check-pill">
                <span className={`ops-dot ops-dot--${tone}`} aria-hidden="true" />
                <strong>{item.label}</strong>
                <span className="ops-check-detail">{item.detail}</span>
              </span>
            );
          })}
        </div>
      )}

      {feedback && (
        <div className={`ops-inline-msg ops-inline-msg--${feedback.tone}`}>
          {feedback.tone === 'ok'
            ? <CheckCircle2 size={14} aria-hidden="true" />
            : (feedback.tone === 'bad' ? <AlertTriangle size={14} aria-hidden="true" /> : <Clock size={14} aria-hidden="true" />)}
          <span>{feedback.text}</span>
        </div>
      )}

      <div className="ops-lock-actions">
        {waiting && (
          <>
            <button
              type="button"
              className="primary-button"
              disabled={busy}
              onClick={runVerify}
            >
              <ScanSearch size={15} aria-hidden="true" />
              {busy
                ? 'Đang quét AI…'
                : (trip.phase === 'WAITING_HOME_UNLOAD'
                  ? 'Quét AI xác nhận khay trống'
                  : (trip.mode === 'PICKING' ? 'Quét AI xác nhận đã lấy hàng' : 'Quét AI xác nhận đã dỡ hàng'))}
            </button>
            <label className="ops-autopoll-toggle">
              <input
                type="checkbox"
                checked={autoPoll}
                onChange={(e) => setAutoPoll(e.target.checked)}
              />
              <span>Tự động quét mỗi 2.5s</span>
            </label>
          </>
        )}
        <div className="ops-lock-actions-right">
          {waiting && (
            <button
              type="button"
              className="secondary-button"
              disabled={busy}
              onClick={handleOverride}
            >
              Xác nhận thủ công
            </button>
          )}
          <button
            type="button"
            className="danger-outline-button"
            disabled={busy}
            onClick={handleCancel}
          >
            <XCircle size={14} aria-hidden="true" />
            Hủy chuyến
          </button>
        </div>
      </div>
    </section>
  );
}
