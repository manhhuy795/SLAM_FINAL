import { useCallback, useEffect, useState } from 'react';
import {
  AlertTriangle,
  Camera,
  CheckCircle2,
  ScanSearch,
  Send,
  Smartphone,
} from 'lucide-react';

import {
  API_BASE,
  captureAndPredictPhoneCamera,
  getPhoneCameraStatus,
} from '../../../services/api';
import OpsTripVerifyBanner from '../shared/OpsTripVerifyBanner';
import PhoneCameraAgvSetupBar from './PhoneCameraAgvSetupBar';

const CLASS_META = {
  cylinder: { label: 'Hình trụ', rack: 'DE_DO_1' },
  rectangular_box: { label: 'Hộp chữ nhật', rack: 'DE_DO_2' },
  triangular_prism: { label: 'Lăng trụ tam giác', rack: 'DE_DO_3' },
};

function labelForClass(cls) {
  const m = CLASS_META[cls];
  return m ? `${m.label} (${m.rack})` : `Vật thể lạ (${cls || 'OOD'})`;
}

/**
 * Unified AI Camera Panel for LINE-01 (AGV_Ver2), powered directly by the
 * custom Android PhoneCameraAGV app (HTTPS :8443 / WS /ws/camera).
 */
export default function AgvCameraAiPanel({ activeTrip = null, onTripUpdated = null }) {
  const [phoneStatus, setPhoneStatus] = useState(null);
  const [liveTick, setLiveTick] = useState(0);

  const [busy, setBusy] = useState(false);
  const [recognition, setRecognition] = useState(null);
  const [snapshotUrl, setSnapshotUrl] = useState('');
  const [statusMsg, setStatusMsg] = useState(null);

  const refreshPhoneStatus = useCallback(() => {
    getPhoneCameraStatus()
      .then((st) => setPhoneStatus(st))
      .catch(() => {});
  }, []);

  useEffect(() => {
    let active = true;
    refreshPhoneStatus();
    const timer = window.setInterval(() => {
      if (active) refreshPhoneStatus();
    }, 2000);
    return () => { active = false; window.clearInterval(timer); };
  }, [refreshPhoneStatus]);

  // Refresh live frame image smoothly ONLY when PhoneCameraAGV is actively pushing frames
  useEffect(() => {
    if (!phoneStatus?.has_frame) return undefined;
    const timer = window.setInterval(() => {
      setLiveTick((t) => t + 1);
    }, 600);
    return () => window.clearInterval(timer);
  }, [phoneStatus?.has_frame]);

  async function handleScan(autoDispatch = false) {
    setBusy(true);
    setStatusMsg(null);
    try {
      const res = await captureAndPredictPhoneCamera({ auto_dispatch: autoDispatch });
      setRecognition(res.recognition || null);
      if (res.snapshot_data_url) setSnapshotUrl(res.snapshot_data_url);
      if (autoDispatch) {
        if (res.dispatched && res.trip) {
          setStatusMsg({
            tone: 'ok',
            text: `Đã nhận diện và xuất phát LINE-01 (${res.trip.trip_id}) tới ${res.trip.target_station}.`,
          });
          if (typeof onTripUpdated === 'function') onTripUpdated(res.trip);
        } else {
          setStatusMsg({
            tone: 'warn',
            text: res.dispatch_error || 'Chưa đủ điều kiện xuất phát tự động.',
          });
        }
      } else {
        setStatusMsg({
          tone: res.ood_count > 0 ? 'bad' : 'ok',
          text: res.ood_count > 0
            ? `Phát hiện ${res.ood_count} vật thể lạ (OOD) trên khay!`
            : (res.known_classes?.length
              ? `Nhận diện: ${res.known_classes.map(labelForClass).join(', ')}`
              : 'Chưa phát hiện kiện hàng nào trên khay.'),
        });
      }
    } catch (err) {
      setStatusMsg({ tone: 'bad', text: err?.message || 'Lỗi khi chụp & nhận diện.' });
    } finally {
      setBusy(false);
    }
  }

  const detected = recognition?.detected_objects || [];
  const phoneReady = Boolean(phoneStatus?.online || phoneStatus?.has_frame);

  return (
    <div className="agv-cam-stack">
      {activeTrip && (
        <OpsTripVerifyBanner
          trip={activeTrip}
          onTripUpdated={onTripUpdated}
          onSnapshot={(snap, rec) => {
            if (snap) setSnapshotUrl(snap);
            if (rec) setRecognition(rec);
          }}
        />
      )}

      <div className="ops-card">
        <PhoneCameraAgvSetupBar status={phoneStatus} onRefresh={refreshPhoneStatus} />
      </div>

      {/* Main 2-column camera + AI result layout */}
      <div className="agv-cam-grid">
        <section className="ops-card agv-cam-feed-card">
          <div className="ops-card-head">
            <h4>
              <Camera size={15} aria-hidden="true" />
              Camera trực tiếp từ PhoneCameraAGV (TLS + WS)
            </h4>
            <span className="ops-meta-tag">CV Ver3 · 3 lớp + OOD</span>
          </div>

          <div className="agv-cam-viewport">
            {phoneStatus?.has_frame ? (
              <img
                src={`${API_BASE}/phone-camera/live.jpg?t=${liveTick}`}
                alt="Khung hình trực tiếp từ PhoneCameraAGV"
                className="agv-cam-video"
              />
            ) : (
              <div className="agv-cam-placeholder">
                <Smartphone size={28} aria-hidden="true" />
                <strong>
                  {phoneStatus?.online
                    ? 'PhoneCameraAGV đã kết nối — bấm "Phát Live" trên điện thoại'
                    : 'Kết nối app PhoneCameraAGV trên điện thoại vào WRMS'}
                </strong>
                <ol>
                  <li>Mở app <strong>PhoneCameraAGV</strong> trên điện thoại gắn trên xe <strong>LINE-01</strong>.</li>
                  <li>
                    Nhập địa chỉ server:{' '}
                    <code>{phoneStatus?.server_https_url || 'https://192.168.1.112:8443'}</code>
                  </li>
                  <li>
                    Nhấn giữ <strong>✓ Lưu IP</strong> trên điện thoại để nhập mã ghép nối 1 lần (tạo ở khung trên), rồi bấm <strong>Phát Live</strong>.
                  </li>
                </ol>
              </div>
            )}
          </div>

          <div className="agv-cam-actions">
            <button
              type="button"
              className="secondary-button"
              disabled={busy || !phoneReady}
              onClick={() => handleScan(false)}
            >
              <ScanSearch size={15} aria-hidden="true" />
              {busy ? 'Đang nhận diện…' : 'Chụp & Nhận diện thử'}
            </button>
            <button
              type="button"
              className="primary-button"
              disabled={busy || !phoneReady || Boolean(activeTrip)}
              title={activeTrip ? 'LINE-01 đang có chuyến chạy' : 'Phân loại hàng trên khay tại HOME và tự chạy nhập kệ'}
              onClick={() => handleScan(true)}
            >
              <Send size={15} aria-hidden="true" />
              Nhận diện & Nhập kệ (LINE-01)
            </button>
          </div>
        </section>

        <section className="ops-card agv-cam-result-card">
          <div className="ops-card-head">
            <h4>Kết quả nhận diện CV Ver3</h4>
            {recognition?.inference_time_ms != null && (
              <span className="ops-meta-tag">{recognition.inference_time_ms} ms</span>
            )}
          </div>

          {statusMsg && (
            <div className={`ops-inline-msg ops-inline-msg--${statusMsg.tone}`}>
              {statusMsg.tone === 'ok' ? <CheckCircle2 size={14} aria-hidden="true" /> : <AlertTriangle size={14} aria-hidden="true" />}
              <span>{statusMsg.text}</span>
            </div>
          )}

          {snapshotUrl && (
            <div className="agv-cam-snap-wrap">
              <img src={snapshotUrl} alt="Ảnh chụp gần nhất từ camera LINE-01" className="agv-cam-snap" />
            </div>
          )}

          {detected.length === 0 ? (
            <p className="fleet-muted">
              {recognition
                ? 'Không phát hiện vật thể nào trên khay hàng.'
                : 'Bấm "Chụp & Nhận diện thử" hoặc "Nhận diện & Nhập kệ" để kiểm tra hàng trên khay LINE-01.'}
            </p>
          ) : (
            <ul className="agv-det-list">
              {detected.map((obj) => {
                const isKnown = Boolean(CLASS_META[obj.class_name]);
                return (
                  <li key={obj.id} className="agv-det-row">
                    <span className={`ops-dot ops-dot--${isKnown ? 'ok' : 'bad'}`} aria-hidden="true" />
                    <strong>{labelForClass(obj.class_name)}</strong>
                    <span className="agv-det-conf">{Number(obj.confidence_percent || 0).toFixed(1)}%</span>
                  </li>
                );
              })}
            </ul>
          )}
        </section>
      </div>
    </div>
  );
}
