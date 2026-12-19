import { useState } from 'react';
import { Copy, KeyRound, Trash2 } from 'lucide-react';

import {
  createPhonePairingCode,
  revokePhoneCameraDevice,
} from '../../../services/api';

/**
 * Isolated setup & pairing bar for the custom Android PhoneCameraAGV APK.
 * Displays the HTTPS server URL (e.g. https://192.168.1.111:8443), online status,
 * 1-time pairing code generator, and paired device list.
 */
export default function PhoneCameraAgvSetupBar({ status, onRefresh = null }) {
  const [pairing, setPairing] = useState(null);
  const [busy, setBusy] = useState(false);
  const [copied, setCopied] = useState('');
  const [errMsg, setErrMsg] = useState('');

  async function handleGenerateCode() {
    setBusy(true);
    setErrMsg('');
    try {
      const res = await createPhonePairingCode(300);
      setPairing(res);
    } catch (err) {
      setErrMsg(err?.message || 'Không tạo được mã ghép nối.');
    } finally {
      setBusy(false);
    }
  }

  async function handleRevoke(deviceId) {
    setBusy(true);
    try {
      await revokePhoneCameraDevice(deviceId);
      onRefresh?.();
    } catch (err) {
      setErrMsg(err?.message || 'Không thu hồi được thiết bị.');
    } finally {
      setBusy(false);
    }
  }

  function handleCopy(text, key) {
    if (!text || !navigator.clipboard) return;
    navigator.clipboard.writeText(text).then(() => {
      setCopied(key);
      window.setTimeout(() => setCopied(''), 1500);
    }).catch(() => {});
  }

  const serverUrl = status?.server_https_url || pairing?.server_url || '';
  const pairedDevices = status?.paired_devices || [];

  return (
    <div className="phone-cam-setup">
      <div className="phone-cam-setup-row">
        <div className="phone-cam-meta">
          <span className={`ops-dot ops-dot--${status?.online ? 'ok' : 'neutral'}`} aria-hidden="true" />
          <strong>
            {status?.online
              ? `PhoneCameraAGV trực tuyến${status?.device_name ? ` (${status.device_name})` : ''}`
              : 'Chờ app PhoneCameraAGV kết nối'}
          </strong>
          {status?.ws_connected && <span className="ops-meta-tag">WS Realtime</span>}
          {status?.has_frame && status?.frame_age_sec != null && (
            <span className="ops-meta-tag">Ảnh cách {status.frame_age_sec}s</span>
          )}
        </div>

        <div className="phone-cam-actions">
          {serverUrl && (
            <button
              type="button"
              className="secondary-button"
              onClick={() => handleCopy(serverUrl, 'url')}
              title="Sao chép địa chỉ HTTPS để dán vào app điện thoại"
            >
              <Copy size={13} aria-hidden="true" />
              {copied === 'url' ? 'Đã chép URL' : serverUrl}
            </button>
          )}
          <button
            type="button"
            className="primary-button"
            disabled={busy}
            onClick={handleGenerateCode}
          >
            <KeyRound size={14} aria-hidden="true" />
            {busy ? 'Đang tạo…' : 'Tạo mã ghép nối 1 lần'}
          </button>
        </div>
      </div>

      {pairing?.pairing_code && (
        <div className="phone-cam-pair-box">
          <div>
            <span className="ops-field-label">Mã ghép nối 1 lần (hết hạn sau {Math.round((pairing.expires_in || 300) / 60)} phút):</span>
            <strong className="phone-cam-code">{pairing.pairing_code}</strong>
          </div>
          <button
            type="button"
            className="secondary-button"
            onClick={() => handleCopy(pairing.pairing_code, 'code')}
          >
            <Copy size={13} aria-hidden="true" />
            {copied === 'code' ? 'Đã chép mã' : 'Chép mã'}
          </button>
        </div>
      )}

      {pairedDevices.length > 0 && (
        <div className="phone-cam-devices">
          <span className="ops-field-label">Thiết bị đã ghép nối:</span>
          {pairedDevices.map((dev) => (
            <span key={dev.device_id} className="ops-check-pill">
              <span className="ops-dot ops-dot--ok" aria-hidden="true" />
              <strong>{dev.device_name}</strong>
              <span className="ops-check-detail">({dev.device_id})</span>
              <button
                type="button"
                className="phone-cam-revoke-btn"
                title="Thu hồi quyền thiết bị"
                disabled={busy}
                onClick={() => handleRevoke(dev.device_id)}
              >
                <Trash2 size={12} aria-hidden="true" />
              </button>
            </span>
          ))}
        </div>
      )}

      {errMsg && (
        <div className="ops-inline-msg ops-inline-msg--bad">
          <span>{errMsg}</span>
        </div>
      )}
    </div>
  );
}
