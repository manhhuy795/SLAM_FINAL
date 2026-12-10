import { useMemo, useRef, useState } from 'react';

import { createMapStation, setRealInitialPose } from '../../services/api';
import {
  CARGO_CLASSES,
  STATION_ROLES,
  degToRad,
  describeMatch,
  dragYaw,
  radToDeg,
  validateStationDraft,
} from './realMapStations';

const MODES = [
  { id: 'view', label: 'Xem' },
  { id: 'station', label: 'Đặt trạm' },
  { id: 'pose', label: 'Định vị ban đầu (2D Pose)' },
];

const CARGO_LABELS = {
  cylinder: 'Hình trụ',
  rectangular_box: 'Hộp chữ nhật',
  triangular_prism: 'Lăng trụ tam giác',
};

// Click/drag on the live map. Default mode is "view" so a stray click never edits anything.
export function useRealMapInteraction() {
  const [mode, setModeState] = useState('view');
  const [draft, setDraft] = useState(null);
  const anchorRef = useRef(null);

  const setMode = (next) => {
    setModeState(next);
    setDraft(null);
    anchorRef.current = null;
  };

  const interaction = useMemo(() => {
    if (mode === 'view') return null;
    const kind = mode === 'pose' ? 'pose' : 'station';
    return {
      cursor: 'crosshair',
      onDown: (world, event) => {
        event.currentTarget.setPointerCapture?.(event.pointerId);
        anchorRef.current = world;
        setDraft((current) => ({ kind, x: world.x, y: world.y, yaw: current?.kind === kind ? current.yaw : 0 }));
      },
      onMove: (world) => {
        const yaw = dragYaw(anchorRef.current, world);
        if (yaw !== null) setDraft((current) => (current ? { ...current, yaw } : current));
      },
      onUp: () => { anchorRef.current = null; },
    };
  }, [mode]);

  return { mode, setMode, draft, setDraft, interaction };
}

export function RealMapModeToggle({ mode, onChange, disabled }) {
  return (
    <span className="map-toolbar-actions" role="group" aria-label="Chế độ tương tác bản đồ">
      {MODES.map((item) => (
        <button key={item.id} type="button" className="toggle-button" aria-pressed={mode === item.id}
          disabled={disabled && item.id !== 'view'} onClick={() => onChange(item.id)}>
          {item.label}
        </button>
      ))}
    </span>
  );
}

const fieldStyle = { display: 'flex', flexDirection: 'column', gap: 2, fontSize: 12 };
const inputStyle = { width: 96 };
const shown = (value, digits) => (Number.isFinite(value) ? Number(value.toFixed(digits)) : '');

export function RealMapDraftPanel({ mode, draft, setDraft, activeMapName, slamMode, onDone, lastCommand = null }) {
  const [form, setForm] = useState({ name: '', label: '', role: 'SHELF', cargo_class: '' });
  const [busy, setBusy] = useState(false);
  const [message, setMessage] = useState(null);

  if (mode === 'view') return null;
  // Result of the 2D pose just sent: the LiDAR-to-wall fit measured on the Pi.
  const poseResult = mode === 'pose' && lastCommand?.command === 'SET_INITIAL_POSE' ? lastCommand : null;
  const fit = describeMatch(poseResult?.details);
  const poseFeedback = poseResult && (
    <div style={{ marginTop: 4, fontWeight: 600, color: fit ? (fit.ok ? '#16a34a' : '#dc2626') : undefined }}>
      SET_INITIAL_POSE #{poseResult.id}: {poseResult.state}
      {fit ? ` · ${fit.text}` : poseResult.message ? ` · ${poseResult.message}` : ''}
    </div>
  );
  if (!draft) {
    return (
      <div className="map-interaction-hint" style={{ fontSize: 12, margin: '6px 0' }}>
        {mode === 'pose'
          ? 'Bấm vào vị trí thật của robot trên bản đồ, giữ chuột và kéo theo hướng mũi xe, rồi bấm Xác nhận.'
          : `Bấm lên bản đồ để đặt trạm mới cho map ${activeMapName || '—'} (kéo chuột để chọn hướng).`}
        {message && <div style={{ marginTop: 4 }}>{message}</div>}
        {poseFeedback}
      </div>
    );
  }

  const yawDeg = shown(radToDeg(draft.yaw), 1);
  const setNumber = (key) => (event) => {
    const value = event.target.value === '' ? NaN : Number(event.target.value);
    setDraft({ ...draft, [key]: key === 'yaw' ? degToRad(value) : value });
  };
  const cancel = () => { setDraft(null); setMessage(null); };

  async function submit() {
    setBusy(true);
    setMessage(null);
    try {
      if (draft.kind === 'pose') {
        const command = await setRealInitialPose({ x: draft.x, y: draft.y, yaw: draft.yaw || 0 });
        setMessage(`Đã gửi SET_INITIAL_POSE #${command.id}; chờ robot xác nhận khớp tia LiDAR.`);
      } else {
        const station = { ...form, name: form.name.trim().toUpperCase(), x: draft.x, y: draft.y,
          yaw: draft.yaw || 0, cargo_class: form.cargo_class || null };
        const errors = validateStationDraft(station);
        if (errors.length) throw new Error(errors.join(' '));
        const saved = await createMapStation(activeMapName, station);
        setMessage(`Đã lưu trạm ${saved.name} vào map ${activeMapName}.`);
        setForm({ name: '', label: '', role: form.role, cargo_class: '' });
      }
      setDraft(null);
      onDone?.();
    } catch (err) {
      setMessage(err.message);
    } finally {
      setBusy(false);
    }
  }

  const poseBlocked = draft.kind === 'pose' && slamMode !== 'localization';
  return (
    <div className="real-map-draft" style={{ display: 'flex', flexWrap: 'wrap', gap: 8, alignItems: 'flex-end',
      padding: 8, margin: '6px 0', border: '1px solid var(--border)', borderRadius: 6 }}>
      <strong style={{ fontSize: 12, width: '100%' }}>
        {draft.kind === 'pose' ? 'Định vị ban đầu (2D Pose)' : `Trạm mới · map ${activeMapName}`}
      </strong>
      <label style={fieldStyle}>x (m)<input style={inputStyle} type="number" step="0.01" value={shown(draft.x, 3)} onChange={setNumber('x')} /></label>
      <label style={fieldStyle}>y (m)<input style={inputStyle} type="number" step="0.01" value={shown(draft.y, 3)} onChange={setNumber('y')} /></label>
      <label style={fieldStyle}>yaw (độ)<input style={inputStyle} type="number" step="1" value={yawDeg} onChange={setNumber('yaw')} /></label>
      {draft.kind === 'station' && (
        <>
          <label style={fieldStyle}>Tên<input style={inputStyle} placeholder="PHONG_1" maxLength={32} value={form.name} onChange={(e) => setForm({ ...form, name: e.target.value })} /></label>
          <label style={fieldStyle}>Nhãn<input style={{ width: 130 }} placeholder="Phòng 1" maxLength={80} value={form.label} onChange={(e) => setForm({ ...form, label: e.target.value })} /></label>
          <label style={fieldStyle}>Vai trò
            <select value={form.role} onChange={(e) => setForm({ ...form, role: e.target.value })}>
              {STATION_ROLES.map((role) => <option key={role} value={role}>{role}</option>)}
            </select>
          </label>
          <label style={fieldStyle}>Loại hàng CV
            <select value={form.cargo_class} onChange={(e) => setForm({ ...form, cargo_class: e.target.value })}>
              <option value="">— không —</option>
              {CARGO_CLASSES.map((cargo) => <option key={cargo} value={cargo}>{CARGO_LABELS[cargo]}</option>)}
            </select>
          </label>
        </>
      )}
      <button type="button" className="primary-button" disabled={busy || poseBlocked || (draft.kind === 'station' && !activeMapName)} onClick={submit}>
        {draft.kind === 'pose' ? 'Xác nhận' : 'Lưu trạm'}
      </button>
      <button type="button" className="secondary-button" disabled={busy} onClick={cancel}>Hủy</button>
      {poseBlocked && <span style={{ fontSize: 12 }}>2D Pose chỉ dùng khi SLAM_MODE=localization.</span>}
      {message && <span style={{ fontSize: 12, width: '100%' }}>{message}</span>}
    </div>
  );
}
