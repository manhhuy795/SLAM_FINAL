import { useEffect, useState } from 'react';
import { getAmrHardwareTelemetry } from '../../../services/api';
import { subscribeRealtime } from '../../../services/realtime';

function measured(value, unit, digits = 2) {
  return Number.isFinite(value) ? `${value.toFixed(digits)} ${unit}` : 'N/A';
}

export default function AmrTelemetryPanel({ robotId }) {
  const source = 'HARDWARE';
  const [telemetry, setTelemetry] = useState(null);
  const [error, setError] = useState('');

  useEffect(() => {
    let active = true;
    setTelemetry(null);
    const load = () => getAmrHardwareTelemetry(robotId, source).then((data) => {
      if (active) { setTelemetry(data); setError(''); }
    }).catch((cause) => {
      if (active) {
        setTelemetry((current) => current && { ...current, state: 'OFFLINE',
          diagnostics_state: 'OFFLINE', odometry_state: 'OFFLINE' });
        setError(cause.message);
      }
    });
    load();
    const timer = window.setInterval(load, 1000);
    const unsubscribe = subscribeRealtime((message) => {
      if (active && message.type === 'AMR_HARDWARE_TELEMETRY_UPDATED'
          && message.data?.robot_id === robotId && message.data?.source === source)
        setTelemetry(message.data);
    });
    return () => { active = false; window.clearInterval(timer); unsubscribe(); };
  }, [robotId]);

  const diagnostics = telemetry?.diagnostics_state === 'ONLINE' ? telemetry.diagnostics : null;
  const odometry = telemetry?.odometry_state === 'ONLINE' ? telemetry.odometry : null;
  const rows = [
    ['Luồng Telemetry', telemetry?.state ?? 'OFFLINE'],
    ['Kết nối ESP32-S3', diagnostics?.serial_connected == null ? 'Chưa có'
      : diagnostics.serial_connected ? 'ĐÃ KẾT NỐI' : 'MẤT KẾT NỐI'],
    ['Trạng thái Encoder', diagnostics?.encoder_online == null
      ? telemetry?.diagnostics_state ?? 'OFFLINE'
      : diagnostics.encoder_online ? 'ONLINE' : 'OFFLINE'],
    ['Encoder bánh trái', Number.isInteger(diagnostics?.left_encoder_count)
      ? `${diagnostics.left_encoder_count} xung` : 'Chưa có'],
    ['Encoder bánh phải', Number.isInteger(diagnostics?.right_encoder_count)
      ? `${diagnostics.right_encoder_count} xung` : 'Chưa có'],
    ['Odometry cục bộ (X / Y)', odometry
      ? `${measured(odometry.x, 'm')} / ${measured(odometry.y, 'm')}` : 'Chưa có'],
    ['Góc hướng Odometry (Yaw)', measured(odometry?.yaw, 'rad')],
    ['Vận tốc thẳng', measured(odometry?.linear_mps, 'm/s')],
    ['Vận tốc góc', measured(odometry?.angular_radps, 'rad/s')],
    ['Khóa E-STOP', diagnostics?.emergency_stop == null ? 'KHÔNG RÕ'
      : diagnostics.emergency_stop ? 'ĐANG KHÓA (ACTIVE)' : 'ĐÃ MỞ (INACTIVE)'],
    ['Pin động cơ (3S)', Number.isFinite(diagnostics?.battery_voltage)
      ? `${diagnostics.battery_voltage.toFixed(2)} V`
        + (Number.isFinite(diagnostics?.battery_percent) ? ` (${Math.round(diagnostics.battery_percent)}%)` : '')
      : 'Chưa có'],
    ['Lỗi phần cứng', diagnostics?.fault_reason || diagnostics?.serial_error || 'Không có'],
    ['Cập nhật gần nhất', telemetry?.last_update
      ? new Date(telemetry.last_update * 1000).toLocaleString('vi-VN') : 'Chưa có'],
  ];

  return <div className="robot-detail-content" aria-label="AMR telemetry">
    <section className="robot-info-section">
      <h3>CẢM BIẾN &amp; TELEMETRY PHẦN CỨNG (AMR-01)</h3>
      <p>Odometry là tọa độ cục bộ theo hệ odom (encoder); vị trí chính xác trên sa bàn xem tại mục Điều hướng (hệ map).</p>
      {error && <p role="alert">{error}</p>}
      <div className="robot-info-table">{rows.map(([label, value]) =>
        <div className="robot-info-row" key={label}><span>{label}</span><strong>{value}</strong></div>)}</div>
    </section>
  </div>;
}
