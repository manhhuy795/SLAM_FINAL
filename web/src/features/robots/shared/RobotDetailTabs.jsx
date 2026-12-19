import {
  Battery,
  MapPin,
  Navigation,
  Radio,
} from 'lucide-react';

import AgvCameraAiPanel from '../agv/AgvCameraAiPanel';
import AmrCameraPanel from '../amr/AmrCameraPanel';
import { InfoCard, InfoRow } from './RobotSharedPrimitives';
import {
  formatEstopFault,
  formatLidarSummary,
  formatLiveBattery,
  getAlertState,
  getCurrentTarget,
  getLiveAmrLocation,
  getLiveAmrStateLabel,
  getLiveLocalizationLabel,
  getTaskStatusLabel,
} from './robotFormatters';


export function RobotNavigation({ robot, task, live, onOpenNavigation = null }) {
  const target = getCurrentTarget(task);
  const diag = live?.telemetry?.diagnostics_state === 'ONLINE' ? live.telemetry.diagnostics : null;
  const rosState = live?.rosState;
  const navStatus = live?.navStatus;
  const navOnline = Boolean(navStatus?.nav2_online || rosState?.nav2_online);
  const batteryText = formatLiveBattery(diag, robot.status?.battery_percent);
  const stateText = getLiveAmrStateLabel(live, robot);
  const locationText = getLiveAmrLocation(live, robot);
  const liveGoalText = navStatus?.goal
    ? `(${navStatus.goal.x.toFixed(2)}, ${navStatus.goal.y.toFixed(2)} m)`
    : target;

  return (
    <div className="robot-detail-content">
      {robot.robot_type === 'AMR' && (
        <div className="robot-overview-grid">
          <InfoCard icon={Battery} label="Pin" value={batteryText} />
          <InfoCard icon={Navigation} label="Trạng thái" value={stateText} />
          <InfoCard icon={MapPin} label="Vị trí (map)" value={locationText} />
          <InfoCard
            icon={Radio}
            label="Nav2"
            value={navOnline ? (navStatus?.state ?? 'ONLINE') : 'OFFLINE'}
            tone={navOnline ? 'orange' : undefined}
          />
        </div>
      )}

      <section className="robot-info-section">
        <h3>Chi tiết điều hướng</h3>

        <div className="robot-info-table">
          <InfoRow label="E-STOP / Lỗi phần cứng" value={formatEstopFault(diag)} />
          <InfoRow
            label="Định vị (SLAM / TF)"
            value={getLiveLocalizationLabel(rosState, robot.status?.localization_quality)}
          />
          <InfoRow label="LiDAR / Vật cản gần nhất" value={formatLidarSummary(rosState)} />
          <InfoRow label="Mục tiêu hiện tại" value={liveGoalText} />
          <InfoRow
            label="Khoảng cách còn lại"
            value={Number.isFinite(navStatus?.distance_remaining)
              ? `${navStatus.distance_remaining.toFixed(2)} m`
              : '—'}
          />
          <InfoRow
            label="Trạng thái nhiệm vụ"
            value={
              task
                ? getTaskStatusLabel(task.status)
                : (navStatus?.state && navStatus.state !== 'IDLE'
                  ? `Nav2: ${navStatus.state}`
                  : 'Không có nhiệm vụ')
            }
          />
        </div>
      </section>

      {robot.robot_type === 'AMR' && onOpenNavigation && (
        <div className="robot-nav-handoff">
          <p>Gửi robot tới trạm, chạy bài kiểm thử Nav2 và xem báo cáo sai số ở trang riêng.</p>
          <button type="button" className="primary-button" onClick={onOpenNavigation}>
            Mở Điều hướng & kiểm thử
          </button>
        </div>
      )}
    </div>
  );
}


export function RobotCamera({ robot, live = null }) {
  return (
    <div className="robot-detail-content">
      <section className="robot-info-section">
        <h3>
          Camera hàng hóa {robot.robot_type === 'AMR'
            ? '— tầng 3 (Pi 5 · CV Ver3)'
            : '— PhoneCameraAGV (LINE-01 · CV Ver3)'}
        </h3>

        {robot.robot_type === 'LINE' ? (
          <AgvCameraAiPanel />
        ) : (
          <AmrCameraPanel robot={robot} live={live} />
        )}
      </section>
    </div>
  );
}


export function RobotDiagnostics({ robot, alerts, backendOnline, live }) {
  const diag = live?.telemetry?.diagnostics_state === 'ONLINE' ? live.telemetry.diagnostics : null;
  const rosState = live?.rosState;

  return (
    <div className="robot-detail-content">
      <section className="robot-info-section">
        <h3>Chẩn đoán hệ thống</h3>

        <div className="robot-info-table">
          <InfoRow label="Kết nối robot" value={live?.online ? 'Trực tuyến' : 'Ngoại tuyến'} />
          <InfoRow
            label="ESP32 / Encoder"
            value={diag?.serial_connected
              ? `CONNECTED (Encoder ${diag.encoder_online ? 'ONLINE' : 'OFFLINE'})`
              : 'OFFLINE'}
          />
          <InfoRow
            label="LiDAR / SLAM / Nav2"
            value={`LiDAR ${rosState?.lidar_online ? 'ONLINE' : 'OFFLINE'} · SLAM ${rosState?.slam_online ? 'ONLINE' : 'OFFLINE'} · Nav2 ${rosState?.nav2_online ? 'ONLINE' : 'OFFLINE'}`}
          />
          <InfoRow label="E-STOP / Lỗi phần cứng" value={formatEstopFault(diag)} />
          <InfoRow label="Backend API" value={backendOnline ? 'Đã kết nối' : 'Mất kết nối'} />
          <InfoRow label="WebSocket realtime" value={backendOnline ? 'Đang hoạt động' : 'Mất kết nối'} />
          <InfoRow label="Lỗi điều hướng" value={getAlertState(alerts, 'NAVIGATION')} />
          <InfoRow label="Lỗi động cơ" value={getAlertState(alerts, 'MOTOR')} />
          <InfoRow label="Lỗi giao tiếp" value={getAlertState(alerts, 'COMMUNICATION')} />
          <InfoRow label="Tổng cảnh báo chưa xử lý" value={String(alerts.length)} />
        </div>
      </section>
    </div>
  );
}
