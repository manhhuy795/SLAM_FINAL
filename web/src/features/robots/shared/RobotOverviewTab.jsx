import {
  Battery,
  Cpu,
  MapPin,
  Navigation,
  Radio,
} from 'lucide-react';

import AgvMissionConfiguration from '../agv/AgvMissionConfiguration';
import { InfoCard, InfoRow } from './RobotSharedPrimitives';
import {
  formatEstopFault,
  formatLidarSummary,
  formatLiveBattery,
  getCurrentTarget,
  getLiveAmrLocation,
  getLiveAmrStateLabel,
  getLiveLocalizationLabel,
  getRobotDescription,
} from './robotFormatters';


export function AgvOverview({ robot, task, state, operatorId, onNavigate }) {
  return (
    <div className="robot-detail-content">
      <div className="robot-overview-grid">
        <InfoCard icon={Radio} label="Kết nối ESP32-S3" value={state?.connected ? 'ONLINE' : 'OFFLINE'} />
        <InfoCard icon={Navigation} label="Nhiệm vụ" value={task?.status ?? 'N/A'} />
        <InfoCard icon={MapPin} label="Đích đến" value={getCurrentTarget(task) ?? 'N/A'} />
        <InfoCard icon={Battery} label="Pin" value="N/A" />
      </div>
      <section className="robot-info-section">
        <h3>THÔNG TIN ROBOT</h3>
        <div className="robot-info-table">
          <InfoRow label="Robot ID" value={robot.robot_code} />
          <InfoRow label="Task đang chạy" value={task?.task_code ?? 'N/A'} />
          <InfoRow label="Vị trí đã xác minh" value="N/A" />
        </div>
      </section>
      <AgvMissionConfiguration
        robot={robot}
        operatorId={operatorId}
        agvState={state}
        onOpenMap={() => onNavigate('map-products')}
      />
    </div>
  );
}


export function RobotOverview({ robot, task, alerts, live }) {
  const diag = live?.telemetry?.diagnostics_state === 'ONLINE' ? live.telemetry.diagnostics : null;
  const odom = live?.telemetry?.odometry_state === 'ONLINE' ? live.telemetry.odometry : null;
  const rosState = live?.rosState;
  const batteryText = formatLiveBattery(diag, robot.status?.battery_percent);
  const stateText = getLiveAmrStateLabel(live, robot);
  const locationText = getLiveAmrLocation(live, robot);
  const localizationText = getLiveLocalizationLabel(rosState, robot.status?.localization_quality);
  const navText = live?.navStatus?.nav2_online || rosState?.nav2_online
    ? `ONLINE (${live?.navStatus?.state ?? 'IDLE'})`
    : 'OFFLINE';

  return (
    <div className="robot-detail-content">
      <div className="robot-overview-grid">
        <InfoCard icon={Battery} label="Pin" value={batteryText} />
        <InfoCard icon={Navigation} label="Trạng thái" value={stateText} />
        <InfoCard icon={MapPin} label="Vị trí" value={locationText} />
        <InfoCard
          icon={Cpu}
          label="Nhiệm vụ hiện tại"
          value={
            task?.task_code
            ?? (live?.navStatus?.state && live.navStatus.state !== 'IDLE'
              ? `Nav2: ${live.navStatus.state}`
              : 'Không có')
          }
          tone="orange"
        />
      </div>

      <section className="robot-info-section">
        <h3>THÔNG TIN VẬN HÀNH</h3>

        <div className="robot-info-table">
          <InfoRow label="Robot ID" value={robot.robot_code} />
          <InfoRow label="Loại robot" value={getRobotDescription(robot.robot_type)} />
          <InfoRow label="Model" value={robot.model ?? '—'} />
          <InfoRow label="Trạng thái kết nối" value={live?.online ? 'Trực tuyến' : 'Ngoại tuyến'} />
          <InfoRow label="Pin động cơ (3S)" value={batteryText} />
          <InfoRow label="E-STOP / Lỗi phần cứng" value={formatEstopFault(diag)} />
          <InfoRow
            label="Nav2 / SLAM"
            value={`${navText} · SLAM ${rosState?.slam_online ? 'ONLINE' : 'OFFLINE'}`}
          />
          <InfoRow label="LiDAR" value={formatLidarSummary(rosState)} />
          <InfoRow
            label="Vận tốc hiện tại"
            value={odom
              ? `${odom.linear_mps.toFixed(2)} m/s · ${odom.angular_radps.toFixed(2)} rad/s`
              : 'Chưa có dữ liệu'}
          />
          <InfoRow label="Chất lượng định vị" value={localizationText} />
          <InfoRow label="Nhiệm vụ hiện tại" value={task?.task_code ?? 'Không có'} />
          <InfoRow
            label="Cảnh báo chưa xử lý"
            value={alerts.length === 0 ? 'Không có' : `${alerts.length} cảnh báo`}
          />
        </div>
      </section>
    </div>
  );
}
