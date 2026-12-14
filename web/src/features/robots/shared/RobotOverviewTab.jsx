import {
  Battery,
  Cpu,
  MapPin,
  Navigation,
  Radio,
} from 'lucide-react';

import AgvMissionConfiguration from '../agv/AgvMissionConfiguration';
import AgvQuickControls from '../agv/AgvQuickControls';
import { AGV_CODE, AGV_DEVICE_ID } from './fleetUi';
import useFleetCommand from './useFleetCommand';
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
  const connected = Boolean(state?.connected);
  const telem = connected ? state?.telemetry : null;
  const { busyKey, feedback, run } = useFleetCommand();
  const batteryText = telem && Number(telem.voltage) > 0
    ? `${telem.battery_pct ?? '—'}% (${Number(telem.voltage).toFixed(2)} V)`
    : 'N/A';
  const station = String(telem?.station || '').toUpperCase();
  const target = String(telem?.target_station || '').toUpperCase();
  const deviceId = telem?.robot_id || AGV_DEVICE_ID;

  return (
    <div className="robot-detail-content">
      <section className="robot-info-section agv-quick-section">
        <div className="agv-quick-header">
          <div>
            <h3>Điều khiển nhanh {AGV_CODE}</h3>
            <p>Mọi lệnh đi qua bộ chống va chạm 4 lớp với AMR-01; lệnh có thể bị chặn hoặc xếp hàng chờ.</p>
          </div>
          {onNavigate && (
            <button type="button" className="text-link" onClick={() => onNavigate('fleet')}>
              Mở Điều phối 2 Robot (có bản đồ)
            </button>
          )}
        </div>
        <AgvQuickControls
          connected={connected}
          station={station}
          target={target}
          busyKey={busyKey}
          onRun={run}
        />
        {feedback && (
          <div className={`fleet-feedback fleet-feedback--${feedback.level}`} role="status">{feedback.text}</div>
        )}
      </section>

      <div className="robot-overview-grid">
        <InfoCard icon={Radio} label="Kết nối ESP32-S3" value={connected ? 'Trực tuyến' : 'Ngoại tuyến'} />
        <InfoCard icon={Navigation} label="Trạng thái" value={telem?.state ?? task?.status ?? 'N/A'} />
        <InfoCard icon={MapPin} label="Trạm → đích" value={connected ? `${station || '—'} → ${target || getCurrentTarget(task) || '—'}` : 'N/A'} />
        <InfoCard icon={Battery} label="Pin" value={batteryText} />
      </div>
      <section className="robot-info-section">
        <h3>Thông tin robot</h3>
        <div className="robot-info-table">
          <InfoRow label="Robot" value={`${robot.robot_code} (${deviceId})`} />
          <InfoRow label="Phiên bản firmware" value={telem?.fw_ver ? `v${telem.fw_ver}` : '—'} />
          <InfoRow label="Nhiệm vụ đang chạy" value={task?.task_code ?? 'Không có'} />
          <InfoRow label="Trạm / chặng hiện tại" value={connected ? `${telem?.station || '—'} · ${telem?.leg || '—'}` : 'N/A'} />
          <InfoRow label="Bản đồ AGV" value={telem?.map_id ?? state?.map?.map_id ?? 'N/A'} />
        </div>
      </section>
      <details className="agv-advanced">
        <summary>Cấu hình nâng cao (Saved Map &amp; Policy)</summary>
        <AgvMissionConfiguration
          robot={robot}
          operatorId={operatorId}
          agvState={state}
          onOpenMap={() => onNavigate('map-products')}
        />
      </details>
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
        <h3>Thông tin vận hành</h3>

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
