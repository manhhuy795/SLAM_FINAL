import { Compass, Crosshair, Square } from 'lucide-react';

import { sendFleetAgvCommand } from '../../../services/api';
import { AGV_CODE } from '../shared/fleetUi';
import StationButtons from '../shared/StationButtons';


// LINE-01 (AGV_Ver2) quick controls. Every command goes through POST /api/fleet/agv/command,
// so the FleetCoordinator's 4-layer collision guard can block or queue it.
export default function AgvQuickControls({
  connected,
  station = '',
  target = '',
  busyKey = '',
  onRun,
}) {
  const offline = !connected;
  const reason = `${AGV_CODE} đang ngoại tuyến`;
  const locked = offline || Boolean(busyKey);

  return (
    <div className="fleet-controls">
      <StationButtons
        robotName={AGV_CODE}
        current={station}
        target={target}
        disabled={offline}
        disabledReason={reason}
        busyKey={busyKey}
        keyPrefix="agv"
        onSelect={(st) => onRun(`agv_${st}`, () => sendFleetAgvCommand({ action: 'go_to', station: st }))}
      />

      <div className="fleet-actions">
        <button
          type="button"
          className="danger-outline-button"
          disabled={locked}
          title={offline ? reason : 'Dừng AGV ngay tại chỗ'}
          onClick={() => onRun('agv_stop', () => sendFleetAgvCommand({ action: 'stop' }))}
        >
          <Square size={14} aria-hidden="true" />
          {busyKey === 'agv_stop' ? 'Đang dừng…' : 'Dừng AGV'}
        </button>
        <button
          type="button"
          className="secondary-button"
          disabled={locked}
          title={offline ? reason : 'Đặt lại gốc tọa độ odometry của AGV'}
          onClick={() => onRun('agv_reset_odom', () => sendFleetAgvCommand({ action: 'reset_odom' }))}
        >
          <Crosshair size={14} aria-hidden="true" />
          Đặt lại gốc
        </button>
        <button
          type="button"
          className="secondary-button"
          disabled={locked}
          title={offline ? reason : 'Hiệu chuẩn gyro — để AGV đứng yên'}
          onClick={() => onRun('agv_calib_gyro', () => sendFleetAgvCommand({ action: 'calibrate_gyro' }))}
        >
          <Compass size={14} aria-hidden="true" />
          Hiệu chuẩn Gyro
        </button>
      </div>
    </div>
  );
}
