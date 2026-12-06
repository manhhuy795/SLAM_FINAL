export const TERMINAL_TASK_STATUSES = new Set([
  'COMPLETED',
  'FAILED',
  'CANCELLED',
]);


export function getActiveTask(robotId, tasks) {
  return tasks.find(
    (task) =>
      task.robot_id === robotId &&
      !TERMINAL_TASK_STATUSES.has(task.status)
  );
}


export function getRobotAccent(robot) {
  return robot.robot_type === 'LINE' ? 'green' : 'orange';
}


export function getRobotDescription(type) {
  if (type === 'AMR') {
    return 'Robot di động tự hành';
  }
  if (type === 'LINE') {
    return 'AGV chạy theo vạch';
  }
  return type ?? 'Không xác định';
}


export function getRobotStateLabel(state) {
  const labels = {
    UNKNOWN: 'Chưa xác định',
    IDLE: 'Đang rảnh',
    MOVING: 'Đang di chuyển',
    PICKING_UP: 'Đang nhận hàng',
    DELIVERING: 'Đang giao hàng',
    PAUSED: 'Tạm dừng',
    ERROR: 'Lỗi',
  };
  return labels[state] ?? 'Chưa xác định';
}


export function getLocalizationLabel(value) {
  const labels = {
    GOOD: 'Tốt',
    MEDIUM: 'Trung bình',
    POOR: 'Kém',
  };
  return labels[value] ?? 'Chưa có dữ liệu';
}


export function formatBattery(value) {
  if (value === null || value === undefined) {
    return '—';
  }
  return `${Math.round(value)}%`;
}


export function formatLiveBattery(diag, fallbackPercent) {
  if (Number.isFinite(diag?.battery_voltage)) {
    const pct = Number.isFinite(diag?.battery_percent)
      ? `${Math.round(diag.battery_percent)}% `
      : '';
    return `${pct}(${diag.battery_voltage.toFixed(2)}V)`;
  }
  return formatBattery(fallbackPercent);
}


export function formatEstopFault(diag) {
  if (!diag) return 'Chưa có dữ liệu';
  const estop = diag.emergency_stop ? 'ACTIVE' : 'INACTIVE';
  const fault = diag.fault_reason || diag.serial_error;
  return fault ? `E-STOP ${estop} · ${fault}` : `E-STOP ${estop} · Không có lỗi`;
}


export function formatLidarSummary(rosState) {
  if (!rosState?.lidar_online) return 'OFFLINE';
  const rate = Number.isFinite(rosState.scan_rate_hz) ? `${rosState.scan_rate_hz.toFixed(1)} Hz` : 'ONLINE';
  const nearest = Number.isFinite(rosState.nearest_obstacle_m)
    ? ` · Gần nhất ${rosState.nearest_obstacle_m.toFixed(2)} m`
    : '';
  return `${rate}${nearest}`;
}


export function getLiveLocalizationLabel(rosState, fallbackQuality) {
  if (rosState?.bridge_online) {
    if (rosState.tf_available && rosState.localization_available) return 'Tốt (TF map→base ONLINE)';
    if (rosState.slam_online) return 'Đang khởi tạo TF';
    return 'Chưa có định vị';
  }
  return getLocalizationLabel(fallbackQuality);
}


export function getLiveAmrStateLabel(live, robot) {
  if (!live?.online) return 'Ngoại tuyến';
  const diag = live.telemetry?.diagnostics_state === 'ONLINE' ? live.telemetry.diagnostics : null;
  const odom = live.telemetry?.odometry_state === 'ONLINE' ? live.telemetry.odometry : null;
  const faultText = (diag?.fault_reason || '').trim();
  const isStartupHint = faultText.startsWith('connected:') || faultText.startsWith('startup:');
  if (faultText && !isStartupHint) return `Lỗi: ${faultText}`;
  if (diag?.emergency_stop) return 'Đang khóa E-STOP';
  const navState = live.navStatus?.state;
  if (navState === 'NAVIGATING' || navState === 'SENDING') return 'Đang điều hướng';
  if (odom && (Math.abs(odom.linear_mps) > 0.02 || Math.abs(odom.angular_radps) > 0.05)) {
    return 'Đang di chuyển';
  }
  if (navState === 'SUCCEEDED') return 'Đã đến đích';
  if (navState === 'FAILED') return 'Điều hướng lỗi';
  if (robot.status?.state && robot.status.state !== 'UNKNOWN') {
    return getRobotStateLabel(robot.status.state);
  }
  return 'Sẵn sàng';
}


export function extractRecoverableFault(faultReason) {
  const text = String(faultReason || '').toUpperCase();
  if (text.includes('FIRMWARE_FAULT=NONE') || text.includes('ACKNOWLEDGED')) return null;
  for (const code of ['LEFT_WHEEL_STALL', 'RIGHT_WHEEL_STALL', 'LEFT_OVERSPEED', 'RIGHT_OVERSPEED', 'CMD_TIMEOUT_500MS']) {
    if (text.includes(code)) return code;
  }
  return null;
}


export function getLiveAmrLocation(live, robot) {
  if (live?.rosPose && Number.isFinite(live.rosPose.x) && Number.isFinite(live.rosPose.y)) {
    return `${live.rosPose.x.toFixed(2)}, ${live.rosPose.y.toFixed(2)} m (map)`;
  }
  const odom = live?.telemetry?.odometry_state === 'ONLINE' ? live.telemetry.odometry : null;
  if (odom && Number.isFinite(odom.x) && Number.isFinite(odom.y)) {
    return `${odom.x.toFixed(2)}, ${odom.y.toFixed(2)} m (odom)`;
  }
  return getRobotLocation(robot);
}


export function getRobotLocation(robot) {
  const status = robot.status;
  if (!status) {
    return 'Chưa có dữ liệu';
  }
  if (robot.robot_type === 'AMR' && status.x !== null && status.y !== null) {
    return `${status.x.toFixed(1)}, ${status.y.toFixed(1)}m`;
  }
  if (robot.robot_type === 'LINE' && status.line_segment_id !== null) {
    return `Đoạn #${status.line_segment_id}`;
  }
  return 'Chưa có dữ liệu';
}


export function getCurrentTarget(task) {
  if (!task) {
    return 'Không có';
  }
  if (['WAITING', 'MOVING_TO_PICKUP', 'ARRIVED_AT_PICKUP'].includes(task.status)) {
    return task.pickup_location_code;
  }
  return task.dropoff_location_code;
}


export function getTaskStatusLabel(status) {
  const labels = {
    WAITING: 'Đang chờ',
    MOVING_TO_PICKUP: 'Đang đến điểm nhận',
    ARRIVED_AT_PICKUP: 'Đã đến điểm nhận',
    PICKUP_CONFIRMED: 'Đã xác nhận nhận hàng',
    TRANSPORTING: 'Đang vận chuyển',
    ARRIVED_AT_DELIVERY: 'Đã đến điểm giao',
    DELIVERY_CONFIRMED: 'Đã xác nhận giao hàng',
    COMPLETED: 'Hoàn thành',
    FAILED: 'Thất bại',
    CANCELLED: 'Đã hủy',
  };
  return labels[status] ?? status;
}


export function getAlertState(alerts, keyword) {
  const found = alerts.some((alert) => alert.alert_type.includes(keyword));
  return found ? 'Có cảnh báo' : 'Không có';
}
