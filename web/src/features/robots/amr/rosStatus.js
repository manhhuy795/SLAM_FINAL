export function receiveRosStatus(status, now = performance.now()) {
  return status ? { ...status, receivedAt: now } : null;
}

export function getVisibleSlamStatus(status, now) {
  if (!status) return null;
  const elapsed = Math.max(0, now - status.receivedAt);
  const visible = {
    ...status,
    update_age_ms: elapsed,
    lidar_status: status.lidar_status || (status.lidar_online ? 'ONLINE' : 'OFFLINE'),
  };
  const heartbeatAge = (status.heartbeat_age_ms ?? 0) + elapsed;
  if (!status.bridge_online || heartbeatAge > (status.heartbeat_timeout_sec ?? 3) * 1000) {
    return {
      ...visible,
      bridge_online: false,
      nav2_online: false,
      slam_online: false,
      lidar_online: false,
      lidar_status: 'OFFLINE',
      localization_available: false,
      tf_available: false,
      scan_rate_hz: null,
      last_scan_age_ms: null,
      imu_status: null,
      imu_age_ms: null,
    };
  }
  if (Number.isFinite(status.last_scan_age_ms)) {
    visible.last_scan_age_ms += elapsed;
  }
  if (Number.isFinite(status.scan_stale_sec) && Number.isFinite(status.scan_offline_sec)) {
    const age = visible.last_scan_age_ms;
    visible.lidar_status = age == null || age > status.scan_offline_sec * 1000
      ? 'OFFLINE'
      : age > status.scan_stale_sec * 1000 ? 'STALE' : 'ONLINE';
    visible.lidar_online = visible.lidar_status === 'ONLINE';
  }
  if (!visible.lidar_online) visible.scan_rate_hz = null;
  return visible;
}

// The EKF fuses /imu/data; when the ESP32 failed to calibrate the MPU6050 at boot it never streams
// IMU and the EKF silently runs on wheel odometry only. null = not reported (simulation, no bridge).
export function imuAlert(status) {
  if (!status || status.imu_status == null) return null;
  if (status.imu_status === 'ONLINE') return null;
  if (!status.imu_required) return null;
  return 'IMU không có dữ liệu: EKF đang chỉ dùng encoder bánh, hướng robot sẽ trôi. '
    + 'Bật Dừng khẩn cấp và để robot đứng yên: hệ thống tự hiệu chuẩn lại MPU6050. '
    + 'Nếu sau 1 phút vẫn còn, kiểm tra dây I2C của MPU6050. '
    + 'Không chạy benchmark khi còn cảnh báo này.';
}
