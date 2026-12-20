// Pure view helpers for the two-robot fleet UI (AMR-01 + LINE-01 / AGV_Ver2).
// No React here so the rules stay unit-testable with `node --test`.

export const FLEET_STATIONS = ['HOME', 'CENTER', 'DE_DO_1', 'DE_DO_2', 'DE_DO_3'];

export const AMR_CODE = 'AMR-01';
export const AGV_CODE = 'LINE-01';
export const AGV_DEVICE_ID = 'AGV_Ver2';


// One display name per robot everywhere: "AMR-01" and "LINE-01 (AGV_Ver2)".
export function getRobotDisplayName(robot) {
  if (!robot) return '—';
  const code = robot.robot_code || (robot.robot_type === 'LINE' ? AGV_CODE : AMR_CODE);
  return robot.robot_type === 'LINE' ? `${code} (${AGV_DEVICE_ID})` : code;
}


// Fleet coordinator speaks in device ids (AMR-01 / AGV_Ver2); map them to display names.
export function getFleetRobotName(robotId) {
  const id = String(robotId || '').trim();
  if (!id) return '';
  if (id === AGV_DEVICE_ID || id === AGV_CODE || id.startsWith('AGV')) {
    return `${AGV_CODE} (${id === AGV_CODE ? AGV_DEVICE_ID : id})`;
  }
  return id;
}


export function formatPeerDistance(value) {
  return Number.isFinite(value) ? `${value.toFixed(2)} m` : '—';
}


// Banner level + text. Backend alert_level wins; when nobody is online the banner is never green.
export function getFleetAlert(fleet) {
  const amrOnline = Boolean(fleet?.amr?.connected);
  const agvOnline = Boolean(fleet?.agv?.connected);
  const backendLevel = ['ok', 'warning', 'danger'].includes(fleet?.alert_level)
    ? fleet.alert_level
    : 'ok';
  const level = backendLevel === 'ok' && !(amrOnline && agvOnline) ? 'warning' : backendLevel;

  let text = fleet?.alert_message || '';
  if (!text) {
    if (amrOnline && agvOnline) text = 'Cả 2 xe trực tuyến — giữ khoảng cách và khóa trạm/CENTER đang hoạt động.';
    else if (amrOnline) text = `${AGV_CODE} ngoại tuyến — ${AMR_CODE} chạy độc lập, chống va chạm 2 xe tạm nghỉ.`;
    else if (agvOnline) text = `${AMR_CODE} ngoại tuyến — chỉ ${AGV_CODE} đang trực tuyến.`;
    else text = 'Cả 2 xe đều ngoại tuyến — các nút điều khiển đang khóa.';
  }
  return { level, text, amrOnline, agvOnline, bothOffline: !amrOnline && !agvOnline };
}


// Who holds each station lock. CENTER also counts a robot physically inside the crossing.
export function getStationLocks(fleet) {
  const locks = fleet?.station_locks || {};
  const amr = fleet?.amr || {};
  const agv = fleet?.agv || {};
  return FLEET_STATIONS.map((station) => {
    let owner = locks[station] || '';
    if (!owner && station === 'CENTER') {
      if (amr.in_center) owner = amr.robot_id || AMR_CODE;
      else if (agv.in_center) owner = agv.robot_id || AGV_DEVICE_ID;
    }
    return { station, owner, ownerName: getFleetRobotName(owner) };
  });
}


// Highlight for a station button: where the robot is, where it is heading, or where it waits to go.
export function getStationRole(station, { current = '', target = '', queued = '' } = {}) {
  const st = String(station || '').toUpperCase();
  if (st && st === String(target || '').toUpperCase()) return 'target';
  if (st && st === String(queued || '').toUpperCase()) return 'queued';
  if (st && st === String(current || '').toUpperCase()) return 'current';
  return null;
}


// Everything the coordinator is holding back right now, for collision-avoidance testing.
export function getFleetQueue(fleet) {
  const items = [];
  if (fleet?.yielding_for_agv) {
    items.push({
      key: 'yield',
      level: 'warning',
      label: `${AMR_CODE} đang nhường đường`,
      detail: fleet.yield_resume_station
        ? `Tự chạy tiếp tới ${fleet.yield_resume_station} khi đủ xa`
        : 'Tự chạy tiếp khi đủ khoảng cách',
    });
  }
  const queued = fleet?.queued_amr_command;
  if (queued?.station) {
    items.push({
      key: 'queued',
      level: 'warning',
      label: `${AMR_CODE} chờ đi ${queued.station}`,
      detail: queued.waiting_for ? `Chờ ${getFleetRobotName(queued.waiting_for)} rời trạm` : 'Chờ trạm trống',
    });
  }
  const route = fleet?.amr_route;
  if (route?.goal) {
    const vias = (route.legs || []).filter((leg) => leg.code !== route.goal).length;
    if (route.hold) {
      items.push({
        key: 'route',
        level: 'warning',
        label: `${AMR_CODE} chờ cạnh line`,
        detail: `${AGV_CODE} chạy qua xong thì tự đi tiếp tới ${route.goal}`,
      });
    } else if (vias > 0) {
      items.push({
        key: 'route',
        level: 'info',
        label: `${AMR_CODE} đi vòng ngoài line → ${route.goal}`,
        detail: `Né line của ${AGV_CODE}, qua ${vias} điểm trung gian`,
      });
    }
  }
  const agvDetour = fleet?.agv_detour_route;
  if (agvDetour?.goal && Array.isArray(agvDetour.full_path) && agvDetour.full_path.length > 2) {
    items.push({
      key: 'agv_detour',
      level: 'info',
      label: `${AGV_CODE} đi vòng né vật cản LiDAR → ${agvDetour.goal}`,
      detail: `Lộ trình: ${agvDetour.full_path.join(' → ')}`,
    });
  }
  const pending = fleet?.pending_agv_command;
  if (pending?.cmd) {
    items.push({
      key: 'agv',
      level: 'info',
      label: `Lệnh ${AGV_CODE}: ${pending.cmd}`,
      detail: [pending.cmd_id ? `#${pending.cmd_id}` : '', pending.reason || ''].filter(Boolean).join(' · '),
    });
  }
  return items;
}


export function summarizeCommandResult(res) {
  const status = res?.status || 'success';
  const level = status === 'blocked_conflict' || status === 'blocked_obstacle' || status === 'error'
    ? 'danger'
    : (status === 'queued_conflict' ? 'warning' : 'ok');
  return { level, text: res?.message || 'Đã gửi lệnh.' };
}
