import { useEffect, useState } from 'react';
import { ArrowLeftRight, Bot, Route, ScanSearch } from 'lucide-react';

import {
  getNavigationStatus,
  getRobots,
  getRosPose,
  getRosState,
  getTasks,
} from '../../../services/api';
import {
  subscribeRealtime,
  subscribeRealtimeStatus,
} from '../../../services/realtime';
import { getAgvState } from '../agv/agv';
import { getRobotDisplayName } from './fleetUi';
import { getRobotDescription, getTaskStatusLabel } from './robotFormatters';
import { TERMINAL_TASK_STATUSES } from '../../../shared/taskStatus';




export default function RobotStatus({ onRobotDetails, onOpenFleet = null, onOpenCamera = null }) {
  const [robots, setRobots] = useState([]);
  const [tasks, setTasks] = useState([]);
  const [agvConnections, setAgvConnections] = useState({});
  const [amrPose, setAmrPose] = useState(null);
  const [rosState, setRosState] = useState(null);
  const [navStatus, setNavStatus] = useState(null);
  const [now, setNow] = useState(Date.now());
  const lineCodes = robots.filter((robot) => robot.robot_type === 'LINE')
    .map((robot) => robot.robot_code).join(',');

  const [loading, setLoading] = useState(true);
  const [error, setError] = useState(null);


  useEffect(() => {
    async function loadData() {
      try {
        setLoading(true);

        const [
          robotData,
          taskData,
        ] = await Promise.all([
          getRobots(),
          getTasks(),
        ]);

        setRobots(robotData);
        setTasks(taskData);

        setError(null);
      } catch (err) {
        console.error(
          'Không thể tải trạng thái robot:',
          err
        );

        setError(err.message);
      } finally {
        setLoading(false);
      }
    }

    loadData();
    getRosPose().then(setAmrPose).catch(() => {});
    getRosState().then(setRosState).catch(() => {});
    getNavigationStatus().then(setNavStatus).catch(() => {});
    const clock = window.setInterval(() => setNow(Date.now()), 1000);
    return () => window.clearInterval(clock);
  }, []);

  useEffect(() => {
    if (!lineCodes) return;
    let active = true;
    const load = () => lineCodes.split(',').forEach((code) => {
      getAgvState(code).then((state) => {
        if (active) setAgvConnections((current) => current[code] === !!state.connected
          ? current : { ...current, [code]: !!state.connected });
      }).catch(() => {
        if (active) setAgvConnections((current) => current[code] === false
          ? current : { ...current, [code]: false });
      });
    });
    load();
    const timer = window.setInterval(load, 1000);
    return () => { active = false; window.clearInterval(timer); };
  }, [lineCodes]);


  useEffect(() => {
    const unsubscribe = subscribeRealtime((message) => {
      if (message.type === 'ROBOT_STATUS_UPDATED') {
        setRobots((current) => {
          const exists = current.some(
            (robot) => robot.id === message.data.id
          );

          return exists
            ? current.map((robot) =>
              robot.id === message.data.id
                ? message.data
                : robot
            )
            : [...current, message.data];
        });
      }

      if (message.type === 'TASK_UPDATED') {
        setTasks((current) => {
          const exists = current.some(
            (task) => task.id === message.data.id
          );

          return exists
            ? current.map((task) =>
              task.id === message.data.id
                ? message.data
                : task
            )
            : [...current, message.data];
        });
      }

      if (message.type === 'ROBOT_POSE_UPDATED') setAmrPose(message.data);
      if (message.type === 'SLAM_STATUS_UPDATED') setRosState(message.data);
      if (message.type === 'NAVIGATION_STATUS_UPDATED') setNavStatus(message.data);
    });

    const unsubscribeStatus = subscribeRealtimeStatus(
      (online, isReconnect) => {
        if (!online || !isReconnect) {
          return;
        }

        Promise.all([
          getRobots(),
          getTasks(),
        ]).then(([robotData, taskData]) => {
          setRobots(robotData);
          setTasks(taskData);
        }).catch((err) => {
          setError(err.message);
        });
      }
    );

    return () => {
      unsubscribe();
      unsubscribeStatus();
    };
  }, []);


  if (loading) {
    return (
      <section
        className="fleet-grid"
        aria-label="Trạng thái robot"
      >
        <p>Đang tải trạng thái robot...</p>
      </section>
    );
  }


  if (error) {
    return (
      <section
        className="fleet-grid"
        aria-label="Trạng thái robot"
      >
        <p>
          Không thể tải dữ liệu robot: {error}
        </p>
      </section>
    );
  }


  return (
    <section
      className="fleet-grid"
      aria-label="Trạng thái robot"
    >
      {robots.map((robot) => {
        const view = buildRobotViewModel(
          robot,
          tasks,
          agvConnections[robot.robot_code],
          amrPose,
          rosState,
          navStatus,
          now
        );

        return (
          <article
            className={
              `robot-card robot-card--${view.accent}`
            }
            key={robot.id}
          >
            <div className="robot-card-accent" />

            <div className="robot-card-header">
              <div className="robot-identity">
                <div
                  className={
                    `robot-marker robot-marker--${view.accent}`
                  }
                  aria-hidden="true"
                >
                  <view.Icon size={18} />
                </div>

                <div>
                  <div className="robot-name-row">
                    <h2>{view.id}</h2>

                    <span className={`online-badge ${view.online ? '' : 'online-badge--offline'}`}>
                      {view.online
                        ? 'Trực tuyến'
                        : 'Ngoại tuyến'}
                    </span>
                  </div>

                  <p>{view.type}</p>
                </div>
              </div>

            </div>

            <div className="robot-kpis">
              <RobotKpi
                label="Trạng thái"
                value={view.mission}
              />

              <RobotKpi
                label="Đích đến"
                value={view.target}
                tone="orange"
              />

              <RobotKpi
                label="Vị trí đã xác minh"
                value={view.verifiedPosition}
              />
            </div>

            <div className="robot-card-footer">
              <span>
                Nhiệm vụ:{' '}
                <strong>{view.task}</strong>
              </span>
            </div>

            <div className="robot-card-actions">
              {robot.robot_type === 'AMR' && onOpenCamera && (
                <button type="button" className="secondary-button" onClick={() => onOpenCamera(robot.robot_code)}>
                  <ScanSearch size={14} aria-hidden="true" />
                  Camera AI
                </button>
              )}
              {onOpenFleet && (
                <button type="button" className="secondary-button" onClick={onOpenFleet}>
                  <ArrowLeftRight size={14} aria-hidden="true" />
                  Điều phối 2 xe
                </button>
              )}
              <button type="button" className="secondary-button" aria-label={`Xem chi tiết robot ${view.id}`} onClick={() => onRobotDetails(robot.robot_code)}>
                Chi tiết
              </button>
            </div>
          </article>
        );
      })}
    </section>
  );
}


function buildRobotViewModel(
  robot,
  tasks,
  agvConnected,
  amrPose,
  rosState,
  navStatus,
  now
) {
  const activeTask = tasks.find(
    (task) =>
      task.robot_id === robot.id &&
      !TERMINAL_TASK_STATUSES.has(
        task.status
      )
  );


  const status = robot.status;
  const amrOnline = Boolean(rosState?.bridge_online || status?.online);
  const hasLivePose = robot.robot_type === 'AMR' && amrOnline
    && amrPose?.frame_id === 'map'
    && Number.isFinite(amrPose?.x) && Number.isFinite(amrPose?.y)
    && (!Number.isFinite(amrPose?.timestamp) || Math.abs(now / 1000 - amrPose.timestamp) <= 15);
  const amrNavGoal = robot.robot_type === 'AMR' && navStatus?.goal
    && Number.isFinite(navStatus.goal.x) && Number.isFinite(navStatus.goal.y)
    ? `(${navStatus.goal.x.toFixed(2)}, ${navStatus.goal.y.toFixed(2)} m)`
    : null;


  return {
    id: getRobotDisplayName(robot),

    type: getRobotDescription(robot.robot_type),

    accent:
      robot.robot_type === 'LINE'
        ? 'green'
        : 'orange',

    Icon: robot.robot_type === 'LINE' ? Route : Bot,

    online: robot.robot_type === 'LINE' ? (agvConnected ?? false) : amrOnline,

    mission: activeTask
      ? getTaskStatusLabel(activeTask.status)
      : robot.robot_type === 'AMR' && amrOnline
        ? (navStatus?.state && navStatus.state !== 'IDLE' ? `Nav2: ${navStatus.state}` : 'Sẵn sàng')
        : 'Không kết nối',

    target: activeTask ? getTaskTarget(activeTask) : (amrNavGoal ?? '—'),

    verifiedPosition: hasLivePose
      ? `${amrPose.x.toFixed(2)}, ${amrPose.y.toFixed(2)} m` : 'N/A',

    task:
      activeTask?.task_code ??
      (robot.robot_type === 'AMR' && navStatus?.state && navStatus.state !== 'IDLE'
        ? `Nav2 (${navStatus.state})`
        : 'Không có'),
  };
}


function getTaskTarget(task) {
  if (!task) {
    return 'N/A';
  }


  const goingToPickup = [
    'WAITING',
    'MOVING_TO_PICKUP',
    'ARRIVED_AT_PICKUP',
  ].includes(task.status);


  if (goingToPickup) {
    return task.pickup_location_code ?? 'N/A';
  }


  return task.dropoff_location_code ?? 'N/A';
}


function RobotKpi({
  label,
  value,
  tone,
}) {
  return (
    <div className="robot-kpi">
      <span>{label}</span>

      <strong
        className={
          tone === 'orange'
            ? 'text-orange'
            : ''
        }
      >
        {value}
      </strong>
    </div>
  );
}
