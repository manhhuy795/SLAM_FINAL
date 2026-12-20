import { useEffect, useRef, useState } from 'react';
import { ArrowLeftRight, Bot } from 'lucide-react';

import {
  cancelNavigation,
  getAlerts,
  getAmrHardwareTelemetry,
  getNavigationStatus,
  getRobots,
  getRosPose,
  getRosState,
  getTasks,
  sendAmrHardwareControl,
} from '../../../services/api';
import {
  subscribeRealtime,
  subscribeRealtimeStatus,
} from '../../../services/realtime';
import { getAgvState } from '../agv/agv';
import AgvTelemetryPanel, { AgvDiagnosticsPanel } from '../agv/AgvTelemetryPanel';
import AmrTelemetryPanel from '../amr/AmrTelemetryPanel';
import { AgvOverview, RobotOverview } from './RobotOverviewTab';
import { RobotCamera, RobotDiagnostics, RobotNavigation } from './RobotDetailTabs';
import { RobotTab } from './RobotSharedPrimitives';
import { getRobotDisplayName } from './fleetUi';
import {
  extractRecoverableFault,
  getActiveTask,
  getRobotAccent,
  getRobotDescription,
} from './robotFormatters';


export default function Robots({
  backendOnline,
  selectedRobotCode,
  initialTab = null,
  operatorId,
  onNavigate,
  onSelectRobot,
}) {
  const [robots, setRobots] = useState([]);
  const [tasks, setTasks] = useState([]);
  const [alerts, setAlerts] = useState([]);

  const [tab, setTab] = useState(initialTab || 'overview');
  const tabsRef = useRef(null);
  const [cameraMounted, setCameraMounted] = useState(initialTab === 'camera');
  const [agvState, setAgvState] = useState(null);
  const [agvError, setAgvError] = useState('');
  const [rosState, setRosState] = useState(null);
  const [rosPose, setRosPose] = useState(null);
  const [navStatus, setNavStatus] = useState(null);
  const [amrTelemetry, setAmrTelemetry] = useState(null);
  const [hwBusy, setHwBusy] = useState(false);
  const [hwError, setHwError] = useState('');

  const [loading, setLoading] = useState(true);
  const [error, setError] = useState(null);

  useEffect(() => {
    Promise.all([getRobots(), getTasks(), getAlerts()])
      .then(([robotData, taskData, alertData]) => {
        setRobots(robotData);
        setTasks(taskData);
        setAlerts(alertData);
        setError(null);
      })
      .catch((err) => {
        console.error(err);
        setError(err.message);
      })
      .finally(() => {
        setLoading(false);
      });
  }, []);

  useEffect(() => {
    const unsubscribe = subscribeRealtime((message) => {
      if (message.type === 'ROBOT_STATUS_UPDATED') {
        setRobots((current) => {
          const exists = current.some((robot) => robot.id === message.data.id);
          return exists
            ? current.map((robot) => (robot.id === message.data.id ? message.data : robot))
            : [...current, message.data];
        });
      }

      if (message.type === 'TASK_UPDATED') {
        setTasks((current) => {
          const exists = current.some((task) => task.id === message.data.id);
          return exists
            ? current.map((task) => (task.id === message.data.id ? message.data : task))
            : [...current, message.data];
        });
      }

      if (message.type === 'ALERT_UPDATED') {
        setAlerts((current) => {
          const exists = current.some((alert) => alert.id === message.data.id);
          return exists
            ? current.map((alert) => (alert.id === message.data.id ? message.data : alert))
            : [message.data, ...current];
        });
      }
    });

    const unsubscribeStatus = subscribeRealtimeStatus((online, isReconnect) => {
      if (!online || !isReconnect) {
        return;
      }

      Promise.all([getRobots(), getTasks(), getAlerts()])
        .then(([robotData, taskData, alertData]) => {
          setRobots(robotData);
          setTasks(taskData);
          setAlerts(alertData);
        })
        .catch((err) => {
          setError(err.message);
        });
    });

    return () => {
      unsubscribe();
      unsubscribeStatus();
    };
  }, []);

  const robot = selectedRobotCode
    ? robots.find((item) => item.robot_code === selectedRobotCode)
    : robots[0];

  useEffect(() => {
    const nextTab = initialTab || 'overview';
    setTab(nextTab);
    setCameraMounted(nextTab === 'camera');
    if (tabsRef.current) tabsRef.current.scrollLeft = 0;
  }, [selectedRobotCode, initialTab]);

  useEffect(() => {
    if (tab === 'camera') setCameraMounted(true);
  }, [tab]);

  useEffect(() => {
    if (robot?.robot_type !== 'LINE') {
      setAgvState(null);
      return;
    }
    let active = true;
    setAgvState(null);
    const load = () => getAgvState(robot.robot_code)
      .then((state) => {
        if (active) {
          setAgvState(state);
          setAgvError('');
        }
      })
      .catch((err) => {
        if (active) {
          setAgvState((current) => (current ? { ...current, connected: false } : null));
          setAgvError(err.message);
        }
      });
    load();
    const timer = window.setInterval(load, 1000);
    const unsubscribe = subscribeRealtime((message) => {
      if (message.type === 'AGV_TELEMETRY_UPDATED' && message.data?.robot_code === robot.robot_code) {
        setAgvState(message.data);
      }
    });
    return () => {
      active = false;
      window.clearInterval(timer);
      unsubscribe();
    };
  }, [robot?.robot_code, robot?.robot_type]);

  useEffect(() => {
    if (robot?.robot_type !== 'AMR') {
      setRosState(null);
      setRosPose(null);
      setNavStatus(null);
      setAmrTelemetry(null);
      return;
    }
    let active = true;
    const loadLive = () => {
      Promise.allSettled([
        getRosState(),
        getRosPose(),
        getNavigationStatus(),
        getAmrHardwareTelemetry(robot.id, 'HARDWARE'),
      ]).then(([stateRes, poseRes, navRes, telRes]) => {
        if (!active) return;
        if (stateRes.status === 'fulfilled') setRosState(stateRes.value);
        if (poseRes.status === 'fulfilled') setRosPose(poseRes.value);
        if (navRes.status === 'fulfilled') setNavStatus(navRes.value);
        if (telRes.status === 'fulfilled') setAmrTelemetry(telRes.value);
      });
    };
    loadLive();
    const timer = window.setInterval(loadLive, 1500);
    const unsubscribe = subscribeRealtime((message) => {
      if (!active) return;
      if (message.type === 'SLAM_STATUS_UPDATED') setRosState(message.data);
      if (message.type === 'ROBOT_POSE_UPDATED') setRosPose(message.data);
      if (message.type === 'NAVIGATION_STATUS_UPDATED') setNavStatus(message.data);
      if (
        message.type === 'AMR_HARDWARE_TELEMETRY_UPDATED'
        && message.data?.robot_id === robot.id
        && message.data?.source === 'HARDWARE'
      ) {
        setAmrTelemetry(message.data);
      }
    });
    return () => {
      active = false;
      window.clearInterval(timer);
      unsubscribe();
    };
  }, [robot?.id, robot?.robot_type]);

  if (loading) {
    return (
      <div className="page-shell">
        <section className="panel">Đang tải dữ liệu robot...</section>
      </div>
    );
  }

  if (error) {
    return (
      <div className="page-shell">
        <section className="panel">Không thể tải dữ liệu robot: {error}</section>
      </div>
    );
  }

  if (!robot) {
    return (
      <div className="page-shell">
        <section className="panel">
          {selectedRobotCode ? `Robot ${selectedRobotCode} không tồn tại.` : 'Không có robot trong hệ thống.'}
        </section>
      </div>
    );
  }

  const activeTask = getActiveTask(robot.id, tasks);
  const sensorsTab = robot.robot_type === 'LINE' ? 'telemetry' : 'sensors';
  const robotAlerts = alerts.filter(
    (alert) => alert.robot_id === robot.id && alert.status !== 'RESOLVED'
  );

  const amrLiveOnline = Boolean(
    rosState?.bridge_online
    || amrTelemetry?.state === 'ONLINE'
    || robot.status?.online
  );
  const amrLive = {
    online: amrLiveOnline,
    rosState,
    rosPose,
    navStatus,
    telemetry: amrTelemetry,
  };

  const amrDiag = amrTelemetry?.diagnostics_state === 'ONLINE' ? amrTelemetry.diagnostics : null;
  const amrEstopActive = Boolean(amrDiag?.emergency_stop);
  const detectedRecoverableFault = extractRecoverableFault(amrDiag?.fault_reason);

  async function handleHardwareControl(action) {
    setHwBusy(true);
    setHwError('');
    try {
      if (
        action === 'CLEAR_FAULT_AND_ARM'
        && (navStatus?.state === 'NAVIGATING' || navStatus?.state === 'SENDING')
      ) {
        try {
          await cancelNavigation();
        } catch {
          // Ignore if already stopped.
        }
        await new Promise((resolve) => window.setTimeout(resolve, 900));
      }
      await sendAmrHardwareControl(
        action,
        action === 'CLEAR_FAULT_AND_ARM' ? detectedRecoverableFault : null,
      );
    } catch (err) {
      console.error(err);
      setHwError(err?.message || 'Không thể gửi lệnh điều khiển phần cứng.');
    } finally {
      window.setTimeout(() => setHwBusy(false), 700);
    }
  }

  return (
    <div className="page-shell">
      <div className="page-heading">
        <div>
          <h1>Quản lý robot</h1>
          <p>Theo dõi trạng thái vận hành, nhiệm vụ và tình trạng robot.</p>
        </div>
      </div>

      <div className="robots-layout">
        <aside className="panel robot-list-panel">
          <div className="section-header">
            <div className="section-title-group">
              <h2>Danh sách robot</h2>
            </div>

            <span className="section-caption mono">{robots.length} robot</span>
          </div>

          <div className="robot-list">
            {robots.map((item) => {
              const accent = getRobotAccent(item);
              const online = item.robot_type === 'LINE'
                ? (item.id === robot.id ? !!agvState?.connected : (item.status?.online ?? false))
                : (item.id === robot.id ? amrLiveOnline : (item.status?.online ?? false));

              return (
                <button
                  key={item.id}
                  type="button"
                  className={`robot-list-item ${robot.id === item.id ? 'robot-list-item--active' : ''}`}
                  onClick={() => {
                    onSelectRobot(item.robot_code);
                    setTab('overview');
                  }}
                >
                  <div className={`robot-list-marker robot-list-marker--${accent}`}>
                    <Bot size={17} />
                  </div>

                  <div className="robot-list-copy">
                    <strong>{getRobotDisplayName(item)}</strong>
                    <span>{getRobotDescription(item.robot_type)}</span>
                  </div>

                  <span className={`online-badge ${online ? '' : 'online-badge--offline'}`}>
                    {online ? 'Trực tuyến' : 'Ngoại tuyến'}
                  </span>
                </button>
              );
            })}
          </div>
        </aside>

        <section className="panel robot-detail-page">
          <div className="robot-detail-page-header">
            <div>
              <h2>{getRobotDisplayName(robot)}</h2>
              <p>{getRobotDescription(robot.robot_type)}</p>
            </div>

            <div className="robot-detail-header-actions">
              {onNavigate && (
                <button
                  type="button"
                  className="secondary-button"
                  title="Mở trang Điều phối 2 Robot (bản đồ + điều khiển cả 2 xe)"
                  onClick={() => onNavigate('fleet')}
                >
                  <ArrowLeftRight size={14} aria-hidden="true" />
                  Điều phối 2 xe
                </button>
              )}

              {robot.robot_type === 'AMR' && amrLiveOnline && (
                amrEstopActive || detectedRecoverableFault ? (
                  <button
                    type="button"
                    className="primary-button"
                    disabled={hwBusy}
                    onClick={() => handleHardwareControl(
                      detectedRecoverableFault ? 'CLEAR_FAULT_AND_ARM' : 'RELEASE_ESTOP'
                    )}
                  >
                    {hwBusy
                      ? 'Đang gửi lệnh...'
                      : (detectedRecoverableFault ? 'Xóa lỗi (FAULT_ACK)' : 'Mở khóa E-STOP')}
                  </button>
                ) : (
                  <button
                    type="button"
                    className="danger-outline-button"
                    disabled={hwBusy}
                    onClick={() => handleHardwareControl('ENGAGE_ESTOP')}
                  >
                    {hwBusy ? 'Đang khóa...' : 'Khóa E-STOP'}
                  </button>
                )
              )}

              <div className="robot-detail-state">
                <span
                  className={
                    (robot.robot_type === 'LINE' ? agvState?.connected : amrLiveOnline)
                      ? 'status-dot status-dot--green'
                      : 'status-dot'
                  }
                />
                <strong>
                  {(robot.robot_type === 'LINE' ? agvState?.connected : amrLiveOnline)
                    ? 'Trực tuyến'
                    : 'Ngoại tuyến'}
                </strong>
              </div>
            </div>
          </div>

          {hwError && (
            <div
              role="alert"
              style={{
                marginBottom: 12,
                padding: '8px 12px',
                borderRadius: 8,
                background: '#fef2f2',
                border: '1px solid #fecaca',
                color: '#991b1b',
                fontSize: 13,
              }}
            >
              {hwError}
            </div>
          )}

          <div ref={tabsRef} className="robot-detail-tabs">
            <RobotTab active={tab === 'overview'} onClick={() => setTab('overview')} label="Tổng quan" />

            {robot.robot_type === 'AMR' && (
              <RobotTab
                active={tab === 'navigation'}
                onClick={() => setTab('navigation')}
                label="Điều hướng"
              />
            )}

            {/* same "Cảm biến" tab; LINE keeps its older 'telemetry' id so existing ?tab= links work */}
            <RobotTab active={tab === sensorsTab} onClick={() => setTab(sensorsTab)} label="Cảm biến" />

            <RobotTab
              active={tab === 'camera'}
              onClick={() => setTab('camera')}
              label="Camera AI"
            />
            <RobotTab active={tab === 'diagnostics'} onClick={() => setTab('diagnostics')} label="Chẩn đoán" />
          </div>

          {tab === 'overview' && (
            robot.robot_type === 'LINE' ? (
              <AgvOverview
                robot={robot}
                task={activeTask}
                state={agvState}
                operatorId={operatorId}
                onNavigate={onNavigate}
              />
            ) : (
              <RobotOverview
                robot={robot}
                task={activeTask}
                alerts={robotAlerts}
                live={amrLive}
              />
            )
          )}

          {robot.robot_type === 'LINE' && tab === 'telemetry' && (
            <AgvTelemetryPanel state={agvState} error={agvError} />
          )}

          {tab === 'navigation' && (
            <RobotNavigation robot={robot} task={activeTask} live={amrLive} onOpenFleet={onNavigate ? () => onNavigate('fleet') : null} />
          )}

          {tab === 'sensors' && <AmrTelemetryPanel robotId={robot.id} />}

          {robot.robot_type === 'AMR' ? (
            cameraMounted && (
              <div style={tab === 'camera' ? undefined : { display: 'none' }} aria-hidden={tab !== 'camera'}>
                <RobotCamera key={robot.id} robot={robot} live={amrLive} />
              </div>
            )
          ) : (
            tab === 'camera' && <RobotCamera robot={robot} live={null} />
          )}

          {tab === 'diagnostics' && (
            robot.robot_type === 'LINE' ? (
              <AgvDiagnosticsPanel
                robotCode={robot.robot_code}
                state={agvState}
                error={agvError}
                onState={setAgvState}
              />
            ) : (
              <RobotDiagnostics
                robot={robot}
                alerts={robotAlerts}
                backendOnline={backendOnline}
                live={amrLive}
              />
            )
          )}
        </section>
      </div>
    </div>
  );
}
