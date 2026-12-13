import {
  useEffect,
  useMemo,
  useState,
} from "react";

import Header from "./shared/ui/Header";
import Sidebar, { PAGE_IDS } from "./shared/ui/Sidebar";
import PageHeader from "./shared/ui/PageHeader";
import NavigationPanel from "./features/robots/amr/NavigationPanel";
import RobotStatus from "./features/robots/shared/RobotStatus";
import ActiveTasks from "./features/dashboard/ActiveTasks";
import WarehouseMap from "./features/map/WarehouseMap";
import DashboardSidePanel from "./features/dashboard/DashboardSidePanel";

import Tasks from "./features/missions/Tasks";
import Robots from "./features/robots/shared/Robots";
import MapProducts from "./features/map/MapProducts";
import Alerts from "./features/alerts/Alerts";
import History from "./features/history/History";
import AiRecognition from "./features/ai-testing/AiRecognition";

import {
  getAlerts,
  getAmrHardwareTelemetry,
  getOperators,
  getRobots,
  getRosState,
  getTasks,
} from "./services/api";
import {
  connectRealtime,
  subscribeRealtime,
  subscribeRealtimeStatus,
} from "./services/realtime";


const TERMINAL_TASK_STATUSES = new Set([
  "COMPLETED",
  "FAILED",
  "CANCELLED",
]);
const PAGES = new Set(PAGE_IDS);

function readNavigation() {
  const params = new URLSearchParams(window.location.search);
  const page = params.get('page') || (params.has('robot') ? 'robots' : 'dashboard');
  return { page: PAGES.has(page) ? page : 'dashboard',
    robotCode: page === 'robots' ? params.get('robot') : null };
}


function replaceItem(setter, item) {
  setter((current) => {
    const exists = current.some(
      (value) => value.id === item.id
    );

    if (!exists) {
      return [...current, item];
    }

    return current.map((value) =>
      value.id === item.id ? item : value
    );
  });
}


export default function App() {
  const [sidebarOpen, setSidebarOpen] =
    useState(false);

  const [navigation, setNavigation] = useState(readNavigation);
  const activePage = navigation.page;
  // NavigationPanel holds the running test sequence (legs, arrivals, report) in its own state:
  // once opened it stays mounted (hidden) so leaving the page does not stop a run or lose data.
  const [navigationMounted, setNavigationMounted] = useState(activePage === "navigation");
  useEffect(() => {
    if (activePage === "navigation") setNavigationMounted(true);
  }, [activePage]);

  const [backendOnline, setBackendOnline] =
    useState(false);

  const [robots, setRobots] = useState([]);
  const [tasks, setTasks] = useState([]);
  const [alerts, setAlerts] = useState([]);
  const [operator, setOperator] = useState(null);
  const [amrLiveOnline, setAmrLiveOnline] = useState(false);
  const [navRefPath, setNavRefPath] = useState(null);


  useEffect(() => {
    let loadedOnce = false;

    async function loadShellMetrics() {
      try {
        const [
          robots,
          tasks,
          alerts,
          operators,
        ] = await Promise.all([
          getRobots(),
          getTasks(),
          getAlerts(),
          getOperators(),
        ]);


        setRobots(robots);
        setTasks(tasks);
        setAlerts(alerts);
        setOperator(operators[0] ?? null);

        const amr = robots.find((r) => r.robot_type === "AMR");
        const [rosRes, telRes] = await Promise.allSettled([
          getRosState(),
          amr ? getAmrHardwareTelemetry(amr.id, "HARDWARE") : Promise.resolve(null),
        ]);
        const rosOk = rosRes.status === "fulfilled" && Boolean(rosRes.value?.bridge_online);
        const telOk = telRes.status === "fulfilled" && telRes.value?.state === "ONLINE";
        setAmrLiveOnline(rosOk || telOk);


        setBackendOnline(true);
        loadedOnce = true;
      } catch (error) {
        console.error(
          "Không thể tải trạng thái hệ thống:",
          error
        );

        setBackendOnline(false);
      }
    }


    loadShellMetrics();

    const unsubscribe = subscribeRealtime((message) => {
      if (
        message.type ===
        "ROBOT_STATUS_UPDATED"
      ) {
        replaceItem(setRobots, message.data);
      }

      if (message.type === "TASK_UPDATED") {
        replaceItem(setTasks, message.data);
      }

      if (message.type === "ALERT_UPDATED") {
        replaceItem(setAlerts, message.data);
      }

      if (message.type === "SLAM_STATUS_UPDATED") {
        setAmrLiveOnline(Boolean(message.data?.bridge_online));
      }

      if (
        message.type === "AMR_HARDWARE_TELEMETRY_UPDATED"
        && message.data?.source === "HARDWARE"
      ) {
        if (message.data?.state === "ONLINE") {
          setAmrLiveOnline(true);
        }
      }
    });

    const unsubscribeStatus =
      subscribeRealtimeStatus((online, isReconnect) => {
        setBackendOnline(online);

        if (online && (!loadedOnce || isReconnect)) {
          loadShellMetrics();
        }
      });
    const disconnect = connectRealtime();

    return () => {
      unsubscribe();
      unsubscribeStatus();
      disconnect();
    };
  }, []);


  const shellMetrics = useMemo(() => {
    const isRobotOnline = (robot) => (
      robot.robot_type === "AMR"
        ? (amrLiveOnline || Boolean(robot.status?.online))
        : Boolean(robot.status?.online)
    );
    return {
      totalRobots: robots.length,

      activeRobots: robots.filter(isRobotOnline).length,

      idleRobots: robots.filter(
        (robot) =>
          isRobotOnline(robot) &&
          (robot.status?.state === "IDLE" || robot.status?.state === "UNKNOWN")
      ).length,

      activeTasks: tasks.filter(
        (task) =>
          !TERMINAL_TASK_STATUSES.has(task.status) &&
          task.status !== "WAITING"
      ).length,

      alerts: alerts.filter(
        (alert) => alert.status !== "RESOLVED"
      ).length,
    };
  }, [robots, tasks, alerts, amrLiveOnline]);


  useEffect(() => {
    const restore = () => { setNavigation(readNavigation()); setSidebarOpen(false); };
    window.addEventListener('popstate', restore);
    return () => window.removeEventListener('popstate', restore);
  }, []);

  const handleNavigate = (page, robotCode = null) => {
    if (!window.dispatchEvent(new Event("planning:before-leave", { cancelable: true }))) return;
    const url = new URL(window.location.href);
    url.searchParams.set('page', page);
    if (page === 'robots' && robotCode) url.searchParams.set('robot', robotCode);
    else url.searchParams.delete('robot');
    if (url.href !== window.location.href) window.history.pushState(null, '', url);
    setNavigation({ page, robotCode: page === 'robots' ? robotCode : null });
    setSidebarOpen(false);
  };


  return (
    <div className="app-shell">
      <Header
        metrics={shellMetrics}
        backendOnline={backendOnline}
        operator={operator}
        onNavigate={handleNavigate}
        onMenuToggle={() =>
          setSidebarOpen(
            (value) => !value
          )
        }
      />


      <div className="app-body">
        <Sidebar
          open={sidebarOpen}
          activePage={activePage}
          alertCount={
            shellMetrics.alerts
          }
          onNavigate={
            handleNavigate
          }
        />


        {sidebarOpen && (
          <button
            className="sidebar-backdrop"
            type="button"
            aria-label="Đóng menu"
            onClick={() =>
              setSidebarOpen(false)
            }
          />
        )}


        {activePage === "dashboard" && (
          <main className="dashboard-grid">
            <section className="dashboard-main-column" aria-label="Robot và bản đồ">
              <RobotStatus onRobotDetails={(code) => handleNavigate('robots', code)} />
              <WarehouseMap />
              <ActiveTasks operatorId={operator?.id ?? null} />
            </section>

            <section className="dashboard-side-column" aria-label="Cảnh báo và nhật ký">
              <DashboardSidePanel
                operatorId={operator?.id ?? null}
                onNavigate={handleNavigate}
              />
            </section>
          </main>
        )}

        {activePage === "tasks" && (
          <main className="page-content">
            <Tasks operatorId={operator?.id ?? null} />
          </main>
        )}

        {activePage === "inventory" && (
          <main className="page-content">
            <MapProducts view="catalog" />
          </main>
        )}

        {activePage === "map-products" && (
          <main className="page-content">
            <MapProducts view="map" />
          </main>
        )}

        {activePage === "robots" && (
          <main className="page-content">
            <Robots backendOnline={backendOnline} selectedRobotCode={navigation.robotCode}
              operatorId={operator?.id ?? null} onNavigate={handleNavigate}
              onSelectRobot={(code) => handleNavigate('robots', code)} />
          </main>
        )}

        {navigationMounted && (
          <main className="page-content"
            style={activePage === "navigation" ? undefined : { display: "none" }}
            aria-hidden={activePage !== "navigation"}>
            <div className="page-shell navigation-page">
              <PageHeader
                title="Điều hướng & kiểm thử"
                description="Gửi AMR-01 tới một trạm, chạy các vòng kiểm thử Nav2 và xem báo cáo sai số."
              />
              <div className="navigation-layout">
                <div className="navigation-map">
                  {/* Only the panel (run state) stays mounted while hidden; the map polls and
                      redraws its canvas, so it is unmounted off-page (Dashboard has its own). */}
                  {activePage === "navigation" && <WarehouseMap referencePath={navRefPath} />}
                </div>
                <div className="navigation-controls">
                  <NavigationPanel onReferencePathChange={setNavRefPath} />
                </div>
              </div>
            </div>
          </main>
        )}

        {activePage === "ai-testing" && (
          <main className="page-content">
            <AiRecognition />
          </main>
        )}

        {activePage === "alerts" && (
          <main className="page-content">
            <Alerts operatorId={operator?.id ?? null} />
          </main>
        )}

        {activePage === "history" && (
          <main className="page-content">
            <History />
          </main>
        )}
      </div>
    </div>
  );
}
