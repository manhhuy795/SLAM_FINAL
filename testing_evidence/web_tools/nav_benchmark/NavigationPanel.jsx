import { useEffect, useMemo, useRef, useState } from "react";

import {
  cancelNavigation,
  getLocations,
  getMapSession,
  getNavBenchmarkChartUrl,
  getNavBenchmarkCsvUrl,
  getNavBenchmarkReports,
  getNavigationStatus,
  getRosMap,
  getRosPose,
  sendNavigationGoal,
  submitNavBenchmarkReport,
} from "../../../services/api";
import {
  subscribeRealtime,
  subscribeRealtimeStatus,
} from "../../../services/realtime";
import { isWorldPointInMap } from "../../map/transforms/slamMap";
import { formatIsoHcm, measureArrival, measurementPayload } from "./arrivalMeasurement";
import useRealMaps from "../../map/useRealMaps";
import { buildStationRoutes, isArenaMap } from "../../map/realMapStations";
import RealMapCard from "./RealMapCard";


const ACTIVE_STATES = new Set(["SENDING", "NAVIGATING"]);

// Sa bàn kho WAREHOUSE_ROUNDED_1455_1625 — tọa độ đo thực tế trên bản đồ localization cố định (LIDAR_X=0.0)
const WAREHOUSE_ROUTES = [
  {
    id: "TO_CENTER",
    label: "HOME → CENTER (+)",
    badge: "(0.91, -0.09)",
    waypoints: [
      { label: "CENTER (+)", x: 0.91, y: -0.09, yaw: 0.0 },
    ],
  },
  {
    id: "TO_DE_DO_1",
    label: "→ DE_DO_1 (Kệ Trên · ELECTRONIC)",
    badge: "(1.78, -0.12)",
    waypoints: [
      { label: "DE_DO_1", x: 1.78, y: -0.12, yaw: 0.0 },
    ],
  },
  {
    id: "TO_DE_DO_2",
    label: "→ DE_DO_2 (Kệ Trái · MECHANICAL)",
    badge: "(0.99, 0.69)",
    waypoints: [
      { label: "DE_DO_2", x: 0.99, y: 0.69, yaw: 1.57 },
    ],
  },
  {
    id: "TO_DE_DO_3",
    label: "→ DE_DO_3 (Kệ Phải · TOOL)",
    badge: "(0.87, -0.87)",
    waypoints: [
      { label: "DE_DO_3", x: 0.87, y: -0.87, yaw: -1.57 },
    ],
  },
  {
    id: "TO_HOME",
    label: "Về HOME",
    badge: "(0.06, -0.04)",
    waypoints: [
      { label: "HOME", x: 0.06, y: -0.04, yaw: 3.14 },
    ],
  },
  {
    id: "LOOP_4",
    label: "Vòng thuận 4 kệ (2→1→3→HOME)",
    badge: "Đủ vòng",
    isLoop: true,
    waypoints: [
      { label: "DE_DO_2", x: 0.99, y: 0.69, yaw: 0.0 },
      { label: "DE_DO_1", x: 1.78, y: -0.12, yaw: -1.57 },
      { label: "DE_DO_3", x: 0.87, y: -0.87, yaw: 3.14 },
      { label: "HOME", x: 0.06, y: -0.04, yaw: 0.0 },
    ],
  },
  {
    id: "LOOP_4_REV",
    label: "Vòng ngược 4 kệ (3→1→2→HOME)",
    badge: "Ngược chiều",
    isLoop: true,
    waypoints: [
      { label: "DE_DO_3", x: 0.87, y: -0.87, yaw: 0.0 },
      { label: "DE_DO_1", x: 1.78, y: -0.12, yaw: 1.57 },
      { label: "DE_DO_2", x: 0.99, y: 0.69, yaw: 3.14 },
      { label: "HOME", x: 0.06, y: -0.04, yaw: 0.0 },
    ],
  },
  {
    id: "LOOP_CROSS",
    label: "Chữ thập qua CENTER (C→1→C→2→C→3→HOME)",
    badge: "Stress CENTER",
    isLoop: true,
    waypoints: [
      { label: "CENTER", x: 0.91, y: -0.09, yaw: 0.0 },
      { label: "DE_DO_1", x: 1.78, y: -0.12, yaw: 3.14 },
      { label: "CENTER", x: 0.91, y: -0.09, yaw: 1.57 },
      { label: "DE_DO_2", x: 0.99, y: 0.69, yaw: -1.57 },
      { label: "CENTER", x: 0.91, y: -0.09, yaw: -1.57 },
      { label: "DE_DO_3", x: 0.87, y: -0.87, yaw: 3.14 },
      { label: "HOME", x: 0.06, y: -0.04, yaw: 0.0 },
    ],
  },
  {
    id: "LOOP_ZIGZAG_2_3",
    label: "Đảo chéo kệ 2 ↔ kệ 3 (2→3→2→HOME)",
    badge: "Xoay 180°",
    isLoop: true,
    waypoints: [
      { label: "DE_DO_2", x: 0.99, y: 0.69, yaw: -1.57 },
      { label: "DE_DO_3", x: 0.87, y: -0.87, yaw: 1.57 },
      { label: "DE_DO_2", x: 0.99, y: 0.69, yaw: 3.14 },
      { label: "HOME", x: 0.06, y: -0.04, yaw: 0.0 },
    ],
  },
  {
    id: "LOOP_SHUTTLE_1",
    label: "Trục dọc HOME ↔ kệ 1 (1→HOME)",
    badge: "Trục dài",
    isLoop: true,
    waypoints: [
      { label: "DE_DO_1", x: 1.78, y: -0.12, yaw: 3.14 },
      { label: "HOME", x: 0.06, y: -0.04, yaw: 0.0 },
    ],
  },
  {
    id: "LOOP_TRIANGLE",
    label: "Tam giác 3 kệ (C→2→3→1→HOME)",
    badge: "Cua chéo",
    isLoop: true,
    waypoints: [
      { label: "CENTER", x: 0.91, y: -0.09, yaw: 1.57 },
      { label: "DE_DO_2", x: 0.99, y: 0.69, yaw: -1.57 },
      { label: "DE_DO_3", x: 0.87, y: -0.87, yaw: 0.5 },
      { label: "DE_DO_1", x: 1.78, y: -0.12, yaw: 3.14 },
      { label: "HOME", x: 0.06, y: -0.04, yaw: 0.0 },
    ],
  },
];

const SUITE_ALL_STAGES = [
  { id: "LOOP_4", shortName: "Thuận 4 kệ", reps: 3 },
  { id: "LOOP_4_REV", shortName: "Ngược 4 kệ", reps: 3 },
  { id: "LOOP_CROSS", shortName: "Chữ thập (+)", reps: 3 },
  { id: "LOOP_ZIGZAG_2_3", shortName: "Đảo chéo 2↔3", reps: 3 },
  { id: "LOOP_SHUTTLE_1", shortName: "Trục dọc 1↔HOME", reps: 3 },
  { id: "LOOP_TRIANGLE", shortName: "Tam giác 3 kệ", reps: 3 },
];

function buildCombinedSuiteWaypoints(routes, stages) {
  const byId = new Map(routes.map((r) => [r.id, r]));
  const waypoints = [];
  for (const stage of stages) {
    const src = byId.get(stage.id);
    if (!src) continue;
    for (let rep = 1; rep <= stage.reps; rep += 1) {
      for (const pt of src.waypoints) {
        waypoints.push({
          ...pt,
          stage: `${stage.shortName} (${rep}/${stage.reps})`,
        });
      }
    }
  }
  return waypoints;
}

const SUITE_ALL_WAYPOINTS = buildCombinedSuiteWaypoints(WAREHOUSE_ROUTES, SUITE_ALL_STAGES);
// One pass of every test (1/3 of the full benchmark): the quick check after a tuning change.
const SUITE_ALL_X1_STAGES = SUITE_ALL_STAGES.map((stage) => ({ ...stage, reps: 1 }));
const SUITE_ALL_X1_WAYPOINTS = buildCombinedSuiteWaypoints(WAREHOUSE_ROUTES, SUITE_ALL_X1_STAGES);

WAREHOUSE_ROUTES.push({
  id: "SUITE_ALL_X1",
  label: `Trọn bộ 6 bài × 1 lần (${SUITE_ALL_X1_WAYPOINTS.length} chặng)`,
  badge: "Quick check",
  isLoop: false,
  isSuite: true,
  stages: SUITE_ALL_X1_STAGES,
  waypoints: SUITE_ALL_X1_WAYPOINTS,
});

WAREHOUSE_ROUTES.push({
  id: "SUITE_ALL_X3",
  label: `Trọn bộ 6 bài × 3 lần (${SUITE_ALL_WAYPOINTS.length} chặng)`,
  badge: "Full benchmark",
  isLoop: false,
  isSuite: true,
  stages: SUITE_ALL_STAGES,
  waypoints: SUITE_ALL_WAYPOINTS,
});

const REPEAT_OPTIONS = [1, 3, 5, 10];


export default function NavigationPanel({ onReferencePathChange } = {}) {
  const [mapSession,setMapSession]=useState(null);
  const [mode, setMode] = useState("WAREHOUSE");
  const [warehouseRouteId, setWarehouseRouteId] = useState("TO_CENTER");
  const [locations, setLocations] = useState([]);
  const [selectedLocationId, setSelectedLocationId] = useState("");
  const [manualValues, setManualValues] = useState({
    x: "0.6",
    y: "0.0",
    yaw: "0.0",
  });
  const [squareSide, setSquareSide] = useState("1.0");
  const [lForward, setLForward] = useState("1.0");
  const [lRight, setLRight] = useState("0.6");
  const [repeatCount, setRepeatCount] = useState(5);
  const [squareRun, setSquareRun] = useState({
    active: false,
    index: -1,
    lap: 0,
    totalLaps: 1,
    completedLaps: 0,
    outcome: null,
    lastCommandId: null,
  });
  const squareTimerRef = useRef(null);
  const runCancelledRef = useRef(false);
  // The run lives in this component's state: a reload (F5) or closing the tab loses it and the
  // robot stops after its current goal. Ask the browser to confirm while a run is active.
  useEffect(() => {
    if (!squareRun.active) return undefined;
    const warn = (event) => {
      event.preventDefault();
      event.returnValue = "";
    };
    window.addEventListener("beforeunload", warn);
    return () => window.removeEventListener("beforeunload", warn);
  }, [squareRun.active]);
  // Laps finished while waiting for the next leg's timer, and recoveries summed per command.
  const pendingCompletedRef = useRef(0);
  const runRecoveriesRef = useRef({ total: 0, counted: new Set() });
  const latestPoseRef = useRef(null);
  const loggedCommandIdsRef = useRef(new Set());
  const [arrivalLogs, setArrivalLogs] = useState([]);
  const arrivalLogsRef = useRef([]);
  // Arrival rows still being measured (pose fetch); the auto-report waits for them.
  const runSessionRef = useRef(null);
  const [benchmarkReport, setBenchmarkReport] = useState(null);
  const [savedReports, setSavedReports] = useState([]);
  const [reportBusy, setReportBusy] = useState(false);
  const [reportError, setReportError] = useState(null);
  const [copiedCsv, setCopiedCsv] = useState(false);
  const [map, setMap] = useState(null);
  const [status, setStatus] = useState(null);
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState(null);

  const parsedSquareSide = parseCoordinate(squareSide);
  const squareSideValid = Number.isFinite(parsedSquareSide) && parsedSquareSide >= 0.2 && parsedSquareSide <= 3.0;
  const parsedLForward = parseCoordinate(lForward);
  const parsedLRight = parseCoordinate(lRight);
  const lShapeValid = Number.isFinite(parsedLForward) && parsedLForward >= 0.2 && parsedLForward <= 3.0
    && Number.isFinite(parsedLRight) && parsedLRight >= 0.2 && parsedLRight <= 3.0;
  const realMaps = useRealMaps();
  const activeMapName = realMaps.activeMapName;
  const onArenaMap = isArenaMap(activeMapName);
  // warehouse_arena keeps the 6 historical tests (+ custom stations); other maps get
  // one route per station plus "all stations" tours (x N laps / x 3 benchmark suite).
  const warehouseRoutes = useMemo(() => {
    if (onArenaMap) {
      const custom = buildStationRoutes(realMaps.stations.filter((st) => !st.builtin), { includeTours: false });
      return custom.length ? [...WAREHOUSE_ROUTES, ...custom] : WAREHOUSE_ROUTES;
    }
    const routes = buildStationRoutes(realMaps.stations);
    return routes.length ? routes : WAREHOUSE_ROUTES.filter((r) => r.id === "TO_HOME");
  }, [onArenaMap, realMaps.stations]);
  const selectedWarehouseRoute = useMemo(
    () => warehouseRoutes.find((r) => r.id === warehouseRouteId) ?? warehouseRoutes[0],
    [warehouseRoutes, warehouseRouteId],
  );
  const routeWaypoints = useMemo(() => {
    if (mode === "WAREHOUSE") {
      const cur = status?.current_pose;
      const pts = selectedWarehouseRoute.waypoints;
      if (
        pts.length > 1
        && pts[0].skipIfNear
        && cur
        && Number.isFinite(cur.x)
        && Number.isFinite(cur.y)
        && Math.hypot(cur.x - pts[0].x, cur.y - pts[0].y) < 0.30
      ) {
        return pts.slice(1);
      }
      return pts;
    }
    if (mode === "L_SHAPE") {
      const fx = lShapeValid ? Number(parsedLForward.toFixed(2)) : 1.0;
      const ry = lShapeValid ? Number(parsedLRight.toFixed(2)) : 0.6;
      return [
        { label: "Đoạn 1 (Tiến)", x: fx, y: 0.0, yaw: 0.0 },
        { label: "Đoạn 2 (Rẽ phải)", x: fx, y: -ry, yaw: -1.57 },
      ];
    }
    const s = squareSideValid ? Number(parsedSquareSide.toFixed(2)) : 1.0;
    return [
      { label: "Đỉnh 1", x: s, y: 0.0, yaw: 0.0 },
      { label: "Đỉnh 2", x: s, y: -s, yaw: -1.57 },
      { label: "Đỉnh 3", x: 0.0, y: -s, yaw: 3.14 },
      { label: "Đỉnh 4 (Home)", x: 0.0, y: 0.0, yaw: 0.0 },
    ];
  }, [mode, selectedWarehouseRoute, status?.current_pose, parsedSquareSide, squareSideValid, parsedLForward, parsedLRight, lShapeValid]);

  const activeLocations = useMemo(
    () => locations.filter((location) => location.is_active),
    [locations],
  );
  const selectedLocation = activeLocations.find(
    (location) => String(location.id) === selectedLocationId,
  ) ?? null;
  const values = mode === "LOCATION" && selectedLocation
    ? {
        x: String(selectedLocation.x),
        y: String(selectedLocation.y),
        yaw: String(selectedLocation.yaw),
      }
    : manualValues;
  const goal = {
    x: parseCoordinate(values.x),
    y: parseCoordinate(values.y),
    yaw: parseCoordinate(values.yaw),
  };
  const coordinatesValid = Object.values(goal).every(Number.isFinite);
  const insideMap = !map || !coordinatesValid
    || isWorldPointInMap(map, goal.x, goal.y);
  const isMultiRoute = mode === "WAREHOUSE" || mode === "SQUARE" || mode === "L_SHAPE";
  const active = ACTIVE_STATES.has(status?.state);
  const targetReady = mode === "MANUAL" || isMultiRoute || selectedLocation !== null;
  const routeValid = mode === "WAREHOUSE" ? true : (mode === "L_SHAPE" ? lShapeValid : squareSideValid);
  const routeInsideMap = mode === "WAREHOUSE"
    || !map
    || !routeValid
    || routeWaypoints.every((pt) => isWorldPointInMap(map, pt.x, pt.y));
  const validationMessage = isMultiRoute
    ? (!routeValid
      ? "Chiều dài đoạn đường phải từ 0.2 m đến 3.0 m."
      : !routeInsideMap
        ? "Một điểm trên đường ước tính nằm ngoài bản đồ SLAM hiện tại."
        : null)
    : (!targetReady
      ? "Select an active location."
      : !coordinatesValid
        ? "Coordinates must be finite."
        : !insideMap
          ? "Goal is outside the current SLAM map."
          : null);
  const navigateDisabled = busy
    || active
    || squareRun.active
    || (mapSession?.enabled && !mapSession.ready)
    || status?.nav2_online !== true
    || validationMessage !== null;

  async function load() {
    const [nextStatus, nextLocations, nextMap, nextPose] = await Promise.all([
      getNavigationStatus(),
      getLocations(),
      getRosMap(),
      getRosPose().catch(() => null),
    ]);
    setStatus(nextStatus);
    setLocations(nextLocations);
    setMap(nextMap);
    if (nextPose && Number.isFinite(nextPose.x) && Number.isFinite(nextPose.y)) {
      latestPoseRef.current = nextPose;
    }
    if (nextStatus?.command_id != null && (nextStatus.state === "SUCCEEDED" || nextStatus.state === "FAILED")) {
      loggedCommandIdsRef.current.add(nextStatus.command_id);
    }
    setSelectedLocationId((current) => (
      nextLocations.some(
        (location) => location.is_active && String(location.id) === current,
      ) ? current : ""
    ));
  }

  useEffect(() => {
    getMapSession().then(setMapSession).catch(()=>{});
    load().catch((err) => setError(err.message));

    const unsubscribe = subscribeRealtime((message) => {
      if (message.type === "MAP_SESSION_UPDATED") setMapSession(message.data);
      if (message.type === "NAVIGATION_STATUS_UPDATED") {
        setStatus(message.data);
      }
      if (message.type === "SLAM_MAP_UPDATED") {
        setMap(message.data);
      }
      if (message.type === "ROBOT_POSE_UPDATED" && message.data) {
        latestPoseRef.current = message.data;
      }
    });
    const unsubscribeStatus = subscribeRealtimeStatus(
      (online, isReconnect) => {
        if (online && isReconnect) {
          load().catch((err) => setError(err.message));
        }
      },
    );

    return () => {
      unsubscribe();
      unsubscribeStatus();
      if (squareTimerRef.current) {
        window.clearTimeout(squareTimerRef.current);
      }
    };
  }, []);

  useEffect(() => {
    if (!onReferencePathChange) return;
    if (isMultiRoute && routeValid) {
      onReferencePathChange([
        { x: 0.0, y: 0.0, frame_id: "map" },
        ...routeWaypoints.map((pt) => ({ x: pt.x, y: pt.y, frame_id: "map" })),
      ]);
      return;
    }
    if (mode === "MANUAL" && coordinatesValid) {
      onReferencePathChange([
        { x: 0.0, y: 0.0, frame_id: "map" },
        { x: goal.x, y: goal.y, frame_id: "map" },
      ]);
      return;
    }
    onReferencePathChange(null);
  }, [onReferencePathChange, isMultiRoute, routeValid, routeWaypoints, mode, coordinatesValid, goal.x, goal.y]);

  useEffect(() => {
    arrivalLogsRef.current = arrivalLogs;
  }, [arrivalLogs]);

  useEffect(() => {
    let activeFlag = true;
    getNavBenchmarkReports(8)
      .then((res) => {
        if (!activeFlag) return;
        const list = Array.isArray(res?.reports) ? res.reports : [];
        setSavedReports(list);
        if (list.length > 0) {
          setBenchmarkReport((prev) => prev ?? list[0]);
        }
      })
      .catch(() => {});
    return () => {
      activeFlag = false;
    };
  }, []);

  const liveMetrics = useMemo(() => computeLiveArrivalMetrics(arrivalLogs), [arrivalLogs]);

  async function generateBenchmarkReport(rowsSource, meta = {}) {
    const source = Array.isArray(rowsSource) ? rowsSource : [];
    if (source.length === 0) return;
    setReportBusy(true);
    setReportError(null);
    try {
      const payload = {
        route_id: meta.routeId || (mode === "WAREHOUSE" ? selectedWarehouseRoute.id : mode),
        route_label: meta.routeLabel || (mode === "WAREHOUSE" ? selectedWarehouseRoute.label : mode),
        outcome: meta.outcome || "MANUAL_EXPORT",
        tolerance_cm: 6.0,
        started_at: meta.startedAt || source.find((r) => r.wallTime)?.wallTime || null,
        ended_at: formatIsoHcm(),
        run_config: [...source].reverse().find((r) => r.runConfig)?.runConfig || null,
        map_name: activeMapName || null,
        rows: source.map((r) => ({
          station: r.station,
          stage: r.stage || null,
          state: r.state || "SUCCEEDED",
          target_x: Number.isFinite(r.tx) ? r.tx : null,
          target_y: Number.isFinite(r.ty) ? r.ty : null,
          actual_x: Number.isFinite(r.ax) ? r.ax : null,
          actual_y: Number.isFinite(r.ay) ? r.ay : null,
          dx_cm: r.dxCm != null && Number.isFinite(r.dxCm) ? Number(r.dxCm.toFixed(2)) : null,
          dy_cm: r.dyCm != null && Number.isFinite(r.dyCm) ? Number(r.dyCm.toFixed(2)) : null,
          err_cm: r.errCm != null && Number.isFinite(r.errCm) ? Number(r.errCm.toFixed(2)) : null,
          time_s: r.navSec != null && Number.isFinite(r.navSec) ? Number(r.navSec.toFixed(2)) : null,
          recoveries: Number(r.recoveries) || 0,
          ...measurementPayload(r.measurement),
        })),
      };
      const report = await submitNavBenchmarkReport(payload);
      setBenchmarkReport(report);
      setSavedReports((prev) => [report, ...prev.filter((item) => item.run_id !== report.run_id)].slice(0, 10));
    } catch (err) {
      setReportError(err?.message || "Không thể xuất báo cáo biểu đồ");
    } finally {
      setReportBusy(false);
    }
  }

  useEffect(() => {
    if (!status || status.command_id == null) return;
    if (status.state !== "SUCCEEDED" && status.state !== "FAILED") return;
    if (loggedCommandIdsRef.current.has(status.command_id)) return;
    loggedCommandIdsRef.current.add(status.command_id);

    const snapStatus = status;
    const snapWaypoints = routeWaypoints;
    const snapIdx = squareRun.active ? squareRun.index : -1;
    const snapSessionId = runSessionRef.current?.id ?? null;
    // web_bridge posts SUCCEEDED only after the settled snapshot, so the pose is in the
    // status itself (status.arrival); no delayed GET /ros/pose any more.
    const m = measureArrival(snapStatus, latestPoseRef.current);
    const { tx, ty } = m;

    const idxPt = snapIdx >= 0 && snapIdx < snapWaypoints.length ? snapWaypoints[snapIdx] : null;
    const matchedPt = (idxPt && Number.isFinite(tx) && Number.isFinite(ty) && Math.hypot(idxPt.x - tx, idxPt.y - ty) < 0.02)
      ? idxPt
      : snapWaypoints.find(
        (pt) => Number.isFinite(tx) && Number.isFinite(ty) && Math.hypot(pt.x - tx, pt.y - ty) < 0.02,
      );
    const stationLabel = matchedPt?.label
      || (Number.isFinite(tx) && Number.isFinite(ty) ? `(${tx.toFixed(2)}, ${ty.toFixed(2)})` : `CMD #${snapStatus.command_id}`);

    const row = {
      id: snapStatus.command_id,
      runSessionId: snapSessionId,
      time: new Date().toLocaleTimeString(),
      wallTime: m.measurement.wall_time,
      station: stationLabel,
      stage: matchedPt?.stage ?? null,
      state: snapStatus.state,
      tx,
      ty,
      ax: m.ax,
      ay: m.ay,
      dxCm: m.dxCm,
      dyCm: m.dyCm,
      errCm: m.errCm,
      navSec: Number.isFinite(Number(snapStatus.navigation_time)) ? Number(snapStatus.navigation_time) : null,
      recoveries: snapStatus.number_of_recoveries ?? 0,
      poseSource: m.poseSource,
      measurement: m.measurement,
      runConfig: m.runConfig,
    };
    // Update the ref now (not after the next render) so the auto-report sees this row.
    arrivalLogsRef.current = [...arrivalLogsRef.current.slice(-299), row];
    setArrivalLogs((prev) => [...prev.slice(-299), row]);
  }, [status, routeWaypoints, squareRun.active, squareRun.index]);

  useEffect(() => {
    if (squareRun.active || !squareRun.outcome) return;
    const session = runSessionRef.current;
    if (!session || session.submitted) return;
    let cancelled = false;
    const timer = window.setTimeout(() => {
      // Arrival rows are appended synchronously when the terminal status arrives.
      if (cancelled || session.submitted) return;
      session.submitted = true;
      const sessionRows = arrivalLogsRef.current.filter((row) => row.runSessionId === session.id);
      const rowsToSend = sessionRows.length > 0 ? sessionRows : arrivalLogsRef.current;
      if (rowsToSend.length > 0) {
        generateBenchmarkReport(rowsToSend, {
          routeId: session.routeId,
          routeLabel: session.routeLabel,
          outcome: squareRun.outcome,
          startedAt: session.startedAt,
        });
      }
    }, 550);
    return () => {
      cancelled = true;
      window.clearTimeout(timer);
    };
  }, [squareRun.active, squareRun.outcome]);

  useEffect(() => {
    if (!squareRun.active) return;
    if (squareRun.lastCommandId != null && status?.command_id !== squareRun.lastCommandId) {
      return;
    }
    if (status?.state === "SUCCEEDED") {
      const rec = runRecoveriesRef.current;
      if (status.command_id != null && !rec.counted.has(status.command_id)) {
        rec.counted.add(status.command_id);
        rec.total += Number(status.number_of_recoveries) || 0;
      }
      const nextIndex = squareRun.index + 1;
      const finishedLap = nextIndex >= routeWaypoints.length;
      if (finishedLap && squareRun.lap >= squareRun.totalLaps) {
        setSquareRun((prev) => ({
          ...prev,
          active: false,
          index: routeWaypoints.length,
          completedLaps: prev.totalLaps,
          recoveries: rec.total,
          outcome: "COMPLETED",
          lastCommandId: null,
        }));
        return;
      }
      const targetIndex = finishedLap ? 0 : nextIndex;
      const targetLap = finishedLap ? squareRun.lap + 1 : squareRun.lap;
      const nextCompleted = finishedLap ? squareRun.lap : squareRun.completedLaps;
      const pauseMs = finishedLap ? 1000 : 800;
      pendingCompletedRef.current = nextCompleted;

      squareTimerRef.current = window.setTimeout(async () => {
        if (runCancelledRef.current) return;
        const nextPt = routeWaypoints[targetIndex];
        try {
          const nextStatus = await sendNavigationGoal({
            x: nextPt.x,
            y: nextPt.y,
            yaw: nextPt.yaw,
          });
          if (runCancelledRef.current) {
            // CANCEL arrived while this goal was in flight: the backend now has a live goal, stop it.
            try {
              setStatus(await cancelNavigation());
            } catch (cancelErr) {
              setError(cancelErr.message);
            }
            return;
          }
          setStatus(nextStatus);
          setSquareRun((prev) => ({
            ...prev,
            active: true,
            index: targetIndex,
            lap: targetLap,
            completedLaps: nextCompleted,
            recoveries: rec.total,
            outcome: null,
            lastCommandId: nextStatus?.command_id ?? null,
          }));
        } catch (err) {
          if (runCancelledRef.current) return;
          setError(err.message);
          setSquareRun((prev) => ({
            ...prev,
            active: false,
            index: targetIndex,
            lap: targetLap,
            completedLaps: nextCompleted,
            recoveries: rec.total,
            outcome: "ERROR",
            lastCommandId: null,
          }));
        }
      }, pauseMs);
      return () => {
        if (squareTimerRef.current) window.clearTimeout(squareTimerRef.current);
      };
    }
    if (status?.state === "FAILED" || status?.state === "CANCELLED" || status?.state === "REJECTED") {
      setSquareRun((prev) => ({
        ...prev,
        active: false,
        recoveries: runRecoveriesRef.current.total + (Number(status.number_of_recoveries) || 0),
        outcome: status.state,
        lastCommandId: null,
      }));
    }
  }, [
    status?.state,
    status?.command_id,
    squareRun.active,
    squareRun.index,
    squareRun.lap,
    squareRun.totalLaps,
    squareRun.completedLaps,
    squareRun.lastCommandId,
    routeWaypoints,
  ]);

  async function handleSend(event) {
    event.preventDefault();
    if (validationMessage) {
      setError(validationMessage);
      return;
    }

    setBusy(true);
    setError(null);
    runCancelledRef.current = false;
    pendingCompletedRef.current = 0;
    runRecoveriesRef.current = { total: 0, counted: new Set() };
    try {
      if (isMultiRoute) {
        const totalLaps = (mode === "WAREHOUSE" && selectedWarehouseRoute.isLoop)
          ? Math.max(1, Number(repeatCount) || 1)
          : 1;
        const routeId = mode === "WAREHOUSE" ? selectedWarehouseRoute.id : mode;
        const routeLabel = mode === "WAREHOUSE"
          ? (selectedWarehouseRoute.isLoop ? `${selectedWarehouseRoute.label} (${totalLaps} vòng)` : selectedWarehouseRoute.label)
          : mode;
        runSessionRef.current = {
          id: Date.now(),
          routeId,
          routeLabel,
          startedAt: formatIsoHcm(),
          submitted: false,
        };
        setReportError(null);
        const first = routeWaypoints[0];
        const nextStatus = await sendNavigationGoal({
          x: first.x,
          y: first.y,
          yaw: first.yaw,
        });
        setStatus(nextStatus);
        setSquareRun({
          active: true,
          index: 0,
          lap: 1,
          totalLaps,
          completedLaps: 0,
          outcome: null,
          lastCommandId: nextStatus?.command_id ?? null,
        });
      } else {
        setStatus(await sendNavigationGoal({
          ...goal,
          ...(mode === "LOCATION" ? { location_id: selectedLocation.id } : {}),
        }));
      }
    } catch (err) {
      setError(err.message);
      setSquareRun({
        active: false,
        index: -1,
        lap: 0,
        totalLaps: 1,
        completedLaps: 0,
        outcome: "ERROR",
        lastCommandId: null,
      });
    } finally {
      setBusy(false);
    }
  }

  async function handleCancel() {
    runCancelledRef.current = true;
    if (squareTimerRef.current) {
      window.clearTimeout(squareTimerRef.current);
      squareTimerRef.current = null;
    }
    setSquareRun((prev) => ({
      ...prev,
      active: false,
      // A lap that finished during the inter-leg pause still counts.
      completedLaps: prev.active ? Math.max(prev.completedLaps, pendingCompletedRef.current) : prev.completedLaps,
      recoveries: runRecoveriesRef.current.total,
      outcome: "CANCELLED",
      lastCommandId: null,
    }));
    // Between legs no goal is live (backend would answer 409); an in-flight send cancels itself.
    if (!active) return;
    setBusy(true);
    setError(null);
    try {
      setStatus(await cancelNavigation());
    } catch (err) {
      setError(err.message);
    } finally {
      setBusy(false);
    }
  }

  const showGoalMetrics = status?.state && !["IDLE", "CANCELLED"].includes(status.state);
  const currentGoal = showGoalMetrics ? status?.goal : null;
  const displayedDistance = showGoalMetrics ? status?.distance_remaining : null;

  return (
    <section className="panel navigation-panel">
      <div className="section-header">
        <div className="section-title-group">
          <h2>Điều hướng Nav2</h2>
        </div>
        <span className={`online-badge ${status?.nav2_online ? "" : "online-badge--offline"}`}>
          Nav2 {status?.nav2_online ? "sẵn sàng" : "ngoại tuyến"}
        </span>
      </div>

      {(error || status?.error_message) && (
        <div className="map-error">{error || status.error_message}</div>
      )}

      <div className="navigation-status-grid">
        <span>Trạng thái <strong>{status?.state ?? "IDLE"}</strong></span>
        <span>Đích x <strong>{formatNumber(currentGoal?.x)}</strong></span>
        <span>Đích y <strong>{formatNumber(currentGoal?.y)}</strong></span>
        <span>Hướng <strong>{formatNumber(currentGoal?.yaw)}</strong></span>
        <span>Còn lại (m) <strong>{formatNumber(displayedDistance)}</strong></span>
      </div>

      <RealMapCard realMaps={realMaps} disabled={active || squareRun.active || busy} />

      <div className="navigation-mode-switch" aria-label="Navigation goal mode">
        {[
          { id: "WAREHOUSE", label: onArenaMap ? "Trạm trên sa bàn" : `Trạm của map ${activeMapName}` },
          { id: "MANUAL", label: "Nhập tọa độ (x, y)" },
        ].map((item) => (
          <button
            key={item.id}
            type="button"
            className={mode === item.id ? "navigation-mode--active" : ""}
            onClick={() => {
              setMode(item.id);
              setError(null);
            }}
            disabled={active || squareRun.active || busy}
          >
            {item.label}
          </button>
        ))}
      </div>

      <form className="navigation-form" onSubmit={handleSend}>
        {mode === "LOCATION" && (
          <label className="navigation-location-field">
            Vị trí
            <select
              value={selectedLocationId}
              onChange={(event) => {
                setSelectedLocationId(event.target.value);
                setError(null);
              }}
              disabled={active || busy}
            >
              <option value="">Chọn vị trí</option>
              {activeLocations.map((location) => (
                <option key={location.id} value={location.id}>
                  {location.code} — {location.name}
                </option>
              ))}
            </select>
          </label>
        )}

        {isMultiRoute ? (
          <>
            {mode === "WAREHOUSE" ? (
              <div className="route-picker">
                {[
                  { title: "Đi tới một trạm", routes: warehouseRoutes.filter((r) => !r.isLoop && !r.isSuite) },
                  { title: onArenaMap ? "Bài kiểm thử" : "Chạy vòng tất cả trạm của map hiện tại", routes: warehouseRoutes.filter((r) => r.isLoop || r.isSuite) },
                ].filter((group) => group.routes.length > 0).map((group) => (
                  <fieldset key={group.title} className="route-group">
                    <legend>{group.title}</legend>
                    <div className="choice-list">
                      {group.routes.map((route) => (
                        <button
                          key={route.id}
                          type="button"
                          className="choice-chip"
                          aria-pressed={route.id === selectedWarehouseRoute.id}
                          onClick={() => {
                            setWarehouseRouteId(route.id);
                            setSquareRun({
                              active: false,
                              index: -1,
                              lap: 0,
                              totalLaps: 1,
                              completedLaps: 0,
                              outcome: null,
                              lastCommandId: null,
                            });
                            setError(null);
                          }}
                          disabled={active || squareRun.active || busy}
                        >
                          {route.label}
                        </button>
                      ))}
                    </div>
                  </fieldset>
                ))}
              </div>
            ) : mode === "L_SHAPE" ? (
              <>
                <label>
                  Tiến x (m)
                  <input
                    type="number"
                    step="0.05"
                    min="0.2"
                    max="3.0"
                    value={lForward}
                    onChange={(event) => setLForward(event.target.value)}
                    disabled={active || squareRun.active || busy}
                  />
                </label>
                <label>
                  Rẽ phải y (m)
                  <input
                    type="number"
                    step="0.05"
                    min="0.2"
                    max="3.0"
                    value={lRight}
                    onChange={(event) => setLRight(event.target.value)}
                    disabled={active || squareRun.active || busy}
                  />
                </label>
              </>
            ) : (
              <label>
                Cạnh (m)
                <input
                  type="number"
                  step="0.05"
                  min="0.2"
                  max="3.0"
                  value={squareSide}
                  onChange={(event) => setSquareSide(event.target.value)}
                  disabled={active || squareRun.active || busy}
                />
              </label>
            )}
            {mode === "WAREHOUSE" && selectedWarehouseRoute.isLoop && (
              <div className="run-row">
                <span className="run-row-label">Số lần lặp</span>
                {REPEAT_OPTIONS.map((cnt) => {
                  const chosen = repeatCount === cnt;
                  return (
                    <button
                      key={`rep-${cnt}`}
                      type="button"
                      className="choice-chip choice-chip--small"
                      aria-pressed={chosen}
                      onClick={() => setRepeatCount(cnt)}
                      disabled={active || squareRun.active || busy}
                    >
                      {cnt} vòng
                    </button>
                  );
                })}
                {(squareRun.active || squareRun.outcome) && squareRun.totalLaps > 1 && (
                  <span
                    className={`run-badge run-badge--${squareRun.outcome === "COMPLETED" ? "ok" : squareRun.active ? "active" : "bad"}`}
                  >
                    {squareRun.active
                      ? `Đang chạy: Vòng ${squareRun.lap}/${squareRun.totalLaps} · Chặng ${squareRun.index + 1}/${routeWaypoints.length}`
                      : squareRun.outcome === "COMPLETED"
                        ? `Hoàn tất ${squareRun.completedLaps}/${squareRun.totalLaps} vòng · ${squareRun.recoveries ?? 0} recovery`
                        : `Dừng ở Vòng ${squareRun.lap}/${squareRun.totalLaps} · Chặng ${Math.max(1, squareRun.index + 1)} (${squareRun.outcome}) — Đạt ${squareRun.completedLaps} vòng · ${squareRun.recoveries ?? 0} recovery`}
                  </span>
                )}
              </div>
            )}
            {mode === "WAREHOUSE" && selectedWarehouseRoute.isSuite ? (
              <div className="run-progress">
                <ol className="step-list">
                  {(selectedWarehouseRoute.stages || []).map((st, sIdx) => {
                    const currentPt = squareRun.active ? routeWaypoints[squareRun.index] : null;
                    const isCurrentStage = Boolean(currentPt?.stage?.startsWith(st.shortName));
                    const stageEndIdx = routeWaypoints.reduce(
                      (acc, pt, idx) => (pt.stage?.startsWith(st.shortName) ? idx : acc),
                      -1,
                    );
                    const stageDone = stageEndIdx >= 0 && squareRun.index > stageEndIdx;
                    return (
                      <li key={st.id} className={`step ${isCurrentStage ? "step--current" : stageDone ? "step--done" : ""}`}>
                        {sIdx + 1}. {st.shortName} ×{st.reps}
                      </li>
                    );
                  })}
                </ol>
                {(squareRun.active || squareRun.outcome) && (
                  <span
                    className={`run-badge run-badge--${squareRun.outcome === "COMPLETED" ? "ok" : squareRun.active ? "active" : "bad"}`}
                  >
                    {squareRun.active
                      ? `Đang chạy: Chặng ${squareRun.index + 1}/${routeWaypoints.length} · ${routeWaypoints[squareRun.index]?.stage ?? ""} → ${routeWaypoints[squareRun.index]?.label ?? ""}`
                      : squareRun.outcome === "COMPLETED"
                        ? `Hoàn tất trọn bộ ${routeWaypoints.length}/${routeWaypoints.length} chặng (${(selectedWarehouseRoute.stages || []).length} bài × 3 lần) · ${squareRun.recoveries ?? 0} recovery`
                        : `Dừng ở Chặng ${Math.max(1, squareRun.index + 1)}/${routeWaypoints.length} (${squareRun.outcome}) · ${squareRun.recoveries ?? 0} recovery`}
                  </span>
                )}
              </div>
            ) : (
              <ol className="step-list">
                {routeWaypoints.map((pt, idx) => {
                  const done = squareRun.index > idx;
                  const current = squareRun.active && squareRun.index === idx;
                  return (
                    <li key={`${idx}-${pt.label}`} className={`step ${current ? "step--current" : done ? "step--done" : ""}`}>
                      {idx + 1}. {pt.label} ({pt.x.toFixed(2)}, {pt.y.toFixed(2)})
                    </li>
                  );
                })}
              </ol>
            )}
          </>
        ) : (
          ["x", "y", "yaw"].map((field) => (
            <label key={field}>
              {{ x: "x (m)", y: "y (m)", yaw: "Hướng (rad)" }[field]}
              <input
                type="number"
                step="0.1"
                value={values[field]}
                onChange={(event) => setManualValues((current) => ({
                  ...current,
                  [field]: event.target.value,
                }))}
                readOnly={mode === "LOCATION"}
                disabled={active || busy}
              />
            </label>
          ))
        )}

        {/* stays on screen while the route picker above scrolls */}
        <div className="navigation-actions">
          <button className="primary-button" type="submit" disabled={navigateDisabled}>
            {mode === "WAREHOUSE"
              ? (selectedWarehouseRoute.isLoop
                ? `Chạy ${repeatCount} vòng`
                : selectedWarehouseRoute.isSuite ? "Chạy trọn bộ kiểm thử" : "Gửi robot đi")
              : mode === "L_SHAPE"
                ? `Chạy chữ L (${lForward || "1.0"} m → ${lRight || "0.6"} m)`
                : mode === "SQUARE"
                  ? `Chạy hình vuông (${squareSide || "1.0"} m)`
                  : "Gửi robot đi"}
          </button>
          <button
            className="danger-outline-button"
            type="button"
            onClick={handleCancel}
            disabled={(!active && !squareRun.active) || busy}
          >
            Hủy điều hướng
          </button>
        </div>
      </form>

      {validationMessage && (
        <div className="navigation-validation">{validationMessage}</div>
      )}

      {arrivalLogs.length > 0 && liveMetrics && (
        <div className="nav-subpanel">
          <div className="nav-subpanel-header">
            <h3>Kết quả đợt chạy ({liveMetrics.total} chặng)</h3>
            <button
              type="button"
              className="secondary-button"
              disabled={reportBusy || arrivalLogs.length === 0}
              onClick={() => generateBenchmarkReport(arrivalLogs, {
                routeId: mode === "WAREHOUSE" ? selectedWarehouseRoute.id : mode,
                routeLabel: mode === "WAREHOUSE" ? selectedWarehouseRoute.label : mode,
                outcome: squareRun.active ? "IN_PROGRESS" : (squareRun.outcome || "MANUAL_EXPORT"),
              })}
            >
              {reportBusy ? "Đang vẽ biểu đồ…" : "Xuất báo cáo"}
            </button>
          </div>
          <div className="metric-grid">
            {[
              { label: "Tỷ lệ đạt", value: `${liveMetrics.succeeded}/${liveMetrics.total} (${liveMetrics.successRatePct.toFixed(1)}%)`, color: liveMetrics.failed === 0 ? "#15803d" : "#b91c1c" },
              { label: "Sai số TB", value: liveMetrics.meanErrCm != null ? `${liveMetrics.meanErrCm.toFixed(2)} cm` : "-", color: "#1d4ed8" },
              { label: "RMSE", value: liveMetrics.rmseCm != null ? `${liveMetrics.rmseCm.toFixed(2)} cm` : "-", color: "#1d4ed8" },
              { label: "P95 / Max", value: liveMetrics.maxErrCm != null ? `${liveMetrics.p95ErrCm?.toFixed(1) ?? "-"} / ${liveMetrics.maxErrCm.toFixed(1)} cm` : "-", color: liveMetrics.maxErrCm != null && liveMetrics.maxErrCm <= 6 ? "#15803d" : "#b45309" },
              { label: "Đạt ≤ 6 cm", value: `${liveMetrics.within6Count}/${liveMetrics.errCount} (${liveMetrics.within6Pct.toFixed(0)}%)`, color: "#0f766e" },
              { label: "TG TB / Tổng", value: liveMetrics.meanTimeS != null ? `${liveMetrics.meanTimeS.toFixed(1)}s / ${(liveMetrics.totalTimeS / 60).toFixed(1)}p` : "-", color: "#334155" },
              { label: "Recovery", value: `${liveMetrics.totalRecoveries} lần (${liveMetrics.zeroRecPct.toFixed(0)}% sạch)`, color: liveMetrics.totalRecoveries === 0 ? "#15803d" : "#c2410c" },
            ].map((card) => (
              <div key={card.label} className="metric-tile">
                <span>{card.label}</span>
                <strong style={{ color: card.color }}>{card.value}</strong>
              </div>
            ))}
          </div>
          {liveMetrics.byStation.length > 0 && (
            <div className="table-scroll">
              <table className="data-table data-table--compact">
                <thead>
                  <tr>
                    <th>Trạm</th>
                    <th>Số lượt</th>
                    <th>TB (cm)</th>
                    <th>RMSE (cm)</th>
                    <th>Max (cm)</th>
                    <th>TG TB</th>
                    <th>Recovery</th>
                  </tr>
                </thead>
                <tbody>
                  {liveMetrics.byStation.map((st) => (
                    <tr key={st.station}>
                      <td className="cell-strong">{st.station}</td>
                      <td>{st.succeeded}/{st.total}</td>
                      <td>{st.meanErrCm != null ? st.meanErrCm.toFixed(2) : "-"}</td>
                      <td>{st.rmseCm != null ? st.rmseCm.toFixed(2) : "-"}</td>
                      <td style={{ fontWeight: 700, color: st.maxErrCm != null && st.maxErrCm > 6 ? "#b45309" : "#15803d" }}>
                        {st.maxErrCm != null ? st.maxErrCm.toFixed(1) : "-"}
                      </td>
                      <td>{st.meanTimeS != null ? `${st.meanTimeS.toFixed(1)}s` : "-"}</td>
                      <td>{st.recoveries}</td>
                    </tr>
                  ))}
                </tbody>
              </table>
            </div>
          )}
        </div>
      )}

      {(benchmarkReport || reportBusy || reportError || savedReports.length > 0) && (
        <div className="nav-subpanel">
          <div className="nav-subpanel-header">
            <h3>Báo cáo biểu đồ</h3>
            <div className="nav-subpanel-actions">
              {savedReports.length > 1 && (
                <select
                  aria-label="Chọn báo cáo đã lưu"
                  value={benchmarkReport?.run_id || ""}
                  onChange={(e) => {
                    const picked = savedReports.find((r) => r.run_id === e.target.value);
                    if (picked) setBenchmarkReport(picked);
                  }}
                  
                >
                  {savedReports.map((r) => (
                    <option key={r.run_id} value={r.run_id}>
                      {r.run_id} ({r.overall?.succeeded ?? 0}/{r.overall?.total_legs ?? 0})
                    </option>
                  ))}
                </select>
              )}
              {benchmarkReport?.run_id && (
                <>
                  <a
                    href={getNavBenchmarkChartUrl(benchmarkReport.run_id)}
                    download={`${benchmarkReport.run_id}.png`}
                    className="secondary-button"
                   
                  >
                    Tải PNG
                  </a>
                  <a
                    href={getNavBenchmarkCsvUrl(benchmarkReport.run_id)}
                    download={`${benchmarkReport.run_id}_arrivals.csv`}
                    className="secondary-button"
                   
                  >
                    Tải CSV
                  </a>
                </>
              )}
            </div>
          </div>
          {reportBusy && (
            <div className="muted-label">
              Đang tự động gửi log về backend và xuất biểu đồ Matplotlib...
            </div>
          )}
          {reportError && (
            <div className="map-error" style={{ marginBottom: "6px" }}>{reportError}</div>
          )}
          {benchmarkReport && (
            <>
              <div className="report-meta">
                <strong>{benchmarkReport.route_label}</strong>
                {benchmarkReport.run_config?.config_label ? ` [${benchmarkReport.run_config.config_label}]` : ""}
                {" · "}{benchmarkReport.created_at} · Lưu tại: {benchmarkReport.output_dir}
              </div>
              {Array.isArray(benchmarkReport.run_config?.config_warnings) && benchmarkReport.run_config.config_warnings.length > 0 && (
                <div className="map-error" style={{ marginBottom: "6px", background: "#fffbeb", borderColor: "#f59e0b", color: "#92400e" }}>
                  <strong>Cảnh báo cấu hình:</strong> {benchmarkReport.run_config.config_warnings.join(" | ")}
                </div>
              )}
              <img
                src={`${getNavBenchmarkChartUrl(benchmarkReport.run_id)}?t=${encodeURIComponent(benchmarkReport.created_at || "")}`}
                alt={`Biểu đồ benchmark ${benchmarkReport.run_id}`}
                style={{
                  width: "100%",
                  borderRadius: "6px",
                  border: "1px solid #e5e7eb",
                  background: "#ffffff",
                  display: "block",
                }}
              />
            </>
          )}
        </div>
      )}

      {arrivalLogs.length > 0 && (
        <div className="nav-subpanel">
          <div className="nav-subpanel-header">
            <h3>Tọa độ đã tới từng trạm ({arrivalLogs.length})</h3>
            <div className="nav-subpanel-actions">
              <button
                type="button"
                className="secondary-button"
               
                onClick={() => {
                  const header = "Station,State,Target_X,Target_Y,Actual_X,Actual_Y,dX_cm,dY_cm,Err_cm,Time_s,Recoveries";
                  const rows = arrivalLogs.map((r) => [
                    r.station,
                    r.state,
                    Number.isFinite(r.tx) ? r.tx.toFixed(3) : "",
                    Number.isFinite(r.ty) ? r.ty.toFixed(3) : "",
                    Number.isFinite(r.ax) ? r.ax.toFixed(3) : "",
                    Number.isFinite(r.ay) ? r.ay.toFixed(3) : "",
                    r.dxCm != null ? r.dxCm.toFixed(1) : "",
                    r.dyCm != null ? r.dyCm.toFixed(1) : "",
                    r.errCm != null ? r.errCm.toFixed(1) : "",
                    r.navSec != null ? r.navSec.toFixed(2) : "",
                    r.recoveries,
                  ].join(","));
                  navigator.clipboard?.writeText([header, ...rows].join("\n")).catch(() => {});
                  setCopiedCsv(true);
                  window.setTimeout(() => setCopiedCsv(false), 1500);
                }}
              >
                {copiedCsv ? "Đã copy CSV!" : "Copy CSV"}
              </button>
              <button
                type="button"
                className="secondary-button"
               
                onClick={() => setArrivalLogs([])}
              >
                Xóa bảng
              </button>
            </div>
          </div>
          <div className="table-scroll">
            <table className="data-table data-table--compact">
              <thead>
                <tr>
                  <th>Trạm</th>
                  <th>Mục tiêu (X, Y)</th>
                  <th>Thực tế (X, Y)</th>
                  <th>Lệch ΔX / ΔY</th>
                  <th>Sai số</th>
                  <th>TG</th>
                </tr>
              </thead>
              <tbody>
                {arrivalLogs.map((row, idx) => {
                  const errColor = row.errCm == null
                    ? "#6b7280"
                    : row.errCm <= 6
                      ? "#15803d"
                      : row.errCm <= 12
                        ? "#b45309"
                        : "#b91c1c";
                  return (
                    <tr key={`${row.id}-${idx}`}>
                      <td className="cell-strong">
                        {idx + 1}. {row.station} {row.state === "FAILED" ? "(FAIL)" : ""}
                      </td>
                      <td>
                        {Number.isFinite(row.tx) ? `(${row.tx.toFixed(2)}, ${row.ty.toFixed(2)})` : "-"}
                      </td>
                      <td>
                        {Number.isFinite(row.ax) ? `(${row.ax.toFixed(2)}, ${row.ay.toFixed(2)})` : "-"}
                      </td>
                      <td>
                        {row.dxCm != null ? `${row.dxCm >= 0 ? "+" : ""}${row.dxCm.toFixed(1)} / ${row.dyCm >= 0 ? "+" : ""}${row.dyCm.toFixed(1)} cm` : "-"}
                      </td>
                      <td style={{ fontWeight: 700, color: errColor }}>
                        {row.errCm != null ? `${row.errCm.toFixed(1)} cm` : "-"}
                      </td>
                      <td>
                        {row.navSec != null ? `${row.navSec.toFixed(1)}s` : "-"}
                      </td>
                    </tr>
                  );
                })}
              </tbody>
            </table>
          </div>
        </div>
      )}
    </section>
  );
}


function formatNumber(value) {
  return value != null && Number.isFinite(Number(value))
    ? Number(value).toFixed(2)
    : "-";
}


function parseCoordinate(value) {
  return String(value).trim() === "" ? Number.NaN : Number(value);
}


function percentileSorted(sorted, pct) {
  if (!sorted.length) return null;
  if (sorted.length === 1) return sorted[0];
  const k = (sorted.length - 1) * (pct / 100);
  const f = Math.floor(k);
  const c = Math.ceil(k);
  if (f === c) return sorted[f];
  return sorted[f] * (c - k) + sorted[c] * (k - f);
}


function computeLiveArrivalMetrics(rows) {
  if (!Array.isArray(rows) || rows.length === 0) return null;
  const total = rows.length;
  const succeeded = rows.filter((r) => r.state === "SUCCEEDED").length;
  const failed = total - succeeded;
  const errs = rows.map((r) => r.errCm).filter((v) => v != null && Number.isFinite(v));
  const times = rows.map((r) => r.navSec).filter((v) => v != null && Number.isFinite(v));
  const sortedErrs = [...errs].sort((a, b) => a - b);
  const meanErrCm = errs.length ? errs.reduce((s, v) => s + v, 0) / errs.length : null;
  const rmseCm = errs.length ? Math.sqrt(errs.reduce((s, v) => s + v * v, 0) / errs.length) : null;
  const maxErrCm = errs.length ? Math.max(...errs) : null;
  const p95ErrCm = percentileSorted(sortedErrs, 95);
  const within6Count = errs.filter((v) => v <= 6.0).length;
  const totalTimeS = times.reduce((s, v) => s + v, 0);
  const meanTimeS = times.length ? totalTimeS / times.length : null;
  const totalRecoveries = rows.reduce((s, r) => s + (Number(r.recoveries) || 0), 0);
  const zeroRecLegs = rows.filter((r) => (Number(r.recoveries) || 0) === 0).length;

  const order = ["HOME", "CENTER", "CENTER (+)", "DE_DO_1", "DE_DO_2", "DE_DO_3"];
  const buckets = new Map();
  for (const r of rows) {
    const key = r.station || "UNKNOWN";
    if (!buckets.has(key)) buckets.set(key, []);
    buckets.get(key).push(r);
  }
  const byStation = [...buckets.entries()]
    .sort(([a], [b]) => {
      const ia = order.indexOf(a);
      const ib = order.indexOf(b);
      return (ia === -1 ? 99 : ia) - (ib === -1 ? 99 : ib) || a.localeCompare(b);
    })
    .map(([station, items]) => {
      const sErrs = items.map((r) => r.errCm).filter((v) => v != null && Number.isFinite(v));
      const sTimes = items.map((r) => r.navSec).filter((v) => v != null && Number.isFinite(v));
      return {
        station,
        total: items.length,
        succeeded: items.filter((r) => r.state === "SUCCEEDED").length,
        meanErrCm: sErrs.length ? sErrs.reduce((s, v) => s + v, 0) / sErrs.length : null,
        rmseCm: sErrs.length ? Math.sqrt(sErrs.reduce((s, v) => s + v * v, 0) / sErrs.length) : null,
        maxErrCm: sErrs.length ? Math.max(...sErrs) : null,
        meanTimeS: sTimes.length ? sTimes.reduce((s, v) => s + v, 0) / sTimes.length : null,
        recoveries: items.reduce((s, r) => s + (Number(r.recoveries) || 0), 0),
      };
    });

  return {
    total,
    succeeded,
    failed,
    successRatePct: (succeeded / total) * 100,
    errCount: errs.length,
    meanErrCm,
    rmseCm,
    p95ErrCm,
    maxErrCm,
    within6Count,
    within6Pct: errs.length ? (within6Count / errs.length) * 100 : 0,
    totalTimeS,
    meanTimeS,
    totalRecoveries,
    zeroRecPct: (zeroRecLegs / total) * 100,
    byStation,
  };
}
