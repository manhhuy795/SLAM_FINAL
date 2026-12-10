// Pure helpers for per-map stations of the real robot (no React, unit-tested with node --test).

export const DEFAULT_MAP_NAME = "warehouse_arena";
export const STATION_ROLES = ["HOME", "SHELF", "WAYPOINT", "CHARGING"];
export const CARGO_CLASSES = ["cylinder", "rectangular_box", "triangular_prism"];
export const MAP_NAME_PATTERN = /^[A-Za-z0-9_-]{1,64}$/;
export const STATION_NAME_PATTERN = /^[A-Za-z0-9_-]{1,32}$/;

// Fallback used on warehouse_arena (and when the station list is unavailable).
export const LEGACY_CARGO_STATIONS = {
  cylinder: "DE_DO_1",
  rectangular_box: "DE_DO_2",
  triangular_prism: "DE_DO_3",
};

export const ROLE_COLORS = {
  HOME: "#22c55e",
  SHELF: "#f59e0b",
  WAYPOINT: "#3b82f6",
  CHARGING: "#a855f7",
};

export function isArenaMap(mapName) {
  return !mapName || mapName === DEFAULT_MAP_NAME;
}

export function normalizeYaw(yaw) {
  return Math.atan2(Math.sin(yaw), Math.cos(yaw));
}

export function degToRad(deg) {
  return normalizeYaw((Number(deg) * Math.PI) / 180);
}

export function radToDeg(rad) {
  return (normalizeYaw(Number(rad)) * 180) / Math.PI;
}

// Heading of a drag from anchor to point (map frame); null for a click without a drag.
export function dragYaw(anchor, point, minDistance = 0.05) {
  if (!anchor || !point) return null;
  const dx = point.x - anchor.x;
  const dy = point.y - anchor.y;
  if (!Number.isFinite(dx) || !Number.isFinite(dy) || Math.hypot(dx, dy) < minDistance) return null;
  return Math.atan2(dy, dx);
}

// Natural order: PHONG_2 before PHONG_10.
export function compareStationNames(a, b) {
  return String(a).localeCompare(String(b), "en", { numeric: true, sensitivity: "base" });
}

function toWaypoint(station, stage = null) {
  return {
    label: station.name,
    x: Number(station.x),
    y: Number(station.y),
    yaw: Number(station.yaw) || 0,
    ...(stage ? { stage } : {}),
  };
}

function validStation(station) {
  return station && Number.isFinite(Number(station.x)) && Number.isFinite(Number(station.y));
}

// Tour over every station of the map: non-HOME stations in natural name order, then HOME.
export const TOUR_STAGE_NAME = "Vòng trạm";

export function buildStationTour(stations, repeats = 1) {
  const list = (Array.isArray(stations) ? stations : []).filter(validStation);
  const home = list.find((s) => s.role === "HOME");
  const stops = list.filter((s) => s !== home && s.role !== "HOME")
    .sort((a, b) => compareStationNames(a.name, b.name));
  if (stops.length === 0) return [];
  const laps = Math.max(1, Math.floor(Number(repeats) || 1));
  const waypoints = [];
  for (let lap = 1; lap <= laps; lap += 1) {
    // Same "<shortName> (k/n)" format as NavigationPanel suites (stage.startsWith(shortName)).
    const stage = laps > 1 ? `${TOUR_STAGE_NAME} (${lap}/${laps})` : null;
    for (const station of stops) waypoints.push(toWaypoint(station, stage));
    if (home) waypoints.push(toWaypoint(home, stage));
  }
  return waypoints;
}

export function tourLabel(stations) {
  const tour = buildStationTour(stations, 1);
  return tour.map((w) => w.label).join(" → ");
}

// Navigation routes for a non-arena map (same shape as NavigationPanel WAREHOUSE_ROUTES).
export function buildStationRoutes(stations, { includeTours = true } = {}) {
  const list = (Array.isArray(stations) ? stations : []).filter(validStation);
  const single = [...list]
    .sort((a, b) => (a.role === "HOME") - (b.role === "HOME") || compareStationNames(a.name, b.name))
    .map((station) => ({
      id: `STATION_${station.id}`,
      label: station.role === "HOME" ? `Về ${station.name}` : `→ ${station.name}${station.label && station.label !== station.name ? ` (${station.label})` : ""}`,
      badge: `(${Number(station.x).toFixed(2)}, ${Number(station.y).toFixed(2)})`,
      waypoints: [toWaypoint(station)],
    }));
  if (!includeTours) return single;
  const tour = buildStationTour(list, 1);
  if (tour.length < 2) return single;
  const tourX3 = buildStationTour(list, 3);
  return [
    ...single,
    {
      id: "MAP_TOUR",
      label: `Vòng tất cả trạm (${tourLabel(list)})`,
      badge: "×N vòng",
      isLoop: true,
      waypoints: tour,
    },
    {
      id: "MAP_TOUR_X3",
      label: `Vòng tất cả trạm × 3 (${tourX3.length} chặng)`,
      badge: "Benchmark",
      isLoop: false,
      isSuite: true,
      stages: [{ id: "MAP_TOUR", shortName: TOUR_STAGE_NAME, reps: 3 }],
      waypoints: tourX3,
    },
  ];
}

// cargo_class -> station for the active map; warehouse_arena keeps DE_DO_1/2/3.
export function resolveCargoStations(stations, mapName) {
  const list = (Array.isArray(stations) ? stations : []).filter(validStation);
  const result = {};
  for (const cargo of CARGO_CLASSES) {
    const assigned = list.find((s) => s.cargo_class === cargo);
    if (assigned) {
      result[cargo] = assigned;
    } else if (isArenaMap(mapName)) {
      const legacy = list.find((s) => s.name === LEGACY_CARGO_STATIONS[cargo]);
      result[cargo] = legacy || { name: LEGACY_CARGO_STATIONS[cargo], label: LEGACY_CARGO_STATIONS[cargo] };
    } else {
      result[cargo] = null;
    }
  }
  return result;
}

export function validateStationDraft(draft) {
  const errors = [];
  const name = String(draft?.name || "").trim().toUpperCase();
  if (!STATION_NAME_PATTERN.test(name)) errors.push("Tên trạm chỉ gồm A-Z, 0-9, _ hoặc - (tối đa 32 ký tự).");
  for (const key of ["x", "y", "yaw"]) {
    if (!Number.isFinite(Number(draft?.[key]))) errors.push(`${key} phải là số hữu hạn.`);
  }
  if (draft?.role && !STATION_ROLES.includes(draft.role)) errors.push("Vai trò không hợp lệ.");
  if (draft?.cargo_class && !CARGO_CLASSES.includes(draft.cargo_class)) errors.push("Loại hàng CV không hợp lệ.");
  return errors;
}

// Vietnamese one-liner for the scan-to-map match reported by SET_INITIAL_POSE / LOAD_SLAM_MAP.
export function describeMatch(details) {
  const ratio = Number(details?.match_ratio);
  if (details?.match_ratio == null || !Number.isFinite(ratio)) return null;
  const threshold = Number.isFinite(Number(details.match_threshold)) ? Number(details.match_threshold) : 0.45;
  const ok = ratio >= threshold;
  const pct = Math.round(ratio * 100);
  return {
    ok,
    text: ok
      ? `Độ khớp LiDAR–tường ${pct}% (ngưỡng ${Math.round(threshold * 100)}%) — vị trí đúng.`
      : `Độ khớp LiDAR–tường chỉ ${pct}% (< ${Math.round(threshold * 100)}%) — chấm đỏ lệch tường, hãy đặt lại 2D Pose.`,
  };
}
