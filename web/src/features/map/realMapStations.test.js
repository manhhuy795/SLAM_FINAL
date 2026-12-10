import assert from "node:assert/strict";
import { test } from "node:test";

import {
  buildStationRoutes,
  buildStationTour,
  degToRad,
  dragYaw,
  isArenaMap,
  radToDeg,
  resolveCargoStations,
  validateStationDraft,
} from "./realMapStations.js";

const corridor = [
  { id: "h", name: "HOME", role: "HOME", x: 0, y: 0, yaw: 3.14 },
  { id: "p10", name: "PHONG_10", role: "SHELF", x: 9, y: 1, yaw: 0 },
  { id: "p2", name: "PHONG_2", role: "SHELF", x: 4, y: 1, yaw: 1.57, cargo_class: "rectangular_box" },
  { id: "p1", name: "PHONG_1", role: "SHELF", x: 2, y: 1, yaw: 1.57, cargo_class: "cylinder" },
  { id: "bad", name: "BROKEN", role: "WAYPOINT", x: "nan", y: 0, yaw: 0 },
];

test("tour visits rooms in natural order and ends at HOME", () => {
  const tour = buildStationTour(corridor, 1);
  assert.deepEqual(tour.map((w) => w.label), ["PHONG_1", "PHONG_2", "PHONG_10", "HOME"]);
  assert.deepEqual(tour[0], { label: "PHONG_1", x: 2, y: 1, yaw: 1.57 });
  const x3 = buildStationTour(corridor, 3);
  assert.equal(x3.length, 12);
  assert.equal(x3[4].stage, "Vòng trạm (2/3)");
  assert.ok(x3.every((w) => w.stage.startsWith("Vòng trạm")));
  assert.equal(x3.at(-1).label, "HOME");
  assert.deepEqual(buildStationTour([corridor[0]], 1), []);
  assert.deepEqual(buildStationTour(null), []);
});

test("routes: one per station plus loop and x3 suite", () => {
  const routes = buildStationRoutes(corridor);
  const ids = routes.map((r) => r.id);
  assert.deepEqual(ids.slice(0, 4), ["STATION_p1", "STATION_p2", "STATION_p10", "STATION_h"]);
  const loop = routes.find((r) => r.id === "MAP_TOUR");
  assert.equal(loop.isLoop, true);
  assert.equal(loop.waypoints.length, 4);
  const suite = routes.find((r) => r.id === "MAP_TOUR_X3");
  assert.equal(suite.isSuite, true);
  assert.equal(suite.waypoints.length, 12);
  assert.equal(buildStationRoutes(corridor, { includeTours: false }).length, 4);
});

test("cargo mapping uses map stations, arena falls back to DE_DO", () => {
  const rooms = resolveCargoStations(corridor, "corridor_rooms");
  assert.equal(rooms.cylinder.name, "PHONG_1");
  assert.equal(rooms.rectangular_box.name, "PHONG_2");
  assert.equal(rooms.triangular_prism, null);
  const arena = resolveCargoStations([], "warehouse_arena");
  assert.deepEqual(Object.values(arena).map((s) => s.name), ["DE_DO_1", "DE_DO_2", "DE_DO_3"]);
  assert.equal(isArenaMap(null), true);
  assert.equal(isArenaMap("corridor_rooms"), false);
});

test("yaw helpers and drag heading", () => {
  assert.ok(Math.abs(degToRad(90) - Math.PI / 2) < 1e-12);
  assert.ok(Math.abs(degToRad(270) + Math.PI / 2) < 1e-12);
  assert.ok(Math.abs(radToDeg(Math.PI / 4) - 45) < 1e-12);
  assert.equal(dragYaw({ x: 0, y: 0 }, { x: 0.01, y: 0 }), null);
  assert.ok(Math.abs(dragYaw({ x: 1, y: 1 }, { x: 1, y: 2 }) - Math.PI / 2) < 1e-12);
});

test("station draft validation", () => {
  assert.deepEqual(validateStationDraft({ name: "phong_1", x: 1, y: 2, yaw: 0, role: "SHELF" }), []);
  assert.equal(validateStationDraft({ name: "../x", x: 1, y: 2, yaw: 0 }).length, 1);
  assert.equal(validateStationDraft({ name: "A", x: "a", y: Infinity, yaw: 0 }).length, 2);
  assert.equal(validateStationDraft({ name: "A", x: 0, y: 0, yaw: 0, cargo_class: "sphere" }).length, 1);
});

test("describeMatch flags a poor LiDAR fit", async () => {
  const { describeMatch } = await import("./realMapStations.js");
  assert.equal(describeMatch(null), null);
  assert.equal(describeMatch({ match_ratio: null }), null);
  assert.deepEqual(describeMatch({ match_ratio: 0.82, match_threshold: 0.45 }).ok, true);
  const bad = describeMatch({ match_ratio: 0.2 });
  assert.equal(bad.ok, false);
  assert.match(bad.text, /20%.*đặt lại 2D Pose/);
});
