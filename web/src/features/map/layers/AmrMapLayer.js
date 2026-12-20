import { worldToCanvas } from "../transforms/slamMap.js";

export const WAREHOUSE_ARENA_OVERLAY = {
  // WAREHOUSE_ROUNDED_1455_1625 — tọa độ đo thực tế trên bản đồ localization cố định (2026-12-20, LIDAR_FIX=-1.7 deg)
  xMin: 0.06,
  xMax: 1.78,
  yMin: -0.87,
  yMax: 0.69,
  cornerRadius: 0.17,
  crossLines: [
    [{ x: 0.06, y: -0.04 }, { x: 0.91, y: -0.09 }],
    [{ x: 0.91, y: -0.09 }, { x: 1.78, y: -0.12 }],
    [{ x: 0.91, y: -0.09 }, { x: 0.99, y: 0.69 }],
    [{ x: 0.91, y: -0.09 }, { x: 0.87, y: -0.87 }],
  ],
  nodes: [
    { id: "HOME", x: 0.06, y: -0.04, color: "#22c55e" },
    { id: "CENTER", x: 0.91, y: -0.09, color: "#3b82f6" },
    { id: "DE_DO_1", x: 1.78, y: -0.12, color: "#f59e0b" },
    { id: "DE_DO_2", x: 0.99, y: 0.69, color: "#eab308" },
    { id: "DE_DO_3", x: 0.87, y: -0.87, color: "#f97316" },
  ],
};

function buildRoundedRectPoints(xMin, xMax, yMin, yMax, r, steps = 8) {
  const pts = [];
  const corners = [
    { cx: xMax - r, cy: yMax - r, start: 0, end: Math.PI / 2 },
    { cx: xMin + r, cy: yMax - r, start: Math.PI / 2, end: Math.PI },
    { cx: xMin + r, cy: yMin + r, start: Math.PI, end: (3 * Math.PI) / 2 },
    { cx: xMax - r, cy: yMin + r, start: (3 * Math.PI) / 2, end: 2 * Math.PI },
  ];
  for (const c of corners) {
    for (let i = 0; i <= steps; i += 1) {
      const a = c.start + ((c.end - c.start) * i) / steps;
      pts.push({ x: c.cx + r * Math.cos(a), y: c.cy + r * Math.sin(a) });
    }
  }
  return pts;
}

function drawArenaOverlay(context, map, width, height, arena) {
  if (!arena) return;
  context.save();
  const unit = Math.max(1, Math.min(width, height) / 180);

  // Outer rounded boundary (1.455m x 1.625m, R=0.17m)
  const loopPts = buildRoundedRectPoints(
    arena.xMin,
    arena.xMax,
    arena.yMin,
    arena.yMax,
    arena.cornerRadius ?? 0.17,
  );
  context.strokeStyle = "rgba(250, 204, 21, 0.82)";
  context.lineWidth = unit * 1.05;
  context.beginPath();
  loopPts.forEach((pt, idx) => {
    const p = worldToCanvas(map, pt.x, pt.y, width, height);
    if (idx === 0) context.moveTo(p.x, p.y);
    else context.lineTo(p.x, p.y);
  });
  context.closePath();
  context.stroke();

  // Cross (+) lines
  context.strokeStyle = "rgba(250, 204, 21, 0.55)";
  context.lineWidth = unit * 0.85;
  context.setLineDash([unit * 2.5, unit * 2]);
  for (const [a, b] of arena.crossLines || []) {
    const pA = worldToCanvas(map, a.x, a.y, width, height);
    const pB = worldToCanvas(map, b.x, b.y, width, height);
    context.beginPath();
    context.moveTo(pA.x, pA.y);
    context.lineTo(pB.x, pB.y);
    context.stroke();
  }
  context.setLineDash([]);

  // Station nodes & labels
  const nodeR = Math.max(1.8, Math.min(width, height) / 95);
  const fontSize = Math.max(5, Math.round(Math.min(width, height) / 28));
  context.font = `bold ${fontSize}px monospace`;
  context.textBaseline = "bottom";

  for (const node of arena.nodes || []) {
    const p = worldToCanvas(map, node.x, node.y, width, height);
    context.fillStyle = node.color || "#facc15";
    context.strokeStyle = "#0f172a";
    context.lineWidth = Math.max(0.7, unit * 0.6);
    context.beginPath();
    context.arc(p.x, p.y, nodeR, 0, Math.PI * 2);
    context.fill();
    context.stroke();

    context.fillStyle = "#fef08a";
    context.fillText(node.id, p.x + nodeR + 1.5, p.y - 1);
  }

  context.restore();
}

const STATION_COLORS = { HOME: "#22c55e", SHELF: "#f59e0b", WAYPOINT: "#3b82f6", CHARGING: "#a855f7" };

// Per-map stations of the real robot: role-coloured dot, heading tick and name.
export function drawStations(context, map, width, height, stations) {
  if (!Array.isArray(stations) || stations.length === 0) return;
  context.save();
  const unit = Math.max(1, Math.min(width, height) / 180);
  const nodeR = Math.max(1.8, Math.min(width, height) / 95);
  const fontSize = Math.max(5, Math.round(Math.min(width, height) / 30));
  context.font = `bold ${fontSize}px monospace`;
  context.textBaseline = "bottom";
  for (const station of stations) {
    const x = Number(station.x);
    const y = Number(station.y);
    if (!Number.isFinite(x) || !Number.isFinite(y)) continue;
    const p = worldToCanvas(map, x, y, width, height);
    const color = STATION_COLORS[station.role] || "#38bdf8";
    const yaw = Number(station.yaw);
    if (Number.isFinite(yaw)) {
      context.strokeStyle = color;
      context.lineWidth = Math.max(0.8, unit * 0.8);
      context.beginPath();
      context.moveTo(p.x, p.y);
      context.lineTo(p.x + Math.cos(yaw) * nodeR * 2.6, p.y - Math.sin(yaw) * nodeR * 2.6);
      context.stroke();
    }
    context.fillStyle = color;
    context.strokeStyle = "#0f172a";
    context.lineWidth = Math.max(0.7, unit * 0.6);
    context.beginPath();
    context.arc(p.x, p.y, nodeR, 0, Math.PI * 2);
    context.fill();
    context.stroke();
    context.fillStyle = "#e0f2fe";
    context.fillText(String(station.name || ""), p.x + nodeR + 1.5, p.y - 1);
  }
  context.restore();
}

// Draft from the map interaction modes: {kind: "pose" | "station", x, y, yaw}.
export function drawDraft(context, map, width, height, draft) {
  if (!draft || !Number.isFinite(draft.x) || !Number.isFinite(draft.y)) return;
  const p = worldToCanvas(map, draft.x, draft.y, width, height);
  const scale = Math.max(8, Math.min(width, height) * 0.05);
  const color = draft.kind === "pose" ? "#f472b6" : "#22d3ee";
  context.save();
  context.strokeStyle = color;
  context.fillStyle = color;
  context.lineWidth = Math.max(1, Math.min(width, height) / 160);
  context.setLineDash(draft.kind === "pose" ? [] : [scale / 4, scale / 6]);
  context.beginPath();
  context.arc(p.x, p.y, scale * 0.3, 0, Math.PI * 2);
  context.stroke();
  context.setLineDash([]);
  const yaw = Number(draft.yaw);
  if (Number.isFinite(yaw)) {
    const tip = { x: p.x + Math.cos(yaw) * scale, y: p.y - Math.sin(yaw) * scale };
    context.beginPath();
    context.moveTo(p.x, p.y);
    context.lineTo(tip.x, tip.y);
    context.stroke();
    const head = scale * 0.3;
    context.beginPath();
    context.moveTo(tip.x, tip.y);
    context.lineTo(tip.x - Math.cos(yaw - 0.5) * head, tip.y + Math.sin(yaw - 0.5) * head);
    context.lineTo(tip.x - Math.cos(yaw + 0.5) * head, tip.y + Math.sin(yaw + 0.5) * head);
    context.closePath();
    context.fill();
  }
  context.restore();
}

export function drawAmrMapLayer(
  context,
  map,
  pose,
  goal,
  path,
  overlay,
  trail = null,
  referencePath = null,
  arenaOverlay = null,
  scanPoints = null,
  stations = null,
  draft = null,
  agvPose = null,
) {
  const width = Number(map.width);
  const height = Number(map.height);
  if (arenaOverlay) {
    drawArenaOverlay(context, map, width, height, arenaOverlay);
  }
  drawStations(context, map, width, height, stations);
  drawDraft(context, map, width, height, draft);
  if (
    scanPoints
    && (!scanPoints.frame_id || scanPoints.frame_id === map.frame_id)
    && Array.isArray(scanPoints.points)
    && scanPoints.points.length > 0
  ) {
    context.save();
    const dotR = Math.max(1.1, Math.min(width, height) / 145);
    context.fillStyle = "rgba(239, 68, 68, 0.92)";
    for (const pair of scanPoints.points) {
      if (!Array.isArray(pair) || pair.length < 2) continue;
      const sx = Number(pair[0]);
      const sy = Number(pair[1]);
      if (!Number.isFinite(sx) || !Number.isFinite(sy)) continue;
      const marker = worldToCanvas(map, sx, sy, width, height);
      context.beginPath();
      context.arc(marker.x, marker.y, dotR, 0, Math.PI * 2);
      context.fill();
    }
    context.restore();
  }
  if (Array.isArray(referencePath) && referencePath.length > 1) {
    const validRef = referencePath.filter(
      (point) => (!point.frame_id || point.frame_id === map.frame_id)
        && Number.isFinite(point.x) && Number.isFinite(point.y),
    );
    if (validRef.length > 1) {
      context.save();
      context.strokeStyle = "#38bdf8";
      context.fillStyle = "#38bdf8";
      context.lineWidth = Math.max(1, Math.min(width, height) / 180);
      context.setLineDash([Math.max(2, Math.min(width, height) / 60), Math.max(2, Math.min(width, height) / 80)]);
      context.beginPath();
      validRef.forEach((point, index) => {
        const marker = worldToCanvas(map, point.x, point.y, width, height);
        if (index === 0) {
          context.moveTo(marker.x, marker.y);
        } else {
          context.lineTo(marker.x, marker.y);
        }
      });
      context.stroke();
      context.setLineDash([]);
      const dotR = Math.max(1.2, Math.min(width, height) / 170);
      validRef.forEach((point) => {
        const marker = worldToCanvas(map, point.x, point.y, width, height);
        context.beginPath();
        context.arc(marker.x, marker.y, dotR, 0, Math.PI * 2);
        context.fill();
      });
      context.restore();
    }
  }
  if (Array.isArray(trail) && trail.length > 1) {
    const validTrail = trail.filter(
      (point) => (!point.frame_id || point.frame_id === map.frame_id)
        && Number.isFinite(point.x) && Number.isFinite(point.y),
    );
    if (validTrail.length > 1) {
      context.save();
      context.strokeStyle = "#22c55e";
      context.fillStyle = "#22c55e";
      context.lineWidth = Math.max(1, Math.min(width, height) / 180);
      context.lineCap = "round";
      context.lineJoin = "round";
      context.beginPath();
      validTrail.forEach((point, index) => {
        const marker = worldToCanvas(map, point.x, point.y, width, height);
        if (index === 0) {
          context.moveTo(marker.x, marker.y);
        } else {
          context.lineTo(marker.x, marker.y);
        }
      });
      context.stroke();
      const startMarker = worldToCanvas(map, validTrail[0].x, validTrail[0].y, width, height);
      context.beginPath();
      context.arc(startMarker.x, startMarker.y, Math.max(1.2, Math.min(width, height) / 160), 0, Math.PI * 2);
      context.fill();
      context.restore();
    }
  }
  if (path?.poses?.length > 1 && path.frame_id === map.frame_id) {
    context.strokeStyle = "#38bdf8";
    context.lineWidth = Math.max(1, Math.min(width, height) / 180);
    context.beginPath();
    path.poses.forEach((point, index) => {
      const marker = worldToCanvas(
        map,
        point.x,
        point.y,
        width,
        height,
      );
      if (index === 0) {
        context.moveTo(marker.x, marker.y);
      } else {
        context.lineTo(marker.x, marker.y);
      }
    });
    context.stroke();
  }

  if (goal && goal.frame_id !== map.frame_id) {
    return undefined;
  }

  if (goal) {
    const marker = worldToCanvas(
      map,
      goal.x,
      goal.y,
      width,
      height,
    );
    context.strokeStyle = "#f59e0b";
    context.fillStyle = "#f59e0b";
    context.lineWidth = Math.max(1, Math.min(width, height) / 180);
    context.beginPath();
    context.arc(marker.x, marker.y, Math.max(1.5, Math.min(width, height) / 140), 0, Math.PI * 2);
    context.fill();
    context.stroke();

    const locationLabel = !overlay && (goal.planning_point?.name || goal.location?.code || goal.location?.name);
    if (locationLabel) {
      context.font = `${Math.max(6, Math.min(width, height) / 24)}px monospace`;
      context.textBaseline = "bottom";
      context.fillText(locationLabel, marker.x + 6, marker.y - 5);
    }
  }

  if (pose && pose.frame_id === map.frame_id) {
    const marker = worldToCanvas(
      map,
      pose.x,
      pose.y,
      width,
      height,
    );
    const scale = Math.max(8, Math.min(width, height) * 0.035);

    context.strokeStyle = "#ff7300";
    context.fillStyle = "#ff7300";
    context.lineWidth = Math.max(1, Math.min(width, height) / 250);
    context.beginPath();
    context.arc(marker.x, marker.y, scale * 0.35, 0, Math.PI * 2);
    context.fill();
    context.beginPath();
    context.moveTo(marker.x, marker.y);
    context.lineTo(
      marker.x + Math.cos(pose.yaw) * scale,
      marker.y - Math.sin(pose.yaw) * scale,
    );
    context.stroke();
  }

  if (agvPose && Number.isFinite(agvPose.x) && Number.isFinite(agvPose.y)) {
    const marker = worldToCanvas(map, agvPose.x, agvPose.y, width, height);
    const scale = Math.max(8, Math.min(width, height) * 0.035);
    const yaw = Number.isFinite(agvPose.yaw) ? agvPose.yaw : 0;

    context.save();
    context.fillStyle = "#17d6a4";
    context.strokeStyle = "#052e27";
    context.lineWidth = Math.max(1, Math.min(width, height) / 220);
    context.beginPath();
    context.arc(marker.x, marker.y, scale * 0.36, 0, Math.PI * 2);
    context.fill();
    context.stroke();

    context.strokeStyle = "#17d6a4";
    context.beginPath();
    context.moveTo(marker.x, marker.y);
    context.lineTo(
      marker.x + Math.cos(yaw) * scale,
      marker.y - Math.sin(yaw) * scale,
    );
    context.stroke();

    if (!overlay) {
      const fontSize = Math.max(6, Math.round(Math.min(width, height) / 26));
      context.font = `bold ${fontSize}px monospace`;
      context.textBaseline = "bottom";
      context.fillStyle = "#a7f3d0";
      context.fillText(agvPose.label || "AGV", marker.x + scale * 0.45, marker.y - 2);
    }
    context.restore();
  }

  return undefined;
}
