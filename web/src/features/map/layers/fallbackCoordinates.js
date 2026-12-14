const MAP_WIDTH_METERS = 12;
const MAP_HEIGHT_METERS = 8;

export const SVG_LEFT = 15;
export const SVG_TOP = 15;
export const SVG_WIDTH = 610;
export const SVG_HEIGHT = 310;

const INNER_PAD_X = 68;
const INNER_PAD_Y = 44;

export function canPlaceOnFallbackMap(robot) {
  return robot.robot_type !== 'LINE'
    && robot.status?.x != null
    && robot.status?.y != null;
}

export function computeFallbackBounds(locations = [], robots = []) {
  const points = [];
  for (const loc of locations) {
    const x = Number(loc?.x);
    const y = Number(loc?.y);
    if (Number.isFinite(x) && Number.isFinite(y)) points.push({ x, y });
  }
  for (const r of robots) {
    if (!canPlaceOnFallbackMap(r)) continue;
    const x = Number(r.status.x);
    const y = Number(r.status.y);
    if (Number.isFinite(x) && Number.isFinite(y)) points.push({ x, y });
  }

  if (points.length === 0) {
    return {
      minX: 0,
      maxX: MAP_WIDTH_METERS,
      minY: 0,
      maxY: MAP_HEIGHT_METERS,
      flipY: false,
      isCompactArena: false,
    };
  }

  let minX = Math.min(...points.map((p) => p.x));
  let maxX = Math.max(...points.map((p) => p.x));
  let minY = Math.min(...points.map((p) => p.y));
  let maxY = Math.max(...points.map((p) => p.y));

  const spanX = maxX - minX;
  const spanY = maxY - minY;
  const isCompactArena = minY < 0 || (spanX <= 4.5 && spanY <= 4.5);

  if (!isCompactArena) {
    return {
      minX: 0,
      maxX: MAP_WIDTH_METERS,
      minY: 0,
      maxY: MAP_HEIGHT_METERS,
      flipY: false,
      isCompactArena: false,
    };
  }

  const padX = Math.max(0.35, spanX * 0.18);
  const padY = Math.max(0.35, spanY * 0.22);
  return {
    minX: minX - padX,
    maxX: maxX + padX,
    minY: minY - padY,
    maxY: maxY + padY,
    flipY: true,
    isCompactArena: true,
  };
}

export function toSvgX(x, bounds = null) {
  if (!bounds || !bounds.isCompactArena) {
    return (
      SVG_LEFT +
      (Number(x) / MAP_WIDTH_METERS) * SVG_WIDTH
    );
  }
  const usableW = SVG_WIDTH - INNER_PAD_X * 2;
  const spanX = Math.max(0.1, bounds.maxX - bounds.minX);
  return SVG_LEFT + INNER_PAD_X + ((Number(x) - bounds.minX) / spanX) * usableW;
}

export function toSvgY(y, bounds = null) {
  if (!bounds || !bounds.isCompactArena) {
    return (
      SVG_TOP +
      (Number(y) / MAP_HEIGHT_METERS) * SVG_HEIGHT
    );
  }
  const usableH = SVG_HEIGHT - INNER_PAD_Y * 2;
  const spanY = Math.max(0.1, bounds.maxY - bounds.minY);
  const ratio = (Number(y) - bounds.minY) / spanY;
  return bounds.flipY
    ? SVG_TOP + INNER_PAD_Y + (1 - ratio) * usableH
    : SVG_TOP + INNER_PAD_Y + ratio * usableH;
}
