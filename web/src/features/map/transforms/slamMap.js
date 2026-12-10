export function mapOrigin(map) {
  return map.origin || {
    x: map.origin_x || 0,
    y: map.origin_y || 0,
    yaw: map.origin_yaw || 0,
  };
}

export function worldToMapCell(map, x, y) {
  const origin = mapOrigin(map);
  const dx = x - origin.x;
  const dy = y - origin.y;
  const cos = Math.cos(origin.yaw);
  const sin = Math.sin(origin.yaw);

  return {
    column: (cos * dx + sin * dy) / map.resolution,
    row: (-sin * dx + cos * dy) / map.resolution,
  };
}

export function mapCellToWorld(map, column, row) {
  const origin = mapOrigin(map);
  const localX = (column + 0.5) * map.resolution;
  const localY = (row + 0.5) * map.resolution;
  const cos = Math.cos(origin.yaw);
  const sin = Math.sin(origin.yaw);

  return {
    x: origin.x + cos * localX - sin * localY,
    y: origin.y + sin * localX + cos * localY,
  };
}

export function worldToCanvas(map, x, y, width, height) {
  const cell = worldToMapCell(map, x, y);

  return {
    x: (cell.column / map.width) * width,
    y: height - (cell.row / map.height) * height,
  };
}

export function isWorldPointInMap(map, x, y) {
  if (
    !map
    || !Number.isFinite(Number(x))
    || !Number.isFinite(Number(y))
  ) {
    return false;
  }

  const cell = worldToMapCell(map, Number(x), Number(y));
  return cell.column >= 0
    && cell.row >= 0
    && cell.column < map.width
    && cell.row < map.height;
}

// Inverse of worldToCanvas: canvas pixel (map image, row 0 = top) -> map-frame metres.
export function canvasToWorld(map, px, py, width, height) {
  const origin = mapOrigin(map);
  const localX = (px / width) * map.width * map.resolution;
  const localY = ((height - py) / height) * map.height * map.resolution;
  const cos = Math.cos(origin.yaw);
  const sin = Math.sin(origin.yaw);
  return {
    x: origin.x + cos * localX - sin * localY,
    y: origin.y + sin * localX + cos * localY,
  };
}

// Client (mouse) position -> canvas pixel for a canvas drawn with CSS `object-fit: contain`
// (the bitmap is letterboxed inside its element box). Null when outside the drawn image.
export function clientToCanvasPixel(rect, clientX, clientY, canvasWidth, canvasHeight) {
  if (!rect || !(rect.width > 0) || !(rect.height > 0) || !(canvasWidth > 0) || !(canvasHeight > 0)) {
    return null;
  }
  const scale = Math.min(rect.width / canvasWidth, rect.height / canvasHeight);
  const drawnWidth = canvasWidth * scale;
  const drawnHeight = canvasHeight * scale;
  const offsetX = (rect.width - drawnWidth) / 2;
  const offsetY = (rect.height - drawnHeight) / 2;
  const x = (clientX - rect.left - offsetX) / scale;
  const y = (clientY - rect.top - offsetY) / scale;
  if (!Number.isFinite(x) || !Number.isFinite(y) || x < 0 || y < 0 || x > canvasWidth || y > canvasHeight) {
    return null;
  }
  return { x, y };
}

export function clientToWorld(map, rect, clientX, clientY) {
  const width = Number(map?.width);
  const height = Number(map?.height);
  const pixel = clientToCanvasPixel(rect, clientX, clientY, width, height);
  return pixel ? canvasToWorld(map, pixel.x, pixel.y, width, height) : null;
}
