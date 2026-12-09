export const DEFAULT_TRAY_CONFIG = Object.freeze({
  TRAY_WIDTH_CM: 25.0,
  TRAY_DEPTH_CM: 21.0,
  LOWER_TIERS_CM: 20.0,
  ZONE_WIDTH_CM: 21.0,
  ZONE_DEPTH_CM: 14.0,
  CAMERA_HEIGHT_CM: 24.0,
  VIEW_WIDTH_CM: 33.0,
  VIEW_DEPTH_CM: 18.5,
  MAX_ITEMS_PER_TRIP: 2,
  MIN_ITEM_GAP_CM: 2.0,
  CAMERA_ROTATE: 0,
  CAPTURE_SETTLE_SEC: 0.5,
  CAPTURE_FLUSH_FRAMES: 3,
});

/**
 * Convert the physical placement zone (cm) into a centered pixel rectangle
 * for display overlay ONLY (never crops the image sent to the CV model).
 */
export function computePlacementZonePx(imageWidth, imageHeight, trayConfig = DEFAULT_TRAY_CONFIG) {
  const w = Number(imageWidth) || 0;
  const h = Number(imageHeight) || 0;
  if (w <= 0 || h <= 0) {
    return { x1: 0, y1: 0, x2: 0, y2: 0, width: 0, height: 0 };
  }

  const cfg = { ...DEFAULT_TRAY_CONFIG, ...(trayConfig || {}) };
  const pxPerCmX = w / Number(cfg.VIEW_WIDTH_CM);
  const pxPerCmY = h / Number(cfg.VIEW_DEPTH_CM);
  const width = Math.min(w, Math.max(1, Math.round(Number(cfg.ZONE_WIDTH_CM) * pxPerCmX)));
  const height = Math.min(h, Math.max(1, Math.round(Number(cfg.ZONE_DEPTH_CM) * pxPerCmY)));
  const x1 = Math.max(0, Math.round((w - width) / 2));
  const y1 = Math.max(0, Math.round((h - height) / 2));
  const x2 = Math.min(w, x1 + width);
  const y2 = Math.min(h, y1 + height);

  return {
    x1,
    y1,
    x2,
    y2,
    width: x2 - x1,
    height: y2 - y1,
  };
}
