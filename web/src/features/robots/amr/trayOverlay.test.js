import assert from 'node:assert/strict';
import test from 'node:test';

import { computePlacementZonePx, DEFAULT_TRAY_CONFIG } from './trayOverlay.js';

test('1280x720 with VIEW 33x18.5 cm maps 21x14 cm red zone to ~815x545 px centered', () => {
  const zone = computePlacementZonePx(1280, 720, DEFAULT_TRAY_CONFIG);
  assert.ok(Math.abs(zone.width - 815) <= 2, `Expected width ~815, got ${zone.width}`);
  assert.ok(Math.abs(zone.height - 545) <= 2, `Expected height ~545, got ${zone.height}`);
  const centerX = zone.x1 + zone.width / 2;
  const centerY = zone.y1 + zone.height / 2;
  assert.ok(Math.abs(centerX - 640) <= 1, `Expected centered X ~640, got ${centerX}`);
  assert.ok(Math.abs(centerY - 360) <= 1, `Expected centered Y ~360, got ${centerY}`);
  assert.equal(zone.x2 - zone.x1, zone.width);
  assert.equal(zone.y2 - zone.y1, zone.height);
});
