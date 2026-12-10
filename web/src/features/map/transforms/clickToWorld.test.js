import assert from "node:assert/strict";
import { test } from "node:test";

import { canvasToWorld, clientToCanvasPixel, clientToWorld, worldToCanvas } from "./slamMap.js";

const map = { width: 100, height: 50, resolution: 0.05, origin: { x: -1, y: -0.5, yaw: 0 } };
const close = (a, b) => assert.ok(Math.abs(a - b) < 1e-9, `${a} != ${b}`);

test("canvasToWorld inverts worldToCanvas (also with rotated origin)", () => {
  for (const m of [map, { ...map, origin: { x: 2, y: 1, yaw: Math.PI / 6 } }]) {
    for (const [x, y] of [[0, 0], [1.2, 0.7], [-0.5, 1.4]]) {
      const pixel = worldToCanvas(m, x, y, m.width, m.height);
      const world = canvasToWorld(m, pixel.x, pixel.y, m.width, m.height);
      close(world.x, x);
      close(world.y, y);
    }
  }
});

test("object-fit contain letterbox is removed before converting", () => {
  // 100x50 bitmap in a 400x400 box: scale 4, drawn 400x200, 100 px bars top and bottom.
  const rect = { left: 10, top: 20, width: 400, height: 400 };
  assert.deepEqual(clientToCanvasPixel(rect, 10, 120, 100, 50), { x: 0, y: 0 });
  assert.deepEqual(clientToCanvasPixel(rect, 410, 320, 100, 50), { x: 100, y: 50 });
  assert.equal(clientToCanvasPixel(rect, 200, 60, 100, 50), null); // in the top bar
  assert.equal(clientToCanvasPixel({ ...rect, width: 0 }, 0, 0, 100, 50), null);
  // Bottom-left of the drawn image is the map origin; top-right is origin + size.
  const bottomLeft = clientToWorld(map, rect, 10, 320);
  close(bottomLeft.x, -1);
  close(bottomLeft.y, -0.5);
  const topRight = clientToWorld(map, rect, 410, 120);
  close(topRight.x, 4);
  close(topRight.y, 2);
  const centre = clientToWorld(map, rect, 210, 220);
  close(centre.x, 1.5);
  close(centre.y, 0.75);
});
