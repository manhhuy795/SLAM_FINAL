import { useEffect, useRef, useState } from 'react';
import { CheckCircle2, Radar, RotateCcw, Route } from 'lucide-react';

import { configureSharedLidarMap } from '../../../services/api';

// AGV arena frame (0..1.455 x 0..1.625) mapped into SVG viewBox 220 x 210 (DE_DO_1 at top, HOME at bottom)
const ARENA_W = 1.455;
const ARENA_H = 1.625;
const PAD_X = 34;
const PAD_Y = 24;
const DRAW_W = 152;
const DRAW_H = 162;

function toSvg(x, y) {
  return [
    +(PAD_X + (x / ARENA_W) * DRAW_W).toFixed(1),
    +(PAD_Y + (1 - y / ARENA_H) * DRAW_H).toFixed(1),
  ];
}

const NODES = {
  HOME: { xy: [0.728, 0.0], label: 'HOME', dy: 15 },
  CENTER: { xy: [0.728, 0.812], label: 'CENTER', dy: -10 },
  DE_DO_1: { xy: [0.728, 1.625], label: 'DE_DO_1', dy: -9 },
  DE_DO_2: { xy: [0.0, 0.812], label: 'DE_DO_2', dx: -4, dy: -10 },
  DE_DO_3: { xy: [1.455, 0.812], label: 'DE_DO_3', dx: 4, dy: -10 },
};

const EDGE_PATHS = {
  'HOME-CENTER': [[0.728, 0.0], [0.728, 0.812]],
  'CENTER-DE_DO_1': [[0.728, 0.812], [0.728, 1.625]],
  'DE_DO_2-CENTER': [[0.0, 0.812], [0.728, 0.812]],
  'CENTER-DE_DO_3': [[0.728, 0.812], [1.455, 0.812]],
  'HOME-DE_DO_2': [[0.728, 0.0], [0.0, 0.0], [0.0, 0.812]],
  'DE_DO_2-DE_DO_1': [[0.0, 0.812], [0.0, 1.625], [0.728, 1.625]],
  'DE_DO_1-DE_DO_3': [[0.728, 1.625], [1.455, 1.625], [1.455, 0.812]],
  'DE_DO_3-HOME': [[1.455, 0.812], [1.455, 0.0], [0.728, 0.0]],
};

function pointsAttr(coords) {
  return coords.map(([x, y]) => toSvg(x, y).join(',')).join(' ');
}

function detourEdgeSet(fullPath) {
  const set = new Set();
  if (!Array.isArray(fullPath) || fullPath.length < 2) return set;
  for (let i = 0; i < fullPath.length - 1; i += 1) {
    const a = fullPath[i];
    const b = fullPath[i + 1];
    for (const id of Object.keys(EDGE_PATHS)) {
      if (id === `${a}-${b}` || id === `${b}-${a}`) set.add(id);
    }
  }
  return set;
}

export default function SharedLidarMapCard({ sharedMap, agvDetourRoute, onRefresh }) {
  const [busy, setBusy] = useState(false);
  const [errMsg, setErrMsg] = useState('');
  const autoEnableAttempted = useRef(false);

  const enabled = sharedMap?.enabled ?? true;
  const edges = sharedMap?.edges || [];
  const blockedIds = new Set(sharedMap?.blocked_edge_ids || []);
  const obstaclePts = sharedMap?.obstacle_points || [];
  const activeDetourEdges = detourEdgeSet(agvDetourRoute?.full_path);

  // Guarantee Shared LiDAR obstacle map stays automatically enabled in production WMS mode.
  useEffect(() => {
    if (sharedMap && sharedMap.enabled === false && !autoEnableAttempted.current) {
      autoEnableAttempted.current = true;
      configureSharedLidarMap({ enabled: true })
        .then(() => { if (onRefresh) onRefresh(); })
        .catch(() => {});
    }
  }, [sharedMap, onRefresh]);

  async function handleClearObstacles() {
    setBusy(true);
    setErrMsg('');
    try {
      await configureSharedLidarMap({ enabled: true, clear: true });
      if (onRefresh) await onRefresh();
    } catch (err) {
      setErrMsg(err?.message || 'Không làm mới được bản đồ vật cản LiDAR.');
    } finally {
      setBusy(false);
    }
  }

  return (
    <section className="ops-card">
      <div className="ops-card-head">
        <h3 style={{ display: 'inline-flex', alignItems: 'center', gap: 6 }}>
          <Radar size={15} aria-hidden="true" />
          Bản đồ vật cản LiDAR tự động (AMR-01 → LINE-01)
        </h3>
        <span
          className="ops-meta-tag"
          style={
            blockedIds.size > 0
              ? { background: '#fef2f2', color: '#b91c1c', borderColor: '#fecaca' }
              : { background: '#ecfdf5', color: '#047857', borderColor: '#a7f3d0' }
          }
        >
          {blockedIds.size > 0
            ? `Tự động bật · ${blockedIds.size} đoạn bị chắn`
            : 'Tự động bật · Thông thoáng'}
        </span>
      </div>

      <p className="fleet-muted" style={{ marginBottom: 10 }}>
        Hệ thống luôn tự động chia sẻ vật cản cố định từ LiDAR của <strong>AMR-01</strong> sang bản đồ lối đi của{' '}
        <strong>LINE-01</strong> để tự định tuyến vòng né khi có vật cản trên đường line.
      </p>

      <div style={{ display: 'flex', flexWrap: 'wrap', gap: 14, alignItems: 'center' }}>
        <svg
          viewBox="0 0 220 210"
          width="200"
          height="190"
          role="img"
          aria-label="Sơ đồ 8 đoạn lối đi LINE-01 cập nhật tự động từ LiDAR AMR-01"
          style={{
            background: '#fafafa',
            border: '1px solid #e5e7eb',
            borderRadius: 10,
            flexShrink: 0,
          }}
        >
          {Object.entries(EDGE_PATHS).map(([id, coords]) => {
            const isBlocked = enabled && blockedIds.has(id);
            const isDetour = activeDetourEdges.has(id);
            const stroke = isBlocked ? '#dc2626' : (isDetour ? '#ea580c' : '#94a3b8');
            const width = isBlocked || isDetour ? 3.5 : 2;
            return (
              <polyline
                key={id}
                points={pointsAttr(coords)}
                fill="none"
                stroke={stroke}
                strokeWidth={width}
                strokeDasharray={isBlocked ? '5 4' : undefined}
                strokeLinecap="round"
                strokeLinejoin="round"
              >
                <title>
                  {`${id}: ${isBlocked ? 'Đang có vật cản (LiDAR)' : (isDetour ? 'Lộ trình vòng tránh vật cản' : 'Thông thoáng')}`}
                </title>
              </polyline>
            );
          })}

          {enabled && obstaclePts.map(([ox, oy], idx) => {
            const [sx, sy] = toSvg(ox, oy);
            return (
              <circle
                key={idx}
                cx={sx}
                cy={sy}
                r="2.4"
                fill="#dc2626"
                fillOpacity="0.85"
              />
            );
          })}

          {Object.entries(NODES).map(([code, meta]) => {
            const [nx, ny] = toSvg(meta.xy[0], meta.xy[1]);
            return (
              <g key={code}>
                <circle cx={nx} cy={ny} r="4.5" fill="#1e293b" stroke="#ffffff" strokeWidth="1.5" />
                <text
                  x={nx + (meta.dx || 0)}
                  y={ny + (meta.dy || 0)}
                  textAnchor="middle"
                  fontSize="8.5"
                  fontWeight="600"
                  fill="#334155"
                >
                  {meta.label}
                </text>
              </g>
            );
          })}
        </svg>

        <div style={{ flex: 1, minWidth: 200, display: 'flex', flexDirection: 'column', gap: 8 }}>
          {blockedIds.size === 0 ? (
            <div className="ops-inline-msg ops-inline-msg--ok" style={{ margin: 0 }}>
              <CheckCircle2 size={14} aria-hidden="true" />
              <span>Toàn bộ 8 đoạn lối đi thông thoáng — chia sẻ LiDAR đang hoạt động tự động.</span>
            </div>
          ) : (
            <div className="ops-inline-msg ops-inline-msg--warn" style={{ margin: 0 }}>
              <span>
                Phát hiện vật cản trên {blockedIds.size} đoạn:{' '}
                <strong>
                  {edges
                    .filter((e) => e.blocked)
                    .map((e) => `${e.id}${e.source === 'LIDAR' ? ` (${e.hits} tia)` : ''}`)
                    .join(' · ')}
                </strong>
              </span>
            </div>
          )}

          {agvDetourRoute?.full_path?.length > 2 && (
            <div className="ops-inline-msg ops-inline-msg--ok" style={{ margin: 0 }}>
              <Route size={14} aria-hidden="true" />
              <span>
                LINE-01 đang tự đi vòng né vật cản: <strong>{agvDetourRoute.full_path.join(' → ')}</strong>
              </span>
            </div>
          )}

          {blockedIds.size > 0 && (
            <div>
              <button
                type="button"
                className="secondary-button"
                disabled={busy}
                onClick={handleClearObstacles}
              >
                <RotateCcw size={14} aria-hidden="true" />
                {busy ? 'Đang làm mới…' : 'Làm mới vùng quét vật cản'}
              </button>
            </div>
          )}

          {errMsg && (
            <div className="ops-inline-msg ops-inline-msg--bad" style={{ margin: 0 }}>
              <span>{errMsg}</span>
            </div>
          )}
        </div>
      </div>
    </section>
  );
}
