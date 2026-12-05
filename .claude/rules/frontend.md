---
paths:
  - "web/src/**"
---

# Frontend Web UI (React + Vite) Rules

- Keep `API_BASE_URL` in `web/src/services/api.js` derived dynamically from `window.location.hostname` (never hardcode `localhost` or `127.0.0.1` so LAN devices work).
- Reuse `subscribeRealtime` / `subscribeRealtimeStatus` from `web/src/services/realtime.js`; do not open ad-hoc duplicate WebSocket connections in page components.
- Keep components modular and small (follow the split layout in `web/src/features/robots/shared/`: `Robots.jsx`, `RobotOverviewTab.jsx`, `RobotDetailTabs.jsx`, `RobotSharedPrimitives.jsx`, `robotFormatters.js`, `FleetCoordinationPanel.jsx`).
- After any React/JS edit, run unit tests and production build (PowerShell 5.1):
  `Set-Location F:\SLAM_KLTN_FINAL\web; node --test (Get-ChildItem src -Recurse -Filter *.test.js | ForEach-Object FullName); if ($LASTEXITCODE -eq 0) { npm.cmd run build }`
