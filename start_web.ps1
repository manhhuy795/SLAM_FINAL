# Single-command launcher on Windows: starts FastAPI backend (0.0.0.0:8000) + React Frontend
$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
$BackendDir = Join-Path $Root "web\backend"
$WebDir = Join-Path $Root "web"

# Detect real Wi-Fi / Ethernet IPv4 address (exclude WSL, Hyper-V, VMware, VirtualBox virtual adapters)
$LanIp = (Get-NetIPAddress -AddressFamily IPv4 |
  Where-Object {
    $_.IPAddress -notlike "127.*" -and
    $_.IPAddress -notlike "169.254.*" -and
    $_.InterfaceAlias -notmatch "vEthernet|VMware|VirtualBox|WSL|Loopback|Tailscale|ZeroTier" -and
    $_.PrefixOrigin -ne "WellKnown"
  } |
  Sort-Object @{Expression={$_.InterfaceAlias -notmatch "Wi-Fi|Ethernet"}}, InterfaceMetric |
  Select-Object -First 1 -ExpandProperty IPAddress)
if (-not $LanIp) { $LanIp = "<IP_WIFI_WINDOWS>" }

Write-Host "============================================================" -ForegroundColor Cyan
Write-Host "  SLAM_KLTN_FINAL - Web Backend (8000) + Frontend (Vite)" -ForegroundColor Cyan
Write-Host "  Windows LAN IP: $LanIp" -ForegroundColor Green
Write-Host "  Lenh chay tren Raspberry Pi:" -ForegroundColor Yellow
Write-Host "    ~/SLAM_KLTN_FINAL/pi_bringup/start_robot.sh http://${LanIp}:8000" -ForegroundColor White
Write-Host "============================================================" -ForegroundColor Cyan

$backend = Start-Process -FilePath "py" `
  -ArgumentList "-3.11", "-m", "uvicorn", "app.main:app", "--host", "0.0.0.0", "--port", "8000" `
  -WorkingDirectory $BackendDir -PassThru -NoNewWindow

try {
  Push-Location $WebDir
  if (-not (Test-Path "node_modules")) {
    Write-Host "[Web] Installing npm dependencies (first run only)..." -ForegroundColor Yellow
    npm install
  }
  npm run dev
} finally {
  Pop-Location
  if ($backend -and -not $backend.HasExited) {
    Write-Host "`n[Web] Stopping FastAPI backend..." -ForegroundColor Yellow
    Stop-Process -Id $backend.Id -Force -ErrorAction SilentlyContinue
  }
}
