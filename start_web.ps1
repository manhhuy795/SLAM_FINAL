# Single-click launcher on Windows:
#   - Starts FastAPI backend (0.0.0.0:8000) + React Vite Frontend (0.0.0.0:5173)
#   - Checks LAN IP & Pi 5 camera/service readiness
#   - Auto-opens http://localhost:5173 in your default browser
#   - Cleanly stops Backend when you press Ctrl+C or close this window
$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
$BackendDir = Join-Path $Root "web\backend"
$WebDir = Join-Path $Root "web"
$PiIp = if ($env:AMR_PI_IP) { $env:AMR_PI_IP } else { "192.168.1.192" }
$ExpectedBackendIp = "192.168.1.111"

# Detect real Wi-Fi / Ethernet IPv4 address (exclude virtual adapters)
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
Write-Host "  SLAM_KLTN_FINAL - Khoi dong 1-Click (Backend + Web UI)" -ForegroundColor Cyan
Write-Host "  Windows LAN IP : $LanIp" -ForegroundColor Green
Write-Host "  Web UI         : http://localhost:5173  (LAN: http://${LanIp}:5173)" -ForegroundColor White
Write-Host "  Backend API    : http://${LanIp}:8000" -ForegroundColor White
Write-Host "  Raspberry Pi 5 : $PiIp (tu chay qua amr-robot.service, khong can SSH)" -ForegroundColor Yellow
if ($LanIp -ne $ExpectedBackendIp -and $LanIp -ne "<IP_WIFI_WINDOWS>") {
  Write-Host "  [CANH BAO] IP Windows ($LanIp) khac $ExpectedBackendIp trong backend.env cua Pi 5!" -ForegroundColor Red
}
Write-Host "============================================================" -ForegroundColor Cyan

# Avoid duplicate backend if port 8000 is already listening
$port8000 = Get-NetTCPConnection -LocalPort 8000 -State Listen -ErrorAction SilentlyContinue
$backend = $null
if ($port8000) {
  Write-Host "[1/2] Backend :8000 dang chay san (PID $($port8000[0].OwningProcess)), giu nguyen." -ForegroundColor Yellow
} else {
  Write-Host "[1/2] Dang bat FastAPI Backend (:8000)..." -ForegroundColor Green
  $backend = Start-Process -FilePath "py" `
    -ArgumentList "-3.11", "-m", "uvicorn", "app.main:app", "--host", "0.0.0.0", "--port", "8000" `
    -WorkingDirectory $BackendDir -PassThru -NoNewWindow
}

# Quick non-blocking check for Pi 5 camera endpoint (1.5s timeout)
try {
  $cam = Invoke-RestMethod -Uri "http://${PiIp}:8081/health" -TimeoutSec 2 -ErrorAction Stop
  Write-Host "[Pi 5] Camera :8081 ONLINE (has_frame=$($cam.has_frame))" -ForegroundColor Green
} catch {
  Write-Host "[Pi 5] Chua thay camera :8081 (neu moi bat nguon robot, cho ~20s de Pi khoi dong xong)." -ForegroundColor DarkYellow
}

# Open browser automatically once Vite (:5173) starts listening
$browserJob = Start-Job -ScriptBlock {
  for ($i = 0; $i -lt 30; $i++) {
    try {
      $tcp = New-Object System.Net.Sockets.TcpClient("127.0.0.1", 5173)
      $tcp.Close()
      Start-Process "http://localhost:5173"
      break
    } catch {
      Start-Sleep -Milliseconds 500
    }
  }
}

try {
  Push-Location $WebDir
  if (-not (Test-Path "node_modules")) {
    Write-Host "[2/2] Installing npm dependencies (first run only)..." -ForegroundColor Yellow
    npm.cmd install
  }
  Write-Host "[2/2] Dang bat React Web UI (:5173)... (Nhan Ctrl+C de tat toan bo)" -ForegroundColor Green
  npm.cmd run dev -- --host
} finally {
  Pop-Location
  if ($browserJob) {
    Stop-Job -Job $browserJob -ErrorAction SilentlyContinue | Out-Null
    Remove-Job -Job $browserJob -Force -ErrorAction SilentlyContinue | Out-Null
  }
  if ($backend -and -not $backend.HasExited) {
    Write-Host "`n[Stop] Dang tat FastAPI Backend (:8000)..." -ForegroundColor Yellow
    Stop-Process -Id $backend.Id -Force -ErrorAction SilentlyContinue
  }
}
