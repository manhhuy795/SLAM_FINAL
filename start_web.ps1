# Single-click launcher on Windows:
#   - Starts FastAPI backend (0.0.0.0:8000) + React Vite Frontend (0.0.0.0:5173)
#   - Checks LAN IP & Pi 5 camera/service readiness
#   - Auto-opens http://localhost:5173 in your default browser
#   - Cleanly stops Backend when you press Ctrl+C or close this window
$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
$BackendDir = Join-Path $Root "web\backend"
$WebDir = Join-Path $Root "web"
$PiIp = if ($env:AMR_PI_IP) { $env:AMR_PI_IP } else { "192.168.1.191" }
$ExpectedBackendIp = "192.168.1.112"

# Auto-load AGV ESP32-S3 auth tokens from F:\AGV_IoT\include\secrets.h (if present and unset)
$AgvSecretsPath = if ($env:AGV_SECRETS_FILE) { $env:AGV_SECRETS_FILE } else { "F:\AGV_IoT\include\secrets.h" }
if (Test-Path $AgvSecretsPath) {
  $secText = Get-Content $AgvSecretsPath -Raw -ErrorAction SilentlyContinue
  if (-not $env:AGV_DEVICE_TOKEN -and $secText -match '#define\s+AGV_DEVICE_TOKEN_CFG\s+"([^"]+)"') {
    $env:AGV_DEVICE_TOKEN = $Matches[1]
  }
  if (-not $env:AGV_HMAC_SECRET -and $secText -match '#define\s+AGV_HMAC_SECRET_CFG\s+"([^"]+)"') {
    $env:AGV_HMAC_SECRET = $Matches[1]
  }
}
if (-not $env:WRMS_AGV_ENABLE_COMMANDS) {
  $env:WRMS_AGV_ENABLE_COMMANDS = "1"
}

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
Write-Host "  PhoneCameraAGV : https://${LanIp}:8443  (nhap dia chi nay vao app dien thoai)" -ForegroundColor Green
Write-Host "  Raspberry Pi 5 : $PiIp (tu chay qua amr-robot.service, khong can SSH)" -ForegroundColor Yellow
if ($LanIp -ne $ExpectedBackendIp -and $LanIp -ne "<IP_WIFI_WINDOWS>") {
  Write-Host "  [CANH BAO] IP Windows ($LanIp) khac $ExpectedBackendIp trong backend.env cua Pi 5!" -ForegroundColor Red
}
Write-Host "============================================================" -ForegroundColor Cyan

# Cleanly stop any stale uvicorn/python listeners on ports 8000 & 8443 so fresh config & latest code always load
foreach ($p in @(8000, 8443)) {
  $conns = Get-NetTCPConnection -LocalPort $p -State Listen -ErrorAction SilentlyContinue
  if ($conns) {
    $stalePids = $conns | Select-Object -ExpandProperty OwningProcess -Unique
    foreach ($stalePid in $stalePids) {
      $proc = Get-Process -Id $stalePid -ErrorAction SilentlyContinue
      if ($proc -and $proc.ProcessName -match "python|uvicorn") {
        Write-Host "[1/2] Dung Backend :$p cu (PID $stalePid) de khoi dong lai sach se..." -ForegroundColor Yellow
        Stop-Process -Id $stalePid -Force -ErrorAction SilentlyContinue
      }
    }
  }
}
Start-Sleep -Milliseconds 500

$backend = $null
$stillBusy = Get-NetTCPConnection -LocalPort 8000 -State Listen -ErrorAction SilentlyContinue
if ($stillBusy) {
  Write-Host "[1/2] [CANH BAO] Cong :8000 dang bi chiem boi tien trinh khac (PID $($stillBusy[0].OwningProcess))." -ForegroundColor Red
} else {
  Write-Host "[1/2] Dang bat FastAPI Backend (HTTP :8000 + HTTPS :8443 cho PhoneCameraAGV)..." -ForegroundColor Green
  $backend = Start-Process -FilePath "py" `
    -ArgumentList "-3.11", "run_dual_server.py" `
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
