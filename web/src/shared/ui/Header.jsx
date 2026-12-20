import {
  useEffect,
  useState,
} from 'react';

import {
  AlertTriangle,
  BellRing,
  Bot,
  Clock3,
  Menu,
  StopCircle,
  X,
} from 'lucide-react';

import {
  cancelNavigation,
  requestSafeStop,
  sendAmrHardwareControl,
} from '../../services/api';
import { subscribeRealtime } from '../../services/realtime';
import {
  aggregateSafeStopState,
  recordSafeStopResult,
} from '../../services/safeStop';


export default function Header({
  metrics,
  backendOnline,
  operator,
  onMenuToggle,
  onNavigate,
}) {
  const [safeStopOpen, setSafeStopOpen] =
    useState(false);

  const [safeStopState, setSafeStopState] =
    useState('IDLE');

  const [safeStopResults, setSafeStopResults] =
    useState({});

  const [time, setTime] =
    useState(new Date());


  useEffect(() => {
    const timer = setInterval(
      () => setTime(new Date()),
      1000
    );

    return () => clearInterval(timer);
  }, []);


  useEffect(() => subscribeRealtime((message) => {
    if (![
      'COMMAND_ACKNOWLEDGED',
      'COMMAND_FAILED',
    ].includes(message.type)) {
      return;
    }

    const command = message.data;

    if (command.command !== 'SAFE_STOP') {
      return;
    }

    const result = message.type === 'COMMAND_FAILED'
      ? 'FAILED'
      : 'ACKNOWLEDGED';

    setSafeStopResults((current) => {
      return recordSafeStopResult(
        current,
        command.id,
        result,
      );
    });
  }), []);


  useEffect(() => {
    if (Object.keys(safeStopResults).length > 0) {
      setSafeStopState(
        aggregateSafeStopState(safeStopResults)
      );
    }
  }, [safeStopResults]);


  async function handleSafeStop() {
    if (
      safeStopState === 'SENDING'
      || safeStopState === 'PENDING'
    ) {
      return;
    }

    setSafeStopState('SENDING');

    try {
      const [cancelRes, estopRes, safeStopRes] = await Promise.allSettled([
        cancelNavigation(),
        sendAmrHardwareControl('ENGAGE_ESTOP'),
        requestSafeStop(),
      ]);
      const amrStopped = estopRes.status === 'fulfilled' || cancelRes.status === 'fulfilled';
      const commands = safeStopRes.status === 'fulfilled' && Array.isArray(safeStopRes.value)
        ? safeStopRes.value
        : [];
      const results = Object.fromEntries(
        commands.map((command) => [
          command.id,
          'PENDING',
        ])
      );

      setSafeStopResults(results);
      if (commands.length > 0) {
        setSafeStopState(aggregateSafeStopState(results));
      } else if (amrStopped) {
        setSafeStopState('ACKNOWLEDGED');
      } else {
        setSafeStopState('NO_TARGET');
      }
    } catch (error) {
      console.error('Không thể gửi yêu cầu Safe Stop:', error);
      setSafeStopState('FAILED');
    }
  }


  const safeStopMessage = {
    IDLE: 'Chưa gửi yêu cầu.',
    SENDING: 'Đang gửi yêu cầu dừng...',
    PENDING: 'Đã gửi yêu cầu. Đang chờ robot acknowledgement.',
    ACKNOWLEDGED: 'Đã gửi lệnh hủy Nav2 và khóa E-STOP phần cứng tới robot.',
    FAILED: 'Yêu cầu dừng thất bại hoặc bị từ chối.',
    NO_TARGET: 'Không có robot online để nhận yêu cầu.',
  }[safeStopState];


  const robotsOnline = metrics.activeRobots ?? 0;
  const robotsTotal = metrics.totalRobots ?? 0;
  const alertCount = metrics.alerts ?? 0;

  return (
    <>
      <header className="top-header">
        <div className="header-brand-zone">
          <button
            className="mobile-menu-button"
            type="button"
            onClick={onMenuToggle}
            aria-label="Mở menu"
          >
            <Menu size={18} />
          </button>

          <div className="brand-lockup">
            <span className="brand-mark" aria-hidden="true" />
            <div className="brand-copy">
              <span className="brand-title">WRMS</span>
              <span className="brand-subtitle">Quản lý Kho Thông Minh</span>
            </div>
          </div>
        </div>

        <div className="header-status" aria-label="Trạng thái hệ thống">
          <span className={`status-pill ${backendOnline ? 'status-pill--ok' : 'status-pill--off'}`}>
            <span className="status-dot" aria-hidden="true" />
            {backendOnline ? 'Máy chủ' : 'Mất kết nối máy chủ'}
          </span>

          <span className={`status-pill ${robotsOnline > 0 ? 'status-pill--ok' : 'status-pill--idle'}`}>
            <Bot size={14} aria-hidden="true" />
            {robotsOnline}/{robotsTotal} robot
          </span>

          <button
            type="button"
            className={`status-pill status-pill--button ${alertCount > 0 ? 'status-pill--warn' : 'status-pill--idle'}`}
            onClick={() => onNavigate?.('alerts')}
          >
            <BellRing size={14} aria-hidden="true" />
            {alertCount > 0 ? `${alertCount} cảnh báo` : 'Không có cảnh báo'}
          </button>
        </div>

        <div className="header-actions">
          <time className="time-chip" dateTime={time.toISOString()}>
            <Clock3 size={14} aria-hidden="true" />
            {formatTime(time)}
          </time>

          <button
            className="safe-stop-button"
            type="button"
            onClick={() => setSafeStopOpen(true)}
          >
            <StopCircle size={16} aria-hidden="true" />
            <span>Dừng an toàn</span>
          </button>

          <div className="operator-block" title={operator?.operator_code ?? ''}>
            <div className="operator-avatar" aria-hidden="true">
              {initials(operator?.full_name)}
            </div>
            <div className="operator-copy">
              <strong>{operator?.full_name ?? 'Chưa chọn người vận hành'}</strong>
              <span>{operator?.operator_code ?? 'Người vận hành'}</span>
            </div>
          </div>
        </div>
      </header>

      {backendOnline === false && (
        <div className="connection-banner" role="alert">
          <span className="status-dot" aria-hidden="true" />
          Mất kết nối máy chủ — số liệu trên màn hình có thể đã cũ. Đang thử kết nối lại…
        </div>
      )}


      {safeStopOpen && (
        <div
          className="modal-backdrop"
          role="dialog"
          aria-modal="true"
          aria-labelledby="safe-stop-title"
          onKeyDown={(event) => { if (event.key === 'Escape') setSafeStopOpen(false); }}
        >
          <div className="safe-stop-modal">
            <div className="modal-header">
              <div>
                <AlertTriangle size={17} />

                <strong id="safe-stop-title">
                  Yêu cầu dừng an toàn
                </strong>
              </div>

              <button
                type="button"
                onClick={() =>
                  setSafeStopOpen(false)
                }
                aria-label="Đóng"
              >
                <X size={17} />
              </button>
            </div>


            <p>
              Đây là yêu cầu dừng bằng phần mềm
              gửi đến bộ điều khiển robot.
              Robot phải tự xử lý điều kiện an toàn
              trước khi dừng.
            </p>

            <p>
              <strong>
                Đây KHÔNG phải nút E-STOP vật lý.
              </strong>
            </p>


            <div className="create-task-note">
              {safeStopMessage}
            </div>


            <div className="modal-actions">
              <button
                className="secondary-button modal-button"
                type="button"
                onClick={() =>
                  setSafeStopOpen(false)
                }
              >
                Đóng
              </button>

              <button
                className="danger-button modal-button"
                type="button"
                autoFocus
                disabled={
                  safeStopState === 'SENDING'
                  || safeStopState === 'PENDING'
                }
                onClick={handleSafeStop}
              >
                Gửi yêu cầu dừng
              </button>
            </div>
          </div>
        </div>
      )}
    </>
  );
}


function initials(name) {
  if (!name) return 'OP';
  const parts = String(name).trim().split(/\s+/);
  return (parts.length > 1 ? parts[0][0] + parts[parts.length - 1][0] : parts[0].slice(0, 2)).toUpperCase();
}


function formatTime(date) {
  return date.toLocaleTimeString(
    'vi-VN',
    {
      hour12: false,
      hour: '2-digit',
      minute: '2-digit',
    }
  );
}
