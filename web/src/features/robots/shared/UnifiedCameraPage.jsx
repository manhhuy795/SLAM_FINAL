import { useCallback, useEffect, useState } from 'react';
import { Bot, Radio } from 'lucide-react';

import PageHeader from '../../../shared/ui/PageHeader';
import { getOpsState } from '../../../services/api';
import { subscribeRealtime } from '../../../services/realtime';
import AmrCameraPanel from '../amr/AmrCameraPanel';
import AgvCameraAiPanel from '../agv/AgvCameraAiPanel';
import OpsTripVerifyBanner from './OpsTripVerifyBanner';

/**
 * Top-level Unified Camera AI page (?page=camera) for both AMR-01 (Pi 5) and LINE-01 (PhoneCameraAGV Android).
 */
export default function UnifiedCameraPage({
  robots = [],
  amrLiveOnline = false,
  initialRobot = 'AMR-01',
  onSelectRobot = null,
}) {
  const normalizedInitial = initialRobot === 'LINE-01' ? 'LINE-01' : 'AMR-01';
  const [selected, setSelected] = useState(normalizedInitial);
  const [opsState, setOpsState] = useState(null);

  useEffect(() => {
    if (initialRobot === 'AMR-01' || initialRobot === 'LINE-01') {
      setSelected(initialRobot);
    }
  }, [initialRobot]);

  const refreshOps = useCallback(() => {
    getOpsState().then(setOpsState).catch(() => {});
  }, []);

  useEffect(() => {
    let active = true;
    getOpsState().then((d) => { if (active) setOpsState(d); }).catch(() => {});
    const unsub = subscribeRealtime((msg) => {
      if (active && msg.type === 'OPS_STATE_UPDATED' && msg.data) {
        setOpsState(msg.data);
      }
    });
    return () => { active = false; unsub(); };
  }, []);

  const amrRobot = robots.find((r) => r.robot_type === 'AMR') || {
    id: 1,
    robot_code: 'AMR-01',
    robot_type: 'AMR',
    status: { online: amrLiveOnline },
  };
  const amrTrip = opsState?.active_by_robot?.['AMR-01'] || null;
  const agvTrip = opsState?.active_by_robot?.['LINE-01'] || null;

  function choose(code) {
    setSelected(code);
    if (typeof onSelectRobot === 'function') onSelectRobot(code);
  }

  return (
    <div className="page-shell camera-page">
      <PageHeader
        title="Camera AI hàng hóa"
        description="Nhận diện phân loại lúc nhập kệ và khóa xác nhận đúng kiện hàng lúc lấy hàng đa kệ cho cả AMR-01 và LINE-01."
      />

      <div className="ops-card camera-switcher-bar">
        <div className="ops-seg" role="tablist" aria-label="Chọn camera robot">
          <button
            type="button"
            role="tab"
            aria-selected={selected === 'AMR-01'}
            className={`ops-seg-btn${selected === 'AMR-01' ? ' ops-seg-btn--active' : ''}`}
            onClick={() => choose('AMR-01')}
          >
            <Bot size={15} aria-hidden="true" />
            <span>AMR-01 · Camera Pi 5 (Tầng 3)</span>
            {amrTrip?.waiting_verify && <span className="ops-dot ops-dot--brand" title="Đang chờ xác nhận AI" />}
          </button>
          <button
            type="button"
            role="tab"
            aria-selected={selected === 'LINE-01'}
            className={`ops-seg-btn${selected === 'LINE-01' ? ' ops-seg-btn--active' : ''}`}
            onClick={() => choose('LINE-01')}
          >
            <Radio size={15} aria-hidden="true" />
            <span>LINE-01 (AGV_Ver2) · Camera Android</span>
            {agvTrip?.waiting_verify && <span className="ops-dot ops-dot--brand" title="Đang chờ xác nhận AI" />}
          </button>
        </div>
      </div>

      {selected === 'AMR-01' ? (
        <div className="agv-cam-stack">
          {amrTrip && (
            <OpsTripVerifyBanner
              trip={amrTrip}
              onTripUpdated={refreshOps}
            />
          )}
          <section className="ops-card camera-embed-card">
            <AmrCameraPanel robot={amrRobot} live={{ online: amrLiveOnline }} />
          </section>
        </div>
      ) : (
        <AgvCameraAiPanel activeTrip={agvTrip} onTripUpdated={refreshOps} />
      )}
    </div>
  );
}
