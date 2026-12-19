import { useId, useState } from 'react';
import { CheckCircle2, Circle, CircleDot, LocateFixed, XCircle } from 'lucide-react';

import {
  ARENA,
  FLEET_TEST_PLANS,
  PLAN_ORDER,
  PLAN_POINTS,
  POINT_LABELS,
  activeScenarioOf,
  movePoints,
  phaseMoves,
  planProgress,
} from './fleetTestScenarios';

const ROBOT_STYLE = {
  amr: { name: 'AMR-01', className: 'plan-move--amr', badge: 'A' },
  agv: { name: 'LINE-01', className: 'plan-move--agv', badge: 'L' },
  auto: { name: 'Xe rảnh', className: 'plan-move--auto', badge: '?' },
};
const PAD = 0.24;
const STATIONS = ['HOME', 'CENTER', 'DE_DO_1', 'DE_DO_2', 'DE_DO_3'];


function phaseState(idx, progress, isActive) {
  if (!isActive || progress.current < 0) return 'pending';
  if (progress.done) return progress.failed && idx === progress.current ? 'failed' : 'done';
  if (idx < progress.current) return 'done';
  if (idx === progress.current) return progress.failed ? 'failed' : 'current';
  return 'pending';
}

const STATE_ICON = {
  done: <CheckCircle2 size={15} aria-hidden="true" />,
  current: <CircleDot size={15} aria-hidden="true" />,
  failed: <XCircle size={15} aria-hidden="true" />,
  pending: <Circle size={15} aria-hidden="true" />,
};
const STATE_TEXT = { done: 'đã xong', current: 'đang chạy', failed: 'kẹt / lỗi', pending: 'chưa tới' };


function ArenaSketch({ moves, markerId }) {
  return (
    <svg
      className="plan-sketch"
      viewBox={`${-PAD} ${-PAD} ${ARENA.width + 2 * PAD} ${ARENA.height + 2 * PAD}`}
      role="img"
      aria-label="Sơ đồ đường đi dự kiến trên sa bàn"
    >
      <defs>
        {Object.keys(ROBOT_STYLE).map((robot) => (
          <marker
            key={robot}
            id={`${markerId}-${robot}`}
            viewBox="0 0 10 10"
            refX="8"
            refY="5"
            markerWidth="4"
            markerHeight="4"
            orient="auto-start-reverse"
          >
            <path d="M0,0 L10,5 L0,10 z" className={`plan-arrow ${ROBOT_STYLE[robot].className}`} />
          </marker>
        ))}
      </defs>

      <rect x="0" y="0" width={ARENA.width} height={ARENA.height} rx={ARENA.cornerRadius} className="plan-arena" />
      <line x1={PLAN_POINTS.HOME.x} y1={PLAN_POINTS.HOME.y} x2={PLAN_POINTS.DE_DO_1.x} y2={PLAN_POINTS.DE_DO_1.y} className="plan-track" />
      <line x1={PLAN_POINTS.DE_DO_2.x} y1={PLAN_POINTS.DE_DO_2.y} x2={PLAN_POINTS.DE_DO_3.x} y2={PLAN_POINTS.DE_DO_3.y} className="plan-track" />
      <circle cx={PLAN_POINTS.CENTER.x} cy={PLAN_POINTS.CENTER.y} r="0.35" className="plan-center-zone" />

      {STATIONS.map((id) => {
        const p = PLAN_POINTS[id];
        const below = id === 'DE_DO_3' || id === 'CENTER';
        return (
          <g key={id}>
            <circle cx={p.x} cy={p.y} r="0.05" className="plan-station" />
            <text x={p.x} y={below ? p.y + 0.15 : p.y - 0.09} className="plan-label">{id}</text>
          </g>
        );
      })}
      <circle cx={PLAN_POINTS.HOME_STANDBY.x} cy={PLAN_POINTS.HOME_STANDBY.y} r="0.07" className="plan-standby" />
      <text x={PLAN_POINTS.HOME_STANDBY.x} y={PLAN_POINTS.HOME_STANDBY.y + 0.17} className="plan-label plan-label--muted">
        {POINT_LABELS.HOME_STANDBY}
      </text>

      {/* Paths first, robots on top, so an arrowhead never hides a robot badge. */}
      {moves.map((move, idx) => {
        const pts = movePoints(move);
        if (pts.length < 2) return null;
        const style = ROBOT_STYLE[move.robot] || ROBOT_STYLE.auto;
        return (
          <polyline
            key={`path-${move.robot}-${idx}`}
            points={pts.map((p) => `${p.x},${p.y}`).join(' ')}
            className={`plan-path plan-move ${style.className}${move.wait ? ' plan-move--wait' : ''}`}
            markerEnd={`url(#${markerId}-${move.robot})`}
          />
        );
      })}
      {moves.map((move, idx) => {
        const start = movePoints(move)[0];
        if (!start) return null;
        const style = ROBOT_STYLE[move.robot] || ROBOT_STYLE.auto;
        return (
          <g key={`robot-${move.robot}-${idx}`} className={`plan-move ${style.className}`}>
            <g transform={`translate(${start.x} ${start.y})`}>
              <circle r="0.085" className="plan-robot" />
              <text y="0.03" className="plan-robot-text">{style.badge}</text>
            </g>
            {move.wait && (
              <text x={start.x} y={start.y - 0.12} className="plan-wait-text">chờ</text>
            )}
          </g>
        );
      })}
    </svg>
  );
}


// "Kịch bản dự kiến": how each fleet test is expected to move the two robots, step by step.
export default function FleetTestPlan({ run = null, running = false }) {
  const markerId = useId().replace(/:/g, '');
  const liveScenario = activeScenarioOf(run);
  const [chosenScenario, setChosenScenario] = useState(null);
  const [pickedPhase, setPickedPhase] = useState(null);

  // While a test runs, follow it unless the operator picked something to look at;
  // after a run, open on the Bài it ended in (where it passed or got stuck).
  const following = running && pickedPhase === null && liveScenario;
  const scenarioId = following ? liveScenario : (chosenScenario || liveScenario || PLAN_ORDER[0]);
  const plan = FLEET_TEST_PLANS[scenarioId];
  const progress = planProgress(scenarioId, run);
  const isActive = progress.current >= 0;
  const followIdx = progress.current >= 0 ? progress.current : 0;
  const phaseIdx = pickedPhase ?? followIdx;
  const phase = plan.phases[phaseIdx];
  const moves = phaseMoves(scenarioId, phaseIdx, run?.steps || []);

  function chooseScenario(id) {
    setChosenScenario(id);
    setPickedPhase(running ? 0 : null);
  }

  return (
    <section className="plan-panel" aria-label="Kịch bản dự kiến của bài kiểm thử">
      <div className="plan-head">
        <strong>Kịch bản dự kiến</strong>
        {running && pickedPhase !== null && (
          <button
            type="button"
            className="plan-follow"
            onClick={() => { setPickedPhase(null); setChosenScenario(null); }}
          >
            <LocateFixed size={13} aria-hidden="true" />
            Theo dõi chặng đang chạy
          </button>
        )}
      </div>

      <div className="plan-tabs" role="tablist" aria-label="Chọn bài kiểm thử">
        {PLAN_ORDER.map((id) => {
          const p = planProgress(id, run);
          const tone = p.failed ? 'bad' : (p.done ? 'ok' : (id === liveScenario && running ? 'brand' : ''));
          return (
            <button
              key={id}
              type="button"
              role="tab"
              aria-selected={id === scenarioId}
              className={`plan-tab${id === scenarioId ? ' plan-tab--active' : ''}`}
              title={FLEET_TEST_PLANS[id].title}
              onClick={() => chooseScenario(id)}
            >
              {tone && <span className={`ops-dot ops-dot--${tone}`} aria-hidden="true" />}
              {FLEET_TEST_PLANS[id].label}
            </button>
          );
        })}
      </div>

      <p className="plan-goal">
        <strong>{plan.label} · {plan.title}.</strong> {plan.goal}
      </p>

      <div className="plan-body">
        <div className="plan-sketch-wrap">
          <ArenaSketch moves={moves} markerId={markerId} />
          <div className="plan-legend">
            <span className="plan-key plan-key--amr">AMR-01 (tự tìm đường)</span>
            <span className="plan-key plan-key--agv">LINE-01 (chạy theo line)</span>
            <span className="plan-key plan-key--wait">mờ = đang chờ</span>
          </div>
        </div>

        <ol className="plan-steps">
          {plan.phases.map((ph, idx) => {
            const state = phaseState(idx, progress, isActive);
            return (
              <li key={ph.title}>
                <button
                  type="button"
                  className={`plan-step plan-step--${state}${idx === phaseIdx ? ' plan-step--selected' : ''}`}
                  aria-current={state === 'current' ? 'step' : undefined}
                  onClick={() => setPickedPhase(idx)}
                >
                  <span className="plan-step-icon" title={STATE_TEXT[state]}>{STATE_ICON[state]}</span>
                  <span className="plan-step-copy">
                    <strong>{idx + 1}. {ph.title}</strong>
                    {idx === phaseIdx && <span>{ph.expect}</span>}
                  </span>
                </button>
              </li>
            );
          })}
        </ol>
      </div>

      {isActive && progress.failed && progress.failReason && (
        <p className="plan-fail">Kẹt ở chặng {progress.current + 1}: {progress.failReason}</p>
      )}
      {!phase && <p className="fleet-muted">Không có dữ liệu chặng.</p>}
    </section>
  );
}
