import { FLEET_STATIONS, getStationRole } from './fleetUi';

const ROLE_HINT = {
  current: 'đang ở đây',
  target: 'đang tới',
  queued: 'chờ tới',
};


// Five one-click station buttons; the robot's current / target / queued station is highlighted.
export default function StationButtons({
  robotName,
  current = '',
  target = '',
  queued = '',
  disabled = false,
  disabledReason = '',
  busyKey = '',
  keyPrefix,
  onSelect,
}) {
  return (
    <div className="fleet-stations" role="group" aria-label={`Chọn trạm cho ${robotName}`}>
      {FLEET_STATIONS.map((station) => {
        const role = getStationRole(station, { current, target, queued });
        const busy = busyKey === `${keyPrefix}_${station}`;
        return (
          <button
            key={station}
            type="button"
            className={`fleet-station-button${role ? ` fleet-station-button--${role}` : ''}`}
            disabled={disabled || Boolean(busyKey)}
            title={disabled ? disabledReason : `Gửi ${robotName} tới ${station}${role ? ` (${ROLE_HINT[role]})` : ''}`}
            aria-current={role === 'current' ? 'location' : undefined}
            onClick={() => onSelect(station)}
          >
            <span>{busy ? 'Đang gửi…' : station}</span>
            {role && <small>{ROLE_HINT[role]}</small>}
          </button>
        );
      })}
    </div>
  );
}
