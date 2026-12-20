import { toSvgX, toSvgY } from './fallbackCoordinates';

export default function LocationsLayer({ locations, activeTasks, bounds = null }) {
  return locations.map((location) => (
    <MapLocation
      key={location.id}
      location={location}
      bounds={bounds}
      task={findTaskAtLocation(location.id, activeTasks)}
    />
  ));
}

function MapLocation({
  location,
  bounds = null,
  task,
}) {
  const x = toSvgX(location.x, bounds);
  const y = toSvgY(location.y, bounds);

  const config =
    getLocationConfig(
      location.location_type
    );

  const shortName = location.name && location.name.length > 22
    ? `${location.name.slice(0, 21)}…`
    : location.name;

  const width =
    location.location_type === 'RACK'
      ? 112
      : 108;

  const height =
    location.location_type === 'RACK'
      ? 36
      : 42;


  return (
    <g
      transform={
        `translate(${
          x - width / 2
        } ${
          y - height / 2
        })`
      }
      opacity={
        location.is_active
          ? 1
          : 0.45
      }
    >
      <rect
        width={width}
        height={height}
        rx="4"
        fill="#0E1014"
        stroke={
          task
            ? '#FF7300'
            : config.stroke
        }
        strokeWidth={
          task
            ? 1.4
            : 1
        }
      />


      <text
        x="7"
        y="7"
        fill={config.color}
        fontFamily="Inter, Arial, sans-serif"
        fontSize="7.5"
        fontWeight="700"
        dominantBaseline="hanging"
      >
        {shortName}
      </text>


      {location.location_type === 'RACK' && Number(location.capacity) > 0 && (
        <>
          <rect
            x={width - 31}
            y="5"
            width="26"
            height="11"
            rx="3"
            fill="#161C24"
            stroke="#334155"
            strokeWidth="0.6"
          />
          <text
            x={width - 18}
            y="10.5"
            textAnchor="middle"
            dominantBaseline="central"
            fill="#CBD5E1"
            fontFamily="JetBrains Mono, monospace"
            fontSize="5.8"
            fontWeight="700"
          >
            {Number(location.stock_qty ?? 0)}/{Number(location.capacity)}
          </text>
        </>
      )}


      <text
        x="7"
        y="21"
        fill="#94A3B8"
        fontFamily="JetBrains Mono, monospace"
        fontSize="6.3"
        dominantBaseline="hanging"
      >
        {location.code} ({Number(location.x).toFixed(2)}, {Number(location.y).toFixed(2)})
      </text>


      {task && (
        <>
          <rect
            x={width - 39}
            y={height - 14}
            width="35"
            height="10"
            fill="#08090C"
            stroke="#FF7300"
            strokeWidth="0.6"
          />

          <text
            x={width - 36}
            y={height - 12}
            fill="#FF7300"
            fontFamily="JetBrains Mono, monospace"
            fontSize="5.7"
            fontWeight="700"
            dominantBaseline="hanging"
          >
            {task.task_code}
          </text>
        </>
      )}
    </g>
  );
}


function getLocationConfig(type) {
  const configs = {
    HOME: {
      color: '#FF7300',
      stroke: '#FF7300',
    },

    RACK: {
      color: '#F1F5F9',
      stroke: '#2A313D',
    },

    PICKUP: {
      color: '#8BA888',
      stroke: '#8BA888',
    },

    DELIVERY: {
      color: '#8BA888',
      stroke: '#8BA888',
    },

    CHARGING: {
      color: '#8BA888',
      stroke: '#8BA888',
    },
  };


  return (
    configs[type] ?? {
      color: '#F1F5F9',
      stroke: '#2A313D',
    }
  );
}


function findTaskAtLocation(
  locationId,
  tasks
) {
  return tasks.find(
    (task) =>
      task.pickup_location_id ===
        locationId ||
      task.dropoff_location_id ===
        locationId
  );
}


