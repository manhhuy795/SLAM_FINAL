import {
  SVG_LEFT,
  SVG_TOP,
  SVG_WIDTH,
  SVG_HEIGHT,
  computeFallbackBounds,
  toSvgX,
  toSvgY,
  canPlaceOnFallbackMap,
} from './fallbackCoordinates';
import RestrictedZone from './RestrictedZones';
import LocationsLayer from './LocationsLayer';
import { TERMINAL_TASK_STATUSES } from '../../../shared/taskStatus';



export default function FallbackWarehouseMap({ locations, robots, tasks, agvPose = null }) {
  const activeTasks = tasks.filter(
    (task) =>
      !TERMINAL_TASK_STATUSES.has(
        task.status
      )
  );


  const hasLiveAgv = Boolean(
    agvPose
    && Number.isFinite(Number(agvPose.x))
    && Number.isFinite(Number(agvPose.y))
  );
  const positionedRobots = robots.filter(canPlaceOnFallbackMap);
  const bounds = computeFallbackBounds(locations, positionedRobots);
  const unpositionedCount = robots.filter(robot => robot.robot_type !== 'LINE' && !canPlaceOnFallbackMap(robot)).length;
  const uncalibratedAgvs = hasLiveAgv ? [] : robots.filter(robot => robot.robot_type === 'LINE');

  return (
      <div className="map-canvas warehouse-map-schematic">
        <svg
          viewBox="0 0 640 340"
          role="img"
          aria-label="Bản đồ tổng quan kho hàng"
        >
          <defs>
            <pattern
              id="grid-pattern"
              width="20"
              height="20"
              patternUnits="userSpaceOnUse"
            >
              <path
                d="M 20 0 L 0 0 0 20"
                fill="none"
                stroke="#12151B"
                strokeWidth="0.8"
              />
            </pattern>


            <pattern
              id="hazard-pattern"
              width="8"
              height="8"
              patternUnits="userSpaceOnUse"
              patternTransform="rotate(45)"
            >
              <line
                x1="0"
                y1="0"
                x2="0"
                y2="8"
                stroke="#F59E0B"
                strokeWidth="1.8"
                opacity="0.35"
              />
            </pattern>
          </defs>


          {/* Nền */}
          <rect
            width="640"
            height="340"
            fill="url(#grid-pattern)"
          />

          <rect
            x={SVG_LEFT}
            y={SVG_TOP}
            width={SVG_WIDTH}
            height={SVG_HEIGHT}
            fill="none"
            stroke="#1E2229"
            strokeWidth="1.5"
          />


          {/* Tọa độ */}
          <MapCoordinates bounds={bounds} />


          {/* Khu vực hạn chế: chỉ hiển thị trên sơ đồ testbed 12x8m cũ */}
          {!bounds.isCompactArena && <RestrictedZone />}


          {/* Lối đi chính nối các kệ trên sơ đồ kho */}
          {bounds.isCompactArena && <ArenaAisles locations={locations} bounds={bounds} />}

          {/* Location thật từ DB */}
          <LocationsLayer locations={locations} activeTasks={activeTasks} bounds={bounds} />


          {/* Robot chỉ render khi có tọa độ thật */}
          {positionedRobots.map((robot) => (
            <RobotMarker
              key={robot.id}
              robot={robot}
              bounds={bounds}
              task={findRobotTask(
                robot.id,
                activeTasks
              )}
            />
          ))}

          {/* AGV dò line (LINE-01 / AGV_Ver2) đã quy đổi sang hệ tọa độ sa bàn AMR */}
          {hasLiveAgv && <LiveAgvMarker agvPose={agvPose} bounds={bounds} />}
        </svg>


        {(unpositionedCount > 0 || uncalibratedAgvs.length > 0) && (
          <div className="map-telemetry-note" role="status">
            {unpositionedCount > 0 && <div>{unpositionedCount} robot chưa có dữ liệu vị trí</div>}
            {uncalibratedAgvs.map(robot => (
              <div key={robot.id}>{robot.robot_code}: chưa kết nối hoặc chưa có tọa độ</div>
            ))}
          </div>
        )}
      </div>

  );
}

function ArenaAisles({ locations, bounds }) {
  const byCode = Object.fromEntries(locations.map((loc) => [loc.code, loc]));
  const pairs = [
    ['HOME', 'PICKUP'],
    ['PICKUP', 'DE_DO_1'],
    ['PICKUP', 'DE_DO_2'],
    ['PICKUP', 'DE_DO_3'],
  ].filter(([a, b]) => byCode[a] && byCode[b]);

  return (
    <g>
      {pairs.map(([a, b]) => (
        <line
          key={`${a}-${b}`}
          x1={toSvgX(byCode[a].x, bounds)}
          y1={toSvgY(byCode[a].y, bounds)}
          x2={toSvgX(byCode[b].x, bounds)}
          y2={toSvgY(byCode[b].y, bounds)}
          stroke="#273244"
          strokeWidth="3"
          strokeDasharray="5 4"
          strokeLinecap="round"
        />
      ))}
    </g>
  );
}

function MapCoordinates({ bounds }) {
  const fmt = (v) => `${Number(v).toFixed(1)}m`;
  const topY = bounds.flipY ? bounds.maxY : bounds.minY;
  const bottomY = bounds.flipY ? bounds.minY : bounds.maxY;
  return (
    <>
      <MapText x="20" y="22" text={`[${fmt(bounds.minX)}, ${fmt(topY)}]`} />
      <MapText x="542" y="22" text={`[${fmt(bounds.maxX)}, ${fmt(topY)}]`} />
      <MapText x="20" y="314" text={`[${fmt(bounds.minX)}, ${fmt(bottomY)}]`} />
      <MapText x="536" y="314" text={`[${fmt(bounds.maxX)}, ${fmt(bottomY)}]`} />
    </>
  );
}


function MapText({
  x,
  y,
  text,
}) {
  return (
    <text
      x={x}
      y={y}
      fill="#94A3B8"
      fontFamily="JetBrains Mono, monospace"
      fontSize="7"
    >
      {text}
    </text>
  );
}


// The fallback schematic has no map identity to validate AGV-local odometry against.
function RobotMarker({
  robot,
  bounds = null,
  task,
}) {
  const status = robot.status;

  const x = toSvgX(status.x, bounds);
  const y = toSvgY(status.y, bounds);

  const online =
    status.online ?? false;

  const isLine =
    robot.robot_type === 'LINE';

  const color =
    isLine
      ? '#8BA888'
      : '#FF7300';


  const yawDegrees =
    status.yaw === null ||
    status.yaw === undefined
      ? 0
      : status.yaw *
        (180 / Math.PI);


  return (
    <g
      transform={`translate(${x} ${y})`}
      opacity={online ? 1 : 0.5}
    >
      {isLine ? (
        <polygon
          points="0,-8 8,0 0,8 -8,0"
          fill={color}
          stroke="#000000"
          strokeWidth="1.2"
        />
      ) : (
        <>
          <circle
            cx="0"
            cy="0"
            r="10"
            fill={color}
            stroke="#FFFFFF"
            strokeWidth="1.1"
          />

          <polygon
            points="-3,-5 6,0 -3,5"
            fill="#000000"
            transform={
              `rotate(${yawDegrees})`
            }
          />

          <circle
            cx="0"
            cy="0"
            r="15"
            fill="none"
            stroke={color}
            strokeDasharray="2 2"
            strokeWidth="0.8"
          />
        </>
      )}


      <RobotLabel
        robot={robot}
        task={task}
        color={color}
        right={isLine}
      />
    </g>
  );
}


function RobotLabel({
  robot,
  task,
  color,
  right,
}) {
  const x =
    right
      ? 13
      : -82;

  const textX =
    x + 6;


  return (
    <>
      <rect
        x={x}
        y="-15"
        width="68"
        height="31"
        rx="2"
        fill="#08090C"
        stroke={color}
        strokeWidth="0.8"
      />


      <text
        x={textX}
        y="-10"
        fill={color}
        fontFamily="Inter, Arial, sans-serif"
        fontSize="7.5"
        fontWeight="700"
        dominantBaseline="hanging"
      >
        {robot.robot_code}
      </text>


      <text
        x={textX}
        y="2"
        fill="#CBD5E1"
        fontFamily="JetBrains Mono, monospace"
        fontSize="6"
        dominantBaseline="hanging"
      >
        {task
          ? task.task_code
          : 'Không có task'}
      </text>
    </>
  );
}


function LiveAgvMarker({ agvPose, bounds }) {
  const x = toSvgX(agvPose.x, bounds);
  const y = toSvgY(agvPose.y, bounds);
  const rawYawDeg = Number.isFinite(Number(agvPose.yaw))
    ? Number(agvPose.yaw) * (180 / Math.PI)
    : 0;
  const svgRot = bounds?.flipY ? -rawYawDeg : rawYawDeg;
  const label = agvPose.label || 'LINE-01 (AGV)';
  const labelWidth = Math.max(76, Math.min(130, label.length * 5.2 + 14));

  return (
    <g transform={`translate(${x} ${y})`}>
      <circle
        cx="0"
        cy="0"
        r="15"
        fill="none"
        stroke="#10B981"
        strokeDasharray="2 2"
        strokeWidth="0.9"
      />
      <polygon
        points="0,-10 10,0 0,10 -10,0"
        fill="#10B981"
        stroke="#FFFFFF"
        strokeWidth="1.2"
      />
      <polygon
        points="-3,-4.5 7,0 -3,4.5"
        fill="#052E16"
        transform={`rotate(${svgRot})`}
      />
      <rect
        x="13"
        y="-14"
        width={labelWidth}
        height="28"
        rx="3"
        fill="#08090C"
        stroke="#10B981"
        strokeWidth="0.9"
      />
      <text
        x="19"
        y="-9"
        fill="#34D399"
        fontFamily="Inter, Arial, sans-serif"
        fontSize="7.3"
        fontWeight="700"
        dominantBaseline="hanging"
      >
        {label}
      </text>
      <text
        x="19"
        y="3"
        fill="#CBD5E1"
        fontFamily="JetBrains Mono, monospace"
        fontSize="6"
        dominantBaseline="hanging"
      >
        ({Number(agvPose.x).toFixed(2)}, {Number(agvPose.y).toFixed(2)})
      </text>
    </g>
  );
}


function findRobotTask(
  robotId,
  tasks
) {
  return tasks.find(
    (task) =>
      task.robot_id === robotId
  );
}




