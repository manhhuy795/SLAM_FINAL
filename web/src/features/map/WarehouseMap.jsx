import { useEffect, useState } from 'react';

import {
  getFleetState,
  getLocations,
  getNavigationPath,
  getNavigationStatus,
  getRobots,
  getRosMap,
  getRosPose,
  getRosScanPoints,
  getRosState,
  getTasks,
} from '../../services/api';
import {
  subscribeRealtime,
  subscribeRealtimeStatus,
} from '../../services/realtime';
import SlamMap from './layers/SlamMap';
import { WAREHOUSE_ARENA_OVERLAY } from './layers/AmrMapLayer';
import { getAgvState } from '../robots/agv/agv';
import { agvToSharedMap } from '../robots/agv/agvAlignment';
import SavedMapControls from './SavedMapControls';
import MapEditor from './MapEditor';
import SavedMapNavigation from '../robots/amr/SavedMapNavigation';
import { mapView } from './savedMap';
import { getVisibleSlamStatus, imuAlert, receiveRosStatus } from '../robots/amr/rosStatus';
import FallbackWarehouseMap from './layers/FallbackWarehouseMap';
import useRealMaps from './useRealMaps';
import { isArenaMap } from './realMapStations';
import { RealMapDraftPanel, RealMapModeToggle, useRealMapInteraction } from './RealMapInteraction';


export default function WarehouseMap({ referencePath = null } = {}) {
  const [locations, setLocations] = useState([]);
  const [agvState,setAgvState] = useState(null);
  const [fleetState, setFleetState] = useState(null);
  const [agvAlignment,setAgvAlignment] = useState(null);
  const [robots, setRobots] = useState([]);
  const [tasks, setTasks] = useState([]);
  const [slamMap, setSlamMap] = useState(null);
  const [chosenMapMode, setMapMode] = useState('live');
  const [savedMap, setSavedMap] = useState(null);
  const mapMode = chosenMapMode ?? 'live';
  const [showAdvancedMapTools, setShowAdvancedMapTools] = useState(false);
  const [mapSession,setMapSession]=useState(null);
  const [editingMap, setEditingMap] = useState(false);
  const [mapSourceBusy, setMapSourceBusy] = useState(false);
  const [slamPose, setSlamPose] = useState(null);
  const [scanPoints, setScanPoints] = useState(null);
  const [scanReceivedAt, setScanReceivedAt] = useState(0);
  const [showLidarScan, setShowLidarScan] = useState(true);
  const [poseTrail, setPoseTrail] = useState([]);
  // null = automatic: arena frame only on warehouse_arena; the toggle sets it explicitly.
  const [showArenaOverlay, setShowArenaOverlay] = useState(null);
  const realMaps = useRealMaps();
  const mapInteraction = useRealMapInteraction();
  const [slamStatus, setSlamStatus] = useState(null);
  const [navigationStatus, setNavigationStatus] = useState(null);
  const [navigationPath, setNavigationPath] = useState(null);
  const [statusNow, setStatusNow] = useState(() => performance.now());

  const [error, setError] = useState(null);


  useEffect(() => {
    let cancelled = false;


    async function loadMap() {
      try {
        const [
          locationData,
          robotData,
          taskData,
          mapData,
          poseData,
          statusData,
          navigationStatusData,
          navigationPathData,
          scanPointsData,
        ] = await Promise.all([
          getLocations(),
          getRobots(),
          getTasks(),
          getRosMap(),
          getRosPose(),
          getRosState(),
          getNavigationStatus(),
          getNavigationPath(),
          getRosScanPoints().catch(() => null),
        ]);

        if (cancelled) {
          return;
        }

        setLocations(locationData);
        setRobots(robotData);
        setTasks(taskData);
        setSlamMap(mapData);
        setSlamPose(poseData);
        setSlamStatus(receiveRosStatus(statusData));
        setNavigationStatus(navigationStatusData);
        setNavigationPath(navigationPathData);
        setScanPoints(scanPointsData);
        if (scanPointsData) setScanReceivedAt(performance.now());
        setError(null);
      } catch (err) {
        if (!cancelled) {
          console.error(
            'Không thể tải dữ liệu bản đồ:',
            err
          );

          setError(err.message);
        }
      }
    }


    loadMap();

    return () => {
      cancelled = true;
    };
  }, []);


  useEffect(() => {
    if (!slamPose || !Number.isFinite(slamPose.x) || !Number.isFinite(slamPose.y)) {
      return;
    }
    setPoseTrail((current) => {
      const last = current[current.length - 1];
      if (last) {
        const dx = slamPose.x - last.x;
        const dy = slamPose.y - last.y;
        if (Math.hypot(dx, dy) < 0.02) {
          return current;
        }
      }
      const next = [...current, { x: slamPose.x, y: slamPose.y, frame_id: slamPose.frame_id }];
      return next.length > 1500 ? next.slice(next.length - 1500) : next;
    });
  }, [slamPose]);


  useEffect(() => {
    const interval = window.setInterval(
      () => setStatusNow(performance.now()),
      250
    );

    return () => window.clearInterval(interval);
  }, []);


  useEffect(() => {
    const unsubscribe = subscribeRealtime((message) => {
      if (message.type === 'ROBOT_STATUS_UPDATED') {
        setRobots((current) => {
          const exists = current.some(
            (robot) => robot.id === message.data.id
          );

          return exists
            ? current.map((robot) =>
              robot.id === message.data.id
                ? message.data
                : robot
            )
            : [...current, message.data];
        });
      }

      if (message.type === 'TASK_UPDATED') {
        setTasks((current) => {
          const exists = current.some(
            (task) => task.id === message.data.id
          );

          return exists
            ? current.map((task) =>
              task.id === message.data.id
                ? message.data
                : task
            )
            : [...current, message.data];
        });
      }

      if (message.type === 'SLAM_MAP_UPDATED') {
        setSlamMap(message.data);
      }

      if (message.type === 'ROBOT_POSE_UPDATED') {
        setSlamPose(message.data);
      }

      if (message.type === 'LIDAR_SCAN_UPDATED') {
        setScanPoints(message.data);
        setScanReceivedAt(performance.now());
      }

      if (message.type === 'SLAM_STATUS_UPDATED') {
        setSlamStatus(receiveRosStatus(message.data));
      }
      if (message.type === 'NAVIGATION_STATUS_UPDATED') {
        setNavigationStatus(message.data);
      }

      if (message.type === 'NAVIGATION_PATH_UPDATED') {
        setNavigationPath(message.data?.poses?.length ? message.data : null);
      }

      if (message.type === 'FLEET_STATUS_UPDATED' && message.data) {
        setFleetState(message.data);
      }

      if (message.type === 'AGV_TELEMETRY_UPDATED' && message.data) {
        setAgvState(message.data);
      }
    });

    const unsubscribeStatus = subscribeRealtimeStatus(
      (online, isReconnect) => {
        if (!online || !isReconnect) {
          return;
        }

        Promise.all([
          getLocations(),
          getRobots(),
          getTasks(),
          getRosMap(),
          getRosPose(),
          getRosState(),
          getNavigationStatus(),
          getNavigationPath(),
        ]).then(([locationData, robotData, taskData, mapData, poseData, statusData, navigationStatusData, navigationPathData]) => {
          setLocations(locationData);
          setRobots(robotData);
          setTasks(taskData);
          setSlamMap(mapData);
          setSlamPose(poseData);
          setSlamStatus(receiveRosStatus(statusData));
          setNavigationStatus(navigationStatusData);
          setNavigationPath(navigationPathData);
        }).catch((err) => {
          setError(err.message);
        });
      }
    );

    return () => {
      unsubscribe();
      unsubscribeStatus();
    };
  }, []);


  useEffect(()=>{
    let active=true;
    const load=()=>{
      getAgvState().then(v=>{if(active)setAgvState(v);}).catch(()=>{});
      getFleetState().then(v=>{if(active)setFleetState(v);}).catch(()=>{});
    };
    load();const timer=window.setInterval(load,1500);
    return ()=>{active=false;window.clearInterval(timer);};
  },[]);

  useEffect(()=>{
    if(!savedMap?.map_hash){setAgvAlignment(null);return;}
    try {setAgvAlignment(JSON.parse(window.localStorage.getItem('wrms-agv-align-'+savedMap.map_hash)||'null'));}
    catch {setAgvAlignment(null);}
  },[savedMap?.map_hash]);

  const visibleSlamStatus = getVisibleSlamStatus(
    slamStatus,
    statusNow
  );
  const activeScanPoints = scanPoints && scanReceivedAt > 0 && (statusNow - scanReceivedAt) <= 2000
    ? scanPoints
    : null;

  const view = mapView(mapMode, slamMap, savedMap, slamPose, navigationStatus?.goal, navigationPath);
  const liveFleetAgv = fleetState?.agv?.connected
    && Number.isFinite(fleetState.agv.amr_map_x)
    && Number.isFinite(fleetState.agv.amr_map_y)
    ? {
        x: fleetState.agv.amr_map_x,
        y: fleetState.agv.amr_map_y,
        yaw: fleetState.agv.amr_map_yaw ?? 0,
        label: fleetState.agv.station ? `AGV (${fleetState.agv.station})` : (fleetState.agv.robot_id || 'AGV'),
      }
    : null;
  const agvSharedPose = agvState?.connected && mapMode === 'saved' && savedMap
    ? agvToSharedMap(savedMap,agvAlignment,agvState.telemetry,agvState.robot_code) : null;
  const savedRosVisible = mapMode === 'saved' && savedMap?.id === mapSession?.map_id
    && mapSession?.state !== 'OFFLINE' && savedMap?.map_hash === mapSession?.map_hash && mapSession?.map_verified
    && mapSession?.localization_valid && Date.now()-mapSession.received_at<5000;
  const savedGoal = savedRosVisible && navigationStatus?.goal?.map_context?.map_id===savedMap.id
    ? navigationStatus.goal : null;
  const arenaVisible = showArenaOverlay ?? isArenaMap(realMaps.activeMapName);
  const realMapTools = mapMode === 'live' && Boolean(view.map) && realMaps.supported;
  // Built-in arena stations are already drawn by the arena overlay.
  const mapStations = realMaps.activeMapName
    ? realMaps.stations.filter((station) => !(arenaVisible && station.builtin))
    : null;
  const mapTitle = mapMode === 'saved' ? 'Bản đồ đã lưu' : slamMap
    ? 'Bản đồ SLAM trực tiếp'
    : 'Sơ đồ kho thử nghiệm';


  return (
    <section className="panel map-panel" aria-label={mapTitle}>
      <div className="section-header map-section-header">
        <div className="section-title-group">
          <span className="section-indicator section-indicator--orange" />

          <h2>{mapTitle}</h2>

          <span className="section-meta">
            {view.map ? `${(view.map.width * view.map.resolution).toFixed(2)} × ${(view.map.height * view.map.resolution).toFixed(2)} m` : '12.0 × 8.0 m'}
          </span>
        </div>


        <div className="map-legend">
          <Legend
            tone="orange"
            label="AMR"
          />

          <Legend
            tone="green"
            label="AGV theo vạch"
          />

          <Legend
            tone="rack"
            label="Vị trí / Kệ"
          />

          <Legend
            tone="amber"
            label="Khu vực hạn chế"
          />
        </div>
      </div>


      {showAdvancedMapTools && (
        <SavedMapControls onBusyChange={setMapSourceBusy} locked={editingMap} mode={mapMode} onModeChange={setMapMode} map={savedMap} onMapChange={setSavedMap} />
      )}
      {showAdvancedMapTools && mapMode === "saved" && view.map && <SavedMapNavigation key={"nav-"+view.map.id} map={view.map} navigation={navigationStatus} onSession={setMapSession} disabled={editingMap || mapSourceBusy} />}
      <SlamStatusStrip status={visibleSlamStatus} />
      <div className="map-toolbar">
        {mapMode === 'live' && view.map ? (
          <ul className="map-key" aria-label="Chú thích lớp bản đồ">
            {Array.isArray(referencePath) && referencePath.length > 1 && (
              <li><span className="map-key-swatch map-key-swatch--plan" />Đường dự kiến ({referencePath.length - 1} đoạn)</li>
            )}
            <li><span className="map-key-swatch map-key-swatch--trail" />Đường đã đi ({poseTrail.length} điểm)</li>
            {arenaVisible && <li><span className="map-key-swatch map-key-swatch--arena" />Sa bàn 1.455 × 1.625 m</li>}
            {realMaps.activeMapName && <li>Map <strong>{realMaps.activeMapName}</strong> · {realMaps.stations.length} trạm · {(realMaps.slamMode || '—').toUpperCase()}</li>}
            {showLidarScan && <li><span className="map-key-swatch map-key-swatch--scan" />Điểm LiDAR ({activeScanPoints?.points?.length ?? 0})</li>}
          </ul>
        ) : <span />}
        <div className="map-toolbar-actions">
          {mapMode === 'live' && view.map && (
            <>
              <button type="button" className="toggle-button" aria-pressed={showLidarScan} onClick={() => setShowLidarScan((v) => !v)}>
                Tia LiDAR
              </button>
              <button type="button" className="toggle-button" aria-pressed={arenaVisible} onClick={() => setShowArenaOverlay(!arenaVisible)}>
                Sa bàn
              </button>
            </>
          )}
          <button type="button" className="toggle-button" aria-pressed={showAdvancedMapTools} onClick={() => setShowAdvancedMapTools((v) => !v)}>
            Tải lên / mô phỏng
          </button>
          {mapMode === 'live' && view.map && (
            <button
              type="button"
              className="secondary-button"
              onClick={() => setPoseTrail(slamPose ? [{ x: slamPose.x, y: slamPose.y, frame_id: slamPose.frame_id }] : [])}
            >
              Xóa vết
            </button>
          )}
        </div>
      </div>
      {realMapTools && (
        <div className="map-toolbar real-map-toolbar">
          <span style={{ fontSize: 12 }}>Tương tác bản đồ:</span>
          <RealMapModeToggle mode={mapInteraction.mode} onChange={mapInteraction.setMode} disabled={!realMaps.activeMapName} />
        </div>
      )}
      {realMapTools && (
        <RealMapDraftPanel mode={mapInteraction.mode} draft={mapInteraction.draft} setDraft={mapInteraction.setDraft}
          activeMapName={realMaps.activeMapName} slamMode={realMaps.slamMode} onDone={realMaps.refresh}
          lastCommand={realMaps.lastCommand} />
      )}
      {mapMode==='saved' && savedMap && <div style={{padding:10,background:'var(--surface)',color:'var(--text-primary)',border:'1px solid var(--border)',borderRadius:8,marginBottom:10}}>
        <strong>Hai robot · Một bản đồ WRMS</strong>
        <p style={{fontSize:12,margin:'5px 0'}}>Căn chỉnh ba mốc AGV A, B, D bằng tọa độ mét của bản đồ đang chọn. Chỉ dùng sau khi đo thực tế; không tự kéo giãn 1.54 × 1.51 m.</p>
        <div style={{display:'flex',gap:8,flexWrap:'wrap'}}>
          {['a','b','d'].map(anchor=><label key={anchor} style={{fontSize:12}}>Mốc {anchor.toUpperCase()}:
            {['x','y'].map(axis=><input key={axis} aria-label={anchor.toUpperCase()+' '+axis} type="number" step="0.01" placeholder={axis}
              value={agvAlignment?.[anchor]?.[axis] ?? ''}
              onChange={event=>{
                const number=event.target.value===''?null:Number(event.target.value);
                const next={...(agvAlignment||{}),map_hash:savedMap.map_hash,map_id:savedMap.id,
                  [anchor]:{...(agvAlignment?.[anchor]||{}),[axis]:number}};
                setAgvAlignment(next);
                window.localStorage.setItem('wrms-agv-align-'+savedMap.map_hash,JSON.stringify(next));
              }} style={{width:75,marginLeft:4}}/>)}
          </label>)}
        </div>
        <p style={{fontSize:12,marginTop:5}}>{agvSharedPose?'AGV đã căn chỉnh: hiển thị vị trí thật trên bản đồ chung':
          'AGV chưa có phép căn chỉnh hợp lệ; không hiển thị vị trí sai lên bản đồ.'}</p>
      </div>}


      {error && (
        <div className="map-error">
          Không thể cập nhật bản đồ: {error}
        </div>
      )}


      {mapMode === 'saved' && !view.map ? (
        <div className="map-canvas saved-map-empty">Chưa chọn bản đồ đã lưu. Hãy upload hoặc chọn bản đồ từ danh sách.</div>
      ) : mapMode === 'saved' && view.map ? (
        <MapEditor key={view.map.id} agvPose={agvSharedPose} pose={savedRosVisible ? slamPose : null} goal={savedGoal} path={savedGoal ? navigationPath : null} sourceBusy={mapSourceBusy} map={view.map} onEditingChange={setEditingMap} />
      ) : view.map ? (
        <SlamMap {...view} path={null} trail={poseTrail} referencePath={referencePath} arenaOverlay={arenaVisible ? WAREHOUSE_ARENA_OVERLAY : null} scanPoints={showLidarScan ? activeScanPoints : null}
          stations={mapStations} draft={realMapTools ? mapInteraction.draft : null} interaction={realMapTools ? mapInteraction.interaction : null} agvPose={liveFleetAgv} />
      ) : (
      <FallbackWarehouseMap locations={locations} robots={robots} tasks={tasks} />
      )}
    </section>
  );
}


function SlamStatusStrip({ status }) {
  const values = status || {
    bridge_online: false,
    slam_online: false,
    map_status: 'WAITING',
    lidar_online: false,
    localization_available: false,
    tf_available: false,
  };

  const lidarState = values.lidar_status || (values.lidar_online ? 'ONLINE' : 'OFFLINE');
  const lidarSummary = values.lidar_online && Number.isFinite(values.scan_rate_hz)
    ? `${values.scan_rate_hz.toFixed(1)} Hz` : lidarState === 'STALE' ? 'trễ' : null;
  const imuWarning = imuAlert(values);

  return (
    <div className="slam-status-strip" aria-label="Trạng thái ROS">
      <RosStatus label="ROS bridge" online={values.bridge_online} />
      <RosStatus label="SLAM" online={values.slam_online} />
      <RosStatus label="Bản đồ" online={values.map_status === 'RECEIVED'} />
      <RosStatus label="LiDAR" online={values.lidar_online} stale={lidarState === 'STALE'} value={lidarSummary} />
      <RosStatus label="Định vị" online={values.localization_available} />
      <RosStatus label="TF map→base" online={values.tf_available} />
      {values.imu_status != null && (
        <RosStatus label="IMU" online={values.imu_status === 'ONLINE'} />
      )}
      {imuWarning && <p className="slam-status-alert" role="alert">{imuWarning}</p>}
      <details className="slam-status-details">
        <summary>Chi tiết LiDAR</summary>
        <dl>
          <dt>Trạng thái</dt><dd>{lidarState}</dd>
          <dt>Tần số quét</dt><dd>{metric(values.scan_rate_hz, 1, 'Hz')}</dd>
          <dt title="Tuổi bản quét lúc bridge gửi + thời gian từ lúc trình duyệt nhận">Tuổi bản quét</dt><dd>{metric(values.last_scan_age_ms, 0, 'ms')}</dd>
          <dt>Frame</dt><dd>{values.scan_frame_id || '—'}</dd>
          <dt title="Số tia hợp lệ trong khoảng range_min..range_max">Điểm hợp lệ</dt>
          <dd>{values.lidar_online && values.scan_points_total != null ? `${values.scan_points_valid ?? '—'}/${values.scan_points_total}` : '—'}</dd>
          <dt>Vật cản gần nhất</dt><dd>{metric(values.lidar_online ? values.nearest_obstacle_m : null, 2, 'm')}</dd>
          <dt title="Khoảng hở giữa hai bản quét; lớn nhất từ khi bridge khởi động">Khoảng hở / lớn nhất</dt>
          <dd>{metric(values.scan_gap_ms, 0, 'ms')} / {metric(values.scan_max_gap_ms, 0, 'ms')}</dd>
          <dt title="Thời gian từ lần trình duyệt nhận cập nhật trạng thái gần nhất">Cập nhật</dt><dd>{metric(values.update_age_ms, 0, 'ms')}</dd>
        </dl>
      </details>
    </div>
  );
}


function metric(value, digits, unit) {
  return Number.isFinite(value) ? `${value.toFixed(digits)} ${unit}` : '—';
}


function RosStatus({ label, online, value, stale = false }) {
  const state = stale ? 'stale' : online ? 'online' : 'offline';
  const text = stale ? 'trễ' : online ? 'hoạt động' : 'mất kết nối';
  return (
    <span className={`slam-status-item slam-status-item--${state}`} title={`${label}: ${text}`}>
      <span className="slam-status-dot" aria-hidden="true" />
      <span>{label}</span>
      {value && <strong>{value}</strong>}
      <span className="visually-hidden">{text}</span>
    </span>
  );
}


function Legend({
  tone,
  label,
}) {
  return (
    <span
      className={
        `legend-item legend-item--${tone}`
      }
    >
      <span className="legend-swatch" />
      {label}
    </span>
  );
}


