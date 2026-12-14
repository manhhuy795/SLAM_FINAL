import { useCallback, useEffect, useRef, useState } from 'react';
import {
  AlertTriangle,
  Camera,
  CheckCircle2,
  Lock,
  Navigation,
  RefreshCw,
  ScanSearch,
  ShieldCheck,
  Video,
} from 'lucide-react';

import {
  cancelCvBatchTask,
  captureAndPredictAmrCamera,
  dispatchBatchFromCv,
  dispatchFromCv,
  dispatchPickupOrder,
  getAmrCameraConfig,
  getNavigationStatus,
  getTaskUnloadContext,
  getTasks,
  overrideTaskPickup,
  overrideTaskUnload,
  predictCargoClass,
  sendNavigationGoal,
  verifyTaskPickup,
  verifyTaskUnload,
} from '../../../services/api';
import useRealMaps from '../../map/useRealMaps';
import { isArenaMap, resolveCargoStations } from '../../map/realMapStations';
import { subscribeRealtime } from '../../../services/realtime';

const DEFAULT_PI_CAMERA_URL = 'http://192.168.1.192:8081';

const SHELF_MAP = {
  cylinder: {
    rackCode: 'DE_DO_1',
    rackLabel: 'Kệ 1 — Hàng Điện tử',
    viName: 'Hình trụ (Cylinder)',
    shortVi: 'Hình trụ',
    color: '#ea580c',
  },
  rectangular_box: {
    rackCode: 'DE_DO_2',
    rackLabel: 'Kệ 2 — Hàng Cơ khí',
    viName: 'Hộp chữ nhật (Box)',
    shortVi: 'Hộp chữ nhật',
    color: '#16a34a',
  },
  triangular_prism: {
    rackCode: 'DE_DO_3',
    rackLabel: 'Kệ 3 — Dụng cụ',
    viName: 'Lăng trụ tam giác (Prism)',
    shortVi: 'Lăng trụ',
    color: '#9333ea',
  },
};

const RACK_TO_CLASS = {
  DE_DO_1: 'cylinder',
  DE_DO_2: 'rectangular_box',
  DE_DO_3: 'triangular_prism',
};

function getClassMeta(className) {
  return SHELF_MAP[className] || {
    rackCode: null,
    rackLabel: 'Chặn — Vật thể lạ (OOD)',
    viName: className === 'unknown' ? 'Vật thể lạ (OOD)' : (className || 'Vật thể lạ'),
    shortVi: 'Vật thể lạ',
    color: '#dc2626',
  };
}

function isActiveAmrTask(task, robotId) {
  if (!task) return false;
  if (robotId != null && task.robot_id !== robotId) return false;
  return (
    task.status === 'MOVING_TO_PICKUP'
    || task.status === 'ARRIVED_AT_PICKUP'
    || task.status === 'TRANSPORTING'
    || task.status === 'ARRIVED_AT_DELIVERY'
  );
}

export default function AmrCameraPanel({ robot, live = null }) {
  const [sourceMode, setSourceMode] = useState('pi'); // 'pi' | 'browser'
  const [cameraUrl, setCameraUrl] = useState(DEFAULT_PI_CAMERA_URL);
  const [streamKey, setStreamKey] = useState(0);
  const [streamError, setStreamError] = useState('');
  const [piForceConnect, setPiForceConnect] = useState(false);

  const amrOnline = Boolean(live?.online ?? robot?.status?.online);
  const piStreamActive = sourceMode === 'pi' && (amrOnline || piForceConnect) && !streamError;

  // Delivery gate & hands-free auto-scan options
  const [requireUnloadVerify, setRequireUnloadVerify] = useState(true);
  const [autoReturnHome, setAutoReturnHome] = useState(true);
  const [autoScan, setAutoScan] = useState(true);
  const [autoDispatchOnScan, setAutoDispatchOnScan] = useState(false);
  const [autoPollUnload, setAutoPollUnload] = useState(true);
  const [autoPollPickup, setAutoPollPickup] = useState(true);
  const [stableScanCount, setStableScanCount] = useState(0);
  const [queuedStopsCount, setQueuedStopsCount] = useState(0);
  const scanningRef = useRef(false);
  const stableScanRef = useRef({ key: '', count: 0 });

  // Active task tracking (for ARRIVED_AT_PICKUP & ARRIVED_AT_DELIVERY locks)
  const [activeTask, setActiveTask] = useState(null);
  const [navStatus, setNavStatus] = useState(null);
  const [unloadContext, setUnloadContext] = useState(null);
  const [verifyBusy, setVerifyBusy] = useState(false);
  const [overrideBusy, setOverrideBusy] = useState(false);
  const [verifyResult, setVerifyResult] = useState(null);
  const [pickupVerifyResult, setPickupVerifyResult] = useState(null);
  const verifyingRef = useRef(false);
  const overrideBusyRef = useRef(false);
  const activeTaskIdRef = useRef(null);
  activeTaskIdRef.current = activeTask?.id ?? null;

  const robotMoving = navStatus?.state === 'SENDING' || navStatus?.state === 'NAVIGATING';

  // Browser local USB webcam state
  const videoRef = useRef(null);
  const streamRef = useRef(null);
  const [browserCamOn, setBrowserCamOn] = useState(false);

  // Recognition & dispatch state
  const [busy, setBusy] = useState(false);
  const [snapshotUrl, setSnapshotUrl] = useState('');
  const [recognition, setRecognition] = useState(null);
  const [resolvedClass, setResolvedClass] = useState(null);
  const [resolvedClasses, setResolvedClasses] = useState([]);
  const [blockReason, setBlockReason] = useState('');
  const [dispatchResult, setDispatchResult] = useState(null);
  const [error, setError] = useState('');

  // cargo_class -> station of the active real-robot map. warehouse_arena keeps the WMS
  // task flow (DE_DO_1/2/3 + 2-shot unload verification); other maps send Nav2 straight
  // to the room/station that carries the matching cargo_class.
  const realMaps = useRealMaps();
  const roomMode = !isArenaMap(realMaps.activeMapName);
  const cargoStations = resolveCargoStations(realMaps.stations, realMaps.activeMapName);
  const classMeta = (className) => {
    const base = getClassMeta(className);
    if (!roomMode || !SHELF_MAP[className]) return base;
    const station = cargoStations[className];
    return {
      ...base,
      rackCode: station?.name || null,
      rackLabel: station ? (station.label || station.name) : `Map ${realMaps.activeMapName} chưa gán trạm cho lớp này`,
    };
  };

  async function deliverToStation(className) {
    const station = cargoStations[className];
    if (!station || !Number.isFinite(Number(station.x)) || !Number.isFinite(Number(station.y))) {
      throw new Error(`Map ${realMaps.activeMapName} chưa có trạm nào gán loại hàng ${className}.`);
    }
    const nav = await sendNavigationGoal({ x: Number(station.x), y: Number(station.y), yaw: Number(station.yaw) || 0 });
    setDispatchResult({
      dispatched: true,
      nav_mode: 'NAV2_MAP_STATION',
      target_station: station.name,
      message: `Đã gửi Nav2 #${nav?.command_id ?? '?'} tới ${station.name} (${Number(station.x).toFixed(2)}, ${Number(station.y).toFixed(2)}) trên map ${realMaps.activeMapName}.`,
    });
  }

  // Load server-pinned camera URL and single-source tray config (SSRF-safe)
  useEffect(() => {
    let active = true;
    getAmrCameraConfig()
      .then((cfg) => {
        if (!active) return;
        if (cfg?.camera_url) setCameraUrl(cfg.camera_url);
      })
      .catch(() => {});
    return () => { active = false; };
  }, []);

  // Track active AMR task + navigation state via initial fetch + realtime events
  useEffect(() => {
    let active = true;
    getTasks()
      .then((tasks) => {
        if (!active || !Array.isArray(tasks)) return;
        const found = tasks.find((t) => isActiveAmrTask(t, robot?.id)) || null;
        setActiveTask(found);
      })
      .catch(() => {});

    getNavigationStatus()
      .then((status) => {
        if (active && status) setNavStatus(status);
      })
      .catch(() => {});

    const unsub = subscribeRealtime((msg) => {
      if (msg?.type === 'NAVIGATION_STATUS_UPDATED' && msg.data) {
        setNavStatus(msg.data);
        return;
      }
      if (msg?.type !== 'TASK_UPDATED' || !msg.data) return;
      const updated = msg.data;
      if (robot?.id != null && updated.robot_id !== robot.id) return;
      setActiveTask((prev) => {
        if (isActiveAmrTask(updated, robot?.id)) return updated;
        if (prev && prev.id === updated.id) return null;
        return prev;
      });
    });

    return () => {
      active = false;
      unsub();
    };
  }, [robot?.id]);

  // Fetch expected remaining items & auto-enable hands-free unload polling on arrival at rack
  useEffect(() => {
    if (activeTask?.status !== 'ARRIVED_AT_DELIVERY') {
      setUnloadContext(null);
      return undefined;
    }
    // Clear any stale verifyResult from a previous stop in a multi-rack batch
    setVerifyResult((prev) => (prev && prev.task?.id === activeTask.id ? prev : null));
    setAutoPollUnload(true);
    let active = true;
    getTaskUnloadContext(activeTask.id)
      .then((ctx) => {
        if (!active || !ctx) return;
        setUnloadContext(ctx);
        setQueuedStopsCount(Array.isArray(ctx.remaining_stops) ? ctx.remaining_stops.length : 0);
      })
      .catch(() => {});
    return () => { active = false; };
  }, [activeTask?.id, activeTask?.status]);

  // Reset pickup verification banner when entering ARRIVED_AT_PICKUP
  useEffect(() => {
    if (activeTask?.status !== 'ARRIVED_AT_PICKUP') {
      return;
    }
    setPickupVerifyResult((prev) => (prev && prev.task?.id === activeTask.id ? prev : null));
    setAutoPollPickup(true);
  }, [activeTask?.id, activeTask?.status]);

  // Clear pre-departure OOD/block warnings once the robot is moving or executing a delivery task
  useEffect(() => {
    const afterDeparture = (
      robotMoving
      || activeTask?.status === 'TRANSPORTING'
      || activeTask?.status === 'ARRIVED_AT_DELIVERY'
    );
    if (afterDeparture) {
      setBlockReason('');
    }
  }, [robotMoving, activeTask?.status]);

  function stopBrowserCam() {
    streamRef.current?.getTracks().forEach((t) => t.stop());
    streamRef.current = null;
    if (videoRef.current) videoRef.current.srcObject = null;
    setBrowserCamOn(false);
  }

  useEffect(() => () => {
    streamRef.current?.getTracks().forEach((t) => t.stop());
  }, []);

  async function openBrowserCam() {
    stopBrowserCam();
    setError('');
    if (!navigator.mediaDevices?.getUserMedia) {
      setError('Trình duyệt không hỗ trợ mở camera USB trực tiếp.');
      return;
    }
    try {
      const next = await navigator.mediaDevices.getUserMedia({ audio: false, video: true });
      streamRef.current = next;
      if (videoRef.current) videoRef.current.srcObject = next;
      setBrowserCamOn(true);
    } catch (err) {
      setError(`Không thể mở camera USB trên máy tính: ${err.message}`);
    }
  }

  async function captureBrowserFrameBlob() {
    const video = videoRef.current;
    if (!video || !browserCamOn) {
      throw new Error('Hãy bấm "Mở camera USB" trước khi chụp.');
    }
    const w = video.videoWidth || 640;
    const h = video.videoHeight || 480;
    const canvas = document.createElement('canvas');
    canvas.width = w;
    canvas.height = h;
    canvas.getContext('2d').drawImage(video, 0, 0, w, h);
    const dataUrl = canvas.toDataURL('image/jpeg', 0.9);
    const blob = await new Promise((resolve) => canvas.toBlob(resolve, 'image/jpeg', 0.9));
    return { dataUrl, blob };
  }

  async function runPiCapture(autoDispatch) {
    setBusy(true);
    setError('');
    setBlockReason('');
    setDispatchResult(null);
    setVerifyResult(null);
    try {
      const res = await captureAndPredictAmrCamera({
        auto_dispatch: autoDispatch && !roomMode,
        auto_navigate: true,
        require_unload_verification: requireUnloadVerify,
        robot_id: robot?.id ?? null,
      });
      setSnapshotUrl(res.image_data_url || '');
      setRecognition(res.recognition || null);
      const nextClasses = Array.isArray(res.resolved_classes) && res.resolved_classes.length > 0
        ? res.resolved_classes
        : (res.resolved_class ? [res.resolved_class] : []);
      setResolvedClass(nextClasses[0] || null);
      setResolvedClasses(nextClasses);
      setBlockReason(res.block_reason || '');
      setDispatchResult(res.dispatch || null);
      if (roomMode && autoDispatch && nextClasses.length > 0) {
        await deliverToStation(nextClasses[0]);
      }
      if (res.dispatch?.task && isActiveAmrTask(res.dispatch.task, robot?.id)) {
        setActiveTask(res.dispatch.task);
        setQueuedStopsCount(Number(res.dispatch?.queued_count || 0));
      }
      return { nextClasses, blockReason: res.block_reason || '', dispatched: Boolean(res.dispatch?.dispatched) };
    } catch (err) {
      setError(err.message || 'Lỗi chụp ảnh / nhận diện từ camera Pi 5.');
      if (sourceMode === 'pi' && !autoDispatch) {
        setStreamError('offline');
      }
      return null;
    } finally {
      setBusy(false);
    }
  }

  async function runBrowserCapture(autoDispatch) {
    setBusy(true);
    setError('');
    setBlockReason('');
    setDispatchResult(null);
    setVerifyResult(null);
    try {
      const { dataUrl, blob } = await captureBrowserFrameBlob();
      const form = new FormData();
      form.append('file', blob, 'amr_tray_capture.jpg');

      const rec = await predictCargoClass(form);
      setSnapshotUrl(dataUrl);
      setRecognition(rec);

      const detected = rec?.detected_objects || [];
      const unknowns = detected.filter((o) => !SHELF_MAP[o.class_name]);
      const uniqueKnown = [...new Set(detected.map((o) => o.class_name).filter((c) => SHELF_MAP[c]))];
      const hasLowConf = Boolean(rec?.needs_review) || detected.some((o) => o.needs_review);

      let nextClasses = [];
      let reason = '';
      if (detected.length === 0) {
        reason = 'Không phát hiện vật phẩm nào trên khay.';
      } else if (robotMoving) {
        reason = '';
      } else if (unknowns.length > 0) {
        reason = 'Phát hiện VẬT THỂ LẠ (ngoài 3 lớp chuẩn) — chặn điều phối để kiểm tra an toàn!';
      } else if (hasLowConf) {
        const minConf = Math.min(...detected.map((o) => Number(o.confidence_percent || 0)));
        reason = `Có vật phẩm nhận diện chưa đủ tin cậy (${minConf.toFixed(1)}%) — cần người vận hành xác nhận.`;
      } else {
        nextClasses = uniqueKnown;
      }

      const nextClass = nextClasses[0] || null;
      setResolvedClass(nextClass);
      setResolvedClasses(nextClasses);
      setBlockReason(reason);

      if (autoDispatch && nextClasses.length > 0 && roomMode) {
        await deliverToStation(nextClasses[0]);
      } else if (autoDispatch && nextClasses.length === 1) {
        const conf = Math.max(...detected.map((o) => Number(o.confidence_percent || 0)));
        const disp = await dispatchFromCv({
          predicted_class: nextClasses[0],
          confidence_percent: conf,
          auto_navigate: true,
          require_unload_verification: requireUnloadVerify,
          robot_id: robot?.id ?? null,
        });
        setDispatchResult(disp);
        if (disp?.task && isActiveAmrTask(disp.task, robot?.id)) {
          setActiveTask(disp.task);
        }
      } else if (autoDispatch && nextClasses.length >= 2) {
        const confsByClass = {};
        for (const obj of detected) {
          const c = obj.class_name;
          const v = Number(obj.confidence_percent || 0);
          if (SHELF_MAP[c] && (confsByClass[c] == null || v > confsByClass[c])) {
            confsByClass[c] = v;
          }
        }
        const disp = await dispatchBatchFromCv({
          predicted_classes: nextClasses,
          confidences_by_class: confsByClass,
          auto_navigate: true,
          require_unload_verification: requireUnloadVerify,
          robot_id: robot?.id ?? null,
        });
        setDispatchResult(disp);
        if (disp?.task && isActiveAmrTask(disp.task, robot?.id)) {
          setActiveTask(disp.task);
          setQueuedStopsCount(Number(disp?.queued_count || 0));
        }
      }
      return { nextClasses, blockReason: reason, dispatched: Boolean(autoDispatch && nextClasses.length > 0) };
    } catch (err) {
      setError(err.message || 'Lỗi nhận diện từ webcam máy tính.');
      return null;
    } finally {
      setBusy(false);
    }
  }

  async function handleBatchDispatch(classes) {
    if (!Array.isArray(classes) || classes.length === 0) return;
    setBusy(true);
    setError('');
    setVerifyResult(null);
    try {
      if (roomMode) {
        await deliverToStation(classes[0]);
        return;
      }
      const confsByClass = {};
      for (const obj of recognition?.detected_objects || []) {
        const c = obj.class_name;
        const v = Number(obj.confidence_percent || 0);
        if (SHELF_MAP[c] && (confsByClass[c] == null || v > confsByClass[c])) {
          confsByClass[c] = v;
        }
      }
      const disp = await dispatchBatchFromCv({
        predicted_classes: classes,
        confidences_by_class: confsByClass,
        auto_navigate: true,
        require_unload_verification: requireUnloadVerify,
        robot_id: robot?.id ?? null,
      });
      setDispatchResult(disp);
      if (disp?.task && isActiveAmrTask(disp.task, robot?.id)) {
        setActiveTask(disp.task);
        setQueuedStopsCount(Number(disp?.queued_count || 0));
      }
    } catch (err) {
      setError(err.message || 'Không thể gửi lộ trình giao tuần tự nhiều kệ.');
    } finally {
      setBusy(false);
    }
  }

  async function handleManualDispatch(className) {
    setBusy(true);
    setError('');
    setVerifyResult(null);
    try {
      if (roomMode) {
        await deliverToStation(className);
        return;
      }
      const disp = await dispatchFromCv({
        predicted_class: className,
        confidence_percent: recognition?.confidence_percent ?? null,
        auto_navigate: true,
        require_unload_verification: requireUnloadVerify,
        robot_id: robot?.id ?? null,
      });
      setDispatchResult(disp);
      if (disp?.task && isActiveAmrTask(disp.task, robot?.id)) {
        setActiveTask(disp.task);
        setQueuedStopsCount(0);
      }
    } catch (err) {
      setError(err.message || 'Không thể gửi lệnh giao hàng về kệ.');
    } finally {
      setBusy(false);
    }
  }

  const handleVerifyUnload = useCallback(async () => {
    if (
      !activeTask
      || activeTask.status !== 'ARRIVED_AT_DELIVERY'
      || verifyingRef.current
      || overrideBusyRef.current
    ) {
      return;
    }
    const targetTaskId = activeTask.id;
    verifyingRef.current = true;
    setVerifyBusy(true);
    setError('');
    try {
      const submitOnce = async () => {
        const form = new FormData();
        form.append('auto_return_home', autoReturnHome ? 'true' : 'false');
        if (sourceMode === 'browser') {
          const { blob } = await captureBrowserFrameBlob();
          form.append('file', blob, 'amr_unload_verify.jpg');
        }
        return verifyTaskUnload(targetTaskId, form);
      };

      let res = await submitOnce();
      if (activeTaskIdRef.current !== targetTaskId || overrideBusyRef.current) return;
      // Browser webcam mode requires 2 consecutive clean frames server-side; auto-capture frame 2 after 300ms.
      if (
        sourceMode === 'browser'
        && !res.verified
        && res.confirmations > 0
        && res.confirmations < (res.required_confirmations || 2)
      ) {
        setVerifyResult(res);
        if (res.image_data_url) setSnapshotUrl(res.image_data_url);
        if (res.recognition) setRecognition(res.recognition);
        await new Promise((resolve) => window.setTimeout(resolve, 300));
        if (activeTaskIdRef.current !== targetTaskId || overrideBusyRef.current) return;
        res = await submitOnce();
      }
      if (activeTaskIdRef.current !== targetTaskId || overrideBusyRef.current) return;

      setVerifyResult(res);
      if (Array.isArray(res.remaining_stops)) {
        setUnloadContext((prev) => ({ ...(prev || {}), remaining_stops: res.remaining_stops }));
      }
      if (res.image_data_url) setSnapshotUrl(res.image_data_url);
      if (res.recognition) setRecognition(res.recognition);
      if (res.verified) {
        setAutoPollUnload(false);
        setUnloadContext(null);
        setQueuedStopsCount(Number(res.remaining_queued_stops || 0));
        if (res.next_task && isActiveAmrTask(res.next_task, robot?.id)) {
          setActiveTask(res.next_task);
        } else {
          setActiveTask(null);
        }
      }
    } catch (err) {
      if (activeTaskIdRef.current !== targetTaskId || overrideBusyRef.current) return;
      setError(err.message || 'Lỗi kiểm tra xác minh dỡ hàng.');
    } finally {
      verifyingRef.current = false;
      setVerifyBusy(false);
    }
  }, [activeTask, autoReturnHome, browserCamOn, sourceMode, robot?.id]);

  async function handleOverrideUnload(action, missingClasses = []) {
    if (!activeTask || activeTask.status !== 'ARRIVED_AT_DELIVERY' || overrideBusyRef.current) return;
    overrideBusyRef.current = true;
    const confirmText = action === 'skip_missing_and_continue'
      ? 'Xác nhận HỦY chặng bị lấy nhầm và hoàn thành chặng hiện tại để xe đi tiếp?'
      : 'Xác nhận THỦ CÔNG đã dỡ đúng hàng tại kệ này và mở khóa cho xe đi tiếp?';
    if (!window.confirm(confirmText)) {
      overrideBusyRef.current = false;
      return;
    }
    setOverrideBusy(true);
    setError('');
    try {
      const res = await overrideTaskUnload(activeTask.id, {
        action,
        missing_classes: missingClasses,
        auto_return_home: autoReturnHome,
      });
      setVerifyResult(res);
      setAutoPollUnload(false);
      setUnloadContext(null);
      setQueuedStopsCount(Number(res.remaining_queued_stops || 0));
      if (res.next_task && isActiveAmrTask(res.next_task, robot?.id)) {
        setActiveTask(res.next_task);
      } else {
        setActiveTask(null);
      }
    } catch (err) {
      setError(err.message || 'Không thể xác nhận thủ công.');
    } finally {
      overrideBusyRef.current = false;
      setOverrideBusy(false);
    }
  }

  async function handleCancelActiveTask() {
    if (!activeTask || overrideBusyRef.current) return;
    overrideBusyRef.current = true;
    const confirmMsg = queuedStopsCount > 0
      ? `Hủy nhiệm vụ ${activeTask.task_code} cùng ${queuedStopsCount} chặng đang chờ trong chuyến này?`
      : `Hủy nhiệm vụ ${activeTask.task_code} hiện tại?`;
    if (!window.confirm(confirmMsg)) {
      overrideBusyRef.current = false;
      return;
    }
    setOverrideBusy(true);
    setError('');
    try {
      await cancelCvBatchTask(activeTask.id);
      setAutoPollUnload(false);
      setUnloadContext(null);
      setVerifyResult(null);
      setActiveTask(null);
      setQueuedStopsCount(0);
    } catch (err) {
      setError(err.message || 'Không thể hủy nhiệm vụ.');
    } finally {
      overrideBusyRef.current = false;
      setOverrideBusy(false);
    }
  }

  async function handleDispatchPickupOrder(cargoClass) {
    setBusy(true);
    setError('');
    setBlockReason('');
    setDispatchResult(null);
    setVerifyResult(null);
    setPickupVerifyResult(null);
    try {
      const res = await dispatchPickupOrder({
        cargo_class: cargoClass,
        pickup_code: 'HOME',
        auto_navigate: true,
        robot_id: robot?.id ?? null,
      });
      setDispatchResult(res);
      if (res?.task && isActiveAmrTask(res.task, robot?.id)) {
        setActiveTask(res.task);
        setQueuedStopsCount(0);
      }
    } catch (err) {
      setError(err.message || 'Không thể gọi AMR tới HOME lấy hàng.');
    } finally {
      setBusy(false);
    }
  }

  const handleVerifyPickup = useCallback(async () => {
    if (
      !activeTask
      || activeTask.status !== 'ARRIVED_AT_PICKUP'
      || verifyingRef.current
      || overrideBusyRef.current
    ) {
      return;
    }
    const targetTaskId = activeTask.id;
    verifyingRef.current = true;
    setVerifyBusy(true);
    setError('');
    try {
      const submitOnce = async () => {
        const form = new FormData();
        form.append('require_unload_verification', requireUnloadVerify ? 'true' : 'false');
        if (sourceMode === 'browser') {
          const { blob } = await captureBrowserFrameBlob();
          form.append('file', blob, 'amr_pickup_verify.jpg');
        }
        return verifyTaskPickup(targetTaskId, form);
      };

      let res = await submitOnce();
      if (activeTaskIdRef.current !== targetTaskId || overrideBusyRef.current) return;
      if (
        sourceMode === 'browser'
        && !res.verified
        && res.confirmations > 0
        && res.confirmations < (res.required_confirmations || 2)
      ) {
        setPickupVerifyResult(res);
        if (res.image_data_url) setSnapshotUrl(res.image_data_url);
        if (res.recognition) setRecognition(res.recognition);
        await new Promise((resolve) => window.setTimeout(resolve, 300));
        if (activeTaskIdRef.current !== targetTaskId || overrideBusyRef.current) return;
        res = await submitOnce();
      }
      if (activeTaskIdRef.current !== targetTaskId || overrideBusyRef.current) return;

      setPickupVerifyResult(res);
      if (res.image_data_url) setSnapshotUrl(res.image_data_url);
      if (res.recognition) setRecognition(res.recognition);
      if (res.verified && res.task) {
        setAutoPollPickup(false);
        setActiveTask(isActiveAmrTask(res.task, robot?.id) ? res.task : null);
      }
    } catch (err) {
      setError(err.message || 'Lỗi xác minh hàng hóa tại kho HOME.');
      if (sourceMode === 'pi') setStreamError('offline');
    } finally {
      verifyingRef.current = false;
      setVerifyBusy(false);
    }
  }, [activeTask, requireUnloadVerify, sourceMode, browserCamOn, robot?.id]);

  async function handleOverridePickup() {
    if (!activeTask || activeTask.status !== 'ARRIVED_AT_PICKUP' || overrideBusyRef.current) return;
    overrideBusyRef.current = true;
    const confirmed = window.confirm(
      `Xác nhận thủ công đã đặt đúng hàng cho ${activeTask.task_code} tại HOME và cho xe xuất phát tới kệ giao?`
    );
    if (!confirmed) {
      overrideBusyRef.current = false;
      return;
    }
    setOverrideBusy(true);
    setError('');
    try {
      const res = await overrideTaskPickup(activeTask.id, {
        require_unload_verification: requireUnloadVerify,
        reason: 'Xác nhận thủ công từ giao diện camera',
      });
      setPickupVerifyResult(res);
      setAutoPollPickup(false);
      if (res?.task && isActiveAmrTask(res.task, robot?.id)) {
        setActiveTask(res.task);
      }
    } catch (err) {
      setError(err.message || 'Không thể xác nhận nhận hàng thủ công.');
    } finally {
      overrideBusyRef.current = false;
      setOverrideBusy(false);
    }
  }

  // Hands-free polling every 2.5s while locked at HOME pickup
  useEffect(() => {
    if (!autoPollPickup || overrideBusy || activeTask?.status !== 'ARRIVED_AT_PICKUP') return undefined;
    if (sourceMode === 'browser' && !browserCamOn) return undefined;
    if (sourceMode === 'pi' && !piStreamActive) return undefined;
    const timer = window.setInterval(() => {
      handleVerifyPickup();
    }, 2500);
    return () => window.clearInterval(timer);
  }, [autoPollPickup, overrideBusy, activeTask?.status, sourceMode, browserCamOn, piStreamActive, handleVerifyPickup]);

  // Hands-free polling every 2.5s while locked at shelf
  useEffect(() => {
    if (!autoPollUnload || overrideBusy || activeTask?.status !== 'ARRIVED_AT_DELIVERY') return undefined;
    if (sourceMode === 'browser' && !browserCamOn) return undefined;
    if (sourceMode === 'pi' && !piStreamActive) return undefined;
    const timer = window.setInterval(() => {
      handleVerifyUnload();
    }, 2500);
    return () => window.clearInterval(timer);
  }, [autoPollUnload, overrideBusy, activeTask?.status, sourceMode, browserCamOn, piStreamActive, handleVerifyUnload]);

  // Continuous hands-free tray auto-scan every 2.5s ONLY while robot is idle & stationary
  const autoScanTickRef = useRef(null);
  autoScanTickRef.current = async () => {
    if (scanningRef.current || busy || activeTask || robotMoving) return;
    if (sourceMode === 'pi' && !piStreamActive) return;
    if (sourceMode === 'browser' && !browserCamOn) return;
    scanningRef.current = true;
    try {
      const outcome = sourceMode === 'pi'
        ? await runPiCapture(false)
        : await runBrowserCapture(false);
      if (!outcome || !autoDispatchOnScan) {
        stableScanRef.current = { key: '', count: 0 };
        setStableScanCount(0);
        return;
      }
      if (outcome.blockReason || !outcome.nextClasses || outcome.nextClasses.length === 0) {
        stableScanRef.current = { key: '', count: 0 };
        setStableScanCount(0);
        return;
      }
      const sig = outcome.nextClasses.join(',');
      if (stableScanRef.current.key === sig) {
        stableScanRef.current.count += 1;
      } else {
        stableScanRef.current = { key: sig, count: 1 };
      }
      setStableScanCount(stableScanRef.current.count);
      if (stableScanRef.current.count >= 2) {
        stableScanRef.current = { key: '', count: 0 };
        setStableScanCount(0);
        if (outcome.nextClasses.length === 1) {
          await handleManualDispatch(outcome.nextClasses[0]);
        } else {
          await handleBatchDispatch(outcome.nextClasses);
        }
      }
    } finally {
      scanningRef.current = false;
    }
  };

  useEffect(() => {
    if (!autoScan || activeTask || robotMoving) {
      stableScanRef.current = { key: '', count: 0 };
      setStableScanCount(0);
      return undefined;
    }
    if (sourceMode === 'browser' && !browserCamOn) return undefined;
    if (sourceMode === 'pi' && !piStreamActive) return undefined;
    const timer = window.setInterval(() => {
      autoScanTickRef.current?.();
    }, 2500);
    return () => window.clearInterval(timer);
  }, [autoScan, activeTask, robotMoving, sourceMode, browserCamOn, piStreamActive]);

  const cleanPiUrl = (cameraUrl || DEFAULT_PI_CAMERA_URL).trim().replace(/\/$/, '');
  const detectedObjects = recognition?.detected_objects || [];
  const imgW = recognition?.image_width || 1280;
  const imgH = recognition?.image_height || 720;

  const activeRackCode = activeTask?.dropoff_location_code || activeTask?.dropoff_location?.code || '';
  const activePickupCode = activeTask?.pickup_location_code || 'HOME';
  const expectedClass = RACK_TO_CLASS[activeRackCode] || null;
  const expectedMeta = expectedClass ? getClassMeta(expectedClass) : null;
  // Pre-departure OOD checks remain active while waiting at HOME (ARRIVED_AT_PICKUP);
  // only suppress OOD after the robot has departed with cargo or is moving.
  const inTransitOrDelivery = (
    activeTask?.status === 'TRANSPORTING'
    || activeTask?.status === 'ARRIVED_AT_DELIVERY'
    || robotMoving
  );
  const currentTaskVerify = (
    verifyResult && activeTask && verifyResult.task?.id === activeTask.id ? verifyResult : null
  );
  const currentPickupVerify = (
    pickupVerifyResult && activeTask && pickupVerifyResult.task?.id === activeTask.id ? pickupVerifyResult : null
  );
  const pickupIssueCode = currentPickupVerify && !currentPickupVerify.verified ? currentPickupVerify.issue_code : null;
  const isPickupErrorAlert = (
    pickupIssueCode === 'WRONG_ITEM_PLACED'
    || pickupIssueCode === 'EXTRA_ITEM_PLACED'
    || pickupIssueCode === 'OOD_BLOCKED'
  );
  const remainingStops = unloadContext?.remaining_stops || currentTaskVerify?.remaining_stops || [];
  const unloadIssueCode = currentTaskVerify && !currentTaskVerify.verified ? currentTaskVerify.issue_code : null;
  const isWrongItemAlert = (
    unloadIssueCode === 'WRONG_ITEM_REMOVED'
    || unloadIssueCode === 'WRONG_AND_STILL_PRESENT'
    || unloadIssueCode === 'UNEXPECTED_ITEM_ON_TRAY'
  );
  const missingClasses = Array.isArray(currentTaskVerify?.missing_classes) ? currentTaskVerify.missing_classes : [];

  return (
    <div style={{ display: 'grid', gap: '16px' }}>
      {/* Shelf assignment legend */}
      <div
        style={{
          display: 'grid',
          gridTemplateColumns: 'repeat(auto-fit, minmax(180px, 1fr))',
          gap: '8px',
        }}
      >
        {Object.keys(SHELF_MAP).map((cls) => [cls, classMeta(cls)]).map(([cls, meta]) => (
          <div
            key={cls}
            style={{
              padding: '8px 12px',
              borderRadius: '8px',
              border: `1px solid ${meta.color}55`,
              background: `${meta.color}12`,
              fontSize: '12px',
            }}
          >
            <strong style={{ color: meta.color, display: 'block' }}>{meta.viName}</strong>
            <span>→ <strong>{meta.rackCode}</strong> ({meta.rackLabel})</span>
          </div>
        ))}
        <div
          style={{
            padding: '8px 12px',
            borderRadius: '8px',
            border: '1px solid rgba(220, 38, 38, 0.35)',
            background: 'rgba(220, 38, 38, 0.08)',
            fontSize: '12px',
          }}
        >
          <strong style={{ color: '#dc2626', display: 'block' }}>Vật thể lạ (OOD)</strong>
          <span>→ Chỉ chặn trước lúc xuất phát</span>
        </div>
      </div>

      {/* 1-click Call AMR to HOME Warehouse for Ordered Pickup */}
      {!roomMode && !activeTask && (
        <div
          style={{
            padding: '10px 12px',
            borderRadius: '10px',
            border: '1px solid rgba(249, 115, 22, 0.35)',
            background: 'rgba(249, 115, 22, 0.06)',
            display: 'flex',
            flexWrap: 'wrap',
            alignItems: 'center',
            justifyContent: 'space-between',
            gap: '8px',
          }}
        >
          <div style={{ fontSize: '12px' }}>
            <strong style={{ display: 'block', color: '#c2410c' }}>
              Lấy hàng theo đơn tại Kho (HOME) → AI kiểm tra đúng hàng mới đi giao
            </strong>
            <span style={{ opacity: 0.85 }}>
              Gọi AMR về HOME đứng chờ; đặt đúng loại hàng (và không có vật lạ) thì xe tự chạy tới kệ giao.
            </span>
          </div>
          <div style={{ display: 'flex', flexWrap: 'wrap', gap: '6px' }}>
            {Object.entries(SHELF_MAP).map(([cls, meta]) => (
              <button
                key={`pickup-${cls}`}
                type="button"
                className="secondary-button"
                disabled={busy || !amrOnline || robotMoving}
                title={!amrOnline ? 'AMR-01 đang ngoại tuyến' : `Gọi AMR về HOME lấy ${meta.shortVi} giao ${meta.rackCode}`}
                onClick={() => handleDispatchPickupOrder(cls)}
                style={{ fontSize: '12px', padding: '5px 10px' }}
              >
                Lấy {meta.shortVi} → {meta.rackCode}
              </button>
            ))}
          </div>
        </div>
      )}

      {/* Moving to HOME Pickup Banner */}
      {activeTask?.status === 'MOVING_TO_PICKUP' && (
        <div
          style={{
            padding: '9px 12px',
            borderRadius: '8px',
            border: '1px solid rgba(59, 130, 246, 0.4)',
            background: 'rgba(59, 130, 246, 0.08)',
            color: '#1d4ed8',
            fontSize: '13px',
            display: 'flex',
            alignItems: 'center',
            justifyContent: 'space-between',
            gap: '10px',
            flexWrap: 'wrap',
          }}
        >
          <span>
            <strong>{activeTask.task_code}</strong> đang di chuyển tới Kho lấy hàng <strong>{activePickupCode}</strong> để nhận{' '}
            <strong>{expectedMeta ? expectedMeta.viName : (activeTask.product_name || 'hàng theo đơn')}</strong> (giao <strong>{activeRackCode}</strong>)...
          </span>
          <button
            type="button"
            className="secondary-button"
            disabled={overrideBusy}
            onClick={handleCancelActiveTask}
            style={{ fontSize: '12px', padding: '4px 10px', color: '#991b1b' }}
          >
            Hủy nhiệm vụ
          </button>
        </div>
      )}

      {/* Proof-of-Pickup Lock Banner when AMR arrived at HOME waiting for exact ordered cargo */}
      {activeTask?.status === 'ARRIVED_AT_PICKUP' && (
        <div
          style={{
            padding: '12px 14px',
            borderRadius: '10px',
            border: isPickupErrorAlert ? '2px solid #dc2626' : '2px solid #0284c7',
            background: isPickupErrorAlert ? 'rgba(220, 38, 38, 0.12)' : 'rgba(2, 132, 199, 0.10)',
            display: 'grid',
            gap: '10px',
          }}
        >
          <div
            style={{
              display: 'flex',
              alignItems: 'center',
              gap: '8px',
              color: isPickupErrorAlert ? '#991b1b' : '#075985',
              fontWeight: 700,
              fontSize: '14px',
            }}
          >
            {isPickupErrorAlert ? <AlertTriangle size={18} /> : <Lock size={17} />}
            <span>
              {isPickupErrorAlert
                ? `CẢNH BÁO TẠI KHO ${activePickupCode} (${activeTask.task_code}) — CHẶN XUẤT PHÁT`
                : `ĐÃ TỚI KHO LẤY HÀNG ${activePickupCode} (${activeTask.task_code}) — CHỜ ĐẶT ĐÚNG HÀNG`}
            </span>
          </div>
          <div style={{ display: 'grid', gap: '4px', fontSize: '13px', color: isPickupErrorAlert ? '#7f1d1d' : '#0c4a6e' }}>
            <div>
              • <strong>Cần đặt lên khay:</strong>{' '}
              <strong>{expectedMeta ? expectedMeta.viName : (activeTask.product_name || 'đúng món theo đơn')}</strong>{' '}
              → sẽ tự động chạy giao tới <strong>{activeRackCode || 'kệ đích'}</strong>.
            </div>
            {currentPickupVerify?.message && (
              <div>• <strong>Trạng thái AI:</strong> {currentPickupVerify.message}</div>
            )}
          </div>
          <div style={{ display: 'flex', flexWrap: 'wrap', gap: '8px', alignItems: 'center' }}>
            <button
              type="button"
              className="primary-button"
              disabled={verifyBusy || overrideBusy}
              onClick={handleVerifyPickup}
              style={{ display: 'inline-flex', alignItems: 'center', gap: '6px', fontSize: '13px', padding: '7px 14px' }}
            >
              <ShieldCheck size={16} />
              {verifyBusy ? 'Đang quét xác minh AI...' : 'Xác minh đã đặt đúng hàng (Đi giao ngay)'}
            </button>
            <button
              type="button"
              className="secondary-button"
              disabled={verifyBusy || overrideBusy}
              onClick={handleOverridePickup}
              style={{ fontSize: '12px', padding: '6px 11px' }}
            >
              Xác nhận thủ công
            </button>
            <button
              type="button"
              className="secondary-button"
              disabled={verifyBusy || overrideBusy}
              onClick={handleCancelActiveTask}
              style={{ fontSize: '12px', padding: '6px 11px', color: '#991b1b' }}
            >
              Hủy nhiệm vụ
            </button>
            <label style={{ display: 'inline-flex', alignItems: 'center', gap: '6px', fontSize: '12px', cursor: 'pointer', color: isPickupErrorAlert ? '#7f1d1d' : '#0c4a6e' }}>
              <input
                type="checkbox"
                checked={autoPollPickup}
                onChange={(e) => setAutoPollPickup(e.target.checked)}
              />
              Tự động quét mỗi 2.5s (rảnh tay)
            </label>
          </div>
        </div>
      )}

      {/* Proof-of-Unload Lock Banner when AMR arrived at target rack */}
      {activeTask?.status === 'ARRIVED_AT_DELIVERY' && (
        <div
          style={{
            padding: '12px 14px',
            borderRadius: '10px',
            border: isWrongItemAlert ? '2px solid #dc2626' : '2px solid #f59e0b',
            background: isWrongItemAlert ? 'rgba(220, 38, 38, 0.12)' : 'rgba(245, 158, 11, 0.12)',
            display: 'grid',
            gap: '10px',
          }}
        >
          <div
            style={{
              display: 'flex',
              alignItems: 'center',
              gap: '8px',
              color: isWrongItemAlert ? '#991b1b' : '#92400e',
              fontWeight: 700,
              fontSize: '14px',
            }}
          >
            {isWrongItemAlert ? <AlertTriangle size={18} /> : <Lock size={17} />}
            <span>
              {isWrongItemAlert
                ? `CẢNH BÁO SAI / LẤY NHẦM HÀNG TẠI ${activeRackCode || 'KỆ ĐÍCH'} (${activeTask.task_code}) — ĐANG KHÓA XE`
                : `ĐÃ TỚI ${activeRackCode || 'Kệ đích'} (${activeTask.task_code}) — KHÓA CHỜ BỎ ĐÚNG VẬT PHẨM`}
            </span>
          </div>
          <div style={{ display: 'grid', gap: '4px', fontSize: '13px', color: isWrongItemAlert ? '#7f1d1d' : '#78350f' }}>
            <div>
              • <strong>Cần lấy ra tại {activeRackCode || 'kệ này'}:</strong>{' '}
              <strong>{expectedMeta ? expectedMeta.viName : 'vật phẩm đúng loại'}</strong>
            </div>
            <div>
              • <strong>Phải giữ nguyên trên khay:</strong>{' '}
              {remainingStops.length > 0 ? (
                remainingStops.map((s, idx) => (
                  <span key={s.task_id || `${s.class_name}-${idx}`}>
                    {idx > 0 ? ', ' : ''}
                    <strong>{s.vi_name || getClassMeta(s.class_name).viName}</strong> (cho <strong>{s.rack_code}</strong>)
                  </span>
                ))
              ) : (
                <span>Không còn kệ tiếp theo — <strong>khay phải trống hoàn toàn</strong> để về HOME.</span>
              )}
            </div>
          </div>
          <div style={{ display: 'flex', flexWrap: 'wrap', gap: '8px', alignItems: 'center' }}>
            <button
              type="button"
              className="primary-button"
              disabled={verifyBusy || overrideBusy}
              onClick={handleVerifyUnload}
              style={{ display: 'inline-flex', alignItems: 'center', gap: '6px', fontSize: '13px', padding: '7px 14px' }}
            >
              <ShieldCheck size={16} />
              {verifyBusy ? 'Đang quét xác minh AI...' : 'Xác minh đã dỡ đúng hàng (Mở khóa đi tiếp)'}
            </button>
            {missingClasses.length > 0 && (
              <button
                type="button"
                className="secondary-button"
                disabled={verifyBusy || overrideBusy}
                onClick={() => handleOverrideUnload('skip_missing_and_continue', missingClasses)}
                style={{
                  fontSize: '12px',
                  padding: '6px 11px',
                  borderColor: 'rgba(220, 38, 38, 0.55)',
                  color: '#991b1b',
                }}
              >
                Bỏ qua chặng bị lấy nhầm &amp; đi tiếp
              </button>
            )}
            <button
              type="button"
              className="secondary-button"
              disabled={verifyBusy || overrideBusy}
              onClick={() => handleOverrideUnload('complete')}
              style={{ fontSize: '12px', padding: '6px 11px' }}
            >
              Xác nhận thủ công
            </button>
            <button
              type="button"
              className="secondary-button"
              disabled={verifyBusy || overrideBusy}
              onClick={handleCancelActiveTask}
              style={{ fontSize: '12px', padding: '6px 11px', color: '#991b1b' }}
            >
              Hủy nhiệm vụ
            </button>
            <label style={{ display: 'inline-flex', alignItems: 'center', gap: '6px', fontSize: '12px', cursor: 'pointer', color: isWrongItemAlert ? '#7f1d1d' : '#78350f' }}>
              <input
                type="checkbox"
                checked={autoPollUnload}
                onChange={(e) => setAutoPollUnload(e.target.checked)}
              />
              Tự động quét mỗi 2.5s (rảnh tay)
            </label>
          </div>
        </div>
      )}

      {activeTask?.status === 'TRANSPORTING' && (
        <div
          style={{
            padding: '9px 12px',
            borderRadius: '8px',
            border: '1px solid rgba(59, 130, 246, 0.4)',
            background: 'rgba(59, 130, 246, 0.08)',
            color: '#1d4ed8',
            fontSize: '13px',
            display: 'flex',
            alignItems: 'center',
            justifyContent: 'space-between',
            gap: '10px',
            flexWrap: 'wrap',
          }}
        >
          <span>
            <strong>{activeTask.task_code}</strong> đang di chuyển tới <strong>{activeRackCode || 'kệ đích'}</strong>...
            {queuedStopsCount > 0 && (
              <span> (Còn <strong>{queuedStopsCount}</strong> kệ tiếp theo trong lộ trình tuần tự.)</span>
            )}{' '}
            Tạm dừng quét vật thể lạ khi xe đang chạy; tới kệ sẽ tự động kiểm tra dỡ hàng.
          </span>
          <button
            type="button"
            className="secondary-button"
            disabled={overrideBusy}
            onClick={handleCancelActiveTask}
            style={{ fontSize: '12px', padding: '4px 10px', color: '#991b1b' }}
          >
            Hủy nhiệm vụ
          </button>
        </div>
      )}

      {!activeTask && robotMoving && (
        <div
          style={{
            padding: '9px 12px',
            borderRadius: '8px',
            border: '1px solid rgba(59, 130, 246, 0.4)',
            background: 'rgba(59, 130, 246, 0.08)',
            color: '#1d4ed8',
            fontSize: '13px',
          }}
        >
          AMR đang di chuyển ({navStatus?.goal?.location?.code || 'về HOME'}) — tạm dừng tự động quét và không báo vật thể lạ cho tới khi xe dừng hẳn.
        </div>
      )}

      {/* Camera source selector & unload-gate options */}
      <div style={{ display: 'grid', gap: '8px' }}>
        <div style={{ display: 'flex', flexWrap: 'wrap', gap: '8px', alignItems: 'center' }}>
          <button
            type="button"
            className={sourceMode === 'pi' ? 'primary-button' : 'secondary-button'}
            onClick={() => {
              stopBrowserCam();
              setSourceMode('pi');
              setError('');
            }}
            style={{ fontSize: '12px', padding: '6px 12px' }}
          >
            <Video size={14} style={{ marginRight: '6px' }} />
            Webcam trên Pi 5 (Tầng 3)
          </button>
          <button
            type="button"
            className={sourceMode === 'browser' ? 'primary-button' : 'secondary-button'}
            onClick={() => {
              setSourceMode('browser');
              setStreamError('');
              setError('');
            }}
            style={{ fontSize: '12px', padding: '6px 12px' }}
          >
            <Camera size={14} style={{ marginRight: '6px' }} />
            Webcam USB máy tính
          </button>

          {sourceMode === 'pi' && (
            <div style={{ display: 'inline-flex', alignItems: 'center', gap: '6px', marginLeft: 'auto' }}>
              <span
                className="mono"
                title="Cố định theo cấu hình AMR_CAMERA_URL phía server để chống SSRF"
                style={{
                  fontSize: '12px',
                  padding: '5px 10px',
                  borderRadius: '6px',
                  background: 'rgba(148, 163, 184, 0.14)',
                  border: '1px solid rgba(148, 163, 184, 0.35)',
                }}
              >
                {cleanPiUrl}
              </span>
              <button
                type="button"
                className="secondary-button"
                title="Tải lại luồng camera Pi 5"
                onClick={() => {
                  setStreamError('');
                  setPiForceConnect(true);
                  setStreamKey((k) => k + 1);
                }}
                style={{ fontSize: '12px', padding: '6px 10px' }}
              >
                <RefreshCw size={13} />
              </button>
            </div>
          )}
        </div>

        <div style={{ display: 'flex', flexWrap: 'wrap', gap: '14px', fontSize: '12px', alignItems: 'center' }}>
          <label style={{ display: 'inline-flex', alignItems: 'center', gap: '6px', cursor: 'pointer', fontWeight: 600, color: autoScan ? '#0f766e' : undefined }}>
            <input
              type="checkbox"
              checked={autoScan}
              onChange={(e) => {
                setAutoScan(e.target.checked);
                if (!e.target.checked) setAutoDispatchOnScan(false);
              }}
            />
            Tự động quét nhận diện (2.5s)
          </label>
          <label
            style={{
              display: 'inline-flex',
              alignItems: 'center',
              gap: '6px',
              cursor: autoScan ? 'pointer' : 'not-allowed',
              opacity: autoScan ? 1 : 0.5,
            }}
          >
            <input
              type="checkbox"
              disabled={!autoScan}
              checked={autoDispatchOnScan}
              onChange={(e) => setAutoDispatchOnScan(e.target.checked)}
            />
            Tự động xuất phát khi ổn định 2 lần quét (rảnh tay)
          </label>
          <label style={{ display: 'inline-flex', alignItems: 'center', gap: '6px', cursor: 'pointer' }}>
            <input
              type="checkbox"
              checked={requireUnloadVerify}
              onChange={(e) => setRequireUnloadVerify(e.target.checked)}
            />
            Khóa xác minh bỏ đúng vật phẩm tại kệ (AI) mới cho đi tiếp
          </label>
          <label style={{ display: 'inline-flex', alignItems: 'center', gap: '6px', cursor: 'pointer' }}>
            <input
              type="checkbox"
              checked={autoReturnHome}
              onChange={(e) => setAutoReturnHome(e.target.checked)}
            />
            Tự động về HOME sau khi xác minh dỡ hàng
          </label>
        </div>
      </div>

      {/* Live stream & Capture preview side-by-side */}
      <div
        style={{
          display: 'grid',
          gridTemplateColumns: 'repeat(auto-fit, minmax(280px, 1fr))',
          gap: '14px',
        }}
      >
        {/* Live feed */}
        <div style={{ border: '1px solid rgba(148,163,184,0.35)', borderRadius: '10px', padding: '10px' }}>
          <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', marginBottom: '8px', fontSize: '12px' }}>
            <strong>Camera tầng 3</strong>
            {sourceMode === 'browser' && (
              <button
                type="button"
                className="secondary-button"
                onClick={browserCamOn ? stopBrowserCam : openBrowserCam}
                style={{ fontSize: '12px', padding: '4px 10px' }}
              >
                {browserCamOn ? 'Tắt camera' : 'Mở camera USB'}
              </button>
            )}
          </div>

          {sourceMode === 'pi' ? (
            !piStreamActive ? (
              <div className="camera-placeholder" style={{ minHeight: '210px' }}>
                <Camera size={24} />
                <strong>
                  {streamError
                    ? `Chưa kết nối được ${cleanPiUrl}/stream`
                    : 'AMR-01 đang ngoại tuyến — Tạm dừng luồng camera Pi 5'}
                </strong>
                <span style={{ fontSize: '12px' }}>
                  {streamError
                    ? 'Kiểm tra webcam đã cắm vào Pi 5 và camera_stream.py đang chạy cổng 8081.'
                    : 'Tự động quét tạm ngưng để tránh gửi lỗi 503 khi robot chưa bật. Bấm nút bên dưới nếu camera Pi 5 đã chạy riêng.'}
                </span>
                <button
                  type="button"
                  className="secondary-button"
                  onClick={() => {
                    setStreamError('');
                    setPiForceConnect(true);
                    setStreamKey((k) => k + 1);
                  }}
                  style={{ fontSize: '12px', padding: '5px 10px', marginTop: '4px' }}
                >
                  Thử kết nối camera Pi 5
                </button>
              </div>
            ) : (
              <div style={{ position: 'relative', width: '100%', background: '#0f172a', borderRadius: '8px', overflow: 'hidden' }}>
                <img
                  key={streamKey}
                  src={`${cleanPiUrl}/stream`}
                  alt="Live webcam tầng 3 AMR-01"
                  onError={() => setStreamError('offline')}
                  style={{ display: 'block', width: '100%', maxHeight: '260px', objectFit: 'contain' }}
                />
              </div>
            )
          ) : (
            <>
              <div
                style={{
                  position: 'relative',
                  display: browserCamOn ? 'block' : 'none',
                  width: '100%',
                  background: '#0f172a',
                  borderRadius: '8px',
                  overflow: 'hidden',
                }}
              >
                <video
                  ref={videoRef}
                  autoPlay
                  muted
                  playsInline
                  style={{
                    display: 'block',
                    width: '100%',
                    maxHeight: '260px',
                    objectFit: 'contain',
                  }}
                />
              </div>
              {!browserCamOn && (
                <div className="camera-placeholder" style={{ minHeight: '210px' }}>
                  <Camera size={24} />
                  <strong>Chưa mở camera USB máy tính</strong>
                  <span style={{ fontSize: '12px' }}>Bấm &quot;Mở camera USB&quot; để xem trực tiếp.</span>
                </div>
              )}
            </>
          )}

          <div style={{ display: 'flex', flexWrap: 'wrap', gap: '8px', marginTop: '10px' }}>
            <button
              type="button"
              className="secondary-button"
              disabled={busy || (sourceMode === 'pi' && !piStreamActive) || (sourceMode === 'browser' && !browserCamOn)}
              title={
                sourceMode === 'pi' && !piStreamActive
                  ? 'Camera Pi 5 chưa kết nối'
                  : (sourceMode === 'browser' && !browserCamOn ? 'Hãy bấm Mở camera USB trước' : undefined)
              }
              onClick={() => (sourceMode === 'pi' ? runPiCapture(false) : runBrowserCapture(false))}
              style={{ flex: '1 1 150px', display: 'inline-flex', alignItems: 'center', justifyContent: 'center', gap: '6px', whiteSpace: 'nowrap' }}
            >
              <ScanSearch size={15} />
              {busy ? 'Đang quét...' : 'Chụp & Nhận diện AI'}
            </button>
            <button
              type="button"
              className="primary-button"
              disabled={
                busy
                || Boolean(activeTask)
                || robotMoving
                || !amrOnline
                || (sourceMode === 'pi' && !piStreamActive)
                || (sourceMode === 'browser' && !browserCamOn)
              }
              title={
                !amrOnline
                  ? 'AMR-01 đang ngoại tuyến'
                  : activeTask
                    ? 'Đang có nhiệm vụ chưa hoàn tất / chưa xác minh'
                    : (robotMoving ? 'Robot đang di chuyển — đợi xe dừng hẳn trước khi giao chuyến mới' : undefined)
              }
              onClick={() => (sourceMode === 'pi' ? runPiCapture(true) : runBrowserCapture(true))}
              style={{ flex: '1 1 150px', display: 'inline-flex', alignItems: 'center', justifyContent: 'center', gap: '6px', whiteSpace: 'nowrap' }}
            >
              <Navigation size={15} />
              {busy ? 'Đang chạy...' : 'Nhận diện & Giao kệ'}
            </button>
          </div>
        </div>

        {/* Annotated CV snapshot */}
        <div style={{ border: '1px solid rgba(148,163,184,0.35)', borderRadius: '10px', padding: '10px' }}>
          <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', gap: '8px', flexWrap: 'wrap', marginBottom: '8px', fontSize: '12px' }}>
            <div style={{ display: 'inline-flex', alignItems: 'center', gap: '8px' }}>
              <strong>Kết quả nhận diện (CV Ver3)</strong>
              {autoScan && !activeTask && !robotMoving && (sourceMode === 'browser' ? browserCamOn : piStreamActive) && (
                <span
                  style={{
                    fontSize: '11px',
                    fontWeight: 600,
                    padding: '2px 7px',
                    borderRadius: '999px',
                    background: 'rgba(13, 148, 136, 0.14)',
                    color: '#0f766e',
                  }}
                >
                  {autoDispatchOnScan && stableScanCount > 0
                    ? `Tự động quét · Ổn định ${stableScanCount}/2`
                    : 'Đang tự động quét'}
                </span>
              )}
            </div>
            {recognition?.inference_time_ms != null && (
              <span className="mono">{recognition.inference_time_ms} ms · {detectedObjects.length} vật thể</span>
            )}
          </div>

          {snapshotUrl ? (
            <div style={{ position: 'relative', width: '100%', background: '#0f172a', borderRadius: '8px', overflow: 'hidden' }}>
              <img
                src={snapshotUrl}
                alt="Khung hình nhận diện AI"
                style={{ display: 'block', width: '100%', maxHeight: '260px', objectFit: 'contain' }}
              />
              <svg
                viewBox={`0 0 ${imgW} ${imgH}`}
                preserveAspectRatio="xMidYMid meet"
                style={{ position: 'absolute', inset: 0, width: '100%', height: '100%', pointerEvents: 'none' }}
              >
                {detectedObjects.map((obj) => {
                  const isKnownClass = Boolean(SHELF_MAP[obj.class_name]);
                  if (inTransitOrDelivery && !isKnownClass && !obj.needs_review) {
                    return null;
                  }
                  const [x1, y1, x2, y2] = obj.bbox_xyxy || [0, 0, 0, 0];
                  const meta = isKnownClass
                    ? classMeta(obj.class_name)
                    : (inTransitOrDelivery
                      ? { shortVi: 'Chưa rõ', color: '#d97706' }
                      : classMeta(obj.class_name));
                  const fontSize = Math.max(12, Math.round(imgW / 40));
                  const badgeH = fontSize + 10;
                  const labelText = `${meta.shortVi || obj.class_name} (${Math.round(Number(obj.confidence_percent || 0))}%)`;
                  const badgeW = Math.min(imgW - 4, Math.max(88, Math.round(labelText.length * fontSize * 0.58 + 14)));
                  const badgeX = Math.max(2, Math.min(x1, imgW - badgeW - 2));
                  const badgeY = y1 >= badgeH + 2 ? y1 - badgeH : Math.min(imgH - badgeH - 2, y1 + 2);
                  return (
                    <g key={obj.id}>
                      <rect
                        x={x1}
                        y={y1}
                        width={Math.max(1, x2 - x1)}
                        height={Math.max(1, y2 - y1)}
                        fill="none"
                        stroke={meta.color}
                        strokeWidth={Math.max(2, imgW / 220)}
                      />
                      <rect
                        x={badgeX}
                        y={badgeY}
                        width={badgeW}
                        height={badgeH}
                        rx={3}
                        fill={meta.color}
                      />
                      <text
                        x={badgeX + 6}
                        y={badgeY + fontSize + 2}
                        fill="#ffffff"
                        fontSize={fontSize}
                        fontWeight="bold"
                      >
                        {labelText}
                      </text>
                    </g>
                  );
                })}
              </svg>
            </div>
          ) : (
            <div className="camera-placeholder" style={{ minHeight: '210px' }}>
              <ScanSearch size={24} />
              <strong>Chưa có ảnh chụp nhận diện</strong>
              <span style={{ fontSize: '12px' }}>Đặt hàng mẫu lên khay tầng 3 rồi bấm nút chụp.</span>
            </div>
          )}

          {/* Non-blocking framing warnings (border touch / max items) */}
          {recognition && (recognition.touches_border || recognition.placement_warning) && (
            <div style={{ marginTop: '8px', display: 'grid', gap: '6px', fontSize: '12px' }}>
              {recognition.touches_border && (
                <div
                  style={{
                    display: 'flex',
                    alignItems: 'center',
                    gap: '6px',
                    padding: '6px 10px',
                    borderRadius: '8px',
                    background: 'rgba(245, 158, 11, 0.14)',
                    border: '1px solid rgba(245, 158, 11, 0.5)',
                    color: '#92400e',
                  }}
                >
                  <AlertTriangle size={14} />
                  <span>{recognition.border_warning || 'Vật nằm sát mép ảnh — dời vào giữa khay'}</span>
                </div>
              )}
              {recognition.placement_warning && (
                <div
                  style={{
                    display: 'flex',
                    alignItems: 'center',
                    gap: '6px',
                    padding: '6px 10px',
                    borderRadius: '8px',
                    background: 'rgba(245, 158, 11, 0.14)',
                    border: '1px solid rgba(245, 158, 11, 0.5)',
                    color: '#92400e',
                  }}
                >
                  <AlertTriangle size={14} />
                  <span>{recognition.placement_warning}</span>
                </div>
              )}
            </div>
          )}

          {/* Detection summary & sequential / manual dispatch buttons */}
          {recognition && !verifyResult && (
            <div style={{ marginTop: '10px', display: 'grid', gap: '8px', fontSize: '13px' }}>
              {blockReason ? (
                (() => {
                  const isEmptyTray = detectedObjects.length === 0;
                  return (
                    <div
                      style={{
                        display: 'flex',
                        alignItems: 'center',
                        gap: '8px',
                        padding: '8px 10px',
                        borderRadius: '8px',
                        background: isEmptyTray ? 'rgba(148, 163, 184, 0.14)' : 'rgba(239, 68, 68, 0.12)',
                        border: isEmptyTray ? '1px solid rgba(148, 163, 184, 0.45)' : '1px solid rgba(239, 68, 68, 0.45)',
                        color: isEmptyTray ? '#475569' : '#991b1b',
                      }}
                    >
                      {isEmptyTray ? <ScanSearch size={16} /> : <AlertTriangle size={16} />}
                      <span>
                        {isEmptyTray
                          ? 'Khay đang trống — đặt vật phẩm lên khay để hệ thống tự nhận diện.'
                          : blockReason}
                      </span>
                    </div>
                  );
                })()
              ) : resolvedClasses.length >= 2 ? (
                <div
                  style={{
                    display: 'grid',
                    gap: '8px',
                    padding: '9px 11px',
                    borderRadius: '8px',
                    background: 'rgba(34, 197, 94, 0.10)',
                    border: '1px solid rgba(34, 197, 94, 0.4)',
                    color: '#166534',
                  }}
                >
                  <div style={{ display: 'flex', alignItems: 'center', justifyContent: 'space-between', gap: '8px', flexWrap: 'wrap' }}>
                    <span>
                      <CheckCircle2 size={15} style={{ verticalAlign: 'middle', marginRight: '6px' }} />
                      Lộ trình <strong>{resolvedClasses.length} kệ</strong>:{' '}
                      {resolvedClasses.map((cls, idx) => (
                        <span key={cls}>
                          {idx > 0 ? ' → ' : ''}
                          <strong>{classMeta(cls).rackCode || cls}</strong> ({classMeta(cls).viName})
                        </span>
                      ))}
                    </span>
                    {!dispatchResult && !activeTask && !robotMoving && !roomMode && (
                      <button
                        type="button"
                        className="primary-button"
                        disabled={busy}
                        onClick={() => handleBatchDispatch(resolvedClasses)}
                        style={{ fontSize: '12px', padding: '5px 10px' }}
                      >
                        Giao tuần tự ({resolvedClasses.map((c) => classMeta(c).rackCode).join(' → ')})
                      </button>
                    )}
                  </div>
                  {!dispatchResult && !activeTask && !robotMoving && (
                    <div style={{ display: 'flex', flexWrap: 'wrap', gap: '6px', alignItems: 'center' }}>
                      <span style={{ fontSize: '12px', color: '#14532d' }}>Hoặc chọn kệ thủ công:</span>
                      {resolvedClasses.map((cls) => {
                        const meta = classMeta(cls);
                        return (
                          <button
                            key={cls}
                            type="button"
                            className="secondary-button"
                            disabled={busy || (roomMode && !cargoStations[cls])}
                            onClick={() => handleManualDispatch(cls)}
                            style={{
                              fontSize: '12px',
                              padding: '4px 9px',
                              borderColor: `${meta.color}88`,
                              color: meta.color,
                            }}
                          >
                            Giao {meta.viName} → {meta.rackCode || '—'}
                          </button>
                        );
                      })}
                    </div>
                  )}
                </div>
              ) : resolvedClass && (
                <div
                  style={{
                    display: 'flex',
                    alignItems: 'center',
                    justifyContent: 'space-between',
                    gap: '8px',
                    flexWrap: 'wrap',
                    padding: '8px 10px',
                    borderRadius: '8px',
                    background: 'rgba(34, 197, 94, 0.10)',
                    border: '1px solid rgba(34, 197, 94, 0.4)',
                    color: '#166534',
                  }}
                >
                  <span>
                    <CheckCircle2 size={15} style={{ verticalAlign: 'middle', marginRight: '6px' }} />
                    Nhận diện: <strong>{classMeta(resolvedClass).viName}</strong> ({recognition.confidence_percent}%)
                    → <strong>{classMeta(resolvedClass).rackCode || '—'}</strong>
                  </span>
                  {!dispatchResult && !activeTask && !robotMoving && (
                    <button
                      type="button"
                      className="primary-button"
                      disabled={busy || (roomMode && !cargoStations[resolvedClass])}
                      onClick={() => handleManualDispatch(resolvedClass)}
                      style={{ fontSize: '12px', padding: '5px 10px' }}
                    >
                      Giao ngay tới {classMeta(resolvedClass).rackCode || '—'}
                    </button>
                  )}
                </div>
              )}
            </div>
          )}
        </div>
      </div>

      {/* Error, Unload Verification & Dispatch banners */}
      {error && (
        <div
          style={{
            padding: '10px 14px',
            borderRadius: '8px',
            background: 'rgba(239, 68, 68, 0.12)',
            border: '1px solid rgba(239, 68, 68, 0.4)',
            color: '#991b1b',
            fontSize: '13px',
          }}
        >
          {error}
        </div>
      )}

      {verifyResult && (
        <div
          style={{
            padding: '10px 14px',
            borderRadius: '8px',
            background: verifyResult.verified ? 'rgba(34, 197, 94, 0.12)' : 'rgba(239, 68, 68, 0.12)',
            border: verifyResult.verified ? '1px solid rgba(34, 197, 94, 0.45)' : '1px solid rgba(239, 68, 68, 0.45)',
            color: verifyResult.verified ? '#166534' : '#991b1b',
            fontSize: '13px',
          }}
        >
          <strong>{verifyResult.verified ? 'Đã xác minh dỡ hàng:' : 'Chưa mở khóa:'}</strong> {verifyResult.message}
        </div>
      )}

      {dispatchResult && (
        <div
          style={{
            padding: '10px 14px',
            borderRadius: '8px',
            background: dispatchResult.dispatched ? 'rgba(34, 197, 94, 0.12)' : 'rgba(245, 158, 11, 0.12)',
            border: dispatchResult.dispatched ? '1px solid rgba(34, 197, 94, 0.45)' : '1px solid rgba(245, 158, 11, 0.45)',
            color: dispatchResult.dispatched ? '#166534' : '#92400e',
            fontSize: '13px',
          }}
        >
          <strong>{dispatchResult.task?.task_code || dispatchResult.target_station}:</strong> {dispatchResult.message}
        </div>
      )}
    </div>
  );
}
