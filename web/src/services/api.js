const defaultApiHost = typeof window === "undefined"
  ? "127.0.0.1"
  : window.location.hostname;
const API_BASE_URL = (
  import.meta.env.VITE_API_BASE_URL ||
  `http://${defaultApiHost}:8000/api`
).replace(/\/$/, "");


async function request(path, options = {}) {
  const response = await fetch(`${API_BASE_URL}${path}`, {
    headers: {
      ...(options.body instanceof FormData ? {} : { "Content-Type": "application/json" }),
      ...options.headers,
    },
    ...options,
  });

  if (!response.ok) {
    let message = "API request failed";

    try {
      const error = await response.json();
      message = error.detail || message;
    } catch {
      // Không có JSON error body
    }

    throw new Error(message);
  }

  if (response.status === 204) {
    return null;
  }

  return response.json();
}


// ======================
// ROBOTS
// ======================

export function getRobots() {
  return request("/robots");
}

export function getRobot(robotId) {
  return request(`/robots/${robotId}`);
}

export function updateRobotStatus(robotId, data) {
  return request(`/robots/${robotId}/status`, {
    method: "PATCH",
    body: JSON.stringify(data),
  });
}

export function requestSafeStop() {
  return request("/robots/safe-stop", {
    method: "POST",
  });
}


// ======================
// LOCATIONS
// ======================

export function getLocations() {
  return request("/locations");
}

export function createLocation(data) {
  return request("/locations", {
    method: "POST",
    body: JSON.stringify(data),
  });
}

export function updateLocation(locationId, data) {
  return request(`/locations/${locationId}`, {
    method: "PATCH",
    body: JSON.stringify(data),
  });
}

export function deleteLocation(locationId) {
  return request(`/locations/${locationId}`, {
    method: "DELETE",
  });
}


// ======================
// PRODUCTS
// ======================

export function getProducts() {
  return request("/products");
}

export function createProduct(data) {
  return request("/products", {
    method: "POST",
    body: JSON.stringify(data),
  });
}

export function updateProduct(productId, data) {
  return request(`/products/${productId}`, {
    method: "PATCH",
    body: JSON.stringify(data),
  });
}

export function deleteProduct(productId) {
  return request(`/products/${productId}`, {
    method: "DELETE",
  });
}


// ======================
// TASKS
// ======================

export function getTasks() {
  return request("/tasks");
}

export function updateAgvClassRackPolicy(data, token) {
  return request("/tasks/agv/class-rack-policy", {
    method: "PUT",
    headers: { "X-WRMS-Policy-Token": token },
    body: JSON.stringify(data),
  });
}

export function getTask(taskId) {
  return request(`/tasks/${taskId}`);
}

export function createTask(data) {
  return request("/tasks", {
    method: "POST",
    body: JSON.stringify(data),
  });
}

export function startTask(taskId) {
  return request(`/tasks/${taskId}/start`, {
    method: "PATCH",
  });
}

export function pauseTask(taskId) {
  return request(`/tasks/${taskId}/pause`, {
    method: "PATCH",
  });
}

export function resumeTask(taskId) {
  return request(`/tasks/${taskId}/resume`, {
    method: "PATCH",
  });
}

export function cancelTask(taskId) {
  return request(`/tasks/${taskId}/cancel`, {
    method: "PATCH",
  });
}


// ======================
// ALERTS
// ======================

export function getAlerts() {
  return request("/alerts");
}

export function getOperators() {
  return request("/operators");
}

export function acknowledgeAlert(
  alertId,
  operatorId
) {
  return request(
    `/alerts/${alertId}/acknowledge`,
    {
      method: "PATCH",
      body: JSON.stringify({
        operator_id: operatorId,
      }),
    }
  );
}

export function resolveAlert(
  alertId,
  operatorId
) {
  return request(
    `/alerts/${alertId}/resolve`,
    {
      method: "PATCH",
      body: JSON.stringify({
        operator_id: operatorId,
      }),
    }
  );
}


// ======================
// HISTORY
// ======================

export function getHistory(filters = {}) {
  const params = new URLSearchParams();

  Object.entries(filters).forEach(([key, value]) => {
    if (value !== undefined && value !== null && value !== "") {
      params.set(key, value);
    }
  });

  const query = params.toString();
  return request(`/history${query ? `?${query}` : ""}`);
}

export function createTaskProof(taskId, data) {
  return request(`/tasks/${taskId}/proofs`, {
    method: "POST",
    body: JSON.stringify(data),
  });
}

export function getTaskProofs(taskId) {
  return request(`/tasks/${taskId}/proofs`);
}


// ======================
// ROS BRIDGE
// ======================

export function getRosState() {
  return request("/ros/state");
}

export function getRosMap() {
  return request("/ros/map");
}

export function getRosPose() {
  return request("/ros/pose");
}

export function getRosScanPoints() {
  return request("/ros/scan-points");
}

export function getAmrHardwareTelemetry(robotId, source) {
  return request(`/ros/hardware-telemetry/${robotId}?source=${source}`);
}

export function sendAmrHardwareControl(action, faultCode = null) {
  return request("/ros/hardware/control", {
    method: "POST",
    body: JSON.stringify({
      action,
      ...(faultCode ? { fault_code: faultCode } : {}),
    }),
  });
}

export function getNavigationStatus() {
  return request("/ros/navigation/status");
}

export function getNavigationPath() {
  return request("/ros/navigation/path");
}

export function sendNavigationGoal(data) {
  return request("/ros/navigation/goal", {
    method: "POST",
    body: JSON.stringify(data),
  });
}

export function cancelNavigation() {
  return request("/ros/navigation/cancel", {
    method: "POST",
  });
}

export function submitNavBenchmarkReport(data) {
  return request("/ros/navigation/benchmark-report", {
    method: "POST",
    body: JSON.stringify(data),
  });
}

export function getNavBenchmarkReports(limit = 10) {
  return request(`/ros/navigation/benchmark-reports?limit=${limit}`);
}

export function getNavBenchmarkChartUrl(runId) {
  return `${API_BASE_URL}/ros/navigation/benchmark-reports/${encodeURIComponent(runId)}/chart.png`;
}

export function getNavBenchmarkCsvUrl(runId) {
  return `${API_BASE_URL}/ros/navigation/benchmark-reports/${encodeURIComponent(runId)}/arrivals.csv`;
}

// Saved maps are server files, independent of the live ROS snapshot.
export const getSavedMaps = () => request("/maps");
export const getSelectedMap = () => request("/maps/selected");
export const getSavedMap = (id) => request(`/maps/${id}`);
export const selectSavedMap = (id) => request(`/maps/${id}/select`, { method: "POST" });
export const deleteSavedMap = (id) => request(`/maps/${id}`, { method: "DELETE" });
export const uploadSavedMap = (form) => request("/maps", { method: "POST", body: form });

export const getPlanning = (id) => request(`/maps/${id}/planning`);
export const savePlanning = (id, data) => request(`/maps/${id}/planning`, {
  method: "PUT", body: JSON.stringify(data),
});

export const getMapSession = () => request("/ros/map-session");
export const applyNavMap = (data) => request("/ros/map-session/apply", {
  method: "POST", body: JSON.stringify(data),
});

// ======================
// AI VISION TESTING (YOLO V4-D)
// ======================
export const getVisionModels = () => request("/vision/models");
export const testVisionInference = (formData) => request("/vision/test-inference", {
  method: "POST",
  body: formData,
});

export const predictCargoClass = (formData) => request("/cv/predict", {
  method: "POST",
  body: formData,
});
export const predictCargoBatch = (formData) => request("/cv/predict-batch", {
  method: "POST",
  body: formData,
});
export const dispatchFromCv = (data) => request("/cv/dispatch", {
  method: "POST",
  body: JSON.stringify(data),
});
export const dispatchBatchFromCv = (data) => request("/cv/dispatch-batch", {
  method: "POST",
  body: JSON.stringify(data),
});
export const getCvRackMapping = () => request("/cv/rack-mapping");
export const getAmrCameraConfig = () => request("/cv/amr-camera/config");
export const captureAndPredictAmrCamera = (data) => request("/cv/amr-camera/capture-predict", {
  method: "POST",
  body: JSON.stringify(data),
});
export const verifyTaskUnload = (taskId, formData) => request(`/cv/tasks/${taskId}/verify-unload`, {
  method: "POST",
  body: formData,
});

// ======================
// SHELF INVENTORY (WMS)
// ======================
export const getInventory = () => request("/inventory");
export const syncArenaInventory = () => request("/inventory/sync-arena", {
  method: "POST",
});
export const adjustInventory = (locationId, data) => request(`/inventory/${locationId}`, {
  method: "PATCH",
  body: JSON.stringify(data),
});
export const getVisionTestHistory = () => request("/vision/test-history");
export const clearVisionTestHistory = () => request("/vision/test-history/clear", {
  method: "POST",
});
export const getVisionSampleImages = () => request("/vision/sample-images");

// ======================
// MULTI-ROBOT FLEET COORDINATION (AMR-01 <-> AGV_Ver2)
// ======================
export const getFleetState = () => request("/fleet/state");
export const sendFleetAmrCommand = (data) => request("/fleet/amr/command", {
  method: "POST",
  body: JSON.stringify(data),
});
export const sendFleetAgvCommand = (data) => request("/fleet/agv/command", {
  method: "POST",
  body: JSON.stringify(data),
});
export const triggerFleetEstop = () => request("/fleet/estop", {
  method: "POST",
});

// Real robot (Pi slam_toolbox) saved maps + per-map stations.
const realMapPath = (mapName) => `/ros/real-maps/${encodeURIComponent(mapName)}/stations`;
export const getRealMaps = () => request("/ros/real-maps");
export const saveRealMap = (mapName, overwrite = false) => request("/ros/real-maps/save", {
  method: "POST",
  body: JSON.stringify({ map_name: mapName, overwrite }),
});
export const loadRealMap = (mapName, initialPose = null) => request("/ros/real-maps/load", {
  method: "POST",
  body: JSON.stringify({ map_name: mapName, ...(initialPose ? { initial_pose: initialPose } : {}) }),
});
export const setRealInitialPose = (pose) => request("/ros/real-maps/initial-pose", {
  method: "POST",
  body: JSON.stringify(pose),
});
export const getMapStations = (mapName) => request(realMapPath(mapName));
export const createMapStation = (mapName, station) => request(realMapPath(mapName), {
  method: "POST",
  body: JSON.stringify(station),
});
export const updateMapStation = (mapName, stationId, station) => request(
  `${realMapPath(mapName)}/${encodeURIComponent(stationId)}`,
  { method: "PUT", body: JSON.stringify(station) },
);
export const deleteMapStation = (mapName, stationId) => request(
  `${realMapPath(mapName)}/${encodeURIComponent(stationId)}`,
  { method: "DELETE" },
);
