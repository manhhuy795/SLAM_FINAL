import { useCallback, useEffect, useRef, useState } from "react";

import { getMapStations, getRealMaps } from "../../services/api";
import { subscribeRealtime, subscribeRealtimeStatus } from "../../services/realtime";

const STATUS_KEYS = ["active_map_name", "slam_mode", "map_operation", "bridge_online"];

// Real-robot map status + stations of the active map, kept fresh through the shared
// realtime socket (SLAM_STATUS_UPDATED heartbeat, REAL_MAP_* events) plus a slow poll.
export default function useRealMaps({ pollMs = 5000 } = {}) {
  const [status, setStatus] = useState(null);
  const [stations, setStations] = useState([]);
  const [error, setError] = useState(null);
  const activeRef = useRef(null);

  const refresh = useCallback(async () => {
    try {
      const next = await getRealMaps();
      setStatus(next);
      setError(null);
      return next;
    } catch (err) {
      setError(err.message);
      return null;
    }
  }, []);

  const activeMapName = status?.active_map_name || null;
  activeRef.current = activeMapName;

  const reloadStations = useCallback(async (mapName = activeRef.current) => {
    if (!mapName) {
      setStations([]);
      return [];
    }
    try {
      const data = await getMapStations(mapName);
      if (activeRef.current === mapName) setStations(data.stations || []);
      return data.stations || [];
    } catch (err) {
      setError(err.message);
      return [];
    }
  }, []);

  useEffect(() => {
    let alive = true;
    const tick = () => { if (alive) refresh(); };
    tick();
    const timer = window.setInterval(tick, pollMs);
    return () => { alive = false; window.clearInterval(timer); };
  }, [refresh, pollMs]);

  useEffect(() => { reloadStations(activeMapName); }, [activeMapName, reloadStations]);

  useEffect(() => {
    const unsubscribe = subscribeRealtime((message) => {
      if (message.type === "SLAM_STATUS_UPDATED" && message.data) {
        const data = message.data;
        setStatus((current) => {
          if (!current || data.slam_mode === undefined) return current;
          if (STATUS_KEYS.every((key) => (current[key] ?? null) === (data[key] ?? null))) return current;
          return { ...current, active_map_name: data.active_map_name ?? null,
            slam_mode: data.slam_mode ?? null, map_operation: data.map_operation ?? null,
            bridge_online: Boolean(data.bridge_online), supported: data.slam_mode != null };
        });
      }
      if (message.type === "REAL_MAP_COMMAND_UPDATED") {
        setStatus((current) => (current ? { ...current, last_command: message.data } : current));
        if (["SUCCEEDED", "WARNING", "FAILED", "EXPIRED"].includes(message.data?.state)) refresh();
      }
      if (message.type === "REAL_MAP_STATIONS_UPDATED" && message.data?.map_name === activeRef.current) {
        setStations(message.data.stations || []);
        refresh();
      }
    });
    const unsubscribeStatus = subscribeRealtimeStatus((online, isReconnect) => {
      if (online && isReconnect) { refresh(); reloadStations(); }
    });
    return () => { unsubscribe(); unsubscribeStatus(); };
  }, [refresh, reloadStations]);

  return {
    status,
    error,
    activeMapName,
    slamMode: status?.slam_mode || null,
    supported: Boolean(status?.supported),
    bridgeOnline: Boolean(status?.bridge_online),
    availableMaps: status?.available_maps || [],
    lastCommand: status?.last_command || null,
    stations,
    refresh,
    reloadStations,
  };
}
