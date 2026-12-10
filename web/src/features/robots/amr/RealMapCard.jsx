import { useEffect, useState } from "react";

import { deleteMapStation, loadRealMap, saveRealMap } from "../../../services/api";
import { MAP_NAME_PATTERN, degToRad, describeMatch } from "../../map/realMapStations";

const STATE_TONE = { SUCCEEDED: "ok", WARNING: "active", FAILED: "bad", EXPIRED: "bad", PENDING: "active", RUNNING: "active" };

function formatTime(epochSeconds) {
  if (!Number.isFinite(epochSeconds)) return "—";
  return new Date(epochSeconds * 1000).toLocaleString("vi-VN", { hour12: false });
}

// "Bản đồ & Trạm (Robot thật)": active map + SLAM mode, load / save, stations of the map.
export default function RealMapCard({ realMaps, disabled }) {
  const { status, activeMapName, slamMode, supported, bridgeOnline, availableMaps, lastCommand, stations } = realMaps;
  const [loadName, setLoadName] = useState("");
  const [loadPose, setLoadPose] = useState({ x: "0", y: "0", yawDeg: "0" });
  const [saveName, setSaveName] = useState("");
  const [overwrite, setOverwrite] = useState(false);
  const [busy, setBusy] = useState(false);
  const [message, setMessage] = useState(null);

  useEffect(() => {
    if (!loadName && availableMaps.length) setLoadName(activeMapName || availableMaps[0].name);
  }, [availableMaps, activeMapName, loadName]);

  const running = Boolean(status?.map_operation) || ["PENDING", "RUNNING"].includes(lastCommand?.state);
  const locked = disabled || busy || running || !bridgeOnline;
  const saveValid = MAP_NAME_PATTERN.test(saveName);
  const saveExists = availableMaps.some((m) => m.name === saveName);

  async function run(action) {
    setBusy(true);
    setMessage(null);
    try {
      const command = await action();
      setMessage(`Đã gửi ${command.command} #${command.id} xuống robot…`);
      await realMaps.refresh();
    } catch (err) {
      setMessage(err.message);
    } finally {
      setBusy(false);
    }
  }

  function handleLoad() {
    const pose = { x: Number(loadPose.x), y: Number(loadPose.y), yaw: degToRad(Number(loadPose.yawDeg)) };
    if (![pose.x, pose.y, pose.yaw].every(Number.isFinite)) {
      setMessage("Tọa độ ban đầu phải là số hữu hạn.");
      return;
    }
    run(() => loadRealMap(loadName, pose));
  }

  async function handleDelete(station) {
    if (!window.confirm(`Xóa trạm ${station.name} khỏi map ${activeMapName}?`)) return;
    try {
      await deleteMapStation(activeMapName, station.id);
      await realMaps.reloadStations();
    } catch (err) {
      setMessage(err.message);
    }
  }

  return (
    <fieldset className="route-group real-map-card">
      <legend>Bản đồ &amp; Trạm (Robot thật)</legend>
      {!supported ? (
        <p className="muted-label" style={{ fontSize: 12 }}>
          Chưa nhận trạng thái bản đồ từ web_bridge HARDWARE trên Pi (start_robot.sh với backend URL).
        </p>
      ) : (
        <>
          <div className="run-row" style={{ fontSize: 12 }}>
            <span>Map đang chạy <strong>{activeMapName || "—"}</strong></span>
            <span className={`run-badge run-badge--${slamMode === "localization" ? "ok" : "active"}`}>
              {(slamMode || "—").toUpperCase()}
            </span>
            {!bridgeOnline && <span className="run-badge run-badge--bad">bridge offline</span>}
            {status?.map_operation && <span className="run-badge run-badge--active">Đang chạy {status.map_operation}</span>}
          </div>

          <div className="run-row" style={{ fontSize: 12, flexWrap: "wrap", gap: 6 }}>
            <label>Nạp map
              <select value={loadName} onChange={(e) => setLoadName(e.target.value)} disabled={locked} style={{ marginLeft: 4 }}>
                {availableMaps.map((m) => (
                  <option key={m.name} value={m.name} title={`${formatTime(m.updated_at)} · ${(m.size_bytes / 1024).toFixed(0)} KB`}>
                    {m.name} ({m.station_count ?? 0} trạm{m.has_grid ? "" : ", không có .pgm"})
                  </option>
                ))}
              </select>
            </label>
            {["x", "y"].map((key) => (
              <label key={key}>{key}
                <input type="number" step="0.05" value={loadPose[key]} disabled={locked} style={{ width: 64, marginLeft: 4 }}
                  onChange={(e) => setLoadPose({ ...loadPose, [key]: e.target.value })} />
              </label>
            ))}
            <label>yaw°
              <input type="number" step="5" value={loadPose.yawDeg} disabled={locked} style={{ width: 64, marginLeft: 4 }}
                onChange={(e) => setLoadPose({ ...loadPose, yawDeg: e.target.value })} />
            </label>
            <button type="button" className="secondary-button" onClick={handleLoad}
              disabled={locked || !loadName || slamMode !== "localization"}
              title={slamMode !== "localization" ? "Cần SLAM_MODE=localization" : "LOAD_SLAM_MAP (deserialize_map, LOCALIZE_AT_POSE)"}>
              Nạp map
            </button>
          </div>

          <div className="run-row" style={{ fontSize: 12, flexWrap: "wrap", gap: 6 }}>
            <label>Lưu thành
              <input value={saveName} maxLength={64} placeholder="corridor_rooms" disabled={locked} style={{ width: 150, marginLeft: 4 }}
                onChange={(e) => setSaveName(e.target.value.trim())} />
            </label>
            {saveExists && (
              <label><input type="checkbox" checked={overwrite} onChange={(e) => setOverwrite(e.target.checked)} disabled={locked} /> Ghi đè (backup bản cũ)</label>
            )}
            <button type="button" className="secondary-button"
              disabled={locked || !saveValid || slamMode !== "mapping" || (saveExists && !overwrite)}
              title={slamMode !== "mapping" ? "Cần SLAM_MODE=mapping" : "SAVE_SLAM_MAP (posegraph + data + pgm/yaml)"}
              onClick={() => run(() => saveRealMap(saveName, overwrite))}>
              Lưu bản đồ
            </button>
            {saveName && !saveValid && <span>Tên chỉ gồm A-Z, a-z, 0-9, _ hoặc -.</span>}
          </div>

          {lastCommand && (
            <div className="run-row" style={{ fontSize: 12 }}>
              <span className={`run-badge run-badge--${STATE_TONE[lastCommand.state] || "active"}`}>
                {lastCommand.command} #{lastCommand.id}: {lastCommand.state}
              </span>
              {lastCommand.message && <span>{lastCommand.message}</span>}
            </div>
          )}
          {describeMatch(lastCommand?.details) && (
            <div className="run-row" style={{ fontSize: 12 }}>
              <span className={`run-badge run-badge--${describeMatch(lastCommand.details).ok ? "ok" : "bad"}`}>
                {describeMatch(lastCommand.details).text}
              </span>
            </div>
          )}
          {message && <p style={{ fontSize: 12, margin: "4px 0" }}>{message}</p>}

          <details open={stations.length > 0 && stations.length <= 8}>
            <summary style={{ fontSize: 12 }}>Trạm của map {activeMapName} ({stations.length}) — thêm bằng chế độ “Đặt trạm” trên bản đồ</summary>
            <ul style={{ listStyle: "none", padding: 0, margin: "4px 0", fontSize: 12 }}>
              {stations.map((station) => (
                <li key={station.id} style={{ display: "flex", gap: 6, alignItems: "center", padding: "2px 0" }}>
                  <strong>{station.name}</strong>
                  <span>{station.role}{station.cargo_class ? ` · ${station.cargo_class}` : ""}</span>
                  <span>({Number(station.x).toFixed(2)}, {Number(station.y).toFixed(2)}, {Number(station.yaw).toFixed(2)} rad)</span>
                  {station.builtin ? <em>mặc định</em> : (
                    <button type="button" className="choice-chip choice-chip--small" disabled={disabled}
                      onClick={() => handleDelete(station)} aria-label={`Xóa trạm ${station.name}`}>Xóa</button>
                  )}
                </li>
              ))}
            </ul>
          </details>
        </>
      )}
    </fieldset>
  );
}
