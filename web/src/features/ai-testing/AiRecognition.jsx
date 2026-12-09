import { useEffect, useRef, useState } from "react";
import { Camera, Download, FolderOpen, ImageUp, ScanLine, Send, Sparkles, Square } from "lucide-react";
import { dispatchFromCv, predictCargoBatch, predictCargoClass } from "../../services/api";
import "./ai-recognition.css";

const BASE_CLASSES = ["cylinder", "rectangular_box", "triangular_prism"];
const LOW_CONFIDENCE = 85;
const CLASS_TO_RACK = {
  cylinder: { code: "DE_DO_1", label: "Kệ 1 — Hàng Điện tử (1.74, -0.28)" },
  rectangular_box: { code: "DE_DO_2", label: "Kệ 2 — Hàng Cơ khí (1.06, 0.66)" },
  triangular_prism: { code: "DE_DO_3", label: "Kệ 3 — Dụng cụ (0.82, -0.82)" },
};

export default function AiRecognition() {
  const [file, setFile] = useState(null);
  const [preview, setPreview] = useState("");
  const [result, setResult] = useState(null);
  const [error, setError] = useState("");
  const [busy, setBusy] = useState(false);
  const [stream, setStream] = useState(null);
  const [cameras, setCameras] = useState([]);
  const [cameraId, setCameraId] = useState("");
  const [batchFiles, setBatchFiles] = useState([]);
  const [batchResult, setBatchResult] = useState(null);
  const [batchBusy, setBatchBusy] = useState(false);
  const [dispatchBusy, setDispatchBusy] = useState(false);
  const [dispatchResult, setDispatchResult] = useState(null);
  const [dispatchError, setDispatchError] = useState("");

  const videoRef = useRef(null);
  const previewRef = useRef("");

  useEffect(() => {
    if (videoRef.current && stream) videoRef.current.srcObject = stream;
    return () => stream?.getTracks().forEach((track) => track.stop());
  }, [stream]);

  useEffect(() => () => {
    if (previewRef.current) URL.revokeObjectURL(previewRef.current);
  }, []);

  function selectImage(imageFile) {
    if (!imageFile) return;
    setStream(null);
    setFile(imageFile);
    if (previewRef.current) URL.revokeObjectURL(previewRef.current);
    previewRef.current = URL.createObjectURL(imageFile);
    setPreview(previewRef.current);
    setResult(null);
    setError("");
  }

  async function startCamera(requestedCameraId = cameraId) {
    try {
      if (!navigator.mediaDevices?.getUserMedia) throw new Error("Camera access requires HTTPS or localhost.");
      stream?.getTracks().forEach((track) => track.stop());
      const nextStream = await navigator.mediaDevices.getUserMedia({
        video: requestedCameraId ? { deviceId: { exact: requestedCameraId } } : true,
      });
      const devices = await navigator.mediaDevices.enumerateDevices();
      const available = devices.filter((device) => device.kind === "videoinput");
      setCameras(available);
      setCameraId(nextStream.getVideoTracks()[0]?.getSettings().deviceId || requestedCameraId);
      setStream(nextStream);
      setError("");
    } catch (cause) {
      setError(cause.name ? `${cause.name}: ${cause.message}` : cause.message || "Không thể mở webcam.");
    }
  }

  async function capture() {
    const video = videoRef.current;
    if (!video?.videoWidth) return;
    const canvas = document.createElement("canvas");
    canvas.width = video.videoWidth;
    canvas.height = video.videoHeight;
    canvas.getContext("2d").drawImage(video, 0, 0);
    canvas.toBlob((blob) => {
      if (blob) selectImage(new File([blob], "webcam.jpg", { type: "image/jpeg" }));
    }, "image/jpeg", 0.95);
  }

  async function recognize() {
    if (!file) return;
    setBusy(true);
    setError("");
    setDispatchResult(null);
    setDispatchError("");
    try {
      const body = new FormData();
      body.append("file", file);
      setResult(await predictCargoClass(body));
    } catch (cause) {
      setError(cause.message || "Không thể nhận diện ảnh.");
    } finally {
      setBusy(false);
    }
  }

  async function handleDispatchAmr(targetClass) {
    if (!targetClass) return;
    setDispatchBusy(true);
    setDispatchError("");
    setDispatchResult(null);
    try {
      const res = await dispatchFromCv({
        predicted_class: targetClass,
        confidence_percent: result?.confidence_percent ?? null,
        auto_navigate: true,
      });
      setDispatchResult(res);
    } catch (cause) {
      setDispatchError(cause.message || "Không thể tạo nhiệm vụ giao hàng.");
    } finally {
      setDispatchBusy(false);
    }
  }

  function selectBatchFolder(fileList) {
    const imgs = Array.from(fileList || []).filter(
      (f) => f.type.startsWith("image/") || /\.(jpg|jpeg|png|webp|bmp)$/i.test(f.name),
    );
    imgs.sort((a, b) => a.name.localeCompare(b.name));
    setBatchFiles(imgs);
    setBatchResult(null);
    setError("");
  }

  async function runBatchRecognition() {
    if (!batchFiles.length) return;
    setBatchBusy(true);
    setError("");
    try {
      const body = new FormData();
      batchFiles.forEach((f) => body.append("files", f, f.name));
      setBatchResult(await predictCargoBatch(body));
    } catch (cause) {
      setError(cause.message || "Không thể chạy nhận diện thư mục.");
    } finally {
      setBatchBusy(false);
    }
  }

  function inspectBatchItem(item, idx) {
    const targetFile = batchFiles[idx];
    if (!targetFile) return;
    setStream(null);
    setFile(targetFile);
    if (previewRef.current) URL.revokeObjectURL(previewRef.current);
    previewRef.current = URL.createObjectURL(targetFile);
    setPreview(previewRef.current);
    setResult(item);
    window.scrollTo({ top: 0, behavior: "smooth" });
  }

  function exportBatchCsv() {
    if (!batchResult?.items?.length) return;
    const header = "filename,decision_status,total_objects,predicted_class,confidence_percent,object_counts,inference_time_ms\n";
    const rows = batchResult.items.map((it) => {
      const countsStr = Object.entries(it.object_counts || {}).map(([k, v]) => `${v}x ${k}`).join("; ");
      return [
        `"${(it.filename || "").replace(/"/g, '""')}"`,
        it.decision_status || "",
        it.total_objects ?? 0,
        `"${(it.predicted_class || "").replace(/"/g, '""')}"`,
        (it.confidence_percent ?? 0).toFixed(2),
        `"${countsStr}"`,
        (it.inference_time_ms ?? 0).toFixed(2),
      ].join(",");
    });
    const blob = new Blob([header + rows.join("\n")], { type: "text/csv;charset=utf-8;" });
    const url = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href = url;
    a.download = "cv_batch_results.csv";
    a.click();
    URL.revokeObjectURL(url);
  }

  const detectedObjects = result?.detected_objects || [];
  const objectCounts = result?.object_counts || {};

  return (
    <section className="page-content ai-recognition">
      <header className="ai-recognition-heading">
        <div>
          <h1>AI Recognition</h1>
          <p>Nhận dạng đơn &amp; đa vật thể bằng SLAMCVRecognizer (YOLO11n + MobileNetV3-Small + Hình học OpenCV).</p>
        </div>
      </header>

      <div className="ai-recognition-grid">
        <div className="panel ai-recognition-input">
          <h2>Ảnh đầu vào</h2>
          <label className="primary-button ai-upload">
            <ImageUp size={16} /> Chọn ảnh từ máy tính
            <input type="file" accept="image/*" onChange={(event) => selectImage(event.target.files?.[0])} />
          </label>
          <div className="ai-camera-controls">
            <button className="secondary-button" type="button" onClick={() => startCamera()}>
              <Camera size={16} /> Mở webcam
            </button>
            {cameras.length > 1 && (
              <select aria-label="Chọn webcam" value={cameraId} onChange={(event) => startCamera(event.target.value)}>
                {cameras.map((camera, index) => (
                  <option key={camera.deviceId} value={camera.deviceId}>
                    {camera.label || `Webcam ${index + 1}`}
                  </option>
                ))}
              </select>
            )}
            {stream && (
              <button className="secondary-button" type="button" onClick={capture}>
                <ScanLine size={16} /> Chụp ảnh
              </button>
            )}
            {stream && (
              <button className="secondary-button" type="button" onClick={() => setStream(null)}>
                <Square size={14} /> Dừng
              </button>
            )}
          </div>
          {stream && <video className="ai-preview" ref={videoRef} autoPlay playsInline />}
          {preview && (
            <div className="ai-preview-wrap">
              <img className="ai-preview" src={preview} alt="Ảnh được chọn để nhận diện" />
              {result?.image_width > 0 && result?.image_height > 0 && (
                <svg
                  className="ai-bbox-overlay"
                  viewBox={`0 0 ${result.image_width} ${result.image_height}`}
                  preserveAspectRatio="xMidYMid meet"
                >
                  {result.placement_zone_px?.width > 0 && result.placement_zone_px?.height > 0 && (
                    <rect
                      x={result.placement_zone_px.x1}
                      y={result.placement_zone_px.y1}
                      width={result.placement_zone_px.width}
                      height={result.placement_zone_px.height}
                      fill="none"
                      stroke="#ef4444"
                      strokeWidth={Math.max(2, Math.round(result.image_width * 0.003))}
                      strokeDasharray={`${Math.max(8, Math.round(result.image_width * 0.012))} ${Math.max(5, Math.round(result.image_width * 0.007))}`}
                    />
                  )}
                  {detectedObjects.map((obj) => {
                    const [x1, y1, x2, y2] = obj.bbox_xyxy;
                    const color = obj.needs_review ? "#f59e0b" : "#16a34a";
                    const label = `#${obj.id} ${obj.class_name} ${obj.confidence_percent.toFixed(0)}%`;
                    const fontSize = Math.max(16, Math.round(result.image_width * 0.022));
                    const labelY = y1 > fontSize + 10 ? y1 - 8 : y1 + fontSize + 6;
                    return (
                      <g key={obj.id}>
                        <rect
                          x={x1}
                          y={y1}
                          width={Math.max(1, x2 - x1)}
                          height={Math.max(1, y2 - y1)}
                          fill="none"
                          stroke={color}
                          strokeWidth={Math.max(3, Math.round(result.image_width * 0.004))}
                        />
                        <rect
                          x={x1}
                          y={Math.max(0, labelY - fontSize)}
                          width={Math.min(result.image_width - x1, label.length * fontSize * 0.62 + 12)}
                          height={fontSize + 8}
                          fill={color}
                          rx="4"
                        />
                        <text x={x1 + 6} y={labelY + 2} fill="#ffffff" fontSize={fontSize} fontWeight="700">
                          {label}
                        </text>
                      </g>
                    );
                  })}
                </svg>
              )}
            </div>
          )}
          <button
            className="primary-button ai-recognize-button"
            type="button"
            disabled={!file || busy}
            onClick={recognize}
          >
            {busy ? "Đang nhận diện…" : "Nhận diện"}
          </button>
          {error && <p className="ai-error" role="alert">{error}</p>}
        </div>

        <div className="panel ai-recognition-result" aria-live="polite">
          <h2>Kết quả</h2>
          {!result && <p className="muted-label">Chọn ảnh hoặc chụp webcam để bắt đầu.</p>}
          {result && (
            <>
              <div className="ai-result-main">
                <span>{result.predicted_class || result.decision_status}</span>
                <strong>{(result.confidence_percent ?? 0).toFixed(1)}%</strong>
              </div>
              {(result.needs_review || (result.decision_status !== "CLASSIFIED" && result.decision_status !== "MULTI_OBJECT_DETECTED") || result.confidence_percent < LOW_CONFIDENCE) && (
                <p className="ai-warning" role="status">
                  Confidence thấp hoặc cần kiểm tra lại trước khi dùng tự động.
                </p>
              )}
              {result.touches_border && (
                <p className="ai-warning" role="status">
                  {result.border_warning || "Vật nằm sát mép ảnh — đặt lại vào giữa khung đỏ"}
                </p>
              )}
              {result.placement_warning && (
                <p className="ai-warning" role="status">
                  {result.placement_warning}
                </p>
              )}
              <p className="muted-label">Thời gian inference: {(result.inference_time_ms ?? 0).toFixed(1)} ms</p>

              {detectedObjects.length >= 2 && (
                <div className="ai-multi-list">
                  <h3>Vật thể phát hiện trên khay ({detectedObjects.length})</h3>
                  <div className="ai-count-chips">
                    {Object.entries(objectCounts).map(([cls, count]) => (
                      <span className="ai-count-chip" key={cls}>
                        {count}× {cls}
                      </span>
                    ))}
                  </div>
                  {detectedObjects.map((obj) => (
                    <div className="ai-multi-item" key={obj.id}>
                      <span><strong>#{obj.id}</strong> {obj.class_name}</span>
                      <strong>{obj.confidence_percent.toFixed(1)}%</strong>
                    </div>
                  ))}
                </div>
              )}

              <h3>Xác suất từng lớp</h3>
              {BASE_CLASSES.map((name) => (
                <div className="ai-probability" key={name}>
                  <span>{name}</span>
                  <strong>{(result.probabilities_percent?.[name] ?? 0).toFixed(1)}%</strong>
                  <progress max="100" value={result.probabilities_percent?.[name] ?? 0} />
                </div>
              ))}

              {(() => {
                const rawCls = (result.predicted_class || "").trim().toLowerCase();
                const primaryCls = CLASS_TO_RACK[rawCls]
                  ? rawCls
                  : Object.keys(objectCounts).find((k) => CLASS_TO_RACK[k]) || null;
                const rackInfo = primaryCls ? CLASS_TO_RACK[primaryCls] : null;
                if (!rackInfo) return null;
                return (
                  <div
                    className="ai-wms-dispatch"
                    style={{
                      marginTop: "1rem",
                      padding: "0.85rem 1rem",
                      borderRadius: "10px",
                      border: "1px solid #cbd5e1",
                      background: "#f8fafc",
                    }}
                  >
                    <div style={{ display: "flex", justifyContent: "space-between", alignItems: "center", gap: "0.5rem", marginBottom: "0.5rem" }}>
                      <strong>Điều phối kho tự động (WMS → AMR-01)</strong>
                      <span style={{ fontSize: "0.8rem", fontWeight: 600, color: "#0f766e", background: "#ccfbf1", padding: "0.15rem 0.5rem", borderRadius: "999px" }}>
                        {rackInfo.code}
                      </span>
                    </div>
                    <p className="muted-label" style={{ margin: "0 0 0.7rem" }}>
                      Phân loại <strong>{primaryCls}</strong> → tự động giao về <strong>{rackInfo.label}</strong> và cộng tồn kho +1 khi hoàn thành.
                    </p>
                    <button
                      className="primary-button"
                      type="button"
                      disabled={dispatchBusy}
                      onClick={() => handleDispatchAmr(primaryCls)}
                      style={{ width: "100%", justifyContent: "center" }}
                    >
                      <Send size={15} />{" "}
                      {dispatchBusy
                        ? "Đang tạo nhiệm vụ & gửi lệnh AMR-01…"
                        : `Tạo nhiệm vụ & Giao về ${rackInfo.code} (AMR-01)`}
                    </button>
                    {dispatchError && (
                      <p className="ai-error" role="alert" style={{ marginTop: "0.5rem" }}>
                        {dispatchError}
                      </p>
                    )}
                    {dispatchResult && (
                      <div
                        role="status"
                        style={{
                          marginTop: "0.65rem",
                          padding: "0.6rem 0.75rem",
                          borderRadius: "8px",
                          background: dispatchResult.dispatched ? "#ecfdf5" : "#fffbeb",
                          border: `1px solid ${dispatchResult.dispatched ? "#6ee7b7" : "#fcd34d"}`,
                          color: dispatchResult.dispatched ? "#065f46" : "#92400e",
                          fontSize: "0.85rem",
                        }}
                      >
                        <strong>
                          {dispatchResult.dispatched ? "✓ Đã điều phối AMR-01" : "⏳ Đã tạo nhiệm vụ WMS"} ({dispatchResult.task?.task_code})
                        </strong>
                        <div>{dispatchResult.message}</div>
                      </div>
                    )}
                  </div>
                );
              })()}
            </>
          )}
        </div>
      </div>

      <div className="panel ai-fewshot-panel">
        <h2>Nhận diện hàng loạt cả thư mục ảnh (Batch Folder Test)</h2>
        <p className="muted-label">
          Chọn 1 thư mục chứa nhiều ảnh (tối đa 100 ảnh) để test nhanh và xuất báo cáo CSV. Bấm vào từng dòng kết quả để xem khung Bounding Box.
        </p>
        <div className="ai-fewshot-form">
          <label className="secondary-button ai-upload">
            <FolderOpen size={15} /> Chọn thư mục ảnh ({batchFiles.length} ảnh)
            <input
              type="file"
              accept="image/*"
              multiple
              webkitdirectory=""
              directory=""
              onChange={(e) => selectBatchFolder(e.target.files)}
            />
          </label>
          <button
            type="button"
            className="primary-button"
            disabled={batchBusy || !batchFiles.length}
            onClick={runBatchRecognition}
          >
            <Sparkles size={15} /> {batchBusy ? `Đang chạy ${batchFiles.length} ảnh…` : `Chạy nhận diện (${batchFiles.length} ảnh)`}
          </button>
          {batchResult?.items?.length > 0 && (
            <button type="button" className="secondary-button" onClick={exportBatchCsv}>
              <Download size={15} /> Tải báo cáo CSV
            </button>
          )}
        </div>

        {batchResult && (
          <div className="ai-batch-summary">
            <div className="ai-count-chips">
              <span className="ai-count-chip">Tổng ảnh: {batchResult.total_images}</span>
              <span className="ai-count-chip ai-chip-ok">Đạt chuẩn: {batchResult.ok_count}</span>
              <span className="ai-count-chip ai-chip-warn">Cần kiểm tra: {batchResult.review_count}</span>
              <span className="ai-count-chip">Tổng vật thể: {batchResult.total_objects_detected}</span>
              <span className="ai-count-chip">TB: {batchResult.avg_inference_ms} ms/ảnh</span>
              {Object.entries(batchResult.summary_counts || {}).map(([cls, cnt]) => (
                <span className="ai-count-chip" key={cls}>{cnt}× {cls}</span>
              ))}
            </div>
            <div className="ai-batch-table-wrap">
              <table className="ai-batch-table">
                <thead>
                  <tr>
                    <th>#</th>
                    <th>Tên ảnh</th>
                    <th>Trạng thái</th>
                    <th>Vật thể phát hiện</th>
                    <th>Độ tin cậy</th>
                    <th>Thời gian</th>
                  </tr>
                </thead>
                <tbody>
                  {batchResult.items.map((item, idx) => (
                    <tr
                      key={`${item.filename}-${idx}`}
                      className="ai-batch-row"
                      onClick={() => inspectBatchItem(item, idx)}
                      title="Bấm để xem ảnh kèm Bounding Box"
                    >
                      <td>{idx + 1}</td>
                      <td>{item.filename}</td>
                      <td>
                        <span className={item.needs_review ? "ai-tag-warn" : "ai-tag-ok"}>
                          {item.decision_status}
                        </span>
                      </td>
                      <td>
                        {Object.entries(item.object_counts || {})
                          .map(([k, v]) => `${v}× ${k}`)
                          .join(", ") || item.predicted_class || "—"}
                      </td>
                      <td>{(item.confidence_percent ?? 0).toFixed(1)}%</td>
                      <td>{(item.inference_time_ms ?? 0).toFixed(0)} ms</td>
                    </tr>
                  ))}
                </tbody>
              </table>
            </div>
          </div>
        )}
      </div>
    </section>
  );
}
