// Three AGV reference marks (A, B, D) in metres of the selected saved map; stored per map hash
// in localStorage so the LINE-01 pose can be drawn on the shared WRMS map.
export const agvAlignmentKey = (mapHash) => `wrms-agv-align-${mapHash}`;

const ANCHORS = ['a', 'b', 'd'];
const AXES = ['x', 'y'];


export default function AgvAlignmentPanel({ map, alignment, onChange, aligned }) {
  const update = (anchor, axis, raw) => {
    const value = raw === '' ? null : Number(raw);
    const next = {
      ...(alignment || {}),
      map_hash: map.map_hash,
      map_id: map.id,
      [anchor]: { ...(alignment?.[anchor] || {}), [axis]: value },
    };
    onChange(next);
    window.localStorage.setItem(agvAlignmentKey(map.map_hash), JSON.stringify(next));
  };

  return (
    <div className="agv-alignment-panel">
      <strong>Hai robot · Một bản đồ WRMS</strong>
      <p>
        Căn chỉnh ba mốc AGV A, B, D bằng tọa độ mét của bản đồ đang chọn. Chỉ dùng sau khi đo
        thực tế; không tự kéo giãn 1.54 × 1.51 m.
      </p>
      <div className="agv-alignment-anchors">
        {ANCHORS.map((anchor) => (
          <label key={anchor}>
            Mốc {anchor.toUpperCase()}:
            {AXES.map((axis) => (
              <input
                key={axis}
                aria-label={`${anchor.toUpperCase()} ${axis}`}
                type="number"
                step="0.01"
                placeholder={axis}
                value={alignment?.[anchor]?.[axis] ?? ''}
                onChange={(event) => update(anchor, axis, event.target.value)}
              />
            ))}
          </label>
        ))}
      </div>
      <p className={aligned ? 'agv-alignment-ok' : undefined}>
        {aligned
          ? 'AGV đã căn chỉnh: hiển thị vị trí thật trên bản đồ chung'
          : 'AGV chưa có phép căn chỉnh hợp lệ; không hiển thị vị trí sai lên bản đồ.'}
      </p>
    </div>
  );
}
