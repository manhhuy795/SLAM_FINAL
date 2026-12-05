export function RobotTab({ active, label, onClick }) {
  return (
    <button
      type="button"
      className={`robot-tab ${active ? 'robot-tab--active' : ''}`}
      onClick={onClick}
    >
      {label}
    </button>
  );
}


export function InfoCard({ icon: Icon, label, value, tone }) {
  return (
    <div className="robot-info-card">
      <Icon size={17} />
      <span>{label}</span>
      <strong className={tone === 'orange' ? 'text-orange' : ''}>
        {value}
      </strong>
    </div>
  );
}


export function InfoRow({ label, value }) {
  return (
    <div className="robot-info-row">
      <span>{label}</span>
      <strong>{value}</strong>
    </div>
  );
}
