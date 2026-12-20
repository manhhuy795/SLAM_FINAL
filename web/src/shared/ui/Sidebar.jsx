import {
  ArrowLeftRight,
  BellRing,
  Bot,
  Boxes,
  Camera,
  ClipboardList,
  History,
  LayoutDashboard,
  Map,
} from 'lucide-react';


// Grouped by the operator's job: run the warehouse, dispatch the fleet, monitor operations.
export const navGroups = [
  {
    id: 'overview',
    items: [
      { id: 'dashboard', label: 'Tổng quan', icon: LayoutDashboard },
    ],
  },
  {
    id: 'warehouse',
    label: 'Kho hàng',
    items: [
      { id: 'tasks', label: 'Nhiệm vụ vận chuyển', icon: ClipboardList },
      { id: 'inventory', label: 'Hàng hóa & vị trí kệ', icon: Boxes },
      { id: 'map-products', label: 'Bản đồ kho', icon: Map },
    ],
  },
  {
    id: 'robots',
    label: 'Đội robot',
    items: [
      { id: 'fleet', label: 'Điều phối 2 Robot', icon: ArrowLeftRight },
      { id: 'camera', label: 'Camera AI hàng hóa', icon: Camera },
      { id: 'robots', label: 'Quản lý robot', icon: Bot },
    ],
  },
  {
    id: 'monitoring',
    label: 'Giám sát',
    items: [
      { id: 'alerts', label: 'Cảnh báo', icon: BellRing },
      { id: 'history', label: 'Lịch sử vận hành', icon: History },
    ],
  },
];

export const PAGE_IDS = navGroups.flatMap((group) => group.items.map((item) => item.id));


export default function Sidebar({
  open,
  activePage,
  alertCount,
  onNavigate,
}) {
  return (
    <aside className={`sidebar ${open ? 'sidebar--open' : ''}`}>
      <nav className="sidebar-nav" aria-label="Điều hướng chính">
        {navGroups.map((group) => (
          <div key={group.id} className="sidebar-group">
            {group.label && (
              <div className="sidebar-group-label" id={`nav-group-${group.id}`}>
                {group.label}
              </div>
            )}

            <ul aria-labelledby={group.label ? `nav-group-${group.id}` : undefined}>
              {group.items.map((item) => {
                const Icon = item.icon;
                const active = activePage === item.id;
                const badge = item.id === 'alerts' ? alertCount : 0;

                return (
                  <li key={item.id}>
                    <button
                      type="button"
                      className={`sidebar-link ${active ? 'sidebar-link--active' : ''}`}
                      aria-current={active ? 'page' : undefined}
                      onClick={() => onNavigate(item.id)}
                    >
                      <span className="sidebar-link-main">
                        <Icon size={17} aria-hidden="true" />
                        <span>{item.label}</span>
                      </span>

                      {badge > 0 && (
                        <span className="alert-badge" aria-label={`${badge} cảnh báo chưa xử lý`}>
                          {badge}
                        </span>
                      )}
                    </button>
                  </li>
                );
              })}
            </ul>
          </div>
        ))}
      </nav>
    </aside>
  );
}
