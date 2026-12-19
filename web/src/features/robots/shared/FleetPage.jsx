import WarehouseMap from '../../map/WarehouseMap';
import PageHeader from '../../../shared/ui/PageHeader';
import FleetCoordinationPanel from './FleetCoordinationPanel';


// "Điều phối 2 Robot": live map on the left so the operator sees both robots while running 2-way trips.
export default function FleetPage({ onOpenCamera = null }) {
  return (
    <div className="page-shell fleet-page">
      <PageHeader
        title="Điều phối & Giao nhận 2 Robot"
        description="Tạo chuyến nhập kệ hoặc lấy hàng đa kệ cho AMR-01 và LINE-01 (AGV_Ver2), có chống va chạm 4 lớp và Camera AI xác nhận."
      />
      <div className="fleet-layout">
        <div className="fleet-layout-map">
          <WarehouseMap />
        </div>
        <div className="fleet-layout-controls">
          <FleetCoordinationPanel onOpenCamera={onOpenCamera} />
        </div>
      </div>
    </div>
  );
}
