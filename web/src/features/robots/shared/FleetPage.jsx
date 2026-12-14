import WarehouseMap from '../../map/WarehouseMap';
import PageHeader from '../../../shared/ui/PageHeader';
import FleetCoordinationPanel from './FleetCoordinationPanel';


// "Điều phối 2 Robot": live map on the left so the operator sees both robots while commanding them.
export default function FleetPage() {
  return (
    <div className="page-shell fleet-page">
      <PageHeader
        title="Điều phối 2 Robot"
        description="Ra lệnh cho AMR-01 và LINE-01 (AGV_Ver2) trên cùng sa bàn, có bộ chống va chạm 4 lớp kiểm tra mọi lệnh."
      />
      <div className="fleet-layout">
        <div className="fleet-layout-map">
          <WarehouseMap />
        </div>
        <div className="fleet-layout-controls">
          <FleetCoordinationPanel />
        </div>
      </div>
    </div>
  );
}
