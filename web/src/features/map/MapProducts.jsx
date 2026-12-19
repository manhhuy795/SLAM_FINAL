import { useEffect, useState } from 'react';
import {
  MapPin,
  Minus,
  PackagePlus,
  Pencil,
  Plus,
  RefreshCw,
  Trash2,
  X,
} from 'lucide-react';

import {
  adjustInventory,
  createLocation,
  createProduct,
  deleteLocation,
  deleteProduct,
  getInventory,
  getLocations,
  getProducts,
  syncArenaInventory,
  updateLocation,
  updateProduct,
} from '../../services/api';
import { subscribeRealtime } from '../../services/realtime';

import WarehouseMap from './WarehouseMap';
import PageHeader from '../../shared/ui/PageHeader';


const CORE_ARENA_CODES = new Set(['HOME', 'PICKUP', 'DE_DO_1', 'DE_DO_2', 'DE_DO_3']);

// view="map": the warehouse map and its editor. view="catalog": locations, products, rack stock.
export default function MapProducts({ view = 'map' }) {
  const [tab, setTab] = useState(view === 'map' ? 'map' : 'inventory');
  function changeTab(next) {
    if (window.dispatchEvent(new Event('planning:before-leave', { cancelable: true }))) setTab(next);
  }

  const [locations, setLocations] = useState([]);
  const [products, setProducts] = useState([]);
  const [inventory, setInventory] = useState(null);
  const [inventoryBusyId, setInventoryBusyId] = useState(null);
  const [syncingArena, setSyncingArena] = useState(false);

  const [loading, setLoading] = useState(true);
  const [error, setError] = useState(null);
  const [productForm, setProductForm] = useState(null);
  const [locationForm, setLocationForm] = useState(null);


  async function loadData() {
    try {
      setLoading(true);
      const [locationData, productData, inventoryData] = await Promise.all([
        getLocations(),
        getProducts(),
        getInventory(),
      ]);
      setLocations(locationData);
      setProducts(productData);
      setInventory(inventoryData);
      setError(null);
    } catch (err) {
      console.error(err);
      setError(err.message);
    } finally {
      setLoading(false);
    }
  }


  useEffect(() => {
    loadData();
    return subscribeRealtime((message) => {
      if (message?.type === 'INVENTORY_UPDATED' && Array.isArray(message.data?.racks)) {
        setInventory(message.data);
      } else if (message?.type === 'INVENTORY_UPDATED' || (message?.type === 'TASK_UPDATED' && message.data?.status === 'COMPLETED')) {
        getInventory().then(setInventory).catch(() => {});
      }
    });
  }, []);

  async function handleAdjustStock(rackId, delta) {
    try {
      setInventoryBusyId(rackId);
      const res = await adjustInventory(rackId, { delta });
      if (res?.inventory) setInventory(res.inventory);
    } catch (err) {
      setError(err.message);
    } finally {
      setInventoryBusyId(null);
    }
  }

  async function handleSyncArena() {
    try {
      setSyncingArena(true);
      await syncArenaInventory();
      await loadData();
    } catch (err) {
      setError(err.message);
    } finally {
      setSyncingArena(false);
    }
  }


  async function handleProductDelete(product) {
    if (!window.confirm(`Xóa sản phẩm ${product.product_code}?`)) {
      return;
    }

    try {
      await deleteProduct(product.id);
      await loadData();
    } catch (err) {
      setError(err.message);
    }
  }


  async function handleLocationDelete(location) {
    if (!window.confirm(`Xóa vị trí ${location.code}?`)) {
      return;
    }

    try {
      await deleteLocation(location.id);
      await loadData();
    } catch (err) {
      setError(err.message);
    }
  }


  return (
    <div className="page-shell map-products-page">
      {view === 'map' ? (
        <PageHeader
          title="Bản đồ kho"
          description="Bản đồ SLAM của sa bàn với các trạm và khu vực hạn chế. Chọn Tải lên / mô phỏng để đổi bản đồ hoặc chỉnh sửa bố cục."
        />
      ) : (
        <>
          <PageHeader
            title="Hàng hóa & vị trí"
            description="Tồn kho từng kệ, danh mục sản phẩm và các vị trí robot có thể tới."
          />
          <div className="page-tabs" role="tablist" aria-label="Hàng hóa và vị trí">
            <PageTab active={tab === 'inventory'} onClick={() => changeTab('inventory')}>
              Tồn kho kệ{inventory ? ` (${inventory.total_stock}/${inventory.total_capacity})` : ''}
            </PageTab>
            <PageTab active={tab === 'products'} onClick={() => changeTab('products')}>
              Sản phẩm
            </PageTab>
            <PageTab active={tab === 'locations'} onClick={() => changeTab('locations')}>
              Vị trí & kệ
            </PageTab>
          </div>
        </>
      )}


      {error && (
        <section className="panel">
          Không thể tải dữ liệu: {error}
        </section>
      )}


      <div className="map-products-content">
        {tab === 'map' && (
          <div className="map-products-map">
            <WarehouseMap />
          </div>
        )}


        {tab === 'locations' && (
          <LocationsTable
            locations={locations}
            loading={loading}
            onAdd={() => setLocationForm({})}
            onEdit={setLocationForm}
            onDelete={handleLocationDelete}
          />
        )}


        {tab === 'products' && (
          <ProductsTable
            products={products}
            loading={loading}
            onAdd={() => setProductForm({})}
            onEdit={setProductForm}
            onDelete={handleProductDelete}
          />
        )}

        {tab === 'inventory' && (
          <InventoryPanel
            inventory={inventory}
            loading={loading}
            busyId={inventoryBusyId}
            syncing={syncingArena}
            onAdjust={handleAdjustStock}
            onSyncArena={handleSyncArena}
          />
        )}
      </div>


      {productForm && (
        <ProductForm
          product={productForm.id ? productForm : null}
          locations={locations}
          onClose={() => setProductForm(null)}
          onSaved={async (data) => {
            if (productForm.id) {
              await updateProduct(productForm.id, data);
            } else {
              await createProduct(data);
            }
            setProductForm(null);
            await loadData();
          }}
        />
      )}


      {locationForm && (
        <LocationForm
          location={locationForm.id ? locationForm : null}
          onClose={() => setLocationForm(null)}
          onSaved={async (data) => {
            if (locationForm.id) {
              await updateLocation(locationForm.id, data);
            } else {
              await createLocation(data);
            }
            setLocationForm(null);
            await loadData();
          }}
        />
      )}
    </div>
  );
}


function LocationsTable({
  locations,
  loading,
  onAdd,
  onEdit,
  onDelete,
}) {
  return (
    <section className="panel management-panel">
      <div className="management-toolbar">
        <div className="management-toolbar-copy">
          <h2>Vị trí trong kho</h2>

          <span>
            {locations.length} vị trí đã cấu hình
          </span>
        </div>


        <button
          className="primary-button management-add-button"
          type="button"
          onClick={onAdd}
        >
          <Plus size={15} />
          <span>Thêm vị trí</span>
        </button>
      </div>


      <div className="management-table-wrapper">
        <table className="management-table">
          <thead>
            <tr>
              <th>ID</th>
              <th>Loại / Tên vị trí</th>
              <th>X</th>
              <th>Y</th>
              <th>Yaw</th>
              <th>Trạng thái</th>
              <th>Thao tác</th>
            </tr>
          </thead>


          <tbody>
            {loading && (
              <tr>
                <td colSpan="7">
                  Đang tải vị trí...
                </td>
              </tr>
            )}


            {!loading &&
              locations.length === 0 && (
                <tr>
                  <td colSpan="7">
                    Chưa có vị trí.
                  </td>
                </tr>
              )}


            {!loading &&
              locations.map((location) => (
                <tr key={location.id}>
                  <td>
                    <strong className="text-orange mono">
                      {location.code}
                    </strong>
                  </td>


                  <td>
                    <span className="table-location">
                      <MapPin size={13} />
                      <span>{location.name}</span>
                    </span>

                    <small className="table-location-type">
                      {getLocationTypeLabel(
                        location.location_type
                      )}
                    </small>
                  </td>


                  <td className="mono">
                    {formatCoordinate(location.x)} m
                  </td>


                  <td className="mono">
                    {formatCoordinate(location.y)} m
                  </td>


                  <td className="mono">
                    {formatYaw(location.yaw)}
                  </td>


                  <td>
                    <span
                      className={
                        location.is_active
                          ? 'location-status location-status--active'
                          : 'location-status location-status--inactive'
                      }
                    >
                      <span
                        className={
                          location.is_active
                            ? 'status-dot status-dot--green'
                            : 'status-dot'
                        }
                      />

                      {location.is_active
                        ? 'Đang sử dụng'
                        : 'Tạm ngưng'}
                    </span>
                  </td>


                  <td>
                    <button
                      className="icon-action"
                      type="button"
                      onClick={() => onEdit(location)}
                      aria-label={
                        `Chỉnh sửa ${location.name}`
                      }
                    >
                      <Pencil size={14} />
                    </button>
                    <button
                      className="icon-action"
                      type="button"
                      disabled={CORE_ARENA_CODES.has(location.code)}
                      title={
                        CORE_ARENA_CODES.has(location.code)
                          ? 'Trạm sa bàn cốt lõi — không thể xóa'
                          : `Xóa ${location.name}`
                      }
                      onClick={() => onDelete(location)}
                      aria-label={`Xóa ${location.name}`}
                    >
                      <Trash2 size={14} />
                    </button>
                  </td>
                </tr>
              ))}
          </tbody>
        </table>
      </div>
    </section>
  );
}


function ProductsTable({
  products,
  loading,
  onAdd,
  onEdit,
  onDelete,
}) {
  return (
    <section className="panel management-panel">
      <div className="management-toolbar">
        <div className="management-toolbar-copy">
          <h2>Sản phẩm</h2>

          <span>
            {products.length} sản phẩm đã đăng ký
          </span>
        </div>


        <button
          className="primary-button management-add-button"
          type="button"
          onClick={onAdd}
        >
          <PackagePlus size={15} />
          <span>Thêm sản phẩm</span>
        </button>
      </div>


      <div className="management-table-wrapper">
        <table className="management-table">
          <thead>
            <tr>
              <th>Mã sản phẩm</th>
              <th>Tên sản phẩm</th>
              <th>Kệ mặc định</th>
              <th>Trạng thái</th>
              <th>Thao tác</th>
            </tr>
          </thead>


          <tbody>
            {loading && (
              <tr>
                <td colSpan="5">
                  Đang tải sản phẩm...
                </td>
              </tr>
            )}


            {!loading &&
              products.length === 0 && (
                <tr>
                  <td colSpan="5">
                    Chưa có sản phẩm.
                  </td>
                </tr>
              )}


            {!loading &&
              products.map((product) => (
                <tr key={product.id}>
                  <td>
                    <strong className="text-orange mono">
                      {product.product_code}
                    </strong>
                  </td>


                  <td>
                    <strong className="product-name">
                      {product.name}
                    </strong>
                  </td>


                  <td>
                    <span className="table-location">
                      <MapPin size={13} />

                      {product.default_rack_name ??
                        product.default_rack_code}
                    </span>
                  </td>


                  <td>
                    <span className="product-status">
                      <span
                        className={
                          product.status === 'AVAILABLE'
                            ? 'status-dot status-dot--green'
                            : 'status-dot'
                        }
                      />

                      {getProductStatusLabel(
                        product.status
                      )}
                    </span>
                  </td>


                  <td>
                    <button
                      className="secondary-button table-button"
                      type="button"
                      onClick={() => onEdit(product)}
                      aria-label={
                        `Chỉnh sửa ${product.name}`
                      }
                    >
                      <Pencil size={13} />
                      <span>Chỉnh sửa</span>
                    </button>
                    <button
                      className="icon-action"
                      type="button"
                      onClick={() => onDelete(product)}
                      aria-label={`Xóa ${product.name}`}
                    >
                      <Trash2 size={14} />
                    </button>
                  </td>
                </tr>
              ))}
          </tbody>
        </table>
      </div>
    </section>
  );
}


function PageTab({
  active,
  children,
  onClick,
}) {
  return (
    <button
      className={
        `page-tab ${
          active
            ? 'page-tab--active'
            : ''
        }`
      }
      type="button"
      role="tab"
      aria-selected={active}
      onClick={onClick}
    >
      {children}
    </button>
  );
}


function getLocationTypeLabel(type) {
  const labels = {
    HOME: 'Vị trí chờ robot',
    RACK: 'Kệ hàng',
    PICKUP: 'Điểm nhận hàng',
    DELIVERY: 'Điểm giao hàng',
    CHARGING: 'Trạm sạc',
  };

  return labels[type] ?? type;
}


function getProductStatusLabel(status) {
  const labels = {
    AVAILABLE: 'Có sẵn',
    UNAVAILABLE: 'Không khả dụng',
  };

  return labels[status] ?? status;
}


function formatCoordinate(value) {
  if (
    value === null ||
    value === undefined
  ) {
    return '—';
  }

  return Number(value).toFixed(1);
}


function formatYaw(value) {
  if (
    value === null ||
    value === undefined
  ) {
    return '—';
  }

  return `${Number(value).toFixed(2)} rad`;
}


function ProductForm({
  product,
  locations,
  onClose,
  onSaved,
}) {
  const racks = locations.filter(
    (location) =>
      location.location_type === 'RACK' &&
      location.is_active
  );
  const [form, setForm] = useState({
    product_code: product?.product_code ?? '',
    name: product?.name ?? '',
    image_path: product?.image_path ?? '',
    status: product?.status ?? 'AVAILABLE',
    default_rack_id: String(product?.default_rack_id ?? racks[0]?.id ?? ''),
  });
  const [saving, setSaving] = useState(false);
  const [error, setError] = useState(null);

  async function submit(event) {
    event.preventDefault();
    try {
      setSaving(true);
      setError(null);
      await onSaved({
        ...form,
        image_path: form.image_path || null,
        default_rack_id: Number(form.default_rack_id),
      });
    } catch (err) {
      setError(err.message);
    } finally {
      setSaving(false);
    }
  }

  return (
    <div className="modal-backdrop">
      <form className="create-task-modal" onSubmit={submit}>
        <div className="modal-header">
          <div><PackagePlus size={17} /><strong>{product ? 'Sửa sản phẩm' : 'Thêm sản phẩm'}</strong></div>
          <button type="button" onClick={onClose} aria-label="Đóng"><X size={17} /></button>
        </div>
        <div className="create-task-form">
          <label><span>Mã sản phẩm</span><input value={form.product_code} onChange={(e) => setForm({ ...form, product_code: e.target.value })} required /></label>
          <label><span>Tên sản phẩm</span><input value={form.name} onChange={(e) => setForm({ ...form, name: e.target.value })} required /></label>
          <label><span>Kệ mặc định</span><select value={form.default_rack_id} onChange={(e) => setForm({ ...form, default_rack_id: e.target.value })} required>{racks.map((rack) => <option key={rack.id} value={rack.id}>{rack.name} — {rack.code}</option>)}</select></label>
          <label><span>Trạng thái</span><select value={form.status} onChange={(e) => setForm({ ...form, status: e.target.value })}><option value="AVAILABLE">Có sẵn</option><option value="UNAVAILABLE">Không khả dụng</option></select></label>
          <label><span>Image path</span><input value={form.image_path} onChange={(e) => setForm({ ...form, image_path: e.target.value })} /></label>
          {error && <div className="create-task-note">{error}</div>}
        </div>
        <div className="modal-actions"><button className="secondary-button" type="button" onClick={onClose}>Hủy</button><button className="primary-button" type="submit" disabled={saving || !form.default_rack_id}>{saving ? 'Đang lưu...' : 'Lưu'}</button></div>
      </form>
    </div>
  );
}


function LocationForm({ location, onClose, onSaved }) {
  const [form, setForm] = useState({
    code: location?.code ?? '',
    name: location?.name ?? '',
    location_type: location?.location_type ?? 'RACK',
    x: location?.x ?? 0,
    y: location?.y ?? 0,
    yaw: location?.yaw ?? 0,
    is_active: location?.is_active ?? true,
  });
  const [saving, setSaving] = useState(false);
  const [error, setError] = useState(null);

  async function submit(event) {
    event.preventDefault();
    try {
      setSaving(true);
      setError(null);
      await onSaved({ ...form, x: Number(form.x), y: Number(form.y), yaw: Number(form.yaw) });
    } catch (err) {
      setError(err.message);
    } finally {
      setSaving(false);
    }
  }

  return (
    <div className="modal-backdrop">
      <form className="create-task-modal" onSubmit={submit}>
        <div className="modal-header">
          <div><MapPin size={17} /><strong>{location ? 'Sửa vị trí' : 'Thêm vị trí'}</strong></div>
          <button type="button" onClick={onClose} aria-label="Đóng"><X size={17} /></button>
        </div>
        <div className="create-task-form">
          <label><span>Mã vị trí</span><input value={form.code} onChange={(e) => setForm({ ...form, code: e.target.value })} required /></label>
          <label><span>Tên vị trí</span><input value={form.name} onChange={(e) => setForm({ ...form, name: e.target.value })} required /></label>
          <label><span>Loại</span><select value={form.location_type} onChange={(e) => setForm({ ...form, location_type: e.target.value })}><option value="RACK">Kệ hàng</option><option value="HOME">HOME</option><option value="PICKUP">Điểm nhận</option><option value="DELIVERY">Điểm giao</option><option value="CHARGING">Trạm sạc</option></select></label>
          <label><span>X</span><input type="number" step="0.1" value={form.x} onChange={(e) => setForm({ ...form, x: e.target.value })} required /></label>
          <label><span>Y</span><input type="number" step="0.1" value={form.y} onChange={(e) => setForm({ ...form, y: e.target.value })} required /></label>
          <label><span>Yaw</span><input type="number" step="0.01" value={form.yaw} onChange={(e) => setForm({ ...form, yaw: e.target.value })} required /></label>
          <label><span>Trạng thái</span><select value={String(form.is_active)} onChange={(e) => setForm({ ...form, is_active: e.target.value === 'true' })}><option value="true">Đang sử dụng</option><option value="false">Tạm ngưng</option></select></label>
          {error && <div className="create-task-note">{error}</div>}
        </div>
        <div className="modal-actions"><button className="secondary-button" type="button" onClick={onClose}>Hủy</button><button className="primary-button" type="submit" disabled={saving}>{saving ? 'Đang lưu...' : 'Lưu'}</button></div>
      </form>
    </div>
  );
}


function InventoryPanel({ inventory, loading, busyId, syncing, onAdjust, onSyncArena }) {
  const racks = inventory?.racks || [];
  return (
    <section className="panel" style={{ display: 'flex', flexDirection: 'column', gap: '1rem' }}>
      <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', flexWrap: 'wrap', gap: '0.75rem' }}>
        <div>
          <h2 style={{ margin: 0 }}>Tồn kho theo kệ hàng (Shelf Inventory)</h2>
          <p className="muted-label" style={{ margin: '0.25rem 0 0' }}>
            Tự động cộng +1 khi AMR-01 hoàn thành giao hàng hoặc điều chỉnh thủ công.
          </p>
        </div>
        <button
          className="secondary-button"
          type="button"
          disabled={syncing}
          onClick={onSyncArena}
        >
          <RefreshCw size={15} /> {syncing ? 'Đang đồng bộ...' : 'Đồng bộ 5 trạm kho thực tế'}
        </button>
      </div>

      {inventory && (
        <div style={{ display: 'grid', gridTemplateColumns: 'repeat(auto-fit, minmax(170px, 1fr))', gap: '0.75rem' }}>
          <div style={{ padding: '0.8rem 1rem', borderRadius: '10px', border: '1px solid #e2e8f0', background: '#f8fafc' }}>
            <div className="muted-label">Tổng hàng tồn</div>
            <strong style={{ fontSize: '1.4rem' }}>{inventory.total_stock} kiện</strong>
          </div>
          <div style={{ padding: '0.8rem 1rem', borderRadius: '10px', border: '1px solid #e2e8f0', background: '#f8fafc' }}>
            <div className="muted-label">Tổng sức chứa</div>
            <strong style={{ fontSize: '1.4rem' }}>{inventory.total_capacity} chỗ</strong>
          </div>
          <div style={{ padding: '0.8rem 1rem', borderRadius: '10px', border: '1px solid #e2e8f0', background: '#f8fafc' }}>
            <div className="muted-label">Tỷ lệ lấp đầy</div>
            <strong style={{ fontSize: '1.4rem' }}>{inventory.utilization_pct}%</strong>
          </div>
        </div>
      )}

      {loading && !inventory ? (
        <p className="muted-label">Đang tải dữ liệu tồn kho...</p>
      ) : racks.length === 0 ? (
        <p className="muted-label">Chưa có kệ hàng nào. Bấm "Đồng bộ 5 trạm kho thực tế" để khởi tạo DE_DO_1, DE_DO_2, DE_DO_3.</p>
      ) : (
        <div style={{ display: 'grid', gridTemplateColumns: 'repeat(auto-fit, minmax(260px, 1fr))', gap: '0.9rem' }}>
          {racks.map((rack) => {
            const pct = Math.min(100, rack.utilization_pct || 0);
            const busy = busyId === rack.id;
            return (
              <div
                key={rack.id}
                style={{
                  padding: '1rem',
                  borderRadius: '12px',
                  border: '1px solid #cbd5e1',
                  background: '#ffffff',
                  display: 'flex',
                  flexDirection: 'column',
                  gap: '0.6rem',
                }}
              >
                <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center' }}>
                  <strong>{rack.code}</strong>
                  {rack.mapped_class && (
                    <span style={{ fontSize: '0.75rem', fontWeight: 600, background: '#e0f2fe', color: '#0369a1', padding: '0.15rem 0.5rem', borderRadius: '999px' }}>
                      AI: {rack.mapped_class}
                    </span>
                  )}
                </div>
                <div style={{ fontSize: '0.9rem', color: '#334155' }}>{rack.name}</div>
                <div className="muted-label" style={{ fontSize: '0.8rem' }}>
                  Tọa độ: ({Number(rack.x).toFixed(2)} m, {Number(rack.y).toFixed(2)} m)
                </div>
                <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'baseline' }}>
                  <span style={{ fontSize: '1.25rem', fontWeight: 700 }}>
                    {rack.stock_qty} / {rack.capacity}
                  </span>
                  <span className="muted-label">{pct.toFixed(0)}%</span>
                </div>
                <div style={{ height: '8px', borderRadius: '999px', background: '#e2e8f0', overflow: 'hidden' }}>
                  <div
                    style={{
                      width: `${pct}%`,
                      height: '100%',
                      background: pct >= 90 ? '#ef4444' : pct >= 60 ? '#f59e0b' : '#10b981',
                      transition: 'width 0.25s ease',
                    }}
                  />
                </div>
                <div style={{ display: 'flex', gap: '0.5rem', marginTop: '0.25rem' }}>
                  <button
                    className="secondary-button"
                    type="button"
                    disabled={busy || rack.stock_qty <= 0}
                    onClick={() => onAdjust(rack.id, -1)}
                    style={{ flex: 1, justifyContent: 'center' }}
                  >
                    <Minus size={14} /> Xuất (-1)
                  </button>
                  <button
                    className="primary-button"
                    type="button"
                    disabled={busy}
                    onClick={() => onAdjust(rack.id, 1)}
                    style={{ flex: 1, justifyContent: 'center' }}
                  >
                    <Plus size={14} /> Nhập (+1)
                  </button>
                </div>
              </div>
            );
          })}
        </div>
      )}
    </section>
  );
}
