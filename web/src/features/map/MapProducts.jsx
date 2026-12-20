import { useEffect, useMemo, useState } from 'react';
import {
  MapPin,
  Minus,
  PackagePlus,
  Pencil,
  Plus,
  RefreshCw,
  RotateCcw,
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

const CARGO_CLASS_LABELS = {
  cylinder: 'Hình trụ · Điện tử',
  rectangular_box: 'Hộp chữ nhật · Cơ khí',
  triangular_prism: 'Lăng trụ · Dụng cụ',
};

// view="map": the warehouse map and its editor. view="catalog": rack stock, layout/locations, products.
export default function MapProducts({ view = 'map' }) {
  const [tab, setTab] = useState(view === 'map' ? 'map' : 'inventory');
  function changeTab(next) {
    if (window.dispatchEvent(new Event('planning:before-leave', { cancelable: true }))) setTab(next);
  }

  const [locations, setLocations] = useState([]);
  const [products, setProducts] = useState([]);
  const [inventory, setInventory] = useState(null);
  const [inventoryBusyId, setInventoryBusyId] = useState(null);
  const [resettingStock, setResettingStock] = useState(false);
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
        getLocations().then(setLocations).catch(() => {});
      } else if (
        message?.type === 'INVENTORY_UPDATED'
        || (message?.type === 'TASK_UPDATED' && message.data?.status === 'COMPLETED')
      ) {
        Promise.all([getInventory(), getLocations()])
          .then(([inv, locs]) => {
            setInventory(inv);
            setLocations(locs);
          })
          .catch(() => {});
      }
    });
  }, []);

  async function handleAdjustStock(rackId, delta) {
    try {
      setInventoryBusyId(rackId);
      const res = await adjustInventory(rackId, { delta });
      if (res?.inventory) setInventory(res.inventory);
      const updatedLocations = await getLocations().catch(() => null);
      if (updatedLocations) setLocations(updatedLocations);
    } catch (err) {
      setError(err.message);
    } finally {
      setInventoryBusyId(null);
    }
  }

  async function handleResetAllStock() {
    const racks = (inventory?.racks || []).filter((rack) => Number(rack.stock_qty || 0) > 0);
    if (racks.length === 0) return;
    if (!window.confirm('Đặt lại số lượng tồn kho trên tất cả các kệ về 0?')) return;
    try {
      setResettingStock(true);
      let latestInv = inventory;
      for (const rack of racks) {
        const res = await adjustInventory(rack.id, { stock_qty: 0 });
        if (res?.inventory) latestInv = res.inventory;
      }
      setInventory(latestInv);
      const updatedLocations = await getLocations().catch(() => null);
      if (updatedLocations) setLocations(updatedLocations);
      setError(null);
    } catch (err) {
      setError(err.message);
    } finally {
      setResettingStock(false);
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
          description="Bản đồ SLAM trực tiếp với bố cục lối đi, vị trí các kệ hàng và trạng thái đội robot theo thời gian thực."
        />
      ) : (
        <>
          <PageHeader
            title="Hàng hóa & vị trí kệ"
            description="Quản lý tồn kho từng kệ, bố cục vị trí kệ hàng và danh mục sản phẩm lưu kho."
          />
          <div className="page-tabs" role="tablist" aria-label="Hàng hóa và vị trí kệ">
            <PageTab active={tab === 'inventory'} onClick={() => changeTab('inventory')}>
              Tồn kho kệ{inventory ? ` (${inventory.total_stock}/${inventory.total_capacity})` : ''}
            </PageTab>
            <PageTab active={tab === 'locations'} onClick={() => changeTab('locations')}>
              Vị trí & bố trí kệ ({locations.length})
            </PageTab>
            <PageTab active={tab === 'products'} onClick={() => changeTab('products')}>
              Danh mục sản phẩm ({products.length})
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
          <LocationsSection
            locations={locations}
            inventory={inventory}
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
            resetting={resettingStock}
            syncing={syncingArena}
            onAdjust={handleAdjustStock}
            onResetAll={handleResetAllStock}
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


function WarehouseRackLayout({ locations, stockByCode, selectedId, onSelect, onEdit }) {
  const layout = useMemo(() => {
    const valid = (locations || []).filter(
      (loc) => Number.isFinite(Number(loc.x)) && Number.isFinite(Number(loc.y))
    );
    if (valid.length === 0) return null;

    const xs = valid.map((l) => Number(l.x));
    const ys = valid.map((l) => Number(l.y));
    const minX = Math.min(...xs);
    const maxX = Math.max(...xs);
    const minY = Math.min(...ys);
    const maxY = Math.max(...ys);
    const spanX = Math.max(0.6, maxX - minX);
    const spanY = Math.max(0.6, maxY - minY);
    const padX = Math.max(0.28, spanX * 0.2);
    const padY = Math.max(0.28, spanY * 0.24);
    const x0 = minX - padX;
    const x1 = maxX + padX;
    const y0 = minY - padY;
    const y1 = maxY + padY;

    const W = 640;
    const H = 290;
    const innerL = 56;
    const innerR = 56;
    const innerT = 34;
    const innerB = 34;
    const project = (x, y) => ({
      sx: innerL + ((Number(x) - x0) / (x1 - x0)) * (W - innerL - innerR),
      sy: innerT + (1 - (Number(y) - y0) / (y1 - y0)) * (H - innerT - innerB),
    });

    const byCode = Object.fromEntries(valid.map((loc) => [loc.code, { ...loc, ...project(loc.x, loc.y) }]));
    const aislePairs = [
      ['HOME', 'PICKUP'],
      ['PICKUP', 'DE_DO_1'],
      ['PICKUP', 'DE_DO_2'],
      ['PICKUP', 'DE_DO_3'],
    ].filter(([a, b]) => byCode[a] && byCode[b]);

    return { W, H, nodes: valid.map((loc) => ({ ...loc, ...project(loc.x, loc.y) })), byCode, aislePairs };
  }, [locations]);

  if (!layout) return null;

  const selected = layout.nodes.find((n) => n.id === selectedId) || null;

  return (
    <section className="panel" style={{ display: 'flex', flexDirection: 'column', gap: '0.75rem' }}>
      <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', flexWrap: 'wrap', gap: '0.5rem' }}>
        <div>
          <h2 style={{ margin: 0 }}>Sơ đồ bố trí kệ & lối đi kho</h2>
          <p className="muted-label" style={{ margin: '0.2rem 0 0' }}>
            Bấm vào từng kệ hoặc trạm để xem chi tiết hoặc chỉnh sửa tọa độ.
          </p>
        </div>
        <div style={{ display: 'flex', gap: '0.75rem', fontSize: '0.78rem', color: '#475569', flexWrap: 'wrap' }}>
          <span style={{ display: 'inline-flex', alignItems: 'center', gap: 5 }}>
            <span style={{ width: 9, height: 9, borderRadius: 99, background: '#16a34a' }} /> HOME
          </span>
          <span style={{ display: 'inline-flex', alignItems: 'center', gap: 5 }}>
            <span style={{ width: 9, height: 9, borderRadius: 99, background: '#2563eb' }} /> Điểm nhận hàng
          </span>
          <span style={{ display: 'inline-flex', alignItems: 'center', gap: 5 }}>
            <span style={{ width: 9, height: 9, borderRadius: 99, background: '#ea580c' }} /> Kệ hàng (RACK)
          </span>
        </div>
      </div>

      <div style={{ width: '100%', overflowX: 'auto' }}>
        <svg
          viewBox={`0 0 ${layout.W} ${layout.H}`}
          role="img"
          aria-label="Sơ đồ bố trí các kệ hàng và lối đi trong kho"
          style={{
            width: '100%',
            maxHeight: 300,
            background: '#0f172a',
            borderRadius: 12,
            border: '1px solid #1e293b',
            display: 'block',
          }}
        >
          <defs>
            <pattern id="rack-grid" width="24" height="24" patternUnits="userSpaceOnUse">
              <path d="M 24 0 L 0 0 0 24" fill="none" stroke="#1e293b" strokeWidth="0.7" />
            </pattern>
          </defs>
          <rect width={layout.W} height={layout.H} fill="url(#rack-grid)" />

          {/* Connecting main aisles */}
          {layout.aislePairs.map(([a, b]) => (
            <line
              key={`${a}-${b}`}
              x1={layout.byCode[a].sx}
              y1={layout.byCode[a].sy}
              x2={layout.byCode[b].sx}
              y2={layout.byCode[b].sy}
              stroke="#334155"
              strokeWidth="4"
              strokeDasharray="6 5"
              strokeLinecap="round"
            />
          ))}

          {/* Station & Rack nodes */}
          {layout.nodes.map((node) => {
            const isRack = node.location_type === 'RACK';
            const isSelected = node.id === selectedId;
            const accent = node.location_type === 'HOME'
              ? '#22c55e'
              : (node.location_type === 'PICKUP' ? '#3b82f6' : '#f97316');
            const stock = stockByCode[node.code];
            const cardW = isRack ? 128 : 114;
            const cardH = isRack ? 46 : 40;
            const yawRad = Number(node.yaw) || 0;
            const arrowLen = 11;

            return (
              <g
                key={node.id}
                transform={`translate(${node.sx}, ${node.sy})`}
                style={{ cursor: 'pointer' }}
                onClick={() => onSelect(node.id)}
              >
                <rect
                  x={-cardW / 2}
                  y={-cardH / 2}
                  width={cardW}
                  height={cardH}
                  rx="7"
                  fill={isSelected ? '#1e293b' : '#0b1220'}
                  stroke={isSelected ? '#ffffff' : accent}
                  strokeWidth={isSelected ? 2 : 1.3}
                />
                {/* Role indicator + heading vector */}
                <circle cx={-cardW / 2 + 12} cy={-cardH / 2 + 13} r="4" fill={accent} />
                <line
                  x1={-cardW / 2 + 12}
                  y1={-cardH / 2 + 13}
                  x2={-cardW / 2 + 12 + Math.cos(yawRad) * arrowLen}
                  y2={-cardH / 2 + 13 - Math.sin(yawRad) * arrowLen}
                  stroke={accent}
                  strokeWidth="1.5"
                  strokeLinecap="round"
                />

                <text
                  x={-cardW / 2 + 24}
                  y={-cardH / 2 + 16}
                  fill="#f8fafc"
                  fontSize="10.5"
                  fontWeight="700"
                  fontFamily="JetBrains Mono, monospace"
                >
                  {node.code}
                </text>

                {isRack && stock && (
                  <>
                    <rect
                      x={cardW / 2 - 42}
                      y={-cardH / 2 + 6}
                      width="36"
                      height="14"
                      rx="4"
                      fill={stock.stock_qty > 0 ? '#7c2d12' : '#1e293b'}
                      stroke={stock.stock_qty > 0 ? '#fb923c' : '#475569'}
                      strokeWidth="0.8"
                    />
                    <text
                      x={cardW / 2 - 24}
                      y={-cardH / 2 + 16}
                      textAnchor="middle"
                      fill={stock.stock_qty > 0 ? '#fed7aa' : '#cbd5e1'}
                      fontSize="8.5"
                      fontWeight="700"
                      fontFamily="JetBrains Mono, monospace"
                    >
                      {stock.stock_qty}/{stock.capacity}
                    </text>
                  </>
                )}

                <text
                  x={-cardW / 2 + 10}
                  y={-cardH / 2 + 31}
                  fill="#94a3b8"
                  fontSize="8.5"
                  fontFamily="JetBrains Mono, monospace"
                >
                  ({formatCoordinate(node.x)}, {formatCoordinate(node.y)} m)
                </text>

                {isRack && (
                  <text
                    x={-cardW / 2 + 10}
                    y={-cardH / 2 + 41}
                    fill="#cbd5e1"
                    fontSize="7.6"
                    fontFamily="Inter, Arial, sans-serif"
                  >
                    {CARGO_CLASS_LABELS[stock?.mapped_class] || getLocationTypeLabel(node.location_type)}
                  </text>
                )}
              </g>
            );
          })}
        </svg>
      </div>

      {selected && (
        <div
          style={{
            display: 'flex',
            justifyContent: 'space-between',
            alignItems: 'center',
            flexWrap: 'wrap',
            gap: '0.6rem',
            padding: '0.65rem 0.9rem',
            borderRadius: 10,
            background: '#f8fafc',
            border: '1px solid #e2e8f0',
          }}
        >
          <div style={{ fontSize: '0.88rem' }}>
            <strong className="mono text-orange">{selected.code}</strong>
            {' — '}
            <strong>{selected.name}</strong>
            <span className="muted-label" style={{ marginLeft: 8 }}>
              X: {formatCoordinate(selected.x)} m · Y: {formatCoordinate(selected.y)} m · Yaw: {formatYaw(selected.yaw)}
            </span>
          </div>
          <button
            type="button"
            className="secondary-button"
            onClick={() => onEdit(selected)}
          >
            <Pencil size={13} /> Chỉnh sửa vị trí
          </button>
        </div>
      )}
    </section>
  );
}


function LocationsSection({
  locations,
  inventory,
  loading,
  onAdd,
  onEdit,
  onDelete,
}) {
  const [selectedId, setSelectedId] = useState(null);

  const stockByCode = useMemo(() => {
    const map = {};
    for (const rack of inventory?.racks || []) {
      map[rack.code] = rack;
    }
    return map;
  }, [inventory]);

  return (
    <div style={{ display: 'flex', flexDirection: 'column', gap: '1rem' }}>
      {!loading && locations.length > 0 && (
        <WarehouseRackLayout
          locations={locations}
          stockByCode={stockByCode}
          selectedId={selectedId}
          onSelect={setSelectedId}
          onEdit={onEdit}
        />
      )}

      <section className="panel management-panel">
        <div className="management-toolbar">
          <div className="management-toolbar-copy">
            <h2>Danh sách vị trí & kệ hàng</h2>

            <span>
              {locations.length} vị trí đang cấu hình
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
                <th>Mã vị trí</th>
                <th>Tên & phân loại</th>
                <th>Tọa độ (X, Y)</th>
                <th>Hướng (Yaw)</th>
                <th>Tồn kho</th>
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


              {!loading && locations.length === 0 && (
                <tr>
                  <td colSpan="7">
                    Chưa có vị trí nào được cấu hình.
                  </td>
                </tr>
              )}


              {!loading && locations.map((location) => {
                const rackInfo = stockByCode[location.code];
                const isSelected = location.id === selectedId;
                return (
                  <tr
                    key={location.id}
                    onClick={() => setSelectedId(location.id)}
                    style={isSelected ? { background: '#fff7ed' } : undefined}
                  >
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
                        {getLocationTypeLabel(location.location_type)}
                        {rackInfo?.mapped_class ? ` · ${CARGO_CLASS_LABELS[rackInfo.mapped_class] || rackInfo.mapped_class}` : ''}
                      </small>
                    </td>


                    <td className="mono">
                      ({formatCoordinate(location.x)}, {formatCoordinate(location.y)}) m
                    </td>


                    <td className="mono">
                      {formatYaw(location.yaw)}
                    </td>


                    <td className="mono">
                      {location.location_type === 'RACK'
                        ? `${rackInfo?.stock_qty ?? location.stock_qty ?? 0} / ${rackInfo?.capacity ?? location.capacity ?? 10}`
                        : '—'}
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


                    <td onClick={(e) => e.stopPropagation()}>
                      <button
                        className="icon-action"
                        type="button"
                        onClick={() => onEdit(location)}
                        aria-label={`Chỉnh sửa ${location.name}`}
                      >
                        <Pencil size={14} />
                      </button>
                      <button
                        className="icon-action"
                        type="button"
                        disabled={CORE_ARENA_CODES.has(location.code)}
                        title={
                          CORE_ARENA_CODES.has(location.code)
                            ? 'Vị trí cốt lõi của kho — không thể xóa'
                            : `Xóa ${location.name}`
                        }
                        onClick={() => onDelete(location)}
                        aria-label={`Xóa ${location.name}`}
                      >
                        <Trash2 size={14} />
                      </button>
                    </td>
                  </tr>
                );
              })}
            </tbody>
          </table>
        </div>
      </section>
    </div>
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
          <h2>Danh mục sản phẩm</h2>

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
              <th>Kệ lưu trữ mặc định</th>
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


            {!loading && products.length === 0 && (
              <tr>
                <td colSpan="5">
                  Chưa có sản phẩm.
                </td>
              </tr>
            )}


            {!loading && products.map((product) => (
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

                    {getProductStatusLabel(product.status)}
                  </span>
                </td>


                <td>
                  <button
                    className="secondary-button table-button"
                    type="button"
                    onClick={() => onEdit(product)}
                    aria-label={`Chỉnh sửa ${product.name}`}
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
    RACK: 'Kệ lưu trữ hàng',
    PICKUP: 'Trạm nhận hàng (Center)',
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
  if (value === null || value === undefined || Number.isNaN(Number(value))) {
    return '—';
  }

  return Number(value).toFixed(2);
}


function formatYaw(value) {
  if (value === null || value === undefined || Number.isNaN(Number(value))) {
    return '—';
  }

  const rad = Number(value);
  const deg = Math.round((rad * 180) / Math.PI);
  return `${deg}° (${rad.toFixed(2)} rad)`;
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
          <label><span>Kệ lưu trữ mặc định</span><select value={form.default_rack_id} onChange={(e) => setForm({ ...form, default_rack_id: e.target.value })} required>{racks.map((rack) => <option key={rack.id} value={rack.id}>{rack.name} — {rack.code}</option>)}</select></label>
          <label><span>Trạng thái</span><select value={form.status} onChange={(e) => setForm({ ...form, status: e.target.value })}><option value="AVAILABLE">Có sẵn</option><option value="UNAVAILABLE">Không khả dụng</option></select></label>
          <label><span>Đường dẫn ảnh (tùy chọn)</span><input value={form.image_path} onChange={(e) => setForm({ ...form, image_path: e.target.value })} /></label>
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
          <div><MapPin size={17} /><strong>{location ? 'Chỉnh sửa vị trí / kệ' : 'Thêm vị trí mới'}</strong></div>
          <button type="button" onClick={onClose} aria-label="Đóng"><X size={17} /></button>
        </div>
        <div className="create-task-form">
          <label><span>Mã vị trí</span><input value={form.code} onChange={(e) => setForm({ ...form, code: e.target.value })} required /></label>
          <label><span>Tên vị trí</span><input value={form.name} onChange={(e) => setForm({ ...form, name: e.target.value })} required /></label>
          <label><span>Loại</span><select value={form.location_type} onChange={(e) => setForm({ ...form, location_type: e.target.value })}><option value="RACK">Kệ lưu trữ hàng</option><option value="HOME">Vị trí chờ (HOME)</option><option value="PICKUP">Điểm nhận hàng</option><option value="DELIVERY">Điểm giao hàng</option><option value="CHARGING">Trạm sạc</option></select></label>
          <label><span>Tọa độ X (m)</span><input type="number" step="0.01" value={form.x} onChange={(e) => setForm({ ...form, x: e.target.value })} required /></label>
          <label><span>Tọa độ Y (m)</span><input type="number" step="0.01" value={form.y} onChange={(e) => setForm({ ...form, y: e.target.value })} required /></label>
          <label><span>Góc hướng Yaw (rad)</span><input type="number" step="0.01" value={form.yaw} onChange={(e) => setForm({ ...form, yaw: e.target.value })} required /></label>
          <label><span>Trạng thái</span><select value={String(form.is_active)} onChange={(e) => setForm({ ...form, is_active: e.target.value === 'true' })}><option value="true">Đang sử dụng</option><option value="false">Tạm ngưng</option></select></label>
          {error && <div className="create-task-note">{error}</div>}
        </div>
        <div className="modal-actions"><button className="secondary-button" type="button" onClick={onClose}>Hủy</button><button className="primary-button" type="submit" disabled={saving}>{saving ? 'Đang lưu...' : 'Lưu'}</button></div>
      </form>
    </div>
  );
}


function InventoryPanel({
  inventory,
  loading,
  busyId,
  resetting,
  syncing,
  onAdjust,
  onResetAll,
  onSyncArena,
}) {
  const racks = inventory?.racks || [];
  const totalStock = Number(inventory?.total_stock ?? 0);

  return (
    <section className="panel" style={{ display: 'flex', flexDirection: 'column', gap: '1rem' }}>
      <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', flexWrap: 'wrap', gap: '0.75rem' }}>
        <div>
          <h2 style={{ margin: 0 }}>Tồn kho theo kệ hàng</h2>
          <p className="muted-label" style={{ margin: '0.25rem 0 0' }}>
            Tự động cập nhật khi robot hoàn thành nhập kệ hoặc lấy hàng, hoặc điều chỉnh thủ công trực tiếp.
          </p>
        </div>
        <div style={{ display: 'flex', gap: '0.5rem', flexWrap: 'wrap' }}>
          <button
            className="secondary-button"
            type="button"
            disabled={resetting || totalStock === 0}
            onClick={onResetAll}
          >
            <RotateCcw size={14} /> {resetting ? 'Đang đặt lại…' : 'Đặt lại tồn kho về 0'}
          </button>
          {racks.length === 0 && (
            <button
              className="primary-button"
              type="button"
              disabled={syncing}
              onClick={onSyncArena}
            >
              <RefreshCw size={15} /> {syncing ? 'Đang khởi tạo…' : 'Khởi tạo kệ mặc định'}
            </button>
          )}
        </div>
      </div>

      {inventory && (
        <div style={{ display: 'grid', gridTemplateColumns: 'repeat(auto-fit, minmax(160px, 1fr))', gap: '0.75rem' }}>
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
          <div style={{ padding: '0.8rem 1rem', borderRadius: '10px', border: '1px solid #e2e8f0', background: '#f8fafc' }}>
            <div className="muted-label">Kệ đang hoạt động</div>
            <strong style={{ fontSize: '1.4rem' }}>{racks.length} kệ</strong>
          </div>
        </div>
      )}

      {loading && !inventory ? (
        <p className="muted-label">Đang tải dữ liệu tồn kho...</p>
      ) : racks.length === 0 ? (
        <p className="muted-label">Chưa có kệ hàng nào được cấu hình.</p>
      ) : (
        <div style={{ display: 'grid', gridTemplateColumns: 'repeat(auto-fit, minmax(260px, 1fr))', gap: '0.9rem' }}>
          {racks.map((rack) => {
            const pct = Math.min(100, rack.utilization_pct || 0);
            const busy = busyId === rack.id;
            const cargoLabel = rack.mapped_class
              ? (CARGO_CLASS_LABELS[rack.mapped_class] || rack.mapped_class)
              : null;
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
                <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', gap: 6 }}>
                  <strong className="mono">{rack.code}</strong>
                  {cargoLabel && (
                    <span style={{ fontSize: '0.75rem', fontWeight: 600, background: '#fff7ed', color: '#c2410c', border: '1px solid #fed7aa', padding: '0.15rem 0.55rem', borderRadius: '999px' }}>
                      {cargoLabel}
                    </span>
                  )}
                </div>
                <div style={{ fontSize: '0.92rem', color: '#1e293b', fontWeight: 500 }}>{rack.name}</div>
                <div className="muted-label mono" style={{ fontSize: '0.78rem' }}>
                  Vị trí: ({formatCoordinate(rack.x)}, {formatCoordinate(rack.y)} m) · {formatYaw(rack.yaw)}
                </div>
                <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'baseline' }}>
                  <span style={{ fontSize: '1.3rem', fontWeight: 700 }}>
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
