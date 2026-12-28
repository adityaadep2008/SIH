/**
 * ==============================================================================
 * AM-CORD AI | Scalable Industrial Warehouse Layout & Digital Twin Config
 * Large-scale distribution center (108m x 96m interior + 168m x 148m yard)
 * Preserves the core automation hall coordinate frame ([-22.5,22.5] x [-30,30])
 * so all existing ROS 2 tasks, paths, and AMR navigation remain 100% compatible.
 * ==============================================================================
 */
(function () {
  'use strict';

  const BUILDING = {
    width: 108,        // X: -54 to +54
    depth: 96,         // Z: -48 to +48
    wallHeight: 8.5,
    halfW: 54,
    halfD: 48
  };

  const YARD = {
    width: 172,        // X: -86 to +86
    depth: 152,        // Z: -60 to +92
    minX: -86,
    maxX: 86,
    minZ: -60,
    maxZ: 92,
    apronZStart: 48,
    apronZEnd: 66,
    roadZCenter: 73,
    roadWidth: 9.5,
    parkingZStart: 80.5,
    parkingZEnd: 90.5,
    entryGate: { x: -72, z: 73 },
    exitGate: { x: 72, z: 73 }
  };

  // All 10 required functional zones arranged for realistic material flow:
  // Inbound Receiving -> Storage -> Picking -> Sorting -> Packing -> Outbound Staging -> Loading Docks
  const ZONES = [
    {
      id: 'ZONE_INBOUND',
      code: 'Z1',
      name: 'INBOUND RECEIVING',
      role: 'Dock check-in, QC scanning & deconsolidation',
      x: 0, z: -40.5, w: 46, d: 12.5,
      darkColor: '#1a2639', lightColor: '#dbeafe',
      borderDark: '#38bdf8', borderLight: '#0284c7',
      capacity: '48% (Sim)', activeUnits: 2
    },
    {
      id: 'ZONE_BULK',
      code: 'Z2',
      name: 'BULK STORAGE',
      role: 'Wide-span heavy pallet & overflow reserve storage',
      x: 39.5, z: -18, w: 24, d: 44,
      darkColor: '#152236', lightColor: '#e2e8f0',
      borderDark: '#60a5fa', borderLight: '#2563eb',
      capacity: '74% (Sim)', activeUnits: 2
    },
    {
      id: 'ZONE_HDPALLET',
      code: 'Z3',
      name: 'HIGH-DENSITY STORAGE',
      role: 'Multi-level selective pallet racking (west wing)',
      x: -39.5, z: -2, w: 24, d: 72,
      darkColor: '#132135', lightColor: '#e0f2fe',
      borderDark: '#22d3ee', borderLight: '#0891b2',
      capacity: '81% (Sim)', activeUnits: 4
    },
    {
      id: 'ZONE_PICKING',
      code: 'Z4',
      name: 'ORDER PICKING',
      role: 'Goods-to-person AMR core hall & pick aisles',
      x: 0, z: 0, w: 45, d: 60,
      darkColor: '#0f1c2e', lightColor: '#eef2f6',
      borderDark: '#38bdf8', borderLight: '#0284c7',
      capacity: '68% (Sim)', activeUnits: 4
    },
    {
      id: 'ZONE_SORTING',
      code: 'Z5',
      name: 'SORTING & CONSOLIDATION',
      role: 'Automated conveyor sortation & order tote buffers',
      x: 39.5, z: 10.5, w: 24, d: 11,
      darkColor: '#1a2038', lightColor: '#ede9fe',
      borderDark: '#a78bfa', borderLight: '#7c3aed',
      capacity: '63% (Sim)', activeUnits: 2
    },
    {
      id: 'ZONE_PACKING',
      code: 'Z6',
      name: 'PACKING',
      role: 'Carton sealing, labeling & stretch-wrap stations',
      x: 39.5, z: 23.5, w: 24, d: 12,
      darkColor: '#132732', lightColor: '#dcfce7',
      borderDark: '#10b981', borderLight: '#059669',
      capacity: '59% (Sim)', activeUnits: 2
    },
    {
      id: 'ZONE_OUTBOUND',
      code: 'Z7',
      name: 'OUTBOUND STAGING',
      role: 'Pre-load marshaling lanes behind dock doors',
      x: 0, z: 37.8, w: 94, d: 10,
      darkColor: '#252116', lightColor: '#fef3c7',
      borderDark: '#f59e0b', borderLight: '#d97706',
      capacity: '54% (Sim)', activeUnits: 3
    },
    {
      id: 'ZONE_DOCKS',
      code: 'Z8',
      name: 'LOADING DOCKS',
      role: '8 industrial truck bays with levellers & seals',
      x: 0, z: 45.2, w: 96, d: 5.2,
      darkColor: '#2d2415', lightColor: '#fde68a',
      borderDark: '#f59e0b', borderLight: '#b45309',
      capacity: '4/8 Active (Sim)', activeUnits: 4
    },
    {
      id: 'ZONE_CHARGING',
      code: 'Z9',
      name: 'AMR CHARGING',
      role: 'Inductive fast-charging bays & battery health deck',
      x: 0, z: -29.0, w: 15, d: 5.0,
      darkColor: '#0f2d28', lightColor: '#d1fae5',
      borderDark: '#10b981', borderLight: '#059669',
      capacity: '4 Pads Ready', activeUnits: 0
    },
    {
      id: 'ZONE_YARD',
      code: 'Z10',
      name: 'EXTERNAL TRUCK YARD',
      role: 'Approach roads, gates, trailer waiting & maneuvering',
      x: 0, z: 70, w: 156, d: 42,
      darkColor: '#131922', lightColor: '#cbd5e1',
      borderDark: '#64748b', borderLight: '#475569',
      capacity: '6/10 Stalls (Sim)', activeUnits: 6
    }
  ];

  // 8 Loading Dock Bays aligned along North Dock Wall (Z = 47.6)
  const DOCKS = [
    { id: 'DOCK_01', name: 'Dock 01 (Inbound A)',  door: 'Door 01', x: -38.5, z: 45.2, type: 'INBOUND',    status: 'OCCUPIED',  truckId: 'TRK-01' },
    { id: 'DOCK_02', name: 'Dock 02 (Inbound B)',  door: 'Door 02', x: -27.5, z: 45.2, type: 'INBOUND',    status: 'OCCUPIED',  truckId: 'TRK-02' },
    { id: 'DOCK_03', name: 'Dock 03 (Cross-Dock)', door: 'Door 03', x: -16.5, z: 45.2, type: 'CROSS-DOCK', status: 'AVAILABLE', truckId: null },
    { id: 'DOCK_04', name: 'Dock 04 (Outbound A)', door: 'Door 04', x: -5.5,  z: 45.2, type: 'OUTBOUND',   status: 'OCCUPIED',  truckId: 'TRK-03' },
    { id: 'DOCK_05', name: 'Dock 05 (Outbound B)', door: 'Door 05', x: 5.5,   z: 45.2, type: 'OUTBOUND',   status: 'AVAILABLE', truckId: null },
    { id: 'DOCK_06', name: 'Dock 06 (Express)',    door: 'Door 06', x: 16.5,  z: 45.2, type: 'EXPRESS',    status: 'OCCUPIED',  truckId: 'TRK-04' },
    { id: 'DOCK_07', name: 'Dock 07 (Reefer)',     door: 'Door 07', x: 27.5,  z: 45.2, type: 'OUTBOUND',   status: 'AVAILABLE', truckId: null },
    { id: 'DOCK_08', name: 'Dock 08 (Bulk Out)',   door: 'Door 08', x: 38.5,  z: 45.2, type: 'OUTBOUND',   status: 'AVAILABLE', truckId: null }
  ];

  // Trucks: 4 docked (backed in: trailer rear faces dock/outbound staging, cab faces yard) + 2 circulating in yard
  const TRUCKS = [
    { id: 'TRK-01', dockId: 'DOCK_01', x: -38.5, z: 52.8, yaw: 0, status: 'UNLOADING', arrival: '08:18', shipmentId: 'SHP-5101', carrier: 'Apex Freight',    progress: 74, type: 'Inbound',    moving: false },
    { id: 'TRK-02', dockId: 'DOCK_02', x: -27.5, z: 52.8, yaw: 0, status: 'UNLOADING', arrival: '08:46', shipmentId: 'SHP-5104', carrier: 'Nordic Haul',     progress: 52, type: 'Inbound',    moving: false },
    { id: 'TRK-03', dockId: 'DOCK_04', x: -5.5,  z: 52.8, yaw: 0, status: 'LOADING',   arrival: '09:12', shipmentId: 'SHP-5112', carrier: 'MetroLogix',      progress: 63, type: 'Outbound',   moving: false },
    { id: 'TRK-04', dockId: 'DOCK_06', x: 16.5,  z: 52.8, yaw: 0, status: 'LOADING',   arrival: '09:44', shipmentId: 'SHP-5119', carrier: 'Vanguard Cargo',  progress: 38, type: 'Express',    moving: false },
    { id: 'TRK-05', dockId: 'YARD_W',  x: -44.0, z: 73.0, yaw: Math.PI / 2, status: 'APPROACHING', arrival: '10:22', shipmentId: 'SHP-5128', carrier: 'PrimeHaul', progress: 0, type: 'Cross-Dock', moving: true, routeMinX: -66, routeMaxX: 66, laneZ: 71.2, speed: 3.4, dir: 1 },
    { id: 'TRK-06', dockId: 'PARK_04', x: 24.0,  z: 85.0, yaw: 0, status: 'WAITING', arrival: '10:15', shipmentId: 'SHP-5130', carrier: 'Horizon Freight', progress: 0, type: 'Outbound', moving: false }
  ];

  // Wing High-Density & Bulk Racks (separate from core hall shelves so navigation stays intact)
  function buildWingRacks() {
    const racks = [];
    // West High-Density Pallet Racks (4 long back-to-back rows along Z with Z=0 cross-aisle)
    const westCols = [-48.2, -41.0, -33.8, -28.0];
    const westZSegs = [-28.5, -21.5, -14.5, -7.5, 7.5, 14.5, 21.5, 28.5];
    let wIdx = 1;
    westCols.forEach((x, colIdx) => {
      westZSegs.forEach((z, segIdx) => {
        const occ = 25 + (((colIdx * 23 + segIdx * 17 + 11) % 70));
        racks.push({
          id: `HD_W${colIdx + 1}_B${String(segIdx + 1).padStart(2, '0')}`,
          name: `HD Rack W${colIdx + 1}-${segIdx + 1}`,
          zone: 'WEST_HIGH_DENSITY',
          x, z,
          w: 2.1, d: 5.8, height: 6.4, levels: 4,
          orientation: 'NS',
          occupancyPct: occ,
          qty: Math.round(occ * 1.6),
          maxUnits: 160,
          lowStock: occ <= 30,
          skus: [`HD-${1000 + wIdx * 3}`, `HD-${2000 + wIdx * 5}`]
        });
        wIdx++;
      });
    });

    // East Bulk Wide-Span Racks (Z in [-34, -4])
    const eastCols = [31.5, 39.5, 47.5];
    const eastZSegs = [-30.0, -21.5, -13.0, -4.5];
    let eIdx = 1;
    eastCols.forEach((x, colIdx) => {
      eastZSegs.forEach((z, segIdx) => {
        const occ = 32 + (((colIdx * 19 + segIdx * 29 + 7) % 62));
        racks.push({
          id: `BULK_E${colIdx + 1}_B${String(segIdx + 1).padStart(2, '0')}`,
          name: `Bulk Rack E${colIdx + 1}-${segIdx + 1}`,
          zone: 'EAST_BULK_STORAGE',
          x, z,
          w: 2.8, d: 6.4, height: 6.0, levels: 3,
          orientation: 'NS',
          occupancyPct: occ,
          qty: Math.round(occ * 2.2),
          maxUnits: 220,
          lowStock: occ <= 30,
          skus: [`BK-${3100 + eIdx * 4}`, `BK-${4200 + eIdx * 6}`]
        });
        eIdx++;
      });
    });

    return racks;
  }

  // Forklifts operating STRICTLY inside wide dedicated forklift aisles (zero rack overlap)
  const FORKLIFTS = [
    { id: 'FLT-01', name: 'Forklift FLT-01', zone: 'WEST_HIGH_DENSITY', x: -44.6, z: -22, minZ: -31, maxZ: 31, axis: 'z', speed: 2.1, dir: 1, load: 'PAL-901' },
    { id: 'FLT-02', name: 'Forklift FLT-02', zone: 'WEST_HIGH_DENSITY', x: -37.4, z: 16,  minZ: -31, maxZ: 31, axis: 'z', speed: 1.8, dir: -1, load: 'PAL-914' },
    { id: 'FLT-03', name: 'Forklift FLT-03', zone: 'EAST_BULK_STORAGE', x: 35.5,  z: -16, minZ: -33, maxZ: -1, axis: 'z', speed: 1.9, dir: 1, load: 'PAL-922' },
    { id: 'FLT-04', name: 'Forklift FLT-04', zone: 'OUTBOUND_STAGING',  x: 4.0,   z: 37.5, minX: -40, maxX: 36, axis: 'x', speed: 2.0, dir: -1, load: 'PAL-940' }
  ];

  // Electric pallet trucks parked/staged in receiving, packing & dock areas
  const PALLET_TRUCKS = [
    { id: 'PT-01', x: -12, z: -38.0, yaw: 0, zone: 'INBOUND_RECEIVING' },
    { id: 'PT-02', x: 10,  z: -38.0, yaw: 0, zone: 'INBOUND_RECEIVING' },
    { id: 'PT-03', x: 34,  z: 27.5,  yaw: Math.PI / 2, zone: 'PACKING' },
    { id: 'PT-04', x: -20, z: 41.2,  yaw: 0, zone: 'OUTBOUND_STAGING' }
  ];

  // Human pickers across key operational zones
  const PICKERS = [
    { id: 'PK-01', name: 'Picker PK-01', zone: 'WEST_HIGH_DENSITY', x: -30.9, z: 12.0, activeTask: 'PICK-301', itemsPicked: 48, productivity: 44 },
    { id: 'PK-02', name: 'Picker PK-02', zone: 'WEST_HIGH_DENSITY', x: -30.9, z: -12.0, activeTask: 'PICK-305', itemsPicked: 39, productivity: 40 },
    { id: 'PK-03', name: 'Picker PK-03', zone: 'ORDER_PICKING',     x: -6.2,  z: 1.5,  activeTask: 'PICK-309', itemsPicked: 56, productivity: 49 },
    { id: 'PK-04', name: 'Picker PK-04', zone: 'ORDER_PICKING',     x: 6.2,   z: -4.5, activeTask: 'PICK-312', itemsPicked: 42, productivity: 41 },
    { id: 'PK-05', name: 'Picker PK-05', zone: 'SORTING',           x: 34.0,  z: 14.5, activeTask: 'SORT-204', itemsPicked: 74, productivity: 62 },
    { id: 'PK-06', name: 'Picker PK-06', zone: 'PACKING',           x: 36.5,  z: 24.5, activeTask: 'PACK-118', itemsPicked: 68, productivity: 55 },
    { id: 'PK-07', name: 'Picker PK-07', zone: 'INBOUND_RECEIVING', x: -4.0,  z: -39.5, activeTask: 'RECV-088', itemsPicked: 51, productivity: 46 },
    { id: 'PK-08', name: 'Picker PK-08', zone: 'OUTBOUND_STAGING',  x: -16.5, z: 36.0, activeTask: 'LOAD-042', itemsPicked: 60, productivity: 53 }
  ];

  window.WAREHOUSE_MASTERPLAN = {
    building: BUILDING,
    yard: YARD,
    zones: ZONES,
    docks: DOCKS,
    trucks: TRUCKS,
    wingRacks: buildWingRacks(),
    forklifts: FORKLIFTS,
    palletTrucks: PALLET_TRUCKS,
    pickers: PICKERS,
    parkingStalls: [-36, -24, -12, 0, 12, 24, 36].map((x, i) => ({
      id: `STALL_${String(i + 1).padStart(2, '0')}`,
      x, z: 85.0
    })),
    crossAisles: [-34, -18, 0, 18, 34]
  };
})();
