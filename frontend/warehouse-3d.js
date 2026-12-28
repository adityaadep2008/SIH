/**
 * ==============================================================================
 * AM-CORD AI | Large-Scale Industrial 3D Warehouse Digital Twin (Babylon.js)
 * Features:
 *   - 108m x 96m Distribution Center + 172m x 152m External Truck Yard
 *   - All 10 Functional Operational Zones (Inbound -> Storage -> Picking ->
 *     Sorting -> Packing -> Outbound Staging -> Loading Docks -> Charging -> Yard)
 *   - Preserves Core Automation Hall ([-22.5, 22.5] x [-30, 30]) for ROS 2 AMRs
 *   - Mesh Instancing (createInstance) for high-FPS racks, pallets & infrastructure
 *   - Detailed Semi-Trucks, Counterbalance Forklifts, Pallet Trucks, Pickers, AMRs
 *   - Independent visualization layers: Grid, Trails, Thoughts, Traffic,
 *     Pick Density, Congestion, Inventory Density
 *   - Dynamic Light / Dark Mode synchronization (zero scene rebuild)
 *   - Single Babylon render loop (no competing requestAnimationFrame loop)
 * ==============================================================================
 */
(function () {
  'use strict';

  const THEME_PALETTES = {
    dark: {
      clear: [0.027, 0.043, 0.071, 1],
      hemiIntensity: 0.72,
      hemiGround: [0.06, 0.09, 0.14],
      sunIntensity: 1.05,
      fillIntensity: 0.42,
      siteGround: '#0a121b',
      grass: '#102119',
      asphalt: '#141a22',
      apron: '#1a2330',
      floor: '#0d1624',
      coreFloor: '#101d2f',
      wall: '#182638',
      wallTrim: '#263a54',
      rackUpright: '#26446b',
      rackBeam: '#d97706',
      rackShelf: '#334863',
      palletWood: '#7a5934',
      cartonA: '#8b6d4b',
      cartonB: '#4b6584',
      cartonC: '#5d7a64',
      dockPlate: '#334155',
      dockSeal: '#1e293b',
      chargingPad: '#0f3d33',
      obstacle: '#6b222c',
      aisleLine: '#38bdf8',
      yardLine: '#eab308',
      grid: '#1d3047',
      gridAlpha: 0.55,
      conveyor: '#253244',
      labelBg: 'rgba(9,16,28,0.88)',
      labelText: '#e6edf6'
    },
    light: {
      clear: [0.52, 0.62, 0.74, 1],
      hemiIntensity: 0.72,
      hemiGround: [0.48, 0.56, 0.65],
      sunIntensity: 0.82,
      fillIntensity: 0.35,
      siteGround: '#7d91a3',
      grass: '#5f8f72',
      asphalt: '#3b4958',
      apron: '#7b8a99',
      floor: '#9fb1c4',
      coreFloor: '#b3c2d1',
      wall: '#aebdca',
      wallTrim: '#788899',
      rackUpright: '#1d4ed8',
      rackBeam: '#ea580c',
      rackShelf: '#526275',
      palletWood: '#a67f52',
      cartonA: '#b8966e',
      cartonB: '#5c7c9e',
      cartonC: '#5e876a',
      dockPlate: '#475569',
      dockSeal: '#334155',
      chargingPad: '#10b981',
      obstacle: '#dc2626',
      aisleLine: '#0284c7',
      yardLine: '#facc15',
      grid: '#64748b',
      gridAlpha: 0.42,
      conveyor: '#526275',
      labelBg: 'rgba(243,241,236,0.92)',
      labelText: '#1e293b'
    }
  };

  const Warehouse3D = {
    engine: null,
    scene: null,
    camera: null,
    canvas: null,
    container: null,
    initialized: false,

    hemiLight: null,
    sunLight: null,
    fillLight: null,
    shadowGenerator: null,

    materials: {},
    zoneMaterials: new Map(),
    zoneBorders: new Map(),
    dynamicLabels: [],
    gridMesh: null,
    aisleLines: [],

    robotMeshes: new Map(),
    robotLabels: new Map(),
    robotTrails: new Map(),
    trafficMarkers: new Map(),
    rackNodes: new Map(),
    rackBoxMaterials: new Map(),
    truckMeshes: new Map(),
    forkliftMeshes: new Map(),
    pickerMeshes: new Map(),
    orderMeshes: new Map(),
    dockMeshes: new Map(),
    zoneMeshes: new Map(),
    pickDensityMarkers: [],
    congestionMarkers: [],
    entityIndex: new Map(),

    selectedMesh: null,
    highlightLayer: null,
    gizmoManager: null,

    measurement: {
      active: false,
      firstPoint: null,
      secondPoint: null,
      line: null,
      label: null
    },

    warehouse: { width: 108, depth: 96, wallHeight: 8.5 },

    gridVisible: true,
    trafficVisible: false,
    pickDensityVisible: false,
    congestionVisible: false,
    inventoryDensityVisible: false,
    editMode: false,
    pathKeys: new Map(),
    lastLayerUpdate: 0,
    currentTheme: 'dark',
    infoPanel: null,
    _lastFrameTime: 0,
    _stateTimer: null,

    /* =====================================================
       INIT
       ===================================================== */
    init(containerId) {
      if (this.initialized) return;

      this.container = document.getElementById(containerId || 'babylonWarehouse3D');
      if (!this.container) {
        console.warn('[Warehouse3D] Container not found.');
        return;
      }

      this.currentTheme = window.ThemeManager?.getTheme?.() ||
        document.documentElement.getAttribute('data-theme') || 'dark';

      const mp = window.WAREHOUSE_MASTERPLAN;
      if (mp?.building) {
        this.warehouse.width = mp.building.width;
        this.warehouse.depth = mp.building.depth;
        this.warehouse.wallHeight = mp.building.wallHeight;
      }

      this.createCanvas();

      this.engine = new BABYLON.Engine(this.canvas, true, {
        preserveDrawingBuffer: true,
        stencil: true,
        antialias: true
      });

      this.scene = new BABYLON.Scene(this.engine);
      this.createCamera();
      this.createLights();
      this.createMaterials();
      this.createTools();

      this.buildSiteAndYard();
      this.buildWarehouseShell();
      this.buildFunctionalZones();
      this.buildCoreAutomationHall();
      this.buildWingRacksInstanced();
      this.buildSortingAndPacking();
      this.buildInboundReceiving();
      this.buildLoadingDocks();
      this.buildChargingDeck();
      this.buildAisleMarkings();
      this.createGrid();
      this.createOrientation();
      this.syncDigitalTwinEntities();
      this.buildForkliftsAndPalletTrucks();
      this.buildChristmasExterior();
      this.buildFallingSnow();

      this.applyTheme(this.currentTheme);
      this.setupPointerEvents();

      this.initialized = true;
      this._lastFrameTime = performance.now();

      this.engine.runRenderLoop(() => {
        if (!this.scene) return;
        const now = performance.now();
        const dt = Math.min(0.08, Math.max(0.001, (now - this._lastFrameTime) / 1000));
        this._lastFrameTime = now;

        this.updateRobotMeshes();
        this.updateAnimatedEquipment(dt);
        this.updateChristmasAnimations(dt);
        this.scene.render();
      });

      this._onResize = () => this.resize();
      window.addEventListener('resize', this._onResize);

      this.startStateWatcher();
      console.log('[Warehouse3D] Large-scale industrial digital twin initialized.');
    },

    mount(containerOrId) {
      const target = typeof containerOrId === 'string'
        ? document.getElementById(containerOrId)
        : containerOrId;
      if (!target || !this.canvas) return false;
      if (this.canvas.parentElement && this.canvas.parentElement !== target) {
        this.canvas.parentElement.removeChild(this.canvas);
      }
      if (this.infoPanel?.parentElement && this.infoPanel.parentElement !== target) {
        this.infoPanel.parentElement.removeChild(this.infoPanel);
      }
      this.container = target;
      target.appendChild(this.canvas);
      if (this.infoPanel) target.appendChild(this.infoPanel);
      this.resize();
      return true;
    },

    createCanvas() {
      this.canvas = document.createElement('canvas');
      this.canvas.id = 'babylonWarehouseCanvas';
      this.canvas.style.width = '100%';
      this.canvas.style.height = '100%';
      this.canvas.style.display = 'block';
      this.container.appendChild(this.canvas);
    },

    /* =====================================================
       CAMERA (High-angle isometric default framing full site)
       ===================================================== */
    createCamera() {
      this.camera = new BABYLON.ArcRotateCamera(
        'warehouseCamera',
        -Math.PI / 2.65,
        Math.PI / 3.1,
        142,
        new BABYLON.Vector3(0, 0, 12),
        this.scene
      );
      this.camera.attachControl(this.canvas, true);
      this.camera.lowerRadiusLimit = 18;
      this.camera.upperRadiusLimit = 260;
      this.camera.lowerBetaLimit = 0.08;
      this.camera.upperBetaLimit = Math.PI / 2.04;
      this.camera.wheelDeltaPercentage = 0.015;
      this.camera.panningSensibility = 45;
      this.camera.minZ = 0.5;
      this.camera.maxZ = 800;
    },

    resetCamera() {
      if (!this.camera) return;
      this.camera.alpha = -Math.PI / 2.65;
      this.camera.beta = Math.PI / 3.1;
      this.camera.radius = 142;
      this.camera.target = new BABYLON.Vector3(0, 0, 12);
    },

    setCameraView(view) {
      if (!this.camera) return;
      const views = {
        perspective: { alpha: -Math.PI / 2.65, beta: Math.PI / 3.1, radius: 142, target: [0, 0, 12] },
        top:         { alpha: -Math.PI / 2,    beta: 0.08,          radius: 175, target: [0, 0, 12] },
        front:       { alpha: -Math.PI / 2,    beta: Math.PI / 2.5, radius: 98,  target: [0, 2, 54] },
        side:        { alpha: 0,               beta: Math.PI / 2.5, radius: 120, target: [0, 2, 8] }
      };
      const v = views[view] || views.perspective;
      this.camera.alpha = v.alpha;
      this.camera.beta = v.beta;
      this.camera.radius = v.radius;
      this.camera.target = new BABYLON.Vector3(v.target[0], v.target[1], v.target[2]);
    },

    /* =====================================================
       LIGHTING
       ===================================================== */
    createLights() {
      this.hemiLight = new BABYLON.HemisphericLight('hemi', new BABYLON.Vector3(0, 1, 0), this.scene);
      this.sunLight = new BABYLON.DirectionalLight('sun', new BABYLON.Vector3(-0.45, -1, -0.35), this.scene);
      this.sunLight.position = new BABYLON.Vector3(55, 95, 45);
      this.fillLight = new BABYLON.DirectionalLight('fill', new BABYLON.Vector3(0.5, -0.6, 0.4), this.scene);
      this.fillLight.position = new BABYLON.Vector3(-60, 50, -40);

      this.shadowGenerator = new BABYLON.ShadowGenerator(2048, this.sunLight);
      this.shadowGenerator.useBlurExponentialShadowMap = true;
      this.shadowGenerator.blurKernel = 16;
      this.shadowGenerator.darkness = 0.35;
    },

    /* =====================================================
       MATERIALS & THEME APPLICATION
       ===================================================== */
    makeMaterial(name, hex, specular = 0.14) {
      const m = new BABYLON.StandardMaterial(name, this.scene);
      m.diffuseColor = BABYLON.Color3.FromHexString(hex);
      m.specularColor = new BABYLON.Color3(specular, specular, specular);
      return m;
    },

    createMaterials() {
      const p = THEME_PALETTES[this.currentTheme] || THEME_PALETTES.dark;
      this.materials = {
        siteGround:  this.makeMaterial('siteGroundMat', p.siteGround, 0.05),
        grass:       this.makeMaterial('grassMat', p.grass, 0.03),
        asphalt:     this.makeMaterial('asphaltMat', p.asphalt, 0.08),
        apron:       this.makeMaterial('apronMat', p.apron, 0.08),
        floor:       this.makeMaterial('floorMat', p.floor, 0.1),
        coreFloor:   this.makeMaterial('coreFloorMat', p.coreFloor, 0.1),
        wall:        this.makeMaterial('wallMat', p.wall, 0.12),
        wallTrim:    this.makeMaterial('wallTrimMat', p.wallTrim, 0.2),
        rackUpright: this.makeMaterial('rackUprightMat', p.rackUpright, 0.28),
        rackBeam:    this.makeMaterial('rackBeamMat', p.rackBeam, 0.22),
        rackShelf:   this.makeMaterial('rackShelfMat', p.rackShelf, 0.18),
        palletWood:  this.makeMaterial('palletWoodMat', p.palletWood, 0.06),
        cartonA:     this.makeMaterial('cartonAMat', p.cartonA, 0.08),
        cartonB:     this.makeMaterial('cartonBMat', p.cartonB, 0.12),
        cartonC:     this.makeMaterial('cartonCMat', p.cartonC, 0.1),
        dockPlate:   this.makeMaterial('dockPlateMat', p.dockPlate, 0.25),
        dockSeal:    this.makeMaterial('dockSealMat', p.dockSeal, 0.08),
        charging:    this.makeMaterial('chargingMat', p.chargingPad, 0.2),
        obstacle:    this.makeMaterial('obstacleMat', p.obstacle, 0.15),
        aisleLine:   this.makeMaterial('aisleLineMat', p.aisleLine, 0.2),
        yardLine:    this.makeMaterial('yardLineMat', p.yardLine, 0.15),
        conveyor:    this.makeMaterial('conveyorMat', p.conveyor, 0.3),
        robotWheel:  this.makeMaterial('robotWheelMat', '#111827', 0.2),
        robotSelected: this.makeMaterial('robotSelectedMat', '#22d3ee', 0.3),
        bollard:     this.makeMaterial('bollardMat', '#f59e0b', 0.2),
        forkliftBody: this.makeMaterial('forkliftBodyMat', '#f59e0b', 0.28),
        forkliftDark: this.makeMaterial('forkliftDarkMat', '#1f2937', 0.25),
        measure:     this.makeMaterial('measureMat', '#38bdf8', 0.2)
      };
      this.materials.wall.alpha = 0.86;
      this.materials.aisleLine.emissiveColor = BABYLON.Color3.FromHexString(p.aisleLine).scale(0.35);
      this.materials.yardLine.emissiveColor = BABYLON.Color3.FromHexString(p.yardLine).scale(0.18);
    },

    applyTheme(theme) {
      const mode = theme === 'light' ? 'light' : 'dark';
      this.currentTheme = mode;
      const p = THEME_PALETTES[mode];
      if (!this.scene) return;

      this.scene.clearColor = new BABYLON.Color4(p.clear[0], p.clear[1], p.clear[2], p.clear[3]);
      if (this.hemiLight) {
        this.hemiLight.intensity = p.hemiIntensity;
        this.hemiLight.groundColor = new BABYLON.Color3(p.hemiGround[0], p.hemiGround[1], p.hemiGround[2]);
      }
      if (this.sunLight) this.sunLight.intensity = p.sunIntensity;
      if (this.fillLight) this.fillLight.intensity = p.fillIntensity;

      const setCol = (mat, hex, emissiveScale = 0) => {
        if (!mat) return;
        const c = BABYLON.Color3.FromHexString(hex);
        mat.diffuseColor = c;
        mat.emissiveColor = emissiveScale > 0 ? c.scale(emissiveScale) : new BABYLON.Color3(0, 0, 0);
      };

      setCol(this.materials.siteGround, p.siteGround);
      setCol(this.materials.grass, p.grass);
      setCol(this.materials.asphalt, p.asphalt);
      setCol(this.materials.apron, p.apron);
      setCol(this.materials.floor, p.floor);
      setCol(this.materials.coreFloor, p.coreFloor);
      setCol(this.materials.wall, p.wall);
      setCol(this.materials.wallTrim, p.wallTrim);
      setCol(this.materials.rackUpright, p.rackUpright);
      setCol(this.materials.rackBeam, p.rackBeam, mode === 'dark' ? 0.12 : 0.04);
      setCol(this.materials.rackShelf, p.rackShelf);
      setCol(this.materials.palletWood, p.palletWood);
      setCol(this.materials.cartonA, p.cartonA);
      setCol(this.materials.cartonB, p.cartonB);
      setCol(this.materials.cartonC, p.cartonC);
      setCol(this.materials.dockPlate, p.dockPlate);
      setCol(this.materials.dockSeal, p.dockSeal);
      setCol(this.materials.charging, p.chargingPad, 0.16);
      setCol(this.materials.obstacle, p.obstacle, 0.12);
      setCol(this.materials.aisleLine, p.aisleLine, mode === 'dark' ? 0.32 : 0.12);
      setCol(this.materials.yardLine, p.yardLine, 0.14);
      setCol(this.materials.conveyor, p.conveyor);

      if (this.gridMesh) {
        this.gridMesh.color = BABYLON.Color3.FromHexString(p.grid);
        this.gridMesh.alpha = p.gridAlpha;
      }

      // Update zone fills & borders
      const zones = window.WAREHOUSE_MASTERPLAN?.zones || [];
      zones.forEach(z => {
        const zm = this.zoneMaterials.get(z.id);
        if (zm) {
          zm.diffuseColor = BABYLON.Color3.FromHexString(mode === 'light' ? z.lightColor : z.darkColor);
          zm.alpha = mode === 'light' ? 0.62 : 0.55;
        }
        const zb = this.zoneBorders.get(z.id);
        if (zb) {
          zb.color = BABYLON.Color3.FromHexString(mode === 'light' ? z.borderLight : z.borderDark);
        }
      });

      // Refresh cached world labels with theme-matched text/background
      this.dynamicLabels.forEach(item => {
        this.paintLabelTexture(item.texture, item.text, item.subText, item.accent);
      });

      if (this.inventoryDensityVisible) {
        this.updateInventoryDensityLayer();
      }
    },

    /* =====================================================
       SITE, EXTERNAL YARD, APPROACH ROAD, GATES & LANDSCAPING
       ===================================================== */
    buildSiteAndYard() {
      const y = window.WAREHOUSE_MASTERPLAN?.yard || { width: 172, depth: 152, roadZCenter: 73, roadWidth: 9.5 };

      // Outer site ground plane
      const site = BABYLON.MeshBuilder.CreateGround('siteGround', { width: y.width + 24, height: y.depth + 24 }, this.scene);
      site.position.set(0, -0.35, 16);
      site.material = this.materials.siteGround;
      site.receiveShadows = true;

      // Perimeter landscaped strips
      const strips = [
        { x: -72, z: 16, w: 20, d: 148 },
        { x: 72,  z: 16, w: 20, d: 148 },
        { x: 0,   z: -56, w: 164, d: 12 }
      ];
      strips.forEach((s, i) => {
        const g = BABYLON.MeshBuilder.CreateBox(`grass-${i}`, { width: s.w, height: 0.08, depth: s.d }, this.scene);
        g.position.set(s.x, -0.28, s.z);
        g.material = this.materials.grass;
        g.receiveShadows = true;
      });

      // Concrete Truck Maneuvering Apron (Z: 48 -> 68)
      const apron = BABYLON.MeshBuilder.CreateBox('truckApron', { width: 132, height: 0.14, depth: 20.5 }, this.scene);
      apron.position.set(0, -0.18, 58.2);
      apron.material = this.materials.apron;
      apron.receiveShadows = true;

      // Asphalt Main Approach Road (Z: 68.5 -> 78)
      const road = BABYLON.MeshBuilder.CreateBox('approachRoad', { width: 176, height: 0.16, depth: 9.8 }, this.scene);
      road.position.set(0, -0.16, y.roadZCenter);
      road.material = this.materials.asphalt;
      road.receiveShadows = true;

      // Dashed yellow center line (instanced)
      const dashProto = BABYLON.MeshBuilder.CreateBox('roadDashProto', { width: 3.4, height: 0.03, depth: 0.22 }, this.scene);
      dashProto.material = this.materials.yardLine;
      dashProto.isVisible = false;
      for (let x = -78; x <= 78; x += 7.5) {
        const d = dashProto.createInstance(`roadDash-${x}`);
        d.position.set(x, -0.06, y.roadZCenter);
      }

      // Trailer Parking Apron (Z: 78.5 -> 91.5)
      const parkApron = BABYLON.MeshBuilder.CreateBox('parkingApron', { width: 112, height: 0.14, depth: 13 }, this.scene);
      parkApron.position.set(0, -0.18, 85.0);
      parkApron.material = this.materials.asphalt;
      parkApron.receiveShadows = true;

      // Striped parking stall dividers (instanced)
      const stallLineProto = BABYLON.MeshBuilder.CreateBox('stallLineProto', { width: 0.18, height: 0.03, depth: 10.5 }, this.scene);
      stallLineProto.material = this.materials.yardLine;
      stallLineProto.isVisible = false;
      for (let x = -42; x <= 42; x += 12) {
        const l = stallLineProto.createInstance(`stallLine-${x}`);
        l.position.set(x, -0.09, 85.2);
      }

      // Entry / Exit Security Gates + Guardhouse
      const gatePositions = [
        { name: 'ENTRY GATE', x: -72, z: 73, color: '#10b981' },
        { name: 'EXIT GATE',  x: 72,  z: 73, color: '#3b82f6' }
      ];
      gatePositions.forEach(gp => {
        const booth = BABYLON.MeshBuilder.CreateBox(`${gp.name}-booth`, { width: 3.4, height: 3.1, depth: 3.0 }, this.scene);
        booth.position.set(gp.x, 1.55, gp.z + 6.8);
        booth.material = this.materials.wall;
        const arm = BABYLON.MeshBuilder.CreateBox(`${gp.name}-boom`, { width: 0.2, height: 0.16, depth: 9.0 }, this.scene);
        arm.position.set(gp.x, 1.35, gp.z);
        arm.material = this.materials.bollard;
        const gantry = BABYLON.MeshBuilder.CreateBox(`${gp.name}-arch`, { width: 0.5, height: 0.6, depth: 12.2 }, this.scene);
        gantry.position.set(gp.x, 5.2, gp.z);
        gantry.material = this.materials.wallTrim;
        this.createWorldLabel(gp.name, gp.x, 6.2, gp.z, gp.color);
      });

      // Yard light poles (instanced)
      const poleProto = BABYLON.MeshBuilder.CreateCylinder('lightPoleProto', { diameter: 0.26, height: 10, tessellation: 8 }, this.scene);
      poleProto.material = this.materials.wallTrim;
      poleProto.isVisible = false;
      [[-58, 66], [-20, 66], [20, 66], [58, 66], [-48, 91], [0, 91], [48, 91]].forEach(([px, pz], idx) => {
        const p = poleProto.createInstance(`lightPole-${idx}`);
        p.position.set(px, 5, pz);
      });
    },

    /* =====================================================
       MAIN WAREHOUSE SHELL (108m x 96m)
       ===================================================== */
    buildWarehouseShell() {
      const w = this.warehouse.width;
      const d = this.warehouse.depth;
      const h = this.warehouse.wallHeight;

      // Main slab
      const floor = BABYLON.MeshBuilder.CreateBox('warehouseFloor', { width: w, height: 0.26, depth: d }, this.scene);
      floor.position.set(0, -0.13, 0);
      floor.material = this.materials.floor;
      floor.receiveShadows = true;

      // Core automation hall subtle pad
      const coreFloor = BABYLON.MeshBuilder.CreateBox('coreAutomationFloor', { width: 45, height: 0.04, depth: 60 }, this.scene);
      coreFloor.position.set(0, 0.01, 0);
      coreFloor.material = this.materials.coreFloor;
      coreFloor.receiveShadows = true;

      // Low-cutaway industrial walls so isometric view stays unobstructed
      const lowWallH = 4.2;
      this.createWall('wallSouth', w, lowWallH, 0.45, 0, lowWallH / 2, -d / 2);
      this.createWall('wallWest', 0.45, lowWallH, d, -w / 2, lowWallH / 2, 0);
      this.createWall('wallEast', 0.45, lowWallH, d, w / 2, lowWallH / 2, 0);

      // North Dock Wall (tall industrial facade with bay headers)
      this.createWall('wallNorth', w, 6.2, 0.55, 0, 3.1, d / 2);

      // Subtle steel perimeter columns (instanced)
      const colProto = BABYLON.MeshBuilder.CreateBox('steelColProto', { width: 0.65, height: 7.4, depth: 0.65 }, this.scene);
      colProto.material = this.materials.wallTrim;
      colProto.isVisible = false;
      for (let x = -50; x <= 50; x += 20) {
        const cS = colProto.createInstance(`colS-${x}`);
        cS.position.set(x, 3.7, -d / 2 + 0.5);
      }
      for (let z = -36; z <= 36; z += 18) {
        const cW = colProto.createInstance(`colW-${z}`);
        cW.position.set(-w / 2 + 0.5, 3.7, z);
        const cE = colProto.createInstance(`colE-${z}`);
        cE.position.set(w / 2 - 0.5, 3.7, z);
      }
    },

    createWall(name, width, height, depth, x, y, z) {
      const wall = BABYLON.MeshBuilder.CreateBox(name, { width, height, depth }, this.scene);
      wall.position.set(x, y, z);
      wall.material = this.materials.wall;
      wall.receiveShadows = true;
      return wall;
    },

    /* =====================================================
       ALL 10 FUNCTIONAL WAREHOUSE ZONES
       ===================================================== */
    buildFunctionalZones() {
      const zones = window.WAREHOUSE_MASTERPLAN?.zones || [];
      const p = THEME_PALETTES[this.currentTheme] || THEME_PALETTES.dark;

      zones.forEach(z => {
        const mat = this.makeMaterial(`zoneMat-${z.id}`, this.currentTheme === 'light' ? z.lightColor : z.darkColor, 0.05);
        mat.alpha = this.currentTheme === 'light' ? 0.62 : 0.55;
        this.zoneMaterials.set(z.id, mat);

        const padY = z.id === 'ZONE_YARD' ? -0.04 : 0.03;
        const pad = BABYLON.MeshBuilder.CreateBox(`zone-${z.id}`, { width: z.w, height: 0.03, depth: z.d }, this.scene);
        pad.position.set(z.x, padY, z.z);
        pad.material = mat;
        pad.receiveShadows = true;
        pad.metadata = {
          type: 'zone',
          id: z.id,
          name: `${z.code} · ${z.name}`,
          role: z.role,
          capacity: z.capacity,
          position: { x: z.x, y: 0, z: z.z }
        };
        this.zoneMeshes.set(z.id, pad);
        this.entityIndex.set(`zone:${z.id}`, { mesh: pad, metadata: pad.metadata });

        // Colored perimeter outline
        const hw = z.w / 2;
        const hd = z.d / 2;
        const border = BABYLON.MeshBuilder.CreateLines(`zoneBorder-${z.id}`, {
          points: [
            new BABYLON.Vector3(z.x - hw, padY + 0.04, z.z - hd),
            new BABYLON.Vector3(z.x + hw, padY + 0.04, z.z - hd),
            new BABYLON.Vector3(z.x + hw, padY + 0.04, z.z + hd),
            new BABYLON.Vector3(z.x - hw, padY + 0.04, z.z + hd),
            new BABYLON.Vector3(z.x - hw, padY + 0.04, z.z - hd)
          ]
        }, this.scene);
        border.color = BABYLON.Color3.FromHexString(this.currentTheme === 'light' ? z.borderLight : z.borderDark);
        border.alpha = 0.72;
        this.zoneBorders.set(z.id, border);

        // Readable zone marker (skip huge overlapping floor label inside picking center)
        const labelZ = z.id === 'ZONE_PICKING' ? -1.5 : z.id === 'ZONE_YARD' ? 89.5 : z.id === 'ZONE_OUTBOUND' ? 39.0 : z.z;
        const labelY = z.id === 'ZONE_HDPALLET' || z.id === 'ZONE_BULK' ? 7.6 : 0.6;
        this.createWorldLabel(`${z.code}: ${z.name}`, z.x, labelY, labelZ, this.currentTheme === 'light' ? z.borderLight : z.borderDark);
      });
    },

    /* =====================================================
       CORE AUTOMATION HALL (Preserves canonical ROS 2 racks)
       ===================================================== */
    buildCoreAutomationHall() {
      const shelves = window.WAREHOUSE_CONFIG?.shelves || [];
      if (shelves.length === 0) return;

      // Shared pallet/box prototypes for instancing inside core hall
      const uprightProto = BABYLON.MeshBuilder.CreateBox('coreUprightProto', { width: 0.16, height: 4.8, depth: 0.16 }, this.scene);
      uprightProto.material = this.materials.rackUpright;
      uprightProto.isVisible = false;

      const beamProto = BABYLON.MeshBuilder.CreateBox('coreBeamProto', { width: 3.9, height: 0.12, depth: 0.12 }, this.scene);
      beamProto.material = this.materials.rackBeam;
      beamProto.isVisible = false;

      const shelfProto = BABYLON.MeshBuilder.CreateBox('coreShelfProto', { width: 3.85, height: 0.08, depth: 1.9 }, this.scene);
      shelfProto.material = this.materials.rackShelf;
      shelfProto.isVisible = false;

      shelves.forEach((s, idx) => {
        const rackId = s.id || s.code || `CORE_RACK_${idx}`;
        const rx = Number(s.x) || 0;
        const rz = Number(s.y ?? s.z) || 0;
        const w = Number(s.w) || 3.92;
        const d = Number(s.depth_3d) || 2.0;

        const root = new BABYLON.TransformNode(rackId, this.scene);
        root.position.set(rx, 0, rz);

        // Hitbox mesh for fast reliable clicking & inventory density coloring
        const invMat = this.makeMaterial(`${rackId}-inv-mat`, idx % 3 === 0 ? '#8b6d4b' : idx % 3 === 1 ? '#4b6584' : '#5d7a64', 0.1);
        const boxProto = BABYLON.MeshBuilder.CreateBox(`${rackId}-cargo`, { width: w * 0.84, height: 0.72, depth: d * 0.72 }, this.scene);
        boxProto.parent = root;
        boxProto.position.set(0, 1.32, 0);
        boxProto.material = invMat;

        const box2 = boxProto.createInstance(`${rackId}-cargo-2`);
        box2.parent = root;
        box2.position.set(0, 2.52, 0);

        const box3 = boxProto.createInstance(`${rackId}-cargo-3`);
        box3.parent = root;
        box3.position.set(0, 3.72, 0);

        // Instanced steel frame uprights
        [[-w / 2, -d / 2], [w / 2, -d / 2], [-w / 2, d / 2], [w / 2, d / 2]].forEach(([px, pz], pi) => {
          const u = uprightProto.createInstance(`${rackId}-u-${pi}`);
          u.parent = root;
          u.position.set(px, 2.4, pz);
        });

        // Instanced beams & decks
        [0.9, 2.1, 3.3, 4.5].forEach((ly, li) => {
          const sh = shelfProto.createInstance(`${rackId}-sh-${li}`);
          sh.parent = root;
          sh.position.set(0, ly, 0);
          const bf = beamProto.createInstance(`${rackId}-bf-${li}`);
          bf.parent = root;
          bf.position.set(0, ly, -d / 2);
          const bb = beamProto.createInstance(`${rackId}-bb-${li}`);
          bb.parent = root;
          bb.position.set(0, ly, d / 2);
        });

        const meta = {
          type: 'rack',
          id: rackId,
          name: s.name || rackId,
          zone: s.zone || 'ORDER_PICKING',
          itemType: s.itemType || 'Industrial SKU',
          position: { x: rx, y: 0, z: rz }
        };
        boxProto.metadata = meta;
        this.rackNodes.set(rackId, root);
        this.rackBoxMaterials.set(rackId, invMat);
        this.entityIndex.set(`rack:${rackId}`, { mesh: boxProto, metadata: meta });
      });

      // Dynamic obstacle from APP_STATE.obstacles
      const obstacles = window.APP_STATE?.obstacles || [];
      obstacles.forEach((obs, i) => {
        const m = BABYLON.MeshBuilder.CreateBox(`obstacle-${i}`, { width: obs.w || 2.0, height: 1.3, depth: obs.h || 2.0 }, this.scene);
        m.position.set(obs.x || 0, 0.65, obs.y || 8);
        m.material = this.materials.obstacle;
        m.metadata = { type: 'zone', id: `OBS_${i}`, name: obs.reason || 'Dynamic Obstacle', position: { x: obs.x, y: 0.65, z: obs.y } };
      });
    },

    /* =====================================================
       WING HIGH-DENSITY & BULK PALLET RACKING (INSTANCED)
       ===================================================== */
    buildWingRacksInstanced() {
      const wingRacks = window.WAREHOUSE_MASTERPLAN?.wingRacks || [];
      if (wingRacks.length === 0) return;

      const uProto = BABYLON.MeshBuilder.CreateBox('wingUprightProto', { width: 0.18, height: 6.4, depth: 0.18 }, this.scene);
      uProto.material = this.materials.rackUpright;
      uProto.isVisible = false;

      const bProto = BABYLON.MeshBuilder.CreateBox('wingBeamProto', { width: 0.14, height: 0.14, depth: 5.8 }, this.scene);
      bProto.material = this.materials.rackBeam;
      bProto.isVisible = false;

      const pProto = BABYLON.MeshBuilder.CreateBox('wingPalletProto', { width: 1.65, height: 0.16, depth: 1.45 }, this.scene);
      pProto.material = this.materials.palletWood;
      pProto.isVisible = false;

      wingRacks.forEach((r, idx) => {
        const root = new BABYLON.TransformNode(r.id, this.scene);
        root.position.set(r.x, 0, r.z);

        const hw = r.w / 2;
        const hd = r.d / 2;

        // Uprights at 4 corners
        [[-hw, -hd], [hw, -hd], [-hw, hd], [hw, hd]].forEach(([px, pz], pi) => {
          const u = uProto.createInstance(`${r.id}-u-${pi}`);
          u.parent = root;
          u.position.set(px, r.height / 2, pz);
        });

        // Pickable cargo material per rack for Inventory Density heatmap
        const defaultHex = idx % 3 === 0 ? '#8b6d4b' : idx % 3 === 1 ? '#4b6584' : '#5d7a64';
        const cargoMat = this.makeMaterial(`${r.id}-inv-mat`, defaultHex, 0.1);
        const cargoProto = BABYLON.MeshBuilder.CreateBox(`${r.id}-cargo`, { width: r.w * 0.78, height: 1.05, depth: 1.38 }, this.scene);
        cargoProto.material = cargoMat;
        cargoProto.parent = root;
        cargoProto.position.set(0, 0.78, -hd + 1.0);

        const meta = {
          type: 'rack',
          id: r.id,
          name: r.name,
          zone: r.zone,
          position: { x: r.x, y: 0, z: r.z }
        };
        cargoProto.metadata = meta;
        this.rackBoxMaterials.set(r.id, cargoMat);
        this.entityIndex.set(`rack:${r.id}`, { mesh: cargoProto, metadata: meta });

        const levels = r.levels || 4;
        for (let lv = 0; lv < levels; lv++) {
          const yBase = 0.18 + lv * 1.48;
          // Front & back orange beams
          const bL = bProto.createInstance(`${r.id}-bL-${lv}`);
          bL.parent = root;
          bL.position.set(-hw, yBase, 0);
          bL.scaling.z = r.d / 5.8;
          const bR = bProto.createInstance(`${r.id}-bR-${lv}`);
          bR.parent = root;
          bR.position.set(hw, yBase, 0);
          bR.scaling.z = r.d / 5.8;

          // 3 pallets per shelf level
          for (let slot = 0; slot < 3; slot++) {
            if (lv === levels - 1 && (idx + slot) % 4 === 0) continue; // realistic partial fill
            const pz = -hd + 1.0 + slot * (r.d / 3);
            const pal = pProto.createInstance(`${r.id}-pal-${lv}-${slot}`);
            pal.parent = root;
            pal.position.set(0, yBase + 0.1, pz);
            if (!(lv === 0 && slot === 0)) {
              const c = cargoProto.createInstance(`${r.id}-c-${lv}-${slot}`);
              c.parent = root;
              c.position.set(0, yBase + 0.7, pz);
            }
          }
        }
      });
    },

    /* =====================================================
       SORTING CONVEYOR & PACKING WORKSTATIONS
       ===================================================== */
    buildSortingAndPacking() {
      // Roller conveyor sorter loop in Zone 5 (Sorting & Consolidation)
      const mainLine = BABYLON.MeshBuilder.CreateBox('sorterMainLine', { width: 18, height: 0.72, depth: 1.4 }, this.scene);
      mainLine.position.set(39.5, 0.56, 10.5);
      mainLine.material = this.materials.conveyor;
      mainLine.metadata = { type: 'zone', id: 'ZONE_SORTING', name: 'Z5 · Automated Sorter Loop', position: { x: 39.5, y: 0.6, z: 10.5 } };

      // Divert spurs
      [-5, 0, 5].forEach((dx, i) => {
        const spur = BABYLON.MeshBuilder.CreateBox(`sorterSpur-${i}`, { width: 1.2, height: 0.68, depth: 4.0 }, this.scene);
        spur.position.set(39.5 + dx, 0.54, 13.0);
        spur.material = this.materials.conveyor;
        const tote = BABYLON.MeshBuilder.CreateBox(`sorterTote-${i}`, { width: 0.9, height: 0.55, depth: 0.7 }, this.scene);
        tote.position.set(39.5 + dx, 1.18, 10.5);
        tote.material = this.materials.cartonB;
      });

      // Packing workbenches in Zone 6
      for (let i = 0; i < 4; i++) {
        const bx = 31.5 + i * 5.2;
        const bench = BABYLON.MeshBuilder.CreateBox(`packBench-${i}`, { width: 3.4, height: 0.9, depth: 1.6 }, this.scene);
        bench.position.set(bx, 0.45, 22.0);
        bench.material = this.materials.rackShelf;
        const pkg = BABYLON.MeshBuilder.CreateBox(`packBox-${i}`, { width: 0.85, height: 0.65, depth: 0.85 }, this.scene);
        pkg.position.set(bx, 1.22, 22.0);
        pkg.material = this.materials.cartonA;
      }
    },

    buildInboundReceiving() {
      // QC scan arches & staged inbound pallets in Zone 1
      [-12, 0, 12].forEach((x, i) => {
        const arch = BABYLON.MeshBuilder.CreateBox(`qcArch-${i}`, { width: 0.4, height: 3.2, depth: 3.6 }, this.scene);
        arch.position.set(x, 1.6, -44.2);
        arch.material = this.materials.wallTrim;
        const pal = BABYLON.MeshBuilder.CreateBox(`inboundPallet-${i}`, { width: 2.2, height: 1.1, depth: 2.0 }, this.scene);
        pal.position.set(x, 0.55, -39.0);
        pal.material = this.materials.cartonC;
      });
    },

    /* =====================================================
       8 INDUSTRIAL LOADING DOCKS (North Wall Z = 47.6)
       ===================================================== */
    buildLoadingDocks() {
      const docks = window.WAREHOUSE_MASTERPLAN?.docks || [];
      docks.forEach(d => {
        const meta = {
          type: 'dock',
          id: d.id,
          name: d.name,
          position: { x: d.x, y: 0, z: d.z }
        };

        // Dock floor pad & steel leveller plate
        const pad = BABYLON.MeshBuilder.CreateBox(`${d.id}-pad`, { width: 8.6, height: 0.06, depth: 4.8 }, this.scene);
        pad.position.set(d.x, 0.04, d.z);
        pad.material = this.materials.dockPlate;
        pad.metadata = meta;

        // Overhead roll-up dock door
        const door = BABYLON.MeshBuilder.CreateBox(`${d.id}-door`, { width: 4.2, height: 4.2, depth: 0.35 }, this.scene);
        door.position.set(d.x, 2.2, 47.75);
        door.material = this.materials.dockSeal;
        door.metadata = meta;

        // Safety bollards
        [-2.8, 2.8].forEach(bx => {
          const bol = BABYLON.MeshBuilder.CreateCylinder(`${d.id}-bol-${bx}`, { diameter: 0.28, height: 1.2, tessellation: 10 }, this.scene);
          bol.position.set(d.x + bx, 0.6, 46.8);
          bol.material = this.materials.bollard;
          bol.metadata = meta;
        });

        // Status beacon (amber occupied / green available)
        const bColor = d.status === 'OCCUPIED' ? '#f59e0b' : '#10b981';
        const bMat = this.makeMaterial(`${d.id}-beacon-mat`, bColor, 0.3);
        bMat.emissiveColor = BABYLON.Color3.FromHexString(bColor);
        const beacon = BABYLON.MeshBuilder.CreateSphere(`${d.id}-beacon`, { diameter: 0.45, segments: 12 }, this.scene);
        beacon.position.set(d.x + 2.6, 4.9, 48.2);
        beacon.material = bMat;
        beacon.metadata = meta;

        this.dockMeshes.set(d.id, pad);
        this.entityIndex.set(`dock:${d.id}`, { mesh: pad, metadata: meta });
        this.createWorldLabel(d.id.replace('_', ' '), d.x, 5.5, 48.0, bColor);
      });
    },

    buildChargingDeck() {
      const pads = window.WAREHOUSE_CONFIG?.charging_pads || [
        { id: 'PAD_1', x: -3.6, y: -28.5 },
        { id: 'PAD_2', x: -1.2, y: -28.5 },
        { id: 'PAD_3', x: 1.2,  y: -28.5 },
        { id: 'PAD_4', x: 3.6,  y: -28.5 }
      ];
      pads.forEach(pad => {
        const base = BABYLON.MeshBuilder.CreateBox(`charge-${pad.id}`, { width: 2.0, height: 0.08, depth: 2.2 }, this.scene);
        base.position.set(pad.x, 0.05, pad.y);
        base.material = this.materials.charging;
        base.metadata = { type: 'zone', id: 'ZONE_CHARGING', name: `Charging ${pad.id}`, position: { x: pad.x, y: 0, z: pad.y } };
        const post = BABYLON.MeshBuilder.CreateBox(`chargePost-${pad.id}`, { width: 0.4, height: 1.6, depth: 0.25 }, this.scene);
        post.position.set(pad.x, 0.85, pad.y - 1.15);
        post.material = this.materials.charging;
      });
    },

    buildAisleMarkings() {
      const corridors = window.WAREHOUSE_CONFIG?.corridors || [];
      corridors.forEach((c, idx) => {
        const isV = c.orientation === 'V';
        const line = BABYLON.MeshBuilder.CreateBox(`corridor-${idx}`, {
          width: isV ? 0.14 : 44,
          height: 0.03,
          depth: isV ? 58 : 0.14
        }, this.scene);
        line.position.set(isV ? c.x : 0, 0.05, isV ? 0 : c.y);
        line.material = this.materials.aisleLine;
        this.aisleLines.push(line);
      });

      // Major cross-aisle lane markers spanning entire warehouse width
      [-18, 0, 18].forEach((cz, idx) => {
        const cross = BABYLON.MeshBuilder.CreateBox(`crossAisle-${idx}`, { width: 102, height: 0.025, depth: 0.12 }, this.scene);
        cross.position.set(0, 0.04, cz);
        cross.material = this.materials.aisleLine;
        this.aisleLines.push(cross);
      });
    },

    createGrid() {
      const lines = [];
      const hw = this.warehouse.width / 2;
      const hd = this.warehouse.depth / 2;
      const step = 3;
      for (let x = -hw; x <= hw; x += step) {
        lines.push([new BABYLON.Vector3(x, 0.03, -hd), new BABYLON.Vector3(x, 0.03, hd)]);
      }
      for (let z = -hd; z <= hd; z += step) {
        lines.push([new BABYLON.Vector3(-hw, 0.03, z), new BABYLON.Vector3(hw, 0.03, z)]);
      }
      this.gridMesh = BABYLON.MeshBuilder.CreateLineSystem('warehouseGrid', { lines }, this.scene);
      const p = THEME_PALETTES[this.currentTheme] || THEME_PALETTES.dark;
      this.gridMesh.color = BABYLON.Color3.FromHexString(p.grid);
      this.gridMesh.alpha = p.gridAlpha;
      this.gridMesh.isVisible = this.gridVisible;
    },

    createOrientation() {
      const xAxis = BABYLON.MeshBuilder.CreateLines('XAxis', { points: [new BABYLON.Vector3(0, 0.15, 0), new BABYLON.Vector3(5, 0.15, 0)] }, this.scene);
      xAxis.color = new BABYLON.Color3(1, 0.25, 0.25);
      const zAxis = BABYLON.MeshBuilder.CreateLines('ZAxis', { points: [new BABYLON.Vector3(0, 0.15, 0), new BABYLON.Vector3(0, 0.15, 5)] }, this.scene);
      zAxis.color = new BABYLON.Color3(0.2, 0.65, 1);
    },

    /* =====================================================
       DETAILED INDUSTRIAL EQUIPMENT: TRUCKS, FORKLIFTS, PICKERS
       ===================================================== */
    syncDigitalTwinEntities() {
      const twin = window.APP_STATE?.digitalTwin;
      const mp = window.WAREHOUSE_MASTERPLAN;
      if (!this.scene) return;

      const trucks = twin?.trucks || mp?.trucks || [];
      trucks.forEach(truck => {
        if (this.truckMeshes.has(truck.id)) return;
        const root = new BABYLON.TransformNode(`truck-${truck.id}`, this.scene);
        root.position.set(truck.x, 0, truck.z);
        root.rotation.y = truck.yaw || 0;

        const meta = { type: 'truck', id: truck.id, name: `${truck.id} (${truck.dockId})`, position: { x: truck.x, y: 0, z: truck.z } };

        const trailer = BABYLON.MeshBuilder.CreateBox(`${truck.id}-trailer`, { width: 2.55, height: 2.85, depth: 8.6 }, this.scene);
        trailer.parent = root;
        trailer.position.set(0, 1.9, -0.4);
        trailer.material = this.makeMaterial(`${truck.id}-trailer-mat`, truck.status === 'LOADING' ? '#1e40af' : truck.status === 'UNLOADING' ? '#b45309' : '#334155', 0.2);
        trailer.metadata = meta;

        const cab = BABYLON.MeshBuilder.CreateBox(`${truck.id}-cab`, { width: 2.35, height: 2.35, depth: 2.6 }, this.scene);
        cab.parent = root;
        cab.position.set(0, 1.48, 5.2);
        cab.material = this.makeMaterial(`${truck.id}-cab-mat`, '#e2e8f0', 0.28);
        cab.metadata = meta;

        const windshield = BABYLON.MeshBuilder.CreateBox(`${truck.id}-glass`, { width: 2.05, height: 0.8, depth: 0.12 }, this.scene);
        windshield.parent = root;
        windshield.position.set(0, 1.95, 6.48);
        windshield.material = this.makeMaterial(`${truck.id}-glass-mat`, '#0284c7', 0.45);
        windshield.metadata = meta;

        // Wheels (6 axles side pairs simplified)
        [[-1.18, -3.2], [1.18, -3.2], [-1.18, 0.8], [1.18, 0.8], [-1.12, 5.2], [1.12, 5.2]].forEach(([wx, wz], wi) => {
          const wh = BABYLON.MeshBuilder.CreateCylinder(`${truck.id}-wh-${wi}`, { diameter: 0.92, height: 0.34, tessellation: 14 }, this.scene);
          wh.parent = root;
          wh.rotation.z = Math.PI / 2;
          wh.position.set(wx, 0.46, wz);
          wh.material = this.materials.robotWheel;
        });

        const label = this.createWorldLabel(truck.id, 0, 4.1, 0, '#f59e0b');
        label.parent = root;
        this.shadowGenerator?.addShadowCaster(trailer);

        this.truckMeshes.set(truck.id, { root, mesh: trailer, config: truck, posX: truck.x, dir: truck.dir || 1 });
        this.entityIndex.set(`truck:${truck.id}`, { mesh: trailer, metadata: meta });
      });

      const pickers = twin?.pickers || mp?.pickers || [];
      pickers.forEach(picker => {
        if (this.pickerMeshes.has(picker.id)) return;
        const root = new BABYLON.TransformNode(`picker-${picker.id}`, this.scene);
        root.position.set(picker.x, 0, picker.z);
        const meta = { type: 'picker', id: picker.id, name: `${picker.id} (${picker.zone})`, position: { x: picker.x, y: 0, z: picker.z } };

        const vest = BABYLON.MeshBuilder.CreateCylinder(`${picker.id}-vest`, { diameterTop: 0.5, diameterBottom: 0.65, height: 1.05, tessellation: 12 }, this.scene);
        vest.parent = root;
        vest.position.set(0, 0.82, 0);
        const vestMat = this.makeMaterial(`${picker.id}-vest-mat`, '#eab308', 0.15);
        vestMat.emissiveColor = new BABYLON.Color3(0.18, 0.12, 0.02);
        vest.material = vestMat;
        vest.metadata = meta;

        const helmet = BABYLON.MeshBuilder.CreateSphere(`${picker.id}-helmet`, { diameter: 0.44, segments: 10 }, this.scene);
        helmet.parent = root;
        helmet.position.set(0, 1.56, 0);
        helmet.material = this.makeMaterial(`${picker.id}-helmet-mat`, '#f8fafc', 0.25);
        helmet.metadata = meta;

        const ring = BABYLON.MeshBuilder.CreateTorus(`${picker.id}-ring`, { diameter: 1.15, thickness: 0.06, tessellation: 20 }, this.scene);
        ring.parent = root;
        ring.rotation.x = Math.PI / 2;
        ring.position.y = 0.08;
        ring.material = this.materials.bollard;

        const label = this.createWorldLabel(picker.id, 0, 2.5, 0, '#eab308');
        label.parent = root;

        this.pickerMeshes.set(picker.id, { root, mesh: vest });
        this.entityIndex.set(`picker:${picker.id}`, { mesh: vest, metadata: meta });
      });

      this.syncOrderMarkers();
      this.updateInventoryDensityLayer();
    },

    buildForkliftsAndPalletTrucks() {
      const mp = window.WAREHOUSE_MASTERPLAN;
      if (!mp) return;

      (mp.forklifts || []).forEach(f => {
        const root = new BABYLON.TransformNode(`forklift-${f.id}`, this.scene);
        root.position.set(f.x, 0, f.z);

        const meta = { type: 'forklift', id: f.id, name: f.name, zone: f.zone, load: f.load, position: { x: f.x, y: 0, z: f.z } };
        const body = BABYLON.MeshBuilder.CreateBox(`${f.id}-body`, { width: 1.25, height: 1.0, depth: 2.1 }, this.scene);
        body.parent = root;
        body.position.set(0, 0.72, 0);
        body.material = this.materials.forkliftBody;
        body.metadata = meta;

        const cage = BABYLON.MeshBuilder.CreateBox(`${f.id}-cage`, { width: 1.15, height: 1.1, depth: 1.2 }, this.scene);
        cage.parent = root;
        cage.position.set(0, 1.72, -0.2);
        cage.material = this.materials.forkliftDark;
        cage.metadata = meta;

        const mast = BABYLON.MeshBuilder.CreateBox(`${f.id}-mast`, { width: 0.9, height: 2.8, depth: 0.2 }, this.scene);
        mast.parent = root;
        mast.position.set(0, 1.45, 1.15);
        mast.material = this.materials.forkliftDark;

        const pallet = BABYLON.MeshBuilder.CreateBox(`${f.id}-load`, { width: 1.1, height: 0.85, depth: 1.1 }, this.scene);
        pallet.parent = root;
        pallet.position.set(0, 0.72, 1.85);
        pallet.material = this.materials.cartonA;

        this.shadowGenerator?.addShadowCaster(body);
        this.forkliftMeshes.set(f.id, { root, mesh: body, config: f, pos: f.axis === 'x' ? f.x : f.z, dir: f.dir || 1 });
        this.entityIndex.set(`forklift:${f.id}`, { mesh: body, metadata: meta });
      });

      (mp.palletTrucks || []).forEach(pt => {
        const root = new BABYLON.TransformNode(`pt-${pt.id}`, this.scene);
        root.position.set(pt.x, 0, pt.z);
        root.rotation.y = pt.yaw || 0;
        const deck = BABYLON.MeshBuilder.CreateBox(`${pt.id}-deck`, { width: 0.72, height: 0.16, depth: 1.6 }, this.scene);
        deck.parent = root;
        deck.position.set(0, 0.18, 0);
        deck.material = this.materials.forkliftBody;
        const handle = BABYLON.MeshBuilder.CreateBox(`${pt.id}-handle`, { width: 0.15, height: 1.1, depth: 0.15 }, this.scene);
        handle.parent = root;
        handle.position.set(0, 0.68, -0.7);
        handle.material = this.materials.forkliftDark;
      });
    },

    updateAnimatedEquipment(dt) {
      if (window.APP_STATE?.isPaused || window.APP_STATE?.isEStopped) return;
      const spd = Number(window.APP_STATE?.simSpeed || 1.0);

      // Animate forklifts strictly along their assigned safe aisles
      this.forkliftMeshes.forEach(entry => {
        const c = entry.config;
        const step = c.speed * dt * spd;
        if (c.axis === 'x') {
          entry.pos += step * entry.dir;
          if (entry.pos >= c.maxX) { entry.pos = c.maxX; entry.dir = -1; }
          if (entry.pos <= c.minX) { entry.pos = c.minX; entry.dir = 1; }
          entry.root.position.x = entry.pos;
          entry.root.rotation.y = entry.dir > 0 ? Math.PI / 2 : -Math.PI / 2;
        } else {
          entry.pos += step * entry.dir;
          if (entry.pos >= c.maxZ) { entry.pos = c.maxZ; entry.dir = -1; }
          if (entry.pos <= c.minZ) { entry.pos = c.minZ; entry.dir = 1; }
          entry.root.position.z = entry.pos;
          entry.root.rotation.y = entry.dir > 0 ? 0 : Math.PI;
        }
      });

      // Animate moving external yard truck(s) along the approach road
      this.truckMeshes.forEach(entry => {
        const c = entry.config;
        if (!c || !c.moving) return;
        entry.posX += c.speed * dt * spd * entry.dir;
        if (entry.posX >= c.routeMaxX) { entry.posX = c.routeMaxX; entry.dir = -1; }
        if (entry.posX <= c.routeMinX) { entry.posX = c.routeMinX; entry.dir = 1; }
        entry.root.position.x = entry.posX;
        entry.root.position.z = entry.dir > 0 ? c.laneZ : c.laneZ + 3.6;
        entry.root.rotation.y = entry.dir > 0 ? Math.PI / 2 : -Math.PI / 2;
      });
    },

    /* =====================================================
       LABELS (Theme-aware dynamic textures)
       ===================================================== */
    paintLabelTexture(texture, text, subText, accent) {
      const p = THEME_PALETTES[this.currentTheme] || THEME_PALETTES.dark;
      const ctx = texture.getContext();
      ctx.clearRect(0, 0, 512, 128);
      ctx.fillStyle = p.labelBg;
      ctx.fillRect(6, 6, 500, 116);
      if (accent) {
        ctx.fillStyle = accent;
        ctx.fillRect(6, 6, 12, 116);
      }
      ctx.fillStyle = p.labelText;
      ctx.font = subText ? 'bold 34px Inter, Arial' : 'bold 40px Inter, Arial';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(String(text).toUpperCase(), 262, subText ? 44 : 64);
      if (subText) {
        ctx.font = '600 22px JetBrains Mono, monospace';
        ctx.fillStyle = accent || '#38bdf8';
        ctx.fillText(String(subText), 262, 88);
      }
      texture.update();
    },

    createWorldLabel(text, x, y, z, accent = '#38bdf8') {
      const tex = new BABYLON.DynamicTexture(`wlabel-${text}-${Math.random().toString(36).slice(2, 6)}`, { width: 512, height: 128 }, this.scene, true);
      tex.hasAlpha = true;
      this.paintLabelTexture(tex, text, null, accent);

      const mat = new BABYLON.StandardMaterial(`wlabelMat-${text}`, this.scene);
      mat.diffuseTexture = tex;
      mat.opacityTexture = tex;
      mat.emissiveColor = BABYLON.Color3.White();
      mat.backFaceCulling = false;

      const plane = BABYLON.MeshBuilder.CreatePlane(`wlabelPlane-${text}`, { width: 6.2, height: 1.55 }, this.scene);
      plane.position.set(x, y, z);
      plane.billboardMode = BABYLON.Mesh.BILLBOARDMODE_ALL;
      plane.material = mat;
      plane.isPickable = false;

      this.dynamicLabels.push({ texture: tex, text, subText: null, accent });
      return plane;
    },

    /* =====================================================
       AMRs, TRAILS & LABELS
       ===================================================== */
    createRobot(robotData) {
      const root = new BABYLON.TransformNode(`AMR-${robotData.id}`, this.scene);
      const body = BABYLON.MeshBuilder.CreateBox(`${robotData.id}-body`, { width: 1.55, height: 0.48, depth: 1.95 }, this.scene);
      body.parent = root;
      body.position.y = 0.42;
      body.material = this.makeMaterial(`${robotData.id}-body-mat`, robotData.color || '#22d3ee', 0.35);

      const top = BABYLON.MeshBuilder.CreateBox(`${robotData.id}-top`, { width: 1.15, height: 0.14, depth: 1.35 }, this.scene);
      top.parent = root;
      top.position.y = 0.72;
      top.material = this.materials.robotSelected;

      [[-0.68, -0.68], [0.68, -0.68], [-0.68, 0.68], [0.68, 0.68]].forEach(([wx, wz], idx) => {
        const w = BABYLON.MeshBuilder.CreateCylinder(`${robotData.id}-wh-${idx}`, { diameter: 0.45, height: 0.18, tessellation: 16 }, this.scene);
        w.parent = root;
        w.rotation.z = Math.PI / 2;
        w.position.set(wx, 0.22, wz);
        w.material = this.materials.robotWheel;
      });

      const status = BABYLON.MeshBuilder.CreateSphere(`${robotData.id}-status`, { diameter: 0.24, segments: 12 }, this.scene);
      status.parent = root;
      status.position.set(0, 0.94, 0.38);
      status.material = this.makeMaterial(`${robotData.id}-status-mat`, '#10b981', 0.3);

      // Interactive Santa Cap on each AMR
      const santaCap = new BABYLON.TransformNode(`${robotData.id}-santaCap`, this.scene);
      santaCap.parent = root;
      santaCap.position.set(0, 0.80, -0.05);

      const capBrim = BABYLON.MeshBuilder.CreateCylinder(`${robotData.id}-capBrim`, { diameter: 0.82, height: 0.14, tessellation: 18 }, this.scene);
      capBrim.parent = santaCap;
      capBrim.position.y = 0.07;
      capBrim.material = this.makeMaterial(`${robotData.id}-capBrim-mat`, '#f8fafc', 0.25);

      const capCone = BABYLON.MeshBuilder.CreateCylinder(`${robotData.id}-capCone`, { diameterTop: 0.04, diameterBottom: 0.72, height: 0.70, tessellation: 18 }, this.scene);
      capCone.parent = santaCap;
      capCone.position.set(0, 0.44, -0.04);
      capCone.rotation.x = -0.14;
      capCone.material = this.makeMaterial(`${robotData.id}-capCone-mat`, '#dc2626', 0.2);

      const capPom = BABYLON.MeshBuilder.CreateSphere(`${robotData.id}-capPom`, { diameter: 0.22, segments: 10 }, this.scene);
      capPom.parent = santaCap;
      capPom.position.set(0, 0.80, -0.10);
      capPom.material = this.makeMaterial(`${robotData.id}-capPom-mat`, '#ffffff', 0.35);

      const meta = { robotId: robotData.id, type: 'amr', id: robotData.id };
      const capMeta = { robotId: robotData.id, type: 'santaCap', id: robotData.id };
      body.metadata = meta; top.metadata = meta; status.metadata = meta; root.metadata = meta;
      capBrim.metadata = capMeta; capCone.metadata = capMeta; capPom.metadata = capMeta;
      this.shadowGenerator?.addShadowCaster(body);
      this.shadowGenerator?.addShadowCaster(capCone);

      const labelTex = new BABYLON.DynamicTexture(`rlabel-${robotData.id}`, { width: 512, height: 128 }, this.scene, true);
      labelTex.hasAlpha = true;
      const labelMat = new BABYLON.StandardMaterial(`rlabelMat-${robotData.id}`, this.scene);
      labelMat.diffuseTexture = labelTex;
      labelMat.opacityTexture = labelTex;
      labelMat.emissiveColor = BABYLON.Color3.White();
      labelMat.backFaceCulling = false;

      const label = BABYLON.MeshBuilder.CreatePlane(`rlabelPlane-${robotData.id}`, { width: 3.8, height: 0.95 }, this.scene);
      label.parent = root;
      label.position.y = 2.15;
      label.billboardMode = BABYLON.Mesh.BILLBOARDMODE_ALL;
      label.material = labelMat;
      label.isPickable = false;

      this.robotLabels.set(robotData.id, label);
      const obj = { root, body, top, status, santaCap, capCone, capBounceTimer: 0, targetX: 0, targetZ: 0, currentX: 0, currentZ: 0, targetRotation: 0, initialized: false };
      this.robotMeshes.set(robotData.id, obj);
      return obj;
    },

    updateRobots(robots) {
      if (!robots || !this.scene) return;
      window.calculateTrafficDensity?.();
      this.updateTrafficMarkers();

      const arr = Array.isArray(robots) ? robots : Object.values(robots);
      arr.forEach(rd => {
        if (!rd) return;
        const id = rd.id || rd.robotId;
        if (!id) return;
        if (!this.robotMeshes.has(id)) this.createRobot(rd);
        const r = this.robotMeshes.get(id);
        r.targetX = Number(rd.x) || 0;
        r.targetZ = Number(rd.y) || 0;
        if (!r.initialized) { r.currentX = r.targetX; r.currentZ = r.targetZ; r.initialized = true; }
        if (typeof rd.theta === 'number') r.targetRotation = -rd.theta;
        if (r.status?.material) {
          const sc = rd.isCharging ? '#10b981' : rd.state === 'IDLE' ? '#f59e0b' : '#22d3ee';
          r.status.material.diffuseColor = BABYLON.Color3.FromHexString(sc);
          r.status.material.emissiveColor = BABYLON.Color3.FromHexString(sc);
        }
        this.updateRobotLabel(id, rd);
        this.updateRobotPath(rd);
      });
    },

    updateRobotMeshes() {
      this.robotMeshes.forEach(r => {
        if (!r.initialized) return;
        r.currentX += (r.targetX - r.currentX) * 0.14;
        r.currentZ += (r.targetZ - r.currentZ) * 0.14;
        r.root.position.x = r.currentX;
        r.root.position.z = r.currentZ;
        let diff = r.targetRotation - r.root.rotation.y;
        while (diff > Math.PI) diff -= Math.PI * 2;
        while (diff < -Math.PI) diff += Math.PI * 2;
        r.root.rotation.y += diff * 0.14;
      });
    },

    updateRobotLabel(id, rd) {
      const label = this.robotLabels.get(id);
      if (!label) return;
      label.isVisible = window.APP_STATE?.showThoughts !== false;
      if (!label.isVisible) return;
      const tex = label.material?.diffuseTexture;
      if (!tex) return;
      this.paintLabelTexture(
        tex,
        `${id} · ${Math.round(rd.battery ?? 100)}%`,
        `${String(rd.state || 'IDLE').replaceAll('_', ' ')} (${Number(rd.speed || 0).toFixed(1)} m/s)`,
        rd.color || '#22d3ee'
      );
    },

    updateRobotPath(rd) {
      if (!rd || !Array.isArray(rd.path)) return;
      const show = window.APP_STATE?.showTrails !== false;
      const oldTrail = this.robotTrails.get(rd.id);
      if (!show) {
        if (oldTrail) oldTrail.isVisible = false;
        return;
      }
      const src = rd.path.length > 1 ? rd.path : (Array.isArray(rd.breadcrumbs) ? rd.breadcrumbs : []);
      const key = JSON.stringify(src);
      if (this.pathKeys.get(rd.id) === key) {
        if (oldTrail) oldTrail.isVisible = true;
        return;
      }
      this.pathKeys.set(rd.id, key);
      const pts = src.map(pt => Array.isArray(pt)
        ? new BABYLON.Vector3(Number(pt[0]) || 0, 0.16, Number(pt[1]) || 0)
        : new BABYLON.Vector3(Number(pt.x) || 0, 0.16, Number(pt.y ?? pt.z) || 0)
      );
      if (pts.length < 2) return;
      if (oldTrail) oldTrail.dispose();
      const trail = BABYLON.MeshBuilder.CreateLines(`path-${rd.id}`, { points: pts }, this.scene);
      trail.color = BABYLON.Color3.FromHexString(rd.color || '#22d3ee');
      trail.alpha = 0.85;
      trail.isPickable = false;
      this.robotTrails.set(rd.id, trail);
    },

    /* =====================================================
       LAYERS & HEATMAPS
       ===================================================== */
    toggleGrid() {
      this.gridVisible = !this.gridVisible;
      if (this.gridMesh) this.gridMesh.isVisible = this.gridVisible;
      return this.gridVisible;
    },

    setTrafficVisible(visible) {
      this.trafficVisible = Boolean(visible);
      this.trafficMarkers.forEach(m => { m.isVisible = this.trafficVisible; });
    },

    setLayerVisible(layer, visible) {
      const on = Boolean(visible);
      if (layer === 'grid') { this.gridVisible = on; if (this.gridMesh) this.gridMesh.isVisible = on; }
      else if (layer === 'traffic') this.setTrafficVisible(on);
      else if (layer === 'pickDensity') { this.pickDensityVisible = on; this.updatePickDensityLayer(); }
      else if (layer === 'congestion') { this.congestionVisible = on; this.updateCongestionLayer(); }
      else if (layer === 'inventoryDensity') { this.inventoryDensityVisible = on; this.updateInventoryDensityLayer(); }
      else if (layer === 'thoughts') this.robotLabels.forEach(l => { l.isVisible = on; });
      else if (layer === 'trails') this.robotTrails.forEach(t => { t.isVisible = on; });
      return on;
    },

    updateTrafficMarkers() {
      const zones = window.AM_CORD_TRAFFIC?.zones || [];
      zones.forEach(zone => {
        let marker = this.trafficMarkers.get(zone.robotId);
        if (!marker) {
          marker = BABYLON.MeshBuilder.CreateTorus(`traffic-${zone.robotId}`, { diameter: 3.0, thickness: 0.14, tessellation: 24 }, this.scene);
          marker.rotation.x = Math.PI / 2;
          marker.material = this.makeMaterial(`trafficMat-${zone.robotId}`, '#22c55e');
          marker.isPickable = false;
          this.trafficMarkers.set(zone.robotId, marker);
        }
        const col = zone.density >= 0.75 ? '#ef4444' : zone.density >= 0.35 ? '#f59e0b' : '#22c55e';
        marker.position.set(zone.x, 0.18, zone.y);
        marker.material.diffuseColor = BABYLON.Color3.FromHexString(col);
        marker.material.emissiveColor = BABYLON.Color3.FromHexString(col);
        marker.isVisible = this.trafficVisible && Boolean(window.AM_CORD_TRAFFIC?.enabled);
      });
    },

    syncOrderMarkers() {
      const tasks = (window.APP_STATE?.tasks || []).filter(t => t.status !== 'COMPLETED' && t.status !== 'FAILED').slice(0, 12);
      const seen = new Set();
      tasks.forEach(task => {
        const id = task.task_id;
        seen.add(id);
        const loc = (task.status || '').includes('DROPOFF') ? task.dropoff : task.pickup;
        if (!loc || typeof loc.x !== 'number' || typeof loc.y !== 'number') return;
        let entry = this.orderMeshes.get(id);
        if (!entry) {
          const box = BABYLON.MeshBuilder.CreateBox(`order-${id}`, { width: 0.9, height: 0.9, depth: 0.9 }, this.scene);
          const mat = this.makeMaterial(`orderMat-${id}`, '#a78bfa');
          mat.emissiveColor = new BABYLON.Color3(0.24, 0.14, 0.4);
          box.material = mat;
          const meta = { type: 'order', id, name: id, position: { x: loc.x, y: 0.6, z: loc.y } };
          box.metadata = meta;
          entry = { mesh: box, meta };
          this.orderMeshes.set(id, entry);
          this.entityIndex.set(`order:${id}`, { mesh: box, metadata: meta });
        }
        entry.mesh.position.set(loc.x, 0.6, loc.y);
        entry.mesh.isVisible = true;
      });
      this.orderMeshes.forEach((e, id) => { if (!seen.has(id)) e.mesh.isVisible = false; });
    },

    updatePickDensityLayer() {
      this.pickDensityMarkers.forEach(m => m.dispose());
      this.pickDensityMarkers = [];
      if (!this.pickDensityVisible || !this.scene) return;
      const bins = new Map();
      (window.APP_STATE?.tasks || []).forEach(task => {
        const p = task.pickup;
        if (!p || typeof p.x !== 'number' || typeof p.y !== 'number') return;
        const kx = Math.round(p.x / 4) * 4;
        const kz = Math.round(p.y / 4) * 4;
        const k = `${kx},${kz}`;
        const cur = bins.get(k) || { x: kx, z: kz, count: 0 };
        cur.count++;
        bins.set(k, cur);
      });
      let max = 1;
      bins.forEach(b => { if (b.count > max) max = b.count; });
      bins.forEach((b, k) => {
        const ratio = b.count / max;
        const disc = BABYLON.MeshBuilder.CreateCylinder(`pickHeat-${k}`, { diameter: 3.4 + ratio * 4.2, height: 0.05, tessellation: 20 }, this.scene);
        disc.position.set(b.x, 0.11, b.z);
        const col = ratio >= 0.7 ? '#ef4444' : ratio >= 0.4 ? '#f59e0b' : '#22d3ee';
        const mat = this.makeMaterial(`pickHeatMat-${k}`, col);
        mat.emissiveColor = BABYLON.Color3.FromHexString(col);
        mat.alpha = 0.28 + ratio * 0.28;
        disc.material = mat;
        disc.isPickable = false;
        this.pickDensityMarkers.push(disc);
      });
    },

    updateCongestionLayer() {
      this.congestionMarkers.forEach(m => m.dispose());
      this.congestionMarkers = [];
      if (!this.congestionVisible || !this.scene) return;
      const grid = window.APP_STATE?.heatmapGrid || [];
      const samples = [];
      for (let y = 0; y < grid.length; y += 2) {
        for (let x = 0; x < (grid[y]?.length || 0); x += 2) {
          const v = grid[y][x];
          if (v > 0.04) samples.push({ x: x - 22.5, z: y - 30.0, v });
        }
      }
      samples.sort((a, b) => b.v - a.v);
      const top = samples.slice(0, 32);
      const maxVal = top.length > 0 ? Math.max(0.2, top[0].v) : 1;
      top.forEach((s, i) => {
        const ratio = Math.min(1, s.v / maxVal);
        const tile = BABYLON.MeshBuilder.CreateBox(`congHeat-${i}`, { width: 2.3, height: 0.06, depth: 2.3 }, this.scene);
        tile.position.set(s.x, 0.13, s.z);
        const col = ratio >= 0.66 ? '#ef4444' : ratio >= 0.33 ? '#f59e0b' : '#3b82f6';
        const mat = this.makeMaterial(`congHeatMat-${i}`, col);
        mat.emissiveColor = BABYLON.Color3.FromHexString(col);
        mat.alpha = 0.24 + ratio * 0.34;
        tile.material = mat;
        tile.isPickable = false;
        this.congestionMarkers.push(tile);
      });
    },

    updateInventoryDensityLayer() {
      const allRacks = [
        ...(window.APP_STATE?.digitalTwin?.racks || []),
        ...(window.WAREHOUSE_MASTERPLAN?.wingRacks || [])
      ];
      const byId = new Map(allRacks.map(r => [r.id, r]));
      const p = THEME_PALETTES[this.currentTheme] || THEME_PALETTES.dark;
      let idx = 0;
      this.rackBoxMaterials.forEach((mat, rackId) => {
        if (!this.inventoryDensityVisible) {
          const defHex = idx % 3 === 0 ? p.cartonA : idx % 3 === 1 ? p.cartonB : p.cartonC;
          mat.diffuseColor = BABYLON.Color3.FromHexString(defHex);
          mat.emissiveColor = new BABYLON.Color3(0, 0, 0);
          idx++;
          return;
        }
        const info = byId.get(rackId);
        const occ = info ? info.occupancyPct : 55;
        const hex = occ >= 85 ? '#ef4444' : occ >= 60 ? '#f59e0b' : occ >= 30 ? '#10b981' : '#3b82f6';
        const col = BABYLON.Color3.FromHexString(hex);
        mat.diffuseColor = col;
        mat.emissiveColor = col.scale(0.32);
      });
    },

    /* =====================================================
       SELECTION, TOOLS & MEASUREMENT
       ===================================================== */
    createTools() {
      this.highlightLayer = new BABYLON.HighlightLayer('warehouseHighlight', this.scene);
      this.gizmoManager = new BABYLON.GizmoManager(this.scene);
      this.gizmoManager.attachableMeshes = [];
      const info = document.createElement('div');
      info.className = 'babylon-info-panel';
      info.innerHTML = '<div class="babylon-info-title">Nothing selected</div>';
      this.container.appendChild(info);
      this.infoPanel = info;
    },

    setupPointerEvents() {
      this.scene.onPointerObservable.add(pointerInfo => {
        if (pointerInfo.type !== BABYLON.PointerEventTypes.POINTERPICK) return;
        const pick = pointerInfo.pickInfo;
        if (!pick?.hit || !pick.pickedMesh) return;
        const mesh = pick.pickedMesh;
        if (this.measurement.active) { this.addMeasurementPoint(pick.pickedPoint); return; }
        if (mesh.metadata?.type === 'santaCap' && mesh.metadata?.robotId) {
          this.triggerSantaCapCheer(mesh.metadata.robotId);
          this.selectRobot(mesh.metadata.robotId);
          return;
        }
        if (mesh.metadata?.robotId) { this.selectRobot(mesh.metadata.robotId); return; }
        if (mesh.metadata?.type) { this.selectObject(mesh); }
      });
    },

    triggerSantaCapCheer(robotId) {
      const r = this.robotMeshes.get(robotId);
      if (!r || !r.santaCap) return;
      r.capBounceTimer = 1.4;
      try {
        if (!this._santaCapAudio) {
          this._santaCapAudio = new Audio('assets/santa-cap-sfx.mp3');
          this._santaCapAudio.volume = 0.85;
        }
        this._santaCapAudio.currentTime = 0;
        this._santaCapAudio.play().catch(() => {});
      } catch (_) {}
    },

    buildChristmasExterior() {
      if (!this.scene) return;
      this._christmasLights = [];

      // Decorated Christmas trees on exterior grassy/perimeter areas (never on roads or docks)
      const treeCoords = [
        { x: -62, z: 62, scale: 1.15 },
        { x: 62,  z: 62, scale: 1.15 },
        { x: -64, z: 24, scale: 1.0 },
        { x: 64,  z: 24, scale: 1.0 },
        { x: -64, z: -26, scale: 1.05 },
        { x: 64,  z: -26, scale: 1.05 }
      ];

      const trunkMat = this.makeMaterial('xmas-trunk-mat', '#78350f', 0.05);
      const pineMat = this.makeMaterial('xmas-pine-mat', '#15803d', 0.12);
      const starMat = this.makeMaterial('xmas-star-mat', '#fbbf24', 0.85);
      const ornamentColors = ['#ef4444', '#fbbf24', '#38bdf8', '#22c55e'];
      const ornamentMats = ornamentColors.map((c, idx) => this.makeMaterial(`xmas-orn-${idx}`, c, 0.75));

      treeCoords.forEach((tc, idx) => {
        const tree = new BABYLON.TransformNode(`xmasTree-${idx}`, this.scene);
        tree.position.set(tc.x, 0, tc.z);
        tree.scaling.setAll(tc.scale);

        const trunk = BABYLON.MeshBuilder.CreateCylinder(`xmasTrunk-${idx}`, { diameter: 0.7, height: 1.6, tessellation: 10 }, this.scene);
        trunk.parent = tree;
        trunk.position.y = 0.8;
        trunk.material = trunkMat;

        [[2.1, 3.8, 2.2], [3.5, 3.0, 1.9], [4.7, 2.1, 1.6]].forEach(([ty, diam, h], tier) => {
          const cone = BABYLON.MeshBuilder.CreateCylinder(`xmasTier-${idx}-${tier}`, { diameterTop: 0.12, diameterBottom: diam, height: h, tessellation: 14 }, this.scene);
          cone.parent = tree;
          cone.position.y = ty;
          cone.material = pineMat;
        });

        const star = BABYLON.MeshBuilder.CreateSphere(`xmasStar-${idx}`, { diameter: 0.55, segments: 8 }, this.scene);
        star.parent = tree;
        star.position.y = 5.75;
        star.material = starMat;

        for (let o = 0; o < 6; o++) {
          const ang = (o / 6) * Math.PI * 2;
          const r = o % 2 === 0 ? 1.35 : 0.95;
          const oy = o % 2 === 0 ? 2.1 : 3.4;
          const orb = BABYLON.MeshBuilder.CreateSphere(`xmasOrb-${idx}-${o}`, { diameter: 0.32, segments: 8 }, this.scene);
          orb.parent = tree;
          orb.position.set(Math.cos(ang) * r, oy, Math.sin(ang) * r);
          orb.material = ornamentMats[(idx + o) % ornamentMats.length];
        }
      });

      // Warm festive string lights along exterior North Dock facade (Z = 48.2, Y = 8.0)
      for (let lx = -48; lx <= 48; lx += 6) {
        const bulb = BABYLON.MeshBuilder.CreateSphere(`xmasBulb-${lx}`, { diameter: 0.34, segments: 8 }, this.scene);
        bulb.position.set(lx, 8.0, 48.2);
        const mat = this.makeMaterial(`xmasBulbMat-${lx}`, ornamentColors[Math.abs(lx / 6) % ornamentColors.length], 0.85);
        bulb.material = mat;
        bulb.isPickable = false;
        this._christmasLights.push({ mat, phase: Math.abs(lx) * 0.25 });
      }
    },

    buildFallingSnow() {
      if (!this.scene) return;
      const tex = new BABYLON.DynamicTexture('snowFlakeTex', { width: 64, height: 64 }, this.scene, true);
      const tctx = tex.getContext();
      tctx.clearRect(0, 0, 64, 64);
      const grad = tctx.createRadialGradient(32, 32, 2, 32, 32, 30);
      grad.addColorStop(0, 'rgba(255, 255, 255, 0.95)');
      grad.addColorStop(0.5, 'rgba(224, 242, 254, 0.55)');
      grad.addColorStop(1, 'rgba(255, 255, 255, 0)');
      tctx.fillStyle = grad;
      tctx.fillRect(0, 0, 64, 64);
      tex.update();

      // Falling snow ONLY outside the warehouse (over yard & side lawns; fades before touching roads)
      const snowZones = [
        { name: 'snowYard', min: new BABYLON.Vector3(-82, 24, 49), max: new BABYLON.Vector3(82, 28, 92), rate: 160 },
        { name: 'snowWest', min: new BABYLON.Vector3(-82, 24, -56), max: new BABYLON.Vector3(-56, 28, 49), rate: 80 },
        { name: 'snowEast', min: new BABYLON.Vector3(56, 24, -56), max: new BABYLON.Vector3(82, 28, 49), rate: 80 }
      ];

      this._snowSystems = snowZones.map(sz => {
        const ps = new BABYLON.ParticleSystem(sz.name, 700, this.scene);
        ps.particleTexture = tex;
        ps.emitter = BABYLON.Vector3.Zero();
        ps.minEmitBox = sz.min;
        ps.maxEmitBox = sz.max;
        ps.color1 = new BABYLON.Color4(1, 1, 1, 0.85);
        ps.color2 = new BABYLON.Color4(0.88, 0.95, 1, 0.65);
        ps.colorDead = new BABYLON.Color4(1, 1, 1, 0.0);
        ps.minSize = 0.22;
        ps.maxSize = 0.48;
        ps.minLifeTime = 4.2;
        ps.maxLifeTime = 6.2;
        ps.emitRate = sz.rate;
        ps.gravity = new BABYLON.Vector3(0.25, -1.65, 0.12);
        ps.minEmitPower = 0.4;
        ps.maxEmitPower = 1.1;
        ps.start();
        return ps;
      });
    },

    updateChristmasAnimations(dt) {
      this._xmasClock = (this._xmasClock || 0) + dt;
      // Interactive Santa cap bounce & spin when clicked
      this.robotMeshes.forEach(r => {
        if (!r.santaCap) return;
        if (r.capBounceTimer > 0) {
          r.capBounceTimer = Math.max(0, r.capBounceTimer - dt);
          const p = r.capBounceTimer;
          r.santaCap.position.y = 0.80 + Math.abs(Math.sin(p * 10)) * 0.35;
          r.santaCap.rotation.y += dt * 9.0;
        } else {
          r.santaCap.position.y = 0.80;
          r.santaCap.rotation.y = Math.sin(this._xmasClock * 1.8) * 0.08;
        }
      });

      // Gentle twinkle on exterior string lights
      if (this._christmasLights) {
        this._christmasLights.forEach(item => {
          const pulse = 0.55 + 0.45 * Math.sin(this._xmasClock * 3.0 + item.phase);
          item.mat.alpha = pulse;
        });
      }
    },

    selectObject(mesh) {
      if (!mesh) return;
      if (this.selectedMesh) this.highlightLayer.removeMesh(this.selectedMesh);
      this.selectedMesh = mesh;
      this.highlightLayer.addMesh(mesh, BABYLON.Color3.FromHexString('#00e5ff'));
      if (typeof window.onDigitalTwinEntitySelected === 'function') {
        const pos = mesh.getAbsolutePosition?.() || mesh.position || BABYLON.Vector3.Zero();
        window.onDigitalTwinEntitySelected({ ...(mesh.metadata || {}), position: { x: pos.x, y: pos.y, z: pos.z } });
      }
    },

    selectRobot(robotId) {
      const r = this.robotMeshes.get(robotId);
      if (!r) return;
      if (this.selectedMesh) this.highlightLayer.removeMesh(this.selectedMesh);
      this.selectedMesh = r.body;
      this.highlightLayer.addMesh(r.body, BABYLON.Color3.FromHexString('#00ffff'));
      if (window.APP_STATE) window.APP_STATE.selectedRobotId = robotId;
      window.selectAmr?.(robotId);
      window.onDigitalTwinEntitySelected?.({ type: 'amr', id: robotId, name: robotId.toUpperCase() });
    },

    focusOnEntity(type, id) {
      if (!this.camera) return false;
      if (type === 'amr') {
        const r = this.robotMeshes.get(id);
        if (!r) return false;
        this.selectRobot(id);
        this.camera.target = new BABYLON.Vector3(r.root.position.x, 1.0, r.root.position.z);
        this.camera.radius = Math.min(this.camera.radius, 34);
        return true;
      }
      const entry = this.entityIndex.get(`${type}:${id}`);
      if (!entry) return false;
      this.selectObject(entry.mesh);
      const pos = entry.mesh.getAbsolutePosition?.() || entry.mesh.position;
      this.camera.target = new BABYLON.Vector3(pos.x, 1.5, pos.z);
      this.camera.radius = Math.min(this.camera.radius, 40);
      return true;
    },

    toggleMeasurement() {
      this.measurement.active = !this.measurement.active;
      if (this.measurement.active) {
        this.measurement.firstPoint = null;
        if (this.measurement.line) { this.measurement.line.dispose(); this.measurement.line = null; }
      }
      return this.measurement.active;
    },

    addMeasurementPoint(point) {
      if (!this.measurement.firstPoint) { this.measurement.firstPoint = point.clone(); return; }
      const p1 = this.measurement.firstPoint;
      const p2 = point.clone();
      if (this.measurement.line) this.measurement.line.dispose();
      this.measurement.line = BABYLON.MeshBuilder.CreateLines('measurementLine', { points: [p1, p2] }, this.scene);
      this.measurement.line.color = BABYLON.Color3.White();
      const dist = BABYLON.Vector3.Distance(p1, p2);
      if (this.infoPanel) {
        this.infoPanel.innerHTML = `<div class="babylon-info-title">DISTANCE</div><div class="babylon-info-row"><span>3D</span><strong>${dist.toFixed(2)} m</strong></div>`;
      }
      this.measurement.active = false;
    },

    setVisible(visible) {
      if (this.container) this.container.style.display = visible ? 'block' : 'none';
      if (this.canvas) this.canvas.style.display = visible ? 'block' : 'none';
      if (visible) this.resize();
    },

    startStateWatcher() {
      if (this._stateTimer) clearInterval(this._stateTimer);
      this._stateTimer = setInterval(() => {
        try {
          if (!window.APP_STATE) return;
          const is3D = String(window.APP_STATE.viewMode).toUpperCase() === '3D';
          this.setVisible(is3D);
          if (window.APP_STATE.robots) this.updateRobots(window.APP_STATE.robots);
          const now = Date.now();
          if (is3D && now - (this.lastLayerUpdate || 0) > 700) {
            this.lastLayerUpdate = now;
            this.syncOrderMarkers();
            if (this.pickDensityVisible) this.updatePickDensityLayer();
            if (this.congestionVisible) this.updateCongestionLayer();
          }
        } catch (_) {}
      }, 120);
    },

    resize() {
      if (this.engine) this.engine.resize();
    },

    dispose() {
      if (this._stateTimer) clearInterval(this._stateTimer);
      if (this._onResize) window.removeEventListener('resize', this._onResize);
      if (this.engine) { this.engine.stopRenderLoop(); this.engine.dispose(); }
      this.engine = null;
      this.scene = null;
      this.initialized = false;
    }
  };

  window.Warehouse3D = Warehouse3D;
})();
