/**
 * ==============================================================================
 * AM-CORD AI | Interactive User Guide & Operational Efficiency Center
 * Powers interactive diagrams, Chart.js analytics, path-planning demo,
 * onboarding tracker, search, and synchronized Dark/Light theme updates.
 * ==============================================================================
 */
(function () {
  'use strict';

  const ONBOARD_KEY = 'amcord-ug-onboarding';
  let charts = {};

  function getThemeColors() {
    const isLight = document.documentElement.getAttribute('data-theme') === 'light';
    return {
      isLight,
      text: isLight ? '#0f172a' : '#e2e8f0',
      muted: isLight ? '#475569' : '#94a3b8',
      grid: isLight ? 'rgba(15, 23, 42, 0.08)' : 'rgba(148, 163, 184, 0.14)',
      surface: isLight ? '#f8fafc' : '#0a1724'
    };
  }

  // ---------------------------------------------------------------------------
  // 1. READING PROGRESS & SIDEBAR SCROLL SPY + PREV/NEXT
  // ---------------------------------------------------------------------------
  function initNavigation() {
    const sections = Array.from(document.querySelectorAll('.ug-section'));
    const navLinks = Array.from(document.querySelectorAll('#ug-sidebar-nav .ug-nav-link'));
    const progressFill = document.getElementById('ug-progress-fill');

    function updateScrollState() {
      const docHeight = document.documentElement.scrollHeight - window.innerHeight;
      const pct = docHeight > 0 ? Math.min(100, Math.max(0, (window.scrollY / docHeight) * 100)) : 0;
      if (progressFill) progressFill.style.width = `${pct.toFixed(1)}%`;

      let currentId = sections[0]?.id;
      for (const sec of sections) {
        if (sec.classList.contains('ug-hidden-by-search')) continue;
        const rect = sec.getBoundingClientRect();
        if (rect.top <= 160) currentId = sec.id;
      }
      navLinks.forEach(link => {
        link.classList.toggle('active', link.getAttribute('href') === `#${currentId}`);
      });
    }

    window.addEventListener('scroll', updateScrollState, { passive: true });
    updateScrollState();

    const prevBtn = document.getElementById('ug-prev-sec');
    const nextBtn = document.getElementById('ug-next-sec');
    function jumpSection(delta) {
      const visible = sections.filter(s => !s.classList.contains('ug-hidden-by-search'));
      const activeIdx = visible.findIndex(s => {
        const link = document.querySelector(`#ug-sidebar-nav a[href="#${s.id}"]`);
        return link && link.classList.contains('active');
      });
      const nextIdx = Math.max(0, Math.min(visible.length - 1, (activeIdx === -1 ? 0 : activeIdx) + delta));
      visible[nextIdx]?.scrollIntoView({ behavior: 'smooth', block: 'start' });
    }
    prevBtn?.addEventListener('click', () => jumpSection(-1));
    nextBtn?.addEventListener('click', () => jumpSection(1));
  }

  // ---------------------------------------------------------------------------
  // 2. SEARCH & FAQ FILTER
  // ---------------------------------------------------------------------------
  function initSearch() {
    const input = document.getElementById('ug-search-input');
    const clearBtn = document.getElementById('ug-search-clear');
    const sections = Array.from(document.querySelectorAll('.ug-section'));

    function applySearch() {
      const q = (input?.value || '').trim().toLowerCase();
      if (clearBtn) clearBtn.style.display = q ? 'block' : 'none';
      sections.forEach(sec => {
        if (!q) {
          sec.classList.remove('ug-hidden-by-search');
          return;
        }
        const hay = `${sec.textContent} ${sec.dataset.searchTerms || ''}`.toLowerCase();
        sec.classList.toggle('ug-hidden-by-search', !hay.includes(q));
      });
    }

    input?.addEventListener('input', applySearch);
    clearBtn?.addEventListener('click', () => {
      if (input) input.value = '';
      applySearch();
    });

    const faqFilter = document.getElementById('ug-faq-filter');
    const faqItems = Array.from(document.querySelectorAll('.ug-faq-item'));
    faqFilter?.addEventListener('input', () => {
      const q = faqFilter.value.trim().toLowerCase();
      faqItems.forEach(item => {
        const match = !q || item.textContent.toLowerCase().includes(q);
        item.classList.toggle('ug-hidden', !match);
        if (q && match) item.open = true;
      });
    });
  }

  // ---------------------------------------------------------------------------
  // 3. ONBOARDING STEP TRACKER
  // ---------------------------------------------------------------------------
  function initOnboarding() {
    const cards = Array.from(document.querySelectorAll('.ug-step-card'));
    const pctEl = document.getElementById('ug-onboard-pct');
    const barEl = document.getElementById('ug-onboard-bar');
    let completed = new Set();

    try {
      const saved = JSON.parse(localStorage.getItem(ONBOARD_KEY) || '[]');
      if (Array.isArray(saved)) completed = new Set(saved);
    } catch (_) {}

    function render() {
      cards.forEach(c => {
        c.classList.toggle('completed', completed.has(c.dataset.step));
      });
      const pct = Math.round((completed.size / cards.length) * 100);
      if (pctEl) pctEl.textContent = `${pct}%`;
      if (barEl) barEl.style.width = `${pct}%`;
    }

    cards.forEach(card => {
      card.addEventListener('click', () => {
        const id = card.dataset.step;
        if (completed.has(id)) completed.delete(id);
        else completed.add(id);
        try {
          localStorage.setItem(ONBOARD_KEY, JSON.stringify(Array.from(completed)));
        } catch (_) {}
        render();
      });
    });
    render();
  }

  // ---------------------------------------------------------------------------
  // 4. DASHBOARD COMPONENT INSPECTOR
  // ---------------------------------------------------------------------------
  const DASH_COMPONENTS = {
    fleet: {
      represents: 'Live AMR count (e.g., 4/4), individual robot cards, battery %, coordinates, velocity, and Active / Idle / Charging states.',
      matters: 'Shows immediately whether your fleet has idle capacity or robots blocked/charging.',
      interpret: 'Cyan/Green/Amber/Purple badges identify robot_1–robot_4. Healthy battery stays above 25%; low battery triggers charging on PAD_1–PAD_4.',
      action: 'Click a robot card to focus the 3D camera on it and inspect its current assignment and health.',
      efficiency: 'Prevents unnoticed idle capacity and catches charging bottlenecks before order waves stall.'
    },
    tasks: {
      represents: 'Active and queued warehouse tasks with pickup/dropoff coordinates, CBBA auction status, winning robot, and dwell timers.',
      matters: 'Connects customer/warehouse orders directly to autonomous robot execution.',
      interpret: 'CBBA_AUCTION means robots are bidding; IN_PROGRESS tracks pickup, transit, and dropoff dwell phases.',
      action: 'Create new tasks via the modal, inspect Task JSON schemas, or click ⬆ P100 to boost urgent priority.',
      efficiency: 'Ensures high-priority outbound orders win immediate robot allocation.'
    },
    visual: {
      represents: 'Babylon.js 3D Warehouse Digital Twin and top-down Live Map across the 108m × 96m facility and 172m × 152m yard.',
      matters: 'Gives spatial awareness of racks, corridors, forklifts, pickers, docks, and moving AMRs.',
      interpret: 'Color-coded paths show planned trajectories; heatmap overlays highlight high-traffic aisles.',
      action: 'Orbit/zoom the 3D scene, toggle layer visibility chips, or click any rack, dock, or robot.',
      efficiency: 'Makes aisle congestion and dock bottlenecks visible in seconds.'
    },
    events: {
      represents: 'Real-time multi-agent decision stream for CBBA_AUCTION, WHCA_ROUTING, CORRIDOR_MUTEX, and SAFETY_ALERT.',
      matters: 'Explains why a robot chose a path, yielded in an aisle, or paused.',
      interpret: 'Filter by FLEET, ORDERS, or SAFETY to isolate coordination grants (Lamport clocks) or safety stops.',
      action: 'Use filtered logs to verify quorum consensus and diagnose blocked corridors.',
      efficiency: 'Eliminates guesswork when investigating slow tasks or yielding behavior.'
    },
    analytics: {
      represents: 'Dedicated Statistics and Reports tabs summarizing throughput, task completion rate, mean turns, and fleet KPIs.',
      matters: 'Turns raw telemetry into shift-level performance trends.',
      interpret: 'Rising turn counts or queue depth indicate suboptimal routing or insufficient robot availability.',
      action: 'Review Reports after each shift or wave to adjust staging zones and task batching.',
      efficiency: 'Supports data-driven staffing and dock scheduling decisions.'
    },
    controls: {
      represents: 'Navbar Play, Pause, Restart, Speed toggles (1x, 2x, 5x, 10x), Theme Toggle, and global E-Stop.',
      matters: 'Gives operators instant control over simulation playback and emergency safety.',
      interpret: 'SIMULATION: LIVE badge turns paused or emergency when halted.',
      action: 'Speed up simulation to test long shifts, or press E-Stop to halt all AMRs immediately.',
      efficiency: 'Enables safe scenario testing before applying operational changes on the floor.'
    }
  };

  function initDashboardInspector() {
    const tabs = Array.from(document.querySelectorAll('#ug-comp-tabs .ug-tab-btn'));
    const detailEl = document.getElementById('ug-comp-detail');

    function render(key) {
      const d = DASH_COMPONENTS[key];
      if (!d || !detailEl) return;
      detailEl.innerHTML = `
        <div class="ug-detail-item"><strong>1. What It Represents</strong><span>${d.represents}</span></div>
        <div class="ug-detail-item"><strong>2. Why It Matters</strong><span>${d.matters}</span></div>
        <div class="ug-detail-item"><strong>3. How to Interpret</strong><span>${d.interpret}</span></div>
        <div class="ug-detail-item"><strong>4. Action You Can Take</strong><span>${d.action}</span></div>
        <div class="ug-detail-item"><strong>5. Efficiency Impact</strong><span>${d.efficiency}</span></div>
      `;
    }

    tabs.forEach(btn => {
      btn.addEventListener('click', () => {
        tabs.forEach(t => t.classList.remove('active'));
        btn.classList.add('active');
        render(btn.dataset.comp);
      });
    });
    render('fleet');
  }

  // ---------------------------------------------------------------------------
  // 5. INTERACTIVE 10-ZONE DIGITAL TWIN MAP
  // ---------------------------------------------------------------------------
  const ZONE_DETAILS = {
    ZONE_INBOUND: { equip: 'Pallet trucks (PT-01, PT-02), QC scanners, picker PK-07', ops: 'Unloading, barcode verification, putaway staging', opt: 'Routes incoming pallets directly to Bulk or High-Density racks with minimal cross-traffic.' },
    ZONE_BULK: { equip: 'Wide-span racks, Forklift FLT-03', ops: 'Heavy reserve pallet storage and replenishment', opt: 'Balances overflow inventory so high-velocity picking aisles stay uncluttered.' },
    ZONE_HDPALLET: { equip: '4-level selective racks (32 bays), Forklifts FLT-01 & FLT-02, Pickers PK-01 & PK-02', ops: 'High-density SKU storage & forward pick replenishment', opt: 'Separates wide forklift aisles from AMR core lanes to prevent interference.' },
    ZONE_PICKING: { equip: '4 Core AMRs (robot_1–robot_4), Pickers PK-03 & PK-04, 4 main corridors', ops: 'Goods-to-person shelf retrieval inside [-22.5, 22.5] × [-30, 30]', opt: 'CBBA + WHCA* + Lamport Mutex minimize empty travel and intersection waits.' },
    ZONE_SORTING: { equip: 'Sortation buffers, Picker PK-05', ops: 'Order tote consolidation by route and dock bay', opt: 'Smooths handoff between AMR picking waves and packing stations.' },
    ZONE_PACKING: { equip: 'Sealing stations, Pallet truck PT-03, Picker PK-06', ops: 'Carton packing, labeling, and stretch-wrapping', opt: 'Prevents upstream picking backlogs by matching pack throughput to staging capacity.' },
    ZONE_OUTBOUND: { equip: 'Marshaling lanes, Forklift FLT-04, PT-04, Picker PK-08', ops: 'Pre-load staging behind dock doors', opt: 'Pre-stages pallets before truck arrival to slash dock turnaround time.' },
    ZONE_DOCKS: { equip: '8 dock bays (Dock 01–08) with levellers & seals', ops: 'Inbound unloading & outbound trailer loading', opt: 'Highlights occupied vs. available bays (Cross-Dock, Express, Reefer) in real time.' },
    ZONE_CHARGING: { equip: '4 inductive fast-charging pads (PAD_1–PAD_4)', ops: 'Autonomous docking & recharge cycles', opt: 'Staggers charging so fleet availability stays high during peak order waves.' },
    ZONE_YARD: { equip: 'Entry/exit gates, circulation road, 7 parking stalls, Trucks TRK-01–06', ops: 'Trailer arrival, waiting, and dock approach', opt: 'Synchronizes yard truck readiness with Outbound Staging.' }
  };

  function initZoneMap() {
    const rects = Array.from(document.querySelectorAll('#ug-zone-svg .ug-zone-rect'));
    const infoEl = document.getElementById('ug-zone-info');
    const masterZones = window.WAREHOUSE_MASTERPLAN?.zones || [];

    function render(zoneId) {
      const z = masterZones.find(item => item.id === zoneId) || { id: zoneId, code: '', name: zoneId, role: '', capacity: '' };
      const extra = ZONE_DETAILS[zoneId] || { equip: 'Warehouse equipment', ops: 'Standard operations', opt: 'Coordinated via AM-CORD AI' };
      if (!infoEl) return;
      infoEl.innerHTML = `
        <span class="ug-sec-eyebrow">${z.code || 'ZONE'} · ${z.capacity || 'Active'}</span>
        <h3 style="margin-bottom: 10px;">${z.name}</h3>
        <p style="margin-bottom: 8px;"><strong>Purpose:</strong> ${z.role}</p>
        <p style="margin-bottom: 8px;"><strong>Equipment &amp; Staff:</strong> ${extra.equip}</p>
        <p style="margin-bottom: 8px;"><strong>Typical Activities:</strong> ${extra.ops}</p>
        <p><strong>How AM-CORD AI Optimizes It:</strong> ${extra.opt}</p>
      `;
    }

    rects.forEach(r => {
      r.addEventListener('click', () => {
        rects.forEach(item => item.classList.remove('active'));
        r.classList.add('active');
        render(r.dataset.zone);
      });
    });
    render('ZONE_PICKING');
  }

  // ---------------------------------------------------------------------------
  // 6. ROBOT & TASK LIFECYCLE DIAGRAMS
  // ---------------------------------------------------------------------------
  function initLifecycles() {
    const rData = {
      idle: '<strong>Idle:</strong> The AMR is parked or cruising on standby with healthy battery (&gt;25%) and listening for <code>TaskAnnouncement</code> broadcasts.',
      assigned: '<strong>Task Assigned:</strong> The AMR submitted the lowest marginal-cost CBBA bid and achieved peer consensus to claim the task.',
      navigation: '<strong>Navigation:</strong> <code>whca_planner_node</code> computes a 4D space-time route, reserving corridor slots via <code>reservation_manager_node</code> and <code>corridor_mutex_node</code>.',
      execution: '<strong>Task Execution:</strong> The AMR arrives at pickup/dropoff racks, completes its configured dwell timer, and updates <code>TaskExecutionStatus</code>.',
      completion: '<strong>Completion → Idle:</strong> Delivery is logged to telemetry, reservations are released, and the AMR returns to Idle (or routes to Charging if battery is low).'
    };
    const rBtns = Array.from(document.querySelectorAll('#ug-robot-lifecycle-bar .ug-life-node'));
    const rBox = document.getElementById('ug-robot-lifecycle-detail');
    rBtns.forEach(b => b.addEventListener('click', () => {
      rBtns.forEach(x => x.classList.remove('active'));
      b.classList.add('active');
      if (rBox) rBox.innerHTML = `<p>${rData[b.dataset.rstate]}</p>`;
    }));
    if (rBox) rBox.innerHTML = `<p>${rData.idle}</p>`;

    const tData = {
      created: '<strong>Created:</strong> Generated by an operator in the Dashboard (<em>Create Task</em> modal) or by <code>task_scenario_node</code> / <code>random_task_generator_node</code>.',
      queued: '<strong>Queued (Announced):</strong> Broadcast on <code>/fleet/task_announcement</code> with pickup/dropoff coordinates, priority, and dwell times.',
      assigned: '<strong>Assigned (CBBA Winner):</strong> Robots exchange bids and reach consensus without a central bottleneck. Urgent tasks can be boosted to <code>P100</code>.',
      progress: '<strong>In Progress:</strong> The winning AMR navigates to pickup, dwells for loading, transits to dropoff, and dwells for unloading.',
      completed: '<strong>Completed:</strong> Finalized in telemetry, incrementing shift fulfillment KPIs and freeing the AMR for the next auction.'
    };
    const tBtns = Array.from(document.querySelectorAll('#ug-task-lifecycle-bar .ug-life-node'));
    const tBox = document.getElementById('ug-task-lifecycle-detail');
    tBtns.forEach(b => b.addEventListener('click', () => {
      tBtns.forEach(x => x.classList.remove('active'));
      b.classList.add('active');
      if (tBox) tBox.innerHTML = `<p>${tData[b.dataset.tstate]}</p>`;
    }));
    if (tBox) tBox.innerHTML = `<p>${tData.created}</p>`;
  }

  // ---------------------------------------------------------------------------
  // 7. INTERACTIVE PATH PLANNING & OBSTACLE REROUTE DEMO
  // ---------------------------------------------------------------------------
  let obstacleActive = false;
  function drawPathDemo() {
    const canvas = document.getElementById('ug-path-canvas');
    const expEl = document.getElementById('ug-path-explanation');
    const robotSel = document.getElementById('ug-path-robot');
    const destSel = document.getElementById('ug-path-dest');
    if (!canvas || !expEl) return;

    const ctx = canvas.getContext('2d');
    const colors = getThemeColors();
    const w = canvas.width;
    const h = canvas.height;

    const robotColors = { robot_1: '#06b6d4', robot_2: '#10b981', robot_3: '#f59e0b', robot_4: '#a855f7' };
    const starts = { robot_1: { x: 75, y: 210 }, robot_2: { x: 75, y: 155 }, robot_3: { x: 110, y: 210 }, robot_4: { x: 110, y: 95 } };
    const dests = {
      rack_ne: { label: 'RACK_EAST_NORTH_24', x: 395, y: 55 },
      rack_nw: { label: 'RACK_WEST_NORTH_12', x: 145, y: 55 },
      dock_04: { label: 'DOCK_04 (Outbound A)', x: 345, y: 225 },
      pad_2: { label: 'PAD_2 (Charging)', x: 230, y: 230 }
    };

    const rId = robotSel?.value || 'robot_1';
    const dKey = destSel?.value || 'rack_ne';
    const start = starts[rId];
    const dest = dests[dKey];
    const rCol = robotColors[rId];

    // Background & grid
    ctx.fillStyle = colors.isLight ? '#f1f5f9' : '#071522';
    ctx.fillRect(0, 0, w, h);
    ctx.strokeStyle = colors.grid;
    ctx.lineWidth = 1;
    for (let x = 20; x < w; x += 30) { ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, h); ctx.stroke(); }
    for (let y = 20; y < h; y += 30) { ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(w, y); ctx.stroke(); }

    // Warehouse rack blocks
    ctx.fillStyle = colors.isLight ? '#cbd5e1' : '#1e293b';
    [[140, 95, 55, 42], [255, 95, 55, 42], [140, 160, 55, 42], [255, 160, 55, 42]].forEach(([rx, ry, rw, rh]) => {
      ctx.fillRect(rx, ry, rw, rh);
    });

    // Primary vs Rerouted WHCA* Path
    const midX = 225;
    const obsPt = { x: midX, y: 145 };

    ctx.lineWidth = 3.5;
    ctx.strokeStyle = rCol;
    ctx.setLineDash([7, 5]);
    ctx.beginPath();
    ctx.moveTo(start.x, start.y);
    if (!obstacleActive) {
      ctx.lineTo(midX, start.y);
      ctx.lineTo(midX, dest.y);
      ctx.lineTo(dest.x, dest.y);
    } else {
      const detourX = 330;
      ctx.lineTo(midX, start.y);
      ctx.lineTo(midX, 215);
      ctx.lineTo(detourX, 215);
      ctx.lineTo(detourX, dest.y);
      ctx.lineTo(dest.x, dest.y);
    }
    ctx.stroke();
    ctx.setLineDash([]);

    // Simulated obstacle
    if (obstacleActive) {
      ctx.fillStyle = '#ef4444';
      ctx.beginPath();
      ctx.arc(obsPt.x, obsPt.y, 11, 0, Math.PI * 2);
      ctx.fill();
      ctx.fillStyle = '#ffffff';
      ctx.font = 'bold 11px Inter, sans-serif';
      ctx.textAlign = 'center';
      ctx.fillText('!', obsPt.x, obsPt.y + 4);
    }

    // Start & Destination markers
    ctx.fillStyle = rCol;
    ctx.beginPath(); ctx.arc(start.x, start.y, 9, 0, Math.PI * 2); ctx.fill();
    ctx.fillStyle = '#22c55e';
    ctx.beginPath(); ctx.arc(dest.x, dest.y, 8, 0, Math.PI * 2); ctx.fill();

    ctx.fillStyle = colors.text;
    ctx.font = '600 11px JetBrains Mono, monospace';
    ctx.textAlign = 'left';
    ctx.fillText(rId, start.x - 16, start.y + 20);
    ctx.fillText(dest.label, Math.min(dest.x - 20, w - 135), dest.y - 12);

    expEl.innerHTML = obstacleActive
      ? `<h3><i class="fa-solid fa-route"></i> Dynamic Reroute Active</h3>
         <p style="margin-bottom:8px;"><strong>Simulated Obstacle Detected:</strong> Main corridor blocked at <code>MC-CENTER</code>. <code>blockage_detector_node</code> shares a TTL-bound map update with peers.</p>
         <p><strong>Why the Alternate Route Works:</strong> <code>whca_planner_node</code> computes a collision-free detour via the east cross-aisle while <code>orca_node</code> maintains safe separation from nearby AMRs.</p>`
      : `<h3><i class="fa-solid fa-route"></i> Nominal WHCA* Space-Time Route</h3>
         <p style="margin-bottom:8px;"><strong>Selected:</strong> <code>${rId}</code> → <code>${dest.label}</code>.</p>
         <p><strong>How It Coordinates:</strong> <code>whca_planner_node</code> reserves time-stepped cells along the shortest corridor and acquires a Lamport Mutex grant before entering single-lane segments. Click <strong>Toggle Simulated Obstacle</strong> to test rerouting.</p>`;
  }

  function initPathDemo() {
    document.getElementById('ug-path-robot')?.addEventListener('change', drawPathDemo);
    document.getElementById('ug-path-dest')?.addEventListener('change', drawPathDemo);
    document.getElementById('ug-toggle-obstacle-btn')?.addEventListener('click', () => {
      obstacleActive = !obstacleActive;
      drawPathDemo();
    });
    drawPathDemo();
  }

  // ---------------------------------------------------------------------------
  // 8. CHART.JS ANALYTICS & EFFICIENCY CALCULATOR
  // ---------------------------------------------------------------------------
  function renderCharts() {
    if (typeof Chart === 'undefined') return;
    const c = getThemeColors();

    Object.values(charts).forEach(ch => ch?.destroy());
    charts = {};

    const commonOpts = {
      responsive: true,
      maintainAspectRatio: false,
      plugins: { legend: { labels: { color: c.text, font: { size: 11 } } } },
      scales: {
        x: { ticks: { color: c.muted }, grid: { color: c.grid } },
        y: { ticks: { color: c.muted }, grid: { color: c.grid } }
      }
    };

    const utilCanvas = document.getElementById('ug-chart-fleet-util');
    if (utilCanvas) {
      charts.util = new Chart(utilCanvas, {
        type: 'doughnut',
        data: {
          labels: ['Active Task Execution (64%)', 'Idle Standby (20%)', 'Charging (12%)', 'Yield / Hold (4%)'],
          datasets: [{ data: [64, 20, 12, 4], backgroundColor: ['#06b6d4', '#3b82f6', '#10b981', '#f59e0b'], borderWidth: 0 }]
        },
        options: { responsive: true, maintainAspectRatio: false, plugins: { legend: { position: 'bottom', labels: { color: c.text, font: { size: 11 } } } } }
      });
    }

    const ordersCanvas = document.getElementById('ug-chart-orders');
    if (ordersCanvas) {
      charts.orders = new Chart(ordersCanvas, {
        type: 'bar',
        data: {
          labels: ['08:00', '09:00', '10:00', '11:00', '12:00', '13:00'],
          datasets: [
            { label: 'Orders Received', data: [42, 58, 65, 52, 48, 60], backgroundColor: 'rgba(59, 130, 246, 0.7)' },
            { label: 'Orders Fulfilled', data: [40, 54, 61, 55, 50, 58], backgroundColor: 'rgba(16, 185, 129, 0.8)' }
          ]
        },
        options: commonOpts
      });
    }

    const thruCanvas = document.getElementById('ug-chart-throughput');
    if (thruCanvas) {
      charts.thru = new Chart(thruCanvas, {
        type: 'line',
        data: {
          labels: ['08:00', '09:00', '10:00', '11:00', '12:00', '13:00'],
          datasets: [
            { label: 'Throughput (tasks/hr)', data: [44, 52, 49, 57, 54, 59], borderColor: '#06b6d4', tension: 0.35, fill: false },
            { label: 'Congestion Index (%)', data: [12, 18, 34, 15, 19, 14], borderColor: '#f59e0b', tension: 0.35, fill: false }
          ]
        },
        options: commonOpts
      });
    }
  }

  function initCalculator() {
    const ids = ['calc-amrs', 'calc-tasks-hr', 'calc-time-min', 'calc-hours', 'calc-active-tasks'];
    const outEl = document.getElementById('ug-calc-results');

    function update() {
      const amrs = Math.max(1, Number(document.getElementById('calc-amrs')?.value || 4));
      const tph = Math.max(1, Number(document.getElementById('calc-tasks-hr')?.value || 14));
      const tMin = Math.max(0.5, Number(document.getElementById('calc-time-min')?.value || 3.5));
      const hrs = Math.max(1, Number(document.getElementById('calc-hours')?.value || 8));
      const target = Math.max(1, Number(document.getElementById('calc-active-tasks')?.value || 380));

      const theoreticalByTime = Math.floor((60 / tMin) * amrs * hrs);
      const plannedCapacity = Math.min(theoreticalByTime, Math.floor(amrs * tph * hrs));
      const loadPct = Math.min(200, Math.round((target / Math.max(1, plannedCapacity)) * 100));
      const status = loadPct <= 85 ? 'Healthy Margin' : loadPct <= 100 ? 'Near Peak' : 'Over Capacity';

      if (outEl) {
        outEl.innerHTML = `
          <div class="ug-kpi-tile"><span>Est. Shift Capacity</span><strong>${plannedCapacity} tasks</strong></div>
          <div class="ug-kpi-tile"><span>Est. Fleet Load</span><strong>${loadPct}%</strong></div>
          <div class="ug-kpi-tile"><span>Target Coverage</span><strong>${status}</strong></div>
        `;
      }
    }

    ids.forEach(id => document.getElementById(id)?.addEventListener('input', update));
    update();
  }

  // ---------------------------------------------------------------------------
  // INIT
  // ---------------------------------------------------------------------------
  document.addEventListener('DOMContentLoaded', () => {
    if (window.ThemeManager && typeof window.ThemeManager.init === 'function') {
      window.ThemeManager.init();
      window.ThemeManager.onChange(() => {
        drawPathDemo();
        renderCharts();
      });
    }
    initNavigation();
    initSearch();
    initOnboarding();
    initDashboardInspector();
    initZoneMap();
    initLifecycles();
    initPathDemo();
    renderCharts();
    initCalculator();
  });
})();
