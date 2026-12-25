(() => {
  const STORAGE_KEY = "voxel_game_dashboard_v1";
  const DATA_VERSION = window.DEFAULT_DATA_VERSION || 1;
  const NODE_W = 232;

  const CATEGORY_META = {
    wood:  { color: "#c48d53", label: "Survival / Primitive" },
    agri:  { color: "#e3cf63", label: "Agriculture & Food" },
    build: { color: "#6ec6a8", label: "Building" },
    ore:   { color: "#e09f4a", label: "Copper / Tin / Bronze" },
    iron:  { color: "#8eb4db", label: "Iron & Steel" },
    rare:  { color: "#b98eff", label: "Rare Metals" },
    chem:  { color: "#8fe36a", label: "Chemistry (Dr. Stone)" },
    mech:  { color: "#d9b77a", label: "Gears & Mechanics" },
    elec:  { color: "#5ad1ff", label: "Electricity" },
    sci:   { color: "#ff8fb3", label: "Science & Medicine" }
  };
  const catColor = c => (CATEGORY_META[c] || { color: "#ffffff" }).color;

  const clone = v => JSON.parse(JSON.stringify(v));
  const uid = prefix => `${prefix}-${Date.now().toString(36)}-${Math.random().toString(36).slice(2, 6)}`;

  function escapeHtml(str) {
    return String(str ?? "").replace(/[&<>"']/g, ch => ({
      "&": "&amp;", "<": "&lt;", ">": "&gt;", "\"": "&quot;", "'": "&#39;"
    }[ch]));
  }

  function defaults() {
    return {
      version: DATA_VERSION,
      progress: clone(window.DEFAULT_PROGRESS_ITEMS),
      tech: clone(window.DEFAULT_TECH_TREE)
    };
  }

  let migrated = false;
  function loadState() {
    try {
      const raw = localStorage.getItem(STORAGE_KEY);
      if (raw) {
        const parsed = JSON.parse(raw);
        if (Array.isArray(parsed.progress) && parsed.tech && Array.isArray(parsed.tech.nodes)) {
          if (parsed.version !== DATA_VERSION) {
            // Keep user's progress edits, append newly added default items, upgrade the tech tree
            const known = new Set(parsed.progress.map(p => p.id));
            window.DEFAULT_PROGRESS_ITEMS.forEach(p => {
              if (!known.has(p.id)) parsed.progress.push(clone(p));
            });
            parsed.tech = clone(window.DEFAULT_TECH_TREE);
            parsed.version = DATA_VERSION;
            migrated = true;
          }
          return parsed;
        }
      }
    } catch (_) {}
    return defaults();
  }

  let state = loadState();
  function saveState() {
    try {
      state.version = DATA_VERSION;
      localStorage.setItem(STORAGE_KEY, JSON.stringify(state));
    } catch (_) {}
  }
  saveState();

  let toastTimer = null;
  function showToast(msg) {
    const el = document.getElementById("toast");
    el.textContent = msg;
    el.classList.add("show");
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => el.classList.remove("show"), 2000);
  }

  const statusLabel = s => (s === "done" ? "Done" : s === "wip" ? "In Progress" : "Planned");
  const nextStatus = s => (s === "plan" ? "wip" : s === "wip" ? "done" : "plan");

  // ===================== TABS =====================
  let activeTab = "progress";
  let techFittedOnce = false;
  document.querySelectorAll(".tab").forEach(btn => {
    btn.addEventListener("click", () => {
      activeTab = btn.dataset.tab;
      document.querySelectorAll(".tab").forEach(b => b.classList.toggle("active", b === btn));
      document.querySelectorAll(".view").forEach(v => v.classList.remove("active"));
      document.getElementById(`view-${activeTab}`).classList.add("active");
      if (activeTab === "tech") {
        renderTechTree();
        if (!techFittedOnce) {
          techFittedOnce = true;
          requestAnimationFrame(fitAll);
        }
      }
    });
  });

  // ===================== PROGRESS HUB =====================
  let selectedCategory = "All";
  let searchQuery = "";

  function renderProgress() {
    const items = state.progress;
    const total = items.length;
    const done = items.filter(i => i.status === "done").length;
    const wip = items.filter(i => i.status === "wip").length;
    const plan = items.filter(i => i.status === "plan").length;
    const pct = total ? Math.round((done / total) * 100) : 0;
    const techDone = state.tech.nodes.filter(n => n.status === "done").length;
    const techPct = state.tech.nodes.length ? Math.round((techDone / state.tech.nodes.length) * 100) : 0;

    document.getElementById("kpi-row").innerHTML = `
      <div class="kpi"><div class="label">Total Systems</div><div class="value">${total}</div></div>
      <div class="kpi">
        <div class="label">Completed</div>
        <div class="value" style="color:var(--done)">${done} <span style="font-size:14px;color:var(--muted)">(${pct}%)</span></div>
        <div class="bar"><span style="width:${pct}%"></span></div>
      </div>
      <div class="kpi"><div class="label">In Progress</div><div class="value" style="color:var(--wip)">${wip}</div></div>
      <div class="kpi"><div class="label">Planned</div><div class="value" style="color:var(--plan)">${plan}</div></div>
      <div class="kpi">
        <div class="label">Tech Tree Unlocked</div>
        <div class="value">${techDone}<span style="font-size:14px;color:var(--muted)"> / ${state.tech.nodes.length}</span></div>
        <div class="bar"><span style="width:${techPct}%; background:#8fe36a"></span></div>
      </div>
    `;

    const cats = ["All", ...new Set(items.map(i => i.category))];
    const filterEl = document.getElementById("category-filters");
    filterEl.innerHTML = "";
    cats.forEach(cat => {
      const b = document.createElement("button");
      b.className = `pill ${selectedCategory === cat ? "active" : ""}`;
      b.textContent = cat;
      b.onclick = () => { selectedCategory = cat; renderProgress(); };
      filterEl.appendChild(b);
    });

    const q = searchQuery.trim().toLowerCase();
    const filtered = items.filter(item => {
      if (selectedCategory !== "All" && item.category !== selectedCategory) return false;
      if (!q) return true;
      const hay = `${item.title} ${item.desc} ${item.category} ${(item.files || []).join(" ")}`.toLowerCase();
      return hay.includes(q);
    });

    const grid = document.getElementById("progress-grid");
    grid.innerHTML = "";
    filtered.forEach(item => {
      const card = document.createElement("article");
      card.className = "sys-card";
      card.innerHTML = `
        <div class="sys-top">
          <div>
            <div class="sys-title">${escapeHtml(item.title)}</div>
            <div class="sys-cat">${escapeHtml(item.category)}</div>
          </div>
          <span class="status-badge status-${item.status}" title="คลิกเพื่อเปลี่ยนสถานะ">${statusLabel(item.status)}</span>
        </div>
        <div class="sys-desc">${escapeHtml(item.desc)}</div>
        <div class="sys-files">${(item.files || []).map(f => `<span class="file-chip">${escapeHtml(f)}</span>`).join("")}</div>
        <div class="sys-footer">
          <span>คลิกป้ายสถานะเพื่ออัปเดต</span>
          <button data-del="1">ลบ</button>
        </div>
      `;
      card.querySelector(".status-badge").onclick = () => {
        item.status = nextStatus(item.status);
        saveState();
        renderProgress();
      };
      card.querySelector("[data-del]").onclick = () => {
        state.progress = state.progress.filter(x => x.id !== item.id);
        saveState();
        renderProgress();
      };
      grid.appendChild(card);
    });
  }

  document.getElementById("progress-search").addEventListener("input", e => {
    searchQuery = e.target.value;
    renderProgress();
  });

  const modal = document.getElementById("modal-progress");
  document.getElementById("btn-add-progress").onclick = () => modal.classList.add("open");
  document.getElementById("mp-cancel").onclick = () => modal.classList.remove("open");
  modal.addEventListener("click", e => { if (e.target === modal) modal.classList.remove("open"); });
  document.getElementById("mp-save").onclick = () => {
    const title = document.getElementById("mp-title").value.trim();
    if (!title) return;
    const filesRaw = document.getElementById("mp-files").value.trim();
    state.progress.unshift({
      id: uid("p"),
      title,
      category: document.getElementById("mp-category").value,
      status: document.getElementById("mp-status").value,
      desc: document.getElementById("mp-desc").value.trim() || "—",
      files: filesRaw ? filesRaw.split(",").map(s => s.trim()).filter(Boolean) : []
    });
    ["mp-title", "mp-desc", "mp-files"].forEach(id => { document.getElementById(id).value = ""; });
    modal.classList.remove("open");
    saveState();
    renderProgress();
    showToast("เพิ่มรายการแล้ว");
  };

  // ===================== TECH TREE NODE EDITOR =====================
  const canvasWrap = document.getElementById("canvas-wrap");
  const viewport = document.getElementById("viewport");
  const erasLayer = document.getElementById("eras-layer");
  const groupsLayer = document.getElementById("groups-layer");
  const nodesLayer = document.getElementById("nodes-layer");
  const edgesSvg = document.getElementById("edges");
  const inspectorContent = document.getElementById("inspector-content");
  const zoomLabel = document.getElementById("zoom-label");
  const btnToggleGroups = document.getElementById("btn-toggle-groups");

  let cam = { x: 30, y: 30, zoom: 0.62 };
  let selectedNodeId = null;
  let selectedEdgeId = null;
  let activeCategoryFilter = null;
  let showGroups = true;
  let dragNode = null;
  let dragOffset = { x: 0, y: 0 };
  let panning = false;
  let panStart = { x: 0, y: 0, cx: 0, cy: 0 };
  let connectingFromId = null;
  let mouseWorld = { x: 0, y: 0 };

  function hexToRgba(hex, alpha) {
    const clean = String(hex || "#ffffff").replace("#", "");
    const n = parseInt(clean.length === 3 ? clean.replace(/(.)/g, "$1$1") : clean, 16);
    const r = (n >> 16) & 255;
    const g = (n >> 8) & 255;
    const b = n & 255;
    return `rgba(${r}, ${g}, ${b}, ${alpha})`;
  }

  // Clickable Legend (filter/highlight category)
  const legendEl = document.getElementById("legend");
  function renderLegend() {
    legendEl.innerHTML = Object.entries(CATEGORY_META)
      .map(([key, m]) => {
        const cls = activeCategoryFilter
          ? (activeCategoryFilter === key ? "active" : "dim")
          : "";
        return `<div class="${cls}" data-cat="${escapeHtml(key)}" title="คลิกเพื่อเน้นเฉพาะหมวดนี้"><i style="background:${m.color}"></i>${escapeHtml(m.label)}</div>`;
      })
      .join("");
    legendEl.querySelectorAll("[data-cat]").forEach(el => {
      el.addEventListener("click", () => {
        const key = el.dataset.cat;
        activeCategoryFilter = (activeCategoryFilter === key) ? null : key;
        if (activeCategoryFilter) {
          selectedNodeId = null;
          selectedEdgeId = null;
        }
        renderLegend();
        refreshSelection();
      });
    });
  }
  renderLegend();

  btnToggleGroups.addEventListener("click", () => {
    showGroups = !showGroups;
    btnToggleGroups.textContent = `กรอบหมวดหมู่: ${showGroups ? "ON" : "OFF"}`;
    btnToggleGroups.classList.toggle("primary", showGroups);
    renderCategoryGroups();
  });

  function applyTransform() {
    viewport.style.transform = `translate(${cam.x}px, ${cam.y}px) scale(${cam.zoom})`;
    canvasWrap.style.backgroundPosition = `${cam.x}px ${cam.y}px`;
    canvasWrap.style.backgroundSize = `${28 * cam.zoom}px ${28 * cam.zoom}px`;
    zoomLabel.textContent = `${Math.round(cam.zoom * 100)}%`;
  }

  function screenToWorld(clientX, clientY) {
    const r = canvasWrap.getBoundingClientRect();
    return { x: (clientX - r.left - cam.x) / cam.zoom, y: (clientY - r.top - cam.y) / cam.zoom };
  }

  const nodeById = id => state.tech.nodes.find(n => n.id === id);
  const nodeElById = id => nodesLayer.querySelector(`.node[data-id="${CSS.escape(id)}"]`);

  function getPortPos(node, kind) {
    const el = nodeElById(node.id);
    const w = el ? el.offsetWidth : NODE_W;
    const h = el ? el.offsetHeight : 120;
    return { x: node.x + (kind === "out" ? w : 0), y: node.y + h * 0.5 };
  }

  function bezierPath(a, b) {
    const dx = Math.max(60, Math.abs(b.x - a.x) * 0.5);
    return `M ${a.x} ${a.y} C ${a.x + dx} ${a.y}, ${b.x - dx} ${b.y}, ${b.x} ${b.y}`;
  }

  // Full prerequisite chain (ancestors) & everything it unlocks (descendants) — Civ-style path view
  function relatedSets() {
    if (!selectedNodeId) return null;
    const fwd = new Map();
    const rev = new Map();
    state.tech.edges.forEach(e => {
      if (!fwd.has(e.from)) fwd.set(e.from, []);
      if (!rev.has(e.to)) rev.set(e.to, []);
      fwd.get(e.from).push(e.to);
      rev.get(e.to).push(e.from);
    });
    const walk = (start, map) => {
      const seen = new Set();
      const stack = [start];
      while (stack.length) {
        const u = stack.pop();
        (map.get(u) || []).forEach(v => {
          if (!seen.has(v)) {
            seen.add(v);
            stack.push(v);
          }
        });
      }
      return seen;
    };
    return { anc: walk(selectedNodeId, rev), desc: walk(selectedNodeId, fwd) };
  }

  function renderEras() {
    erasLayer.innerHTML = "";
    (state.tech.eras || []).forEach((era, i) => {
      const band = document.createElement("div");
      band.className = `era-band ${i % 2 ? "alt" : ""}`;
      band.style.left = `${era.x}px`;
      band.style.width = `${era.w}px`;
      band.style.height = `${era.h || 1400}px`;
      band.innerHTML = `<div class="era-label">${era.tier ? `<span>${escapeHtml(era.tier)}</span>` : ""}${escapeHtml(era.name)}</div>`;
      erasLayer.appendChild(band);
    });
  }

  function renderCategoryGroups() {
    if (!groupsLayer) return;
    groupsLayer.innerHTML = "";
    if (!showGroups) return;

    // Group nodes by category + proximity so each cluster gets a clean tight frame
    // instead of one giant box crossing over unrelated eras.
    const byCat = new Map();
    state.tech.nodes.forEach(n => {
      const cat = n.category || "wood";
      if (!byCat.has(cat)) byCat.set(cat, []);
      byCat.get(cat).push(n);
    });

    const PAD_X = 20;
    const PAD_TOP = 24;
    const PAD_BOT = 16;
    const LINK_DX = 260;
    const LINK_DY = 180;

    byCat.forEach((nodes, cat) => {
      if (!nodes.length) return;
      const meta = CATEGORY_META[cat] || { color: "#ffffff", label: cat };
      const parent = nodes.map((_, i) => i);
      const find = i => (parent[i] === i ? i : (parent[i] = find(parent[i])));
      const union = (a, b) => { parent[find(a)] = find(b); };

      const boxes = nodes.map(n => {
        const el = nodeElById(n.id);
        const w = el ? el.offsetWidth : NODE_W;
        const h = el ? el.offsetHeight : 124;
        return { x1: n.x, y1: n.y, x2: n.x + w, y2: n.y + h, status: n.status || "plan" };
      });

      for (let i = 0; i < boxes.length; ++i) {
        for (let j = i + 1; j < boxes.length; ++j) {
          const a = boxes[i], b = boxes[j];
          const gx = Math.max(0, Math.max(a.x1 - b.x2, b.x1 - a.x2));
          const gy = Math.max(0, Math.max(a.y1 - b.y2, b.y1 - a.y2));
          if (gx <= LINK_DX && gy <= LINK_DY) {
            union(i, j);
          }
        }
      }

      const clusters = new Map();
      boxes.forEach((b, i) => {
        const r = find(i);
        if (!clusters.has(r)) clusters.set(r, []);
        clusters.get(r).push(b);
      });

      clusters.forEach(list => {
        let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
        let cntDone = 0, cntWip = 0, cntPlan = 0;
        list.forEach(b => {
          minX = Math.min(minX, b.x1);
          minY = Math.min(minY, b.y1);
          maxX = Math.max(maxX, b.x2);
          maxY = Math.max(maxY, b.y2);
          if (b.status === "done") ++cntDone;
          else if (b.status === "wip") ++cntWip;
          else ++cntPlan;
        });
        const total = list.length || 1;
        const statParts = [];
        if (cntDone) statParts.push(`<span class="grp-stat done" title="Implement ไปแล้ว"><i></i>${cntDone} ทำแล้ว</span>`);
        if (cntWip)  statParts.push(`<span class="grp-stat wip" title="Plan / กำลังทำ"><i></i>${cntWip} กำลังทำ</span>`);
        if (cntPlan) statParts.push(`<span class="grp-stat plan" title="ยังไม่ทำ (Planned)"><i></i>${cntPlan} ยังไม่ทำ</span>`);

        const frame = document.createElement("div");
        frame.className = "cat-group";
        if (activeCategoryFilter) {
          frame.classList.add(activeCategoryFilter === cat ? "active" : "dim");
        }
        frame.style.left = `${minX - PAD_X}px`;
        frame.style.top = `${minY - PAD_TOP}px`;
        frame.style.width = `${(maxX - minX) + PAD_X * 2}px`;
        frame.style.height = `${(maxY - minY) + PAD_TOP + PAD_BOT}px`;
        frame.style.setProperty("--grp-color", meta.color);
        frame.style.setProperty("--grp-border", hexToRgba(meta.color, activeCategoryFilter === cat ? 0.85 : 0.42));
        frame.style.setProperty("--grp-bg", hexToRgba(meta.color, activeCategoryFilter === cat ? 0.11 : 0.048));
        frame.style.setProperty("--grp-glow", hexToRgba(meta.color, 0.25));
        frame.innerHTML = `
          <div class="cat-group-label"><i></i>${escapeHtml(meta.label)}<span class="grp-stats">${statParts.join("")}</span></div>
          <div class="cat-group-bar">
            <span class="seg-done" style="width:${(cntDone / total) * 100}%"></span>
            <span class="seg-wip" style="width:${(cntWip / total) * 100}%"></span>
            <span class="seg-plan" style="width:${(cntPlan / total) * 100}%"></span>
          </div>
        `;
        groupsLayer.appendChild(frame);
      });
    });
  }

  function renderEdges() {
    edgesSvg.innerHTML = "";
    const byId = new Map(state.tech.nodes.map(n => [n.id, n]));
    const rel = relatedSets();
    const sel = selectedNodeId;

    state.tech.edges.forEach(edge => {
      const aNode = byId.get(edge.from);
      const bNode = byId.get(edge.to);
      if (!aNode || !bNode) return;
      const path = document.createElementNS("http://www.w3.org/2000/svg", "path");
      path.setAttribute("d", bezierPath(getPortPos(aNode, "out"), getPortPos(bNode, "in")));
      path.setAttribute("stroke", catColor(aNode.category));

      let cls = "edge";
      if (selectedEdgeId === edge.id) {
        cls += " selected";
      } else if (rel) {
        const onAnc = rel.anc.has(edge.from) && (rel.anc.has(edge.to) || edge.to === sel);
        const onDesc = (rel.desc.has(edge.from) || edge.from === sel) && rel.desc.has(edge.to);
        cls += (onAnc || onDesc) ? " path" : " dim";
      } else if (activeCategoryFilter) {
        const hit = aNode.category === activeCategoryFilter || bNode.category === activeCategoryFilter;
        cls += hit ? " path" : " dim";
      }
      path.setAttribute("class", cls);
      path.addEventListener("mousedown", e => {
        e.stopPropagation();
        selectedEdgeId = edge.id;
        selectedNodeId = null;
        refreshSelection();
      });
      edgesSvg.appendChild(path);
    });

    if (connectingFromId) {
      const src = byId.get(connectingFromId);
      if (src) {
        const preview = document.createElementNS("http://www.w3.org/2000/svg", "path");
        preview.setAttribute("d", bezierPath(getPortPos(src, "out"), mouseWorld));
        preview.setAttribute("class", "edge-preview");
        edgesSvg.appendChild(preview);
      }
    }
  }

  function renderNodesSelection() {
    const rel = relatedSets();
    nodesLayer.querySelectorAll(".node").forEach(el => {
      const id = el.dataset.id;
      const node = nodeById(id);
      const isAnc = !!rel && rel.anc.has(id);
      const isDesc = !!rel && rel.desc.has(id);
      const catDim = !!activeCategoryFilter && !rel && node && node.category !== activeCategoryFilter;
      el.classList.toggle("selected", id === selectedNodeId);
      el.classList.toggle("prereq", isAnc);
      el.classList.toggle("unlocks", isDesc);
      el.classList.toggle("dim", (!!rel && id !== selectedNodeId && !isAnc && !isDesc) || catDim);
    });
  }

  function refreshSelection() {
    renderNodesSelection();
    renderCategoryGroups();
    renderEdges();
    renderInspector();
  }

  function updateTechStats() {
    const done = state.tech.nodes.filter(n => n.status === "done").length;
    document.getElementById("tech-stats").textContent =
      `• ${state.tech.nodes.length} nodes • ${done} done • ${state.tech.edges.length} links`;
  }

  function buildNodeEl(node) {
    const el = document.createElement("div");
    el.className = "node";
    el.dataset.id = node.id;
    el.style.left = `${node.x}px`;
    el.style.top = `${node.y}px`;
    el.innerHTML = `
      <div class="node-stripe" style="background:${catColor(node.category)}"></div>
      <div class="port in" title="ปล่อยเส้นที่นี่ (ต้องมีสิ่งนี้ก่อน)"></div>
      <div class="port out" title="ลากออกเพื่อต่อไปยัง Tech ถัดไป"></div>
      <div class="node-body">
        <div class="node-meta">
          <span class="tier-tag">${escapeHtml(node.tier || "T1")}</span>
          <span class="status-badge status-${node.status}">${statusLabel(node.status)}</span>
        </div>
        <div class="node-title">${escapeHtml(node.title)}</div>
        <div class="node-desc">${escapeHtml(node.desc || "")}</div>
        ${node.cost ? `<div class="node-cost">Req: ${escapeHtml(node.cost)}</div>` : ""}
      </div>
    `;

    el.addEventListener("mousedown", e => {
      if (e.target.classList.contains("port")) return;
      e.stopPropagation();
      selectedNodeId = node.id;
      selectedEdgeId = null;
      const w = screenToWorld(e.clientX, e.clientY);
      dragNode = node;
      dragOffset = { x: w.x - node.x, y: w.y - node.y };
      refreshSelection();
    });

    el.querySelector(".port.out").addEventListener("mousedown", e => {
      e.stopPropagation();
      connectingFromId = node.id;
      mouseWorld = screenToWorld(e.clientX, e.clientY);
      renderEdges();
    });

    el.querySelector(".port.in").addEventListener("mouseup", e => {
      if (!connectingFromId || connectingFromId === node.id) return;
      e.stopPropagation();
      const exists = state.tech.edges.some(ed => ed.from === connectingFromId && ed.to === node.id);
      if (!exists) {
        state.tech.edges.push({ id: uid("e"), from: connectingFromId, to: node.id });
        saveState();
        updateTechStats();
        showToast("เชื่อม Tech เรียบร้อย");
      }
      connectingFromId = null;
      refreshSelection();
    });
    return el;
  }

  function renderTechTree() {
    applyTransform();
    renderEras();
    nodesLayer.innerHTML = "";
    state.tech.nodes.forEach(node => nodesLayer.appendChild(buildNodeEl(node)));
    updateTechStats();
    refreshSelection();
  }

  function selectNode(id, center) {
    selectedNodeId = id;
    selectedEdgeId = null;
    if (center) centerOnNode(nodeById(id));
    refreshSelection();
  }

  function centerOnNode(node) {
    if (!node) return;
    const r = canvasWrap.getBoundingClientRect();
    const el = nodeElById(node.id);
    const w = el ? el.offsetWidth : NODE_W;
    const h = el ? el.offsetHeight : 120;
    cam.x = r.width * 0.5 - (node.x + w * 0.5) * cam.zoom;
    cam.y = r.height * 0.5 - (node.y + h * 0.5) * cam.zoom;
    applyTransform();
  }

  function fitAll() {
    const nodes = state.tech.nodes;
    if (!nodes.length) return;
    const r = canvasWrap.getBoundingClientRect();
    if (r.width < 10 || r.height < 10) return;
    let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
    nodes.forEach(n => {
      const el = nodeElById(n.id);
      const h = el ? el.offsetHeight : 120;
      minX = Math.min(minX, n.x);
      minY = Math.min(minY, n.y);
      maxX = Math.max(maxX, n.x + NODE_W);
      maxY = Math.max(maxY, n.y + h);
    });
    (state.tech.eras || []).forEach(era => { minY = Math.min(minY, 0); minX = Math.min(minX, era.x); });
    const pad = 60;
    cam.zoom = Math.max(0.2, Math.min(1.2, Math.min(
      r.width / (maxX - minX + pad * 2),
      r.height / (maxY - minY + pad * 2))));
    cam.x = (r.width - (maxX - minX) * cam.zoom) * 0.5 - minX * cam.zoom;
    cam.y = (r.height - (maxY - minY) * cam.zoom) * 0.5 - minY * cam.zoom;
    applyTransform();
  }

  function chipsFor(ids) {
    if (!ids.length) return `<span class="chip-none">—</span>`;
    return ids.map(id => {
      const n = nodeById(id);
      return n ? `<span class="chip-link" data-jump="${escapeHtml(id)}">${escapeHtml(n.title)}</span>` : "";
    }).join("");
  }

  function renderInspector() {
    if (selectedEdgeId) {
      const edge = state.tech.edges.find(e => e.id === selectedEdgeId);
      const a = edge && nodeById(edge.from);
      const b = edge && nodeById(edge.to);
      inspectorContent.innerHTML = `
        <div class="inspector-empty">
          เส้นเชื่อม:<br /><b>${escapeHtml(a ? a.title : "?")}</b> → <b>${escapeHtml(b ? b.title : "?")}</b>
        </div>
        <button class="btn danger" id="insp-del-edge">ลบเส้นเชื่อมนี้ (Del)</button>
      `;
      document.getElementById("insp-del-edge").onclick = deleteSelection;
      return;
    }

    const node = nodeById(selectedNodeId);
    if (!node) {
      inspectorContent.innerHTML = `
        <div class="inspector-empty">
          คลิกเลือก Node เพื่อแก้ไข และดู <b>เส้นทาง prerequisite ทั้งสาย</b> (ขอบขาวทึบ = ต้องมีก่อน, ขอบประ = ปลดล็อกต่อ)<br /><br />
          • ลากจาก <b>● ขวา</b> ไปปล่อยที่ <b>● ซ้าย</b> ของอีกกล่องเพื่อเชื่อม<br />
          • คลิกเส้นแล้วกด <b>Del</b> เพื่อลบ<br />
          • พิมพ์ในช่องค้นหาด้านล่างแล้วกด <b>Enter</b> เพื่อกระโดดไปยัง Tech
        </div>
      `;
      return;
    }

    const directReq = state.tech.edges.filter(e => e.to === node.id).map(e => e.from);
    const directUnlock = state.tech.edges.filter(e => e.from === node.id).map(e => e.to);
    const rel = relatedSets();
    const catOptions = Object.entries(CATEGORY_META)
      .map(([k, m]) => `<option value="${k}" ${node.category === k ? "selected" : ""}>${escapeHtml(m.label)}</option>`)
      .join("");

    inspectorContent.innerHTML = `
      <div class="field">
        <label>ชื่อ Tech</label>
        <input id="in-title" value="${escapeHtml(node.title)}" />
      </div>
      <div class="field">
        <label>คำอธิบาย</label>
        <textarea id="in-desc">${escapeHtml(node.desc || "")}</textarea>
      </div>
      <div class="field">
        <label>วัตถุดิบ / เงื่อนไขปลดล็อก</label>
        <input id="in-cost" value="${escapeHtml(node.cost || "")}" />
      </div>
      <div class="row2">
        <div class="field">
          <label>Tier / Era</label>
          <input id="in-tier" value="${escapeHtml(node.tier || "T1")}" />
        </div>
        <div class="field">
          <label>สถานะ</label>
          <select id="in-status">
            <option value="plan" ${node.status === "plan" ? "selected" : ""}>Planned</option>
            <option value="wip" ${node.status === "wip" ? "selected" : ""}>In Progress</option>
            <option value="done" ${node.status === "done" ? "selected" : ""}>Done</option>
          </select>
        </div>
      </div>
      <div class="field">
        <label>สายเทคโนโลยี</label>
        <select id="in-cat">${catOptions}</select>
      </div>
      <div class="field">
        <label>ต้องมีก่อน (direct) • ทั้งสาย ${rel ? rel.anc.size : 0} tech</label>
        <div class="link-chips">${chipsFor(directReq)}</div>
      </div>
      <div class="field">
        <label>ปลดล็อกต่อ (direct) • ทั้งสาย ${rel ? rel.desc.size : 0} tech</label>
        <div class="link-chips">${chipsFor(directUnlock)}</div>
      </div>
      <button class="btn danger" id="insp-del-node">ลบ Node นี้ (Del)</button>
    `;

    inspectorContent.querySelectorAll("[data-jump]").forEach(chip => {
      chip.onclick = () => selectNode(chip.dataset.jump, true);
    });

    const sync = () => {
      node.title = document.getElementById("in-title").value;
      node.desc = document.getElementById("in-desc").value;
      node.cost = document.getElementById("in-cost").value;
      node.tier = document.getElementById("in-tier").value;
      node.status = document.getElementById("in-status").value;
      node.category = document.getElementById("in-cat").value;
      saveState();
      const el = nodeElById(node.id);
      if (el) {
        const fresh = buildNodeEl(node);
        el.replaceWith(fresh);
        renderNodesSelection();
        renderCategoryGroups();
        renderEdges();
      }
      updateTechStats();
    };
    ["in-title", "in-desc", "in-cost", "in-tier"].forEach(id => {
      document.getElementById(id).addEventListener("input", sync);
    });
    ["in-status", "in-cat"].forEach(id => {
      document.getElementById(id).addEventListener("change", sync);
    });
    document.getElementById("insp-del-node").onclick = deleteSelection;
  }

  function deleteSelection() {
    if (selectedEdgeId) {
      state.tech.edges = state.tech.edges.filter(e => e.id !== selectedEdgeId);
      selectedEdgeId = null;
      saveState();
      updateTechStats();
      refreshSelection();
      return;
    }
    if (selectedNodeId) {
      const id = selectedNodeId;
      state.tech.nodes = state.tech.nodes.filter(n => n.id !== id);
      state.tech.edges = state.tech.edges.filter(e => e.from !== id && e.to !== id);
      selectedNodeId = null;
      saveState();
      renderTechTree();
    }
  }

  canvasWrap.addEventListener("mousedown", e => {
    if (e.target === canvasWrap || e.target === viewport || e.target === edgesSvg) {
      selectedNodeId = null;
      selectedEdgeId = null;
      panning = true;
      canvasWrap.classList.add("panning");
      panStart = { x: e.clientX, y: e.clientY, cx: cam.x, cy: cam.y };
      refreshSelection();
    }
  });

  window.addEventListener("mousemove", e => {
    if (dragNode) {
      const w = screenToWorld(e.clientX, e.clientY);
      dragNode.x = Math.round((w.x - dragOffset.x) / 10) * 10;
      dragNode.y = Math.round((w.y - dragOffset.y) / 10) * 10;
      const el = nodeElById(dragNode.id);
      if (el) {
        el.style.left = `${dragNode.x}px`;
        el.style.top = `${dragNode.y}px`;
      }
      renderCategoryGroups();
      renderEdges();
    } else if (panning) {
      cam.x = panStart.cx + (e.clientX - panStart.x);
      cam.y = panStart.cy + (e.clientY - panStart.y);
      applyTransform();
    } else if (connectingFromId) {
      mouseWorld = screenToWorld(e.clientX, e.clientY);
      renderEdges();
    }
  });

  window.addEventListener("mouseup", () => {
    if (dragNode) {
      dragNode = null;
      saveState();
    }
    if (panning) {
      panning = false;
      canvasWrap.classList.remove("panning");
    }
    if (connectingFromId) {
      connectingFromId = null;
      renderEdges();
    }
  });

  canvasWrap.addEventListener("wheel", e => {
    e.preventDefault();
    const r = canvasWrap.getBoundingClientRect();
    const mx = e.clientX - r.left;
    const my = e.clientY - r.top;
    const prevZoom = cam.zoom;
    cam.zoom = Math.max(0.2, Math.min(2.0, cam.zoom * (e.deltaY < 0 ? 1.12 : 0.89)));
    cam.x = mx - (mx - cam.x) * (cam.zoom / prevZoom);
    cam.y = my - (my - cam.y) * (cam.zoom / prevZoom);
    applyTransform();
  }, { passive: false });

  window.addEventListener("keydown", e => {
    if (activeTab !== "tech") return;
    const tag = (document.activeElement && document.activeElement.tagName) || "";
    if (tag === "INPUT" || tag === "TEXTAREA" || tag === "SELECT") return;
    if (e.key === "Delete" || e.key === "Backspace") {
      deleteSelection();
    } else if (e.key === "Escape") {
      selectedNodeId = null;
      selectedEdgeId = null;
      refreshSelection();
    }
  });

  // Search & jump
  let searchCursor = 0;
  document.getElementById("tech-search").addEventListener("keydown", e => {
    if (e.key !== "Enter") return;
    const q = e.target.value.trim().toLowerCase();
    if (!q) return;
    const hits = state.tech.nodes.filter(n =>
      `${n.title} ${n.desc} ${n.cost}`.toLowerCase().includes(q));
    if (!hits.length) {
      showToast("ไม่พบ Tech ที่ค้นหา");
      return;
    }
    searchCursor = (searchCursor + 1) % hits.length;
    const hit = hits[searchCursor % hits.length];
    selectNode(hit.id, true);
    showToast(`พบ ${hits.length} รายการ (${(searchCursor % hits.length) + 1}/${hits.length}) — กด Enter ซ้ำเพื่อไปถัดไป`);
  });
  document.getElementById("tech-search").addEventListener("input", () => { searchCursor = -1; });

  document.getElementById("btn-add-node").onclick = () => {
    const r = canvasWrap.getBoundingClientRect();
    const c = screenToWorld(r.left + r.width * 0.5, r.top + r.height * 0.5);
    const n = {
      id: uid("n"),
      x: Math.round(c.x - NODE_W / 2),
      y: Math.round(c.y - 60),
      tier: "T2",
      category: "chem",
      status: "plan",
      title: "New Tech",
      desc: "รายละเอียดเทคโนโลยี...",
      cost: ""
    };
    state.tech.nodes.push(n);
    selectedNodeId = n.id;
    saveState();
    renderTechTree();
  };

  document.getElementById("btn-fit").onclick = fitAll;

  document.getElementById("btn-auto-layout").onclick = () => {
    const indeg = new Map();
    const adj = new Map();
    state.tech.nodes.forEach(n => { indeg.set(n.id, 0); adj.set(n.id, []); });
    state.tech.edges.forEach(e => {
      if (adj.has(e.from) && indeg.has(e.to)) {
        adj.get(e.from).push(e.to);
        indeg.set(e.to, indeg.get(e.to) + 1);
      }
    });
    const depth = new Map();
    const q = [];
    indeg.forEach((d, id) => { if (d === 0) { depth.set(id, 0); q.push(id); } });
    while (q.length) {
      const u = q.shift();
      for (const v of adj.get(u)) {
        depth.set(v, Math.max(depth.get(v) || 0, (depth.get(u) || 0) + 1));
        indeg.set(v, indeg.get(v) - 1);
        if (indeg.get(v) === 0) q.push(v);
      }
    }
    const cols = new Map();
    state.tech.nodes.forEach(n => {
      const d = depth.get(n.id) || 0;
      if (!cols.has(d)) cols.set(d, []);
      cols.get(d).push(n);
    });
    cols.forEach((list, d) => {
      list.sort((a, b) => a.y - b.y);
      list.forEach((n, i) => {
        n.x = 90 + d * 390;
        n.y = 96 + i * 228;
      });
    });
    saveState();
    renderTechTree();
    requestAnimationFrame(fitAll);
    showToast("จัดเรียง Node ตามลำดับ prerequisite แล้ว");
  };

  // ===================== EXPORT / IMPORT / RESET =====================
  document.getElementById("btn-export").onclick = () => {
    const blob = new Blob([JSON.stringify(state, null, 2)], { type: "application/json" });
    const a = document.createElement("a");
    a.href = URL.createObjectURL(blob);
    a.download = "voxel-game-dashboard.json";
    a.click();
    URL.revokeObjectURL(a.href);
    showToast("Export JSON เรียบร้อย");
  };

  const fileInput = document.getElementById("file-import");
  document.getElementById("btn-import").onclick = () => fileInput.click();
  fileInput.onchange = e => {
    const file = e.target.files[0];
    if (!file) return;
    const reader = new FileReader();
    reader.onload = () => {
      try {
        const parsed = JSON.parse(String(reader.result));
        if (Array.isArray(parsed.progress) && parsed.tech && Array.isArray(parsed.tech.nodes)) {
          state = parsed;
          selectedNodeId = null;
          selectedEdgeId = null;
          saveState();
          renderProgress();
          renderTechTree();
          showToast("Import JSON เรียบร้อย");
        } else {
          showToast("รูปแบบไฟล์ JSON ไม่ถูกต้อง");
        }
      } catch (_) {
        showToast("อ่านไฟล์ JSON ไม่ได้");
      }
    };
    reader.readAsText(file);
    fileInput.value = "";
  };

  document.getElementById("btn-reset").onclick = () => {
    if (!confirm("รีเซ็ต Progress และ Tech Tree กลับเป็นค่าเริ่มต้น?")) return;
    state = defaults();
    selectedNodeId = null;
    selectedEdgeId = null;
    saveState();
    renderProgress();
    renderTechTree();
    requestAnimationFrame(fitAll);
    showToast("รีเซ็ตเป็นค่าเริ่มต้นแล้ว");
  };

  renderProgress();
  renderTechTree();
  if (migrated) {
    showToast("อัปเดต Tech Tree เป็นเวอร์ชันใหม่ (Dr. Stone × Civ) แล้ว");
  }
})();
