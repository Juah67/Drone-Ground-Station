// ============================================================================
// SASP MISSION PLANNER — FRONTEND AVIONICS ENGINE
// ============================================================================

let lastMarkerArmed = null;

function escapeHtml(str) {
  return String(str ?? "")
    .replace(/&/g, "&amp;")
    .replace(/</g, "&lt;")
    .replace(/>/g, "&gt;")
    .replace(/"/g, "&quot;")
    .replace(/'/g, "&#39;");
}

const state = {
  mainTab: "flightData",
  telemetry: {
    connected: false,
    armed: false,
    flightMode: "DISCONNECTED",
    state: "disconnected",
    lat: 41.27641,
    lon: 1.98865,
    homeLat: 41.27641,
    homeLon: 1.98865,
    alt: 0,
    altMsl: 12,
    groundSpeed: 0,
    airSpeed: 0,
    climbRate: 0,
    distToHome: 0,
    heading: 70,
    pitch: 0,
    roll: 0,
    throttle: 0,
    voltage: 0,
    current: 0,
    batteryPct: 0,
    gpsSats: 0,
    gpsFix: "Sin Enlace",
    headingLocked: false,
    currentWp: 0,
    fenceBreached: false,
    logs: [],
  },
  followDrone: true,
  hasCenteredOnGps: false,
  trailCoords: [],
  waypoints: [], // [{cmd, lat, lon, alt, delay, param1}]
  scenario: [],  // [{type:'polygon', waypoints:[{lat,lon}]}, {type:'circle', lat, lon, radius}]
  savedScenarios: [],
  fenceDrawMode: null, // 'incPoly' | 'excPoly' | 'excCircle' | null
  activePolyPts: [],
  paramsGroup: "",
  dirtyParams: new Map(),
  chartHistory: [],
  ctxLatLng: null,
};

// -------------------- Utilities --------------------
function toast(msg, isError = false) {
  const stack = document.getElementById("toastStack");
  const el = document.createElement("div");
  el.className = "toast" + (isError ? " err" : "");
  el.textContent = msg;
  stack.appendChild(el);
  setTimeout(() => {
    el.style.opacity = "0";
    el.style.transition = "opacity 220ms ease";
    setTimeout(() => el.remove(), 240);
  }, 3200);
}

async function apiPost(url, body = {}) {
  const res = await fetch(url, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body),
  });
  const data = await res.json();
  if (!res.ok) throw new Error(data.detail || data.message || "Error HTTP");
  return data;
}

function haversineMeters(lat1, lon1, lat2, lon2) {
  const R = 6371000;
  const toRad = (d) => (d * Math.PI) / 180;
  const dLat = toRad(lat2 - lat1);
  const dLon = toRad(lon2 - lon1);
  const a =
    Math.sin(dLat / 2) ** 2 +
    Math.cos(toRad(lat1)) * Math.cos(toRad(lat2)) * Math.sin(dLon / 2) ** 2;
  return 2 * R * Math.atan2(Math.sqrt(a), Math.sqrt(Math.max(0, 1 - a)));
}

function offsetLatLon(lat, lon, northM, eastM) {
  const dLat = northM / 111319.5;
  const dLon = eastM / (111319.5 * Math.max(0.01, Math.cos((lat * Math.PI) / 180)));
  return [lat + dLat, lon + dLon];
}

// -------------------- Leaflet Tactical & Satellite Map --------------------
let map;
let tileLayers = {};
let droneMarker, homeMarker, headingRay, trailPolyline, guidedMarker, guidedLine;
let wpLayerGroup, fenceLayerGroup, drawingLayerGroup;

function initMap() {
  map = L.map("map", {
    center: [41.27641, 1.98865],
    zoom: 19,
    zoomControl: false,
  });
  L.control.zoom({ position: "bottomright" }).addTo(map);

  tileLayers.sat = L.tileLayer(
    "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}",
    { maxZoom: 21, maxNativeZoom: 19, attribution: "Esri Satellite" }
  );
  tileLayers.osm = L.tileLayer(
    "https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png",
    { maxZoom: 21, maxNativeZoom: 19, attribution: "OpenStreetMap" }
  );
  tileLayers.light = L.tileLayer(
    "https://{s}.basemaps.cartocdn.com/light_all/{z}/{x}/{y}{r}.png",
    { maxZoom: 21, maxNativeZoom: 19, attribution: "CartoDB Light" }
  );
  tileLayers.sat.addTo(map);

  wpLayerGroup = L.layerGroup().addTo(map);
  fenceLayerGroup = L.layerGroup().addTo(map);
  drawingLayerGroup = L.layerGroup().addTo(map);

  trailPolyline = L.polyline([], {
    color: "#FF4F00",
    weight: 2,
    opacity: 0.9,
  }).addTo(map);

  headingRay = L.polyline([], {
    color: "#111111",
    weight: 1.5,
    dashArray: "5, 5",
    opacity: 0.85,
  }).addTo(map);

  homeMarker = L.marker([41.27641, 1.98865], {
    icon: L.divIcon({
      className: "home-marker-wrap",
      html: `<div class="home-Pin" title="Posición HOME">H</div>`,
      iconSize: [26, 26],
      iconAnchor: [13, 13],
    }),
  }).addTo(map);

  droneMarker = L.marker([41.27641, 1.98865], {
    icon: buildDroneDivIcon(70, false),
    zIndexOffset: 1000,
  }).addTo(map);

  // Mouse move coordinates HUD
  map.on("mousemove", (e) => {
    document.getElementById("mapCoordsHud").textContent =
      `LAT: ${e.latlng.lat.toFixed(6)} · LON: ${e.latlng.lng.toFixed(6)}`;
  });

  // Left click on map (Flight Plan WP add or Geofence vertex add)
  map.on("click", (e) => {
    hideContextMenu();
    if (state.mainTab === "flightPlan") {
      addWaypoint(e.latlng.lat, e.latlng.lng);
    } else if (state.mainTab === "geofence" && state.fenceDrawMode) {
      handleGeofenceMapClick(e.latlng.lat, e.latlng.lng);
    }
  });

  // Right click context menu (Classic Mission Planner Guided Fly-Here)
  map.on("contextmenu", (e) => {
    if (state.fenceDrawMode && state.activePolyPts.length >= 3) {
      finishActivePolygon();
      return;
    }
    state.ctxLatLng = e.latlng;
    const menu = document.getElementById("mapContextMenu");
    document.getElementById("ctxCoordsLabel").textContent =
      `${e.latlng.lat.toFixed(6)}, ${e.latlng.lng.toFixed(6)}`;
    menu.style.display = "block";
    menu.style.left = `${Math.min(window.innerWidth - 230, e.originalEvent.clientX)}px`;
    menu.style.top = `${Math.min(window.innerHeight - 170, e.originalEvent.clientY)}px`;
  });

  document.addEventListener("click", (ev) => {
    if (!ev.target.closest("#mapContextMenu")) hideContextMenu();
  });
}

function hideContextMenu() {
  document.getElementById("mapContextMenu").style.display = "none";
}

function buildDroneDivIcon(headingDeg, armed) {
  const noseFill = armed ? "#FF4F00" : "#111111";
  const ringStroke = armed ? "#FF4F00" : "#111111";
  const svg = `
    <svg width="38" height="38" viewBox="0 0 38 38" style="transform: rotate(${headingDeg}deg);">
      <circle cx="19" cy="19" r="16" fill="#FFFFFF" fill-opacity="0.85" stroke="${ringStroke}" stroke-width="1.5"/>
      <line x1="9" y1="9" x2="29" y2="29" stroke="#111111" stroke-width="1.8"/>
      <line x1="29" y1="9" x2="9" y2="29" stroke="#111111" stroke-width="1.8"/>
      <polygon points="19,5 24,22 19,18 14,22" fill="${noseFill}" stroke="#FFFFFF" stroke-width="1"/>
    </svg>`;
  return L.divIcon({
    className: "drone-marker-wrap",
    html: svg,
    iconSize: [38, 38],
    iconAnchor: [19, 19],
  });
}

// -------------------- Primary Flight Display (Flat Swiss Vector HUD) --------------------
function renderPFD() {
  const canvas = document.getElementById("pfdCanvas");
  if (!canvas) return;
  const ctx = canvas.getContext("2d");
  const W = canvas.width;
  const H = canvas.height;
  const cx = W / 2;
  const cy = H / 2 + 8;

  const t = state.telemetry;
  const rollRad = (-t.roll * Math.PI) / 180;
  const pxPerDeg = 3.2;
  const pitchOffset = t.pitch * pxPerDeg;

  ctx.clearRect(0, 0, W, H);

  // 1. Flat Sky & Ground Horizon
  ctx.save();
  ctx.translate(cx, cy);
  ctx.rotate(rollRad);

  ctx.fillStyle = "#DCE9F5";
  ctx.fillRect(-W * 1.5, -H * 2 + pitchOffset, W * 3, H * 2);

  ctx.fillStyle = "#E4E4E7";
  ctx.fillRect(-W * 1.5, pitchOffset, W * 3, H * 2);

  // Horizon 1px ink line
  ctx.strokeStyle = "#111111";
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.moveTo(-W, pitchOffset);
  ctx.lineTo(W, pitchOffset);
  ctx.stroke();

  // Pitch Ladder (-30 to +30 deg)
  ctx.strokeStyle = "#111111";
  ctx.fillStyle = "#111111";
  ctx.font = "600 9.5px Helvetica Neue, Arial, sans-serif";
  ctx.lineWidth = 1;
  for (let deg = -30; deg <= 30; deg += 5) {
    if (deg === 0) continue;
    const y = pitchOffset - deg * pxPerDeg;
    if (y < -82 || y > 82) continue;
    const halfSpan = deg % 10 === 0 ? 24 : 12;
    ctx.beginPath();
    if (deg < 0) ctx.setLineDash([3, 3]);
    else ctx.setLineDash([]);
    ctx.moveTo(-halfSpan, y);
    ctx.lineTo(halfSpan, y);
    ctx.stroke();
    ctx.setLineDash([]);
    if (deg % 10 === 0) {
      ctx.fillText(Math.abs(deg).toString(), halfSpan + 5, y + 3);
      ctx.fillText(Math.abs(deg).toString(), -halfSpan - 17, y + 3);
    }
  }
  ctx.restore();

  // 2. Top Scrolling Compass Tape
  ctx.fillStyle = "#FFFFFF";
  ctx.fillRect(0, 0, W, 24);
  ctx.strokeStyle = "#E4E4E7";
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(0, 24);
  ctx.lineTo(W, 24);
  ctx.stroke();

  const cardinals = { 0: "N", 45: "NE", 90: "E", 135: "SE", 180: "S", 225: "SW", 270: "W", 315: "NW", 360: "N" };
  const pxPerHdgDeg = 2.8;
  ctx.font = "600 10px Helvetica Neue, Arial, sans-serif";
  ctx.textAlign = "center";
  for (let d = -60; d <= 60; d += 5) {
    const rawDeg = Math.round(t.heading + d);
    const normDeg = ((rawDeg % 360) + 360) % 360;
    const x = cx + (normDeg - t.heading + (normDeg - t.heading > 180 ? -360 : normDeg - t.heading < -180 ? 360 : 0)) * pxPerHdgDeg;
    if (normDeg % 15 === 0) {
      ctx.strokeStyle = "#D4D4D8";
      ctx.beginPath();
      ctx.moveTo(x, 18);
      ctx.lineTo(x, 24);
      ctx.stroke();
      const lbl = cardinals[normDeg] || normDeg.toString();
      ctx.fillStyle = cardinals[normDeg] ? "#FF4F00" : "#52525B";
      ctx.fillText(lbl, x, 15);
    }
  }
  // Heading Center Readout Box
  ctx.fillStyle = "#111111";
  ctx.fillRect(cx - 22, 2, 44, 20);
  ctx.fillStyle = "#FFFFFF";
  ctx.font = "700 10.5px Helvetica Neue, Arial, sans-serif";
  ctx.fillText(`${Math.round(t.heading).toString().padStart(3, "0")}°`, cx, 15.5);

  // 3. Left Speed Tape & Right Altitude Tape
  drawSideTape(ctx, 6, 32, 52, H - 40, t.groundSpeed, "VEL", "#FF4F00", true);
  drawSideTape(ctx, W - 58, 32, 52, H - 40, t.alt, "ALT", "#111111", false);

  // 4. Fixed Aircraft Reference Reticle (International Orange)
  ctx.strokeStyle = "#FF4F00";
  ctx.lineWidth = 2.2;
  ctx.beginPath();
  ctx.moveTo(cx - 38, cy);
  ctx.lineTo(cx - 12, cy);
  ctx.lineTo(cx - 12, cy + 6);
  ctx.moveTo(cx + 38, cy);
  ctx.lineTo(cx + 12, cy);
  ctx.lineTo(cx + 12, cy + 6);
  ctx.stroke();
  ctx.fillStyle = "#FF4F00";
  ctx.beginPath();
  ctx.arc(cx, cy, 2.5, 0, Math.PI * 2);
  ctx.fill();

  // 5. Armed / Disarmed Overlay Text
  ctx.textAlign = "center";
  if (!t.connected) {
    ctx.font = "700 12px Helvetica Neue, Arial, sans-serif";
    ctx.fillStyle = "#FF4F00";
    ctx.fillText("DESCONECTADO", cx, cy - 30);
  } else if (!t.armed) {
    ctx.font = "700 12px Helvetica Neue, Arial, sans-serif";
    ctx.fillStyle = "#52525B";
    ctx.fillText("DESARMADO", cx, cy - 30);
  }

  // Bottom HUD telemetry strip
  ctx.fillStyle = "#FFFFFF";
  ctx.fillRect(62, H - 22, W - 124, 18);
  ctx.strokeStyle = "#E4E4E7";
  ctx.lineWidth = 1;
  ctx.strokeRect(62, H - 22, W - 124, 18);
  ctx.font = "600 10px Helvetica Neue, Arial, sans-serif";
  ctx.fillStyle = "#111111";
  ctx.fillText(
    `${t.flightMode}   VZ ${t.climbRate >= 0 ? "+" : ""}${t.climbRate.toFixed(1)} m/s   HOME ${t.distToHome.toFixed(0)} m`,
    cx,
    H - 9.5
  );
}

function drawSideTape(ctx, x, y, w, h, value, label, accentColor, isLeft) {
  ctx.fillStyle = "#FFFFFF";
  ctx.strokeStyle = "#D4D4D8";
  ctx.lineWidth = 1;
  ctx.fillRect(x, y, w, h);
  ctx.strokeRect(x, y, w, h);

  const midY = y + h / 2;
  const stepPx = 12;
  ctx.font = "500 9.5px Helvetica Neue, Arial, sans-serif";
  ctx.fillStyle = "#71717A";
  ctx.textAlign = isLeft ? "right" : "left";

  const baseVal = Math.floor(value);
  for (let delta = -6; delta <= 6; delta += 2) {
    const v = baseVal + delta;
    if (v < 0) continue;
    const ty = midY - (v - value) * stepPx;
    if (ty < y + 16 || ty > y + h - 8) continue;
    ctx.fillText(v.toString(), isLeft ? x + w - 5 : x + 5, ty + 3);
  }

  // Center readout box
  ctx.fillStyle = accentColor;
  ctx.fillRect(x, midY - 10, w, 20);
  ctx.fillStyle = "#FFFFFF";
  ctx.font = "700 11px Helvetica Neue, Arial, sans-serif";
  ctx.textAlign = "center";
  ctx.fillText(value.toFixed(1), x + w / 2, midY + 4);

  // Label top
  ctx.fillStyle = "#52525B";
  ctx.font = "700 9px Helvetica Neue, Arial, sans-serif";
  ctx.fillText(label, x + w / 2, y + 11);
}

// -------------------- Live Telemetry Strip Chart --------------------
function renderStripChart() {
  const canvas = document.getElementById("telemetryChart");
  if (!canvas || state.chartHistory.length < 2) return;
  const ctx = canvas.getContext("2d");
  const W = canvas.width;
  const H = canvas.height;
  ctx.fillStyle = "#FFFFFF";
  ctx.fillRect(0, 0, W, H);

  // Grid lines
  ctx.strokeStyle = "#E4E4E7";
  ctx.lineWidth = 1;
  for (let i = 1; i < 5; i++) {
    const gy = (H / 5) * i;
    ctx.beginPath();
    ctx.moveTo(0, gy);
    ctx.lineTo(W, gy);
    ctx.stroke();
  }

  const series = [
    { key: "alt", color: "#111111", min: 0, max: 60 },
    { key: "gs", color: "#FF4F00", min: 0, max: 25 },
    { key: "pitch", color: "#52525B", min: -30, max: 30 },
    { key: "roll", color: "#A1A1AA", min: -30, max: 30 },
  ];

  const pts = state.chartHistory;
  series.forEach((s) => {
    ctx.strokeStyle = s.color;
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    pts.forEach((p, idx) => {
      const x = (idx / Math.max(1, 120 - 1)) * W;
      const norm = (p[s.key] - s.min) / (s.max - s.min);
      const y = H - Math.max(0.03, Math.min(0.97, norm)) * H;
      if (idx === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();
  });
}

// -------------------- Telemetry UI Update Loop --------------------
let lastLogSignature = "";

function applyTelemetry(snap) {
  state.telemetry = snap;

  // Topbar status
  const pill = document.getElementById("armStatusPill");
  const armTxt = document.getElementById("armStatusText");
  if (!snap.connected) {
    pill.className = "status-pill disarmed";
    armTxt.textContent = "Desconectado";
  } else if (snap.armed) {
    pill.className = "status-pill armed";
    armTxt.textContent = "Armado";
  } else {
    pill.className = "status-pill disarmed";
    armTxt.textContent = "Desarmado";
  }

  document.getElementById("flightModeBadge").textContent = snap.flightMode;
  document.getElementById("topGpsText").textContent = `${snap.gpsSats} sats · ${snap.gpsFix}`;
  document.getElementById("topBattText").textContent = `${snap.voltage.toFixed(1)}V (${snap.batteryPct}%)`;
  const hubPill = document.getElementById("hubStatusPill");
  if (snap.hubActive && snap.hubPort) {
    hubPill.style.display = "flex";
    document.getElementById("topHubText").textContent = `:${snap.hubPort} (${snap.hubClients || 0})`;
  } else {
    hubPill.style.display = "none";
  }

  const connBtn = document.getElementById("connectBtn");
  if (snap.connected) {
    connBtn.textContent = "Desconectar";
    connBtn.classList.add("connected");
  } else {
    connBtn.textContent = "Conectar";
    connBtn.classList.remove("connected");
  }

  // Quick Readouts
  document.getElementById("qAlt").textContent = snap.alt.toFixed(2);
  document.getElementById("qAltMsl").textContent = `MSL: ${snap.altMsl.toFixed(1)} m`;
  document.getElementById("qGs").textContent = snap.groundSpeed.toFixed(2);
  document.getElementById("qAs").textContent = `AirSpeed: ${snap.airSpeed.toFixed(2)} m/s`;
  document.getElementById("qClimb").textContent = (snap.climbRate >= 0 ? "+" : "") + snap.climbRate.toFixed(2);
  document.getElementById("qThrottle").textContent = `Throttle: ${snap.throttle}%`;
  document.getElementById("qDistHome").textContent = snap.distToHome.toFixed(1);
  document.getElementById("qWpState").textContent =
    snap.currentWp > 0 ? `WP: #${snap.currentWp}` : `Estado: ${snap.state}`;
  document.getElementById("qHeading").textContent = `${snap.heading.toFixed(1)}°`;
  document.getElementById("qAttitude").textContent = `P: ${snap.pitch.toFixed(1)}° · R: ${snap.roll.toFixed(1)}°`;
  document.getElementById("qVoltage").textContent = `${snap.voltage.toFixed(2)} V`;
  document.getElementById("qCurrent").textContent = `${snap.current.toFixed(1)} A · ${snap.batteryPct}%`;
  document.getElementById("quickStateLabel").textContent = snap.state.toUpperCase();
  document.getElementById("qArmBtn").textContent = snap.armed ? "Desarmar" : "Armar";

  // Fence breach warning
  document.getElementById("breachBanner").classList.toggle("visible", !!snap.fenceBreached);

  // Lock heading button state
  const lockBtn = document.getElementById("lockHeadingBtn");
  lockBtn.textContent = snap.headingLocked ? "Fijado" : "Libre";
  lockBtn.className = snap.headingLocked ? "btn btn-crimson" : "btn";

  // Map updates
  const hasValidPos = Math.abs(snap.lat) > 0.001 || Math.abs(snap.lon) > 0.001;
  if (hasValidPos) {
    droneMarker.setLatLng([snap.lat, snap.lon]);
    const markerEl = droneMarker.getElement();
    const svgEl = markerEl ? markerEl.querySelector("svg") : null;
    if (!svgEl || lastMarkerArmed !== snap.armed) {
      droneMarker.setIcon(buildDroneDivIcon(snap.heading, snap.armed));
      lastMarkerArmed = snap.armed;
    } else {
      svgEl.style.transform = `rotate(${snap.heading}deg)`;
    }
    if (Math.abs(snap.homeLat) > 0.001 || Math.abs(snap.homeLon) > 0.001) {
      homeMarker.setLatLng([snap.homeLat, snap.homeLon]);
    }

    const rayEnd = offsetLatLon(
      snap.lat,
      snap.lon,
      Math.cos((snap.heading * Math.PI) / 180) * 45,
      Math.sin((snap.heading * Math.PI) / 180) * 45
    );
    headingRay.setLatLngs([[snap.lat, snap.lon], rayEnd]);

    if (snap.connected && snap.armed) {
      const last = state.trailCoords[state.trailCoords.length - 1];
      if (!last || haversineMeters(last[0], last[1], snap.lat, snap.lon) > 0.6) {
        state.trailCoords.push([snap.lat, snap.lon]);
        if (state.trailCoords.length > 600) state.trailCoords.shift();
        trailPolyline.setLatLngs(state.trailCoords);
      }
    }

    if (guidedMarker) {
      const gPos = guidedMarker.getLatLng();
      guidedLine.setLatLngs([[snap.lat, snap.lon], [gPos.lat, gPos.lng]]);
      if (haversineMeters(snap.lat, snap.lon, gPos.lat, gPos.lng) < 1.2) {
        map.removeLayer(guidedMarker);
        map.removeLayer(guidedLine);
        guidedMarker = null;
        guidedLine = null;
      }
    }

    if (snap.connected && !state.hasCenteredOnGps) {
      map.setView([snap.lat, snap.lon], 19);
      state.hasCenteredOnGps = true;
    } else if (state.followDrone && snap.connected && state.mainTab === "flightData") {
      map.panTo([snap.lat, snap.lon], { animate: true, duration: 0.25 });
    }

    if (snap.connected) {
      document.getElementById("mapCoordsHud").textContent =
        `LAT: ${snap.lat.toFixed(6)} · LON: ${snap.lon.toFixed(6)}`;
    }
  }

  // Strip chart history
  state.chartHistory.push({
    alt: snap.alt,
    gs: snap.groundSpeed,
    pitch: snap.pitch,
    roll: snap.roll,
  });
  if (state.chartHistory.length > 120) state.chartHistory.shift();

  // Console logs
  if (snap.logs && snap.logs.length) {
    const sig = `${snap.logs.length}-${snap.logs[snap.logs.length - 1].ts}-${snap.logs[snap.logs.length - 1].text}`;
    if (sig !== lastLogSignature) {
      lastLogSignature = sig;
      const box = document.getElementById("mavConsole");
      box.innerHTML = snap.logs
        .map(
          (l) =>
            `<div class="log-item"><span class="log-ts">[${escapeHtml(l.ts)}]</span><span class="log-lvl ${escapeHtml(l.level)}">${escapeHtml(l.level)}</span><span>${escapeHtml(l.text)}</span></div>`
        )
        .join("");
      box.scrollTop = box.scrollHeight;
    }
  }

  if (state.mainTab === "flightData") {
    renderPFD();
    renderStripChart();
  }
}

// -------------------- Flight Plan (Waypoints) Engine --------------------
function addWaypoint(lat, lon, custom = {}) {
  const defaultAlt = parseFloat(document.getElementById("fpDefaultAlt").value) || 15;
  state.waypoints.push({
    cmd: custom.cmd || "WAYPOINT",
    lat: Number(lat.toFixed(7)),
    lon: Number(lon.toFixed(7)),
    alt: custom.alt !== undefined ? Number(custom.alt) : defaultAlt,
    delay: custom.delay || 0,
    param1: custom.param1 || 0,
  });
  renderWaypoints();
}

function renderWaypoints() {
  wpLayerGroup.clearLayers();
  const tbody = document.getElementById("wpTableBody");
  tbody.innerHTML = "";

  const home = [state.telemetry.homeLat, state.telemetry.homeLon];
  const polyCoords = [home];
  let totalDist = 0;
  let prev = home;

  state.waypoints.forEach((wp, idx) => {
    const hasCoords = wp.cmd !== "CONDITION_YAW" && wp.cmd !== "RTL";
    let legDist = 0;
    if (hasCoords) {
      legDist = haversineMeters(prev[0], prev[1], wp.lat, wp.lon);
      totalDist += legDist;
      prev = [wp.lat, wp.lon];
      polyCoords.push(prev);

      const marker = L.marker([wp.lat, wp.lon], {
        draggable: true,
        icon: L.divIcon({
          className: "wp-marker-wrap",
          html: `<div class="wp-Pin">${idx + 1}</div>`,
          iconSize: [24, 24],
          iconAnchor: [12, 12],
        }),
      }).addTo(wpLayerGroup);

      marker.on("dragend", (ev) => {
        const pos = ev.target.getLatLng();
        state.waypoints[idx].lat = Number(pos.lat.toFixed(7));
        state.waypoints[idx].lon = Number(pos.lng.toFixed(7));
        renderWaypoints();
      });
    }

    const tr = document.createElement("tr");
    tr.innerHTML = `
      <td><strong>${idx + 1}</strong></td>
      <td>
        <select data-wp-idx="${idx}" data-wp-field="cmd">
          <option value="WAYPOINT" ${wp.cmd === "WAYPOINT" ? "selected" : ""}>WAYPOINT</option>
          <option value="LOITER_TIME" ${wp.cmd === "LOITER_TIME" ? "selected" : ""}>LOITER_TIME</option>
          <option value="CONDITION_YAW" ${wp.cmd === "CONDITION_YAW" ? "selected" : ""}>CONDITION_YAW</option>
          <option value="LAND" ${wp.cmd === "LAND" ? "selected" : ""}>LAND</option>
          <option value="RTL" ${wp.cmd === "RTL" ? "selected" : ""}>RETURN_TO_LAUNCH</option>
        </select>
      </td>
      <td><input type="number" step="1" value="${wp.delay || wp.param1 || 0}" data-wp-idx="${idx}" data-wp-field="delay" /></td>
      <td><input type="number" step="0.00001" value="${wp.lat}" data-wp-idx="${idx}" data-wp-field="lat" /></td>
      <td><input type="number" step="0.00001" value="${wp.lon}" data-wp-idx="${idx}" data-wp-field="lon" /></td>
      <td><input type="number" step="1" value="${wp.alt}" data-wp-idx="${idx}" data-wp-field="alt" /></td>
      <td>${legDist.toFixed(1)} m</td>
      <td>
        <div class="row-inline" style="gap:4px;">
          <button class="btn" style="padding:3px 6px;" data-wp-move="-1" data-wp-idx="${idx}">Subir</button>
          <button class="btn" style="padding:3px 6px;" data-wp-move="1" data-wp-idx="${idx}">Bajar</button>
          <button class="btn btn-crimson" style="padding:3px 7px;" data-wp-del="${idx}">x</button>
        </div>
      </td>
    `;
    tbody.appendChild(tr);
  });

  if (polyCoords.length > 1) {
    polyCoords.push(home); // Cierre RTL visual
    L.polyline(polyCoords, {
      color: "#FF4F00",
      weight: 2.2,
      dashArray: "7, 5",
    }).addTo(wpLayerGroup);
  }

  // Stats
  const spd = Math.max(1, parseFloat(document.getElementById("fpSpeed").value) || 6);
  const estSec = Math.round(totalDist / spd + state.waypoints.length * 3);
  const mins = String(Math.floor(estSec / 60)).padStart(2, "0");
  const secs = String(estSec % 60).padStart(2, "0");
  document.getElementById("fpCountBadge").textContent = `${state.waypoints.length} WPs`;
  document.getElementById("fpTotalDist").textContent = `${Math.round(totalDist)} m`;
  document.getElementById("fpEstTime").textContent = `${mins}:${secs}`;
}

function generateSurveyGrid() {
  const center = map.getCenter();
  const size = Math.max(10, parseFloat(document.getElementById("genSizeInput").value) || 35);
  const lines = Math.max(2, Math.min(18, parseInt(document.getElementById("genLinesInput").value, 10) || 5));
  const alt = parseFloat(document.getElementById("fpDefaultAlt").value) || 15;

  state.waypoints = [];
  const half = size / 2;
  const step = size / (lines - 1);
  for (let i = 0; i < lines; i++) {
    const northOffset = -half + i * step;
    const eastStart = i % 2 === 0 ? -half : half;
    const eastEnd = i % 2 === 0 ? half : -half;
    const p1 = offsetLatLon(center.lat, center.lng, northOffset, eastStart);
    const p2 = offsetLatLon(center.lat, center.lng, northOffset, eastEnd);
    addWaypoint(p1[0], p1[1], { alt });
    addWaypoint(p2[0], p2[1], { alt });
  }
  toast(`Grilla fotogramétrica generada (${state.waypoints.length} WPs)`);
}

function generateOrbitMission() {
  const center = map.getCenter();
  const radius = Math.max(8, parseFloat(document.getElementById("genSizeInput").value) || 25);
  const pts = Math.max(4, Math.min(24, parseInt(document.getElementById("genLinesInput").value, 10) || 8));
  const alt = parseFloat(document.getElementById("fpDefaultAlt").value) || 15;

  state.waypoints = [];
  for (let i = 0; i <= pts; i++) {
    const angle = (i / pts) * Math.PI * 2;
    const p = offsetLatLon(center.lat, center.lng, Math.cos(angle) * radius, Math.sin(angle) * radius);
    addWaypoint(p[0], p[1], { alt });
  }
  toast(`Órbita de inspección 360° generada (${state.waypoints.length} WPs)`);
}

// -------------------- Geofence & Scenarios Engine --------------------
function handleGeofenceMapClick(lat, lon) {
  if (state.fenceDrawMode === "excCircle") {
    const radius = Math.max(2, parseFloat(document.getElementById("circleRadiusInput").value) || 8);
    if (state.scenario.length === 0) {
      // Si no hay inclusión aún, el primero actúa como círculo de inclusión
      state.scenario.push({ type: "circle", lat, lon, radius: Math.max(25, radius) });
      toast("Círculo de inclusión creado");
    } else {
      state.scenario.push({ type: "circle", lat, lon, radius });
      toast(`Obstáculo circular (${radius}m) añadido`);
    }
    state.fenceDrawMode = null;
    renderGeofence();
    return;
  }

  state.activePolyPts.push({ lat, lon });
  drawingLayerGroup.clearLayers();
  const latlngs = state.activePolyPts.map((p) => [p.lat, p.lon]);
  const color = state.fenceDrawMode === "incPoly" ? "#111111" : "#FF4F00";
  L.polyline(latlngs, { color, weight: 2, dashArray: "4,4" }).addTo(drawingLayerGroup);
  state.activePolyPts.forEach((p) => {
    L.circleMarker([p.lat, p.lon], { radius: 4, color }).addTo(drawingLayerGroup);
  });
  document.getElementById("finishPolyBtn").style.display =
    state.activePolyPts.length >= 3 ? "block" : "none";
}

function finishActivePolygon() {
  if (state.activePolyPts.length < 3) {
    toast("Un polígono requiere al menos 3 vértices", true);
    return;
  }
  const polyObj = { type: "polygon", waypoints: [...state.activePolyPts] };
  if (state.fenceDrawMode === "incPoly") {
    if (state.scenario.length > 0) state.scenario[0] = polyObj;
    else state.scenario.push(polyObj);
    toast("Polígono de inclusión definido");
  } else {
    if (state.scenario.length === 0) {
      toast("Primero define el polígono de inclusión exterior", true);
    } else {
      state.scenario.push(polyObj);
      toast("Zona de exclusión añadida");
    }
  }
  state.activePolyPts = [];
  state.fenceDrawMode = null;
  drawingLayerGroup.clearLayers();
  document.getElementById("finishPolyBtn").style.display = "none";
  renderGeofence();
}

function renderGeofence() {
  fenceLayerGroup.clearLayers();
  const listEl = document.getElementById("fenceZonesList");
  listEl.innerHTML = "";

  state.scenario.forEach((zone, idx) => {
    const isInclusion = idx === 0;
    const color = isInclusion ? "#111111" : "#FF4F00";
    const fillOpacity = isInclusion ? 0.06 : 0.22;

    if (zone.type === "polygon" && zone.waypoints) {
      L.polygon(
        zone.waypoints.map((p) => [p.lat, p.lon]),
        { color, weight: 2, fillColor: color, fillOpacity }
      ).addTo(fenceLayerGroup);
    } else if (zone.type === "circle") {
      L.circle([zone.lat, zone.lon], {
        radius: zone.radius,
        color,
        weight: 2,
        fillColor: color,
        fillOpacity,
      }).addTo(fenceLayerGroup);
    }

    const row = document.createElement("div");
    row.style.cssText =
      "display:flex; justify-content:space-between; align-items:center; padding:5px 8px; background:var(--bg-subtle); border:1px solid var(--border); border-radius:2px; font-size:11.5px;";
    row.innerHTML = `
      <span style="color:${color}; font-weight:700;">
        ${isInclusion ? "INCLUSIÓN" : `EXCLUSIÓN #${idx}`} (${zone.type === "circle" ? `r=${Math.round(zone.radius)}m` : `${zone.waypoints.length} pts`})
      </span>
      <button class="btn btn-crimson" style="padding:2px 7px; font-size:11px;" data-del-zone="${idx}">x</button>
    `;
    listEl.appendChild(row);
  });
}

// -------------------- Parameters View Engine --------------------
async function loadParameters() {
  try {
    const q = document.getElementById("paramSearchInput").value.trim();
    const res = await fetch(
      `/api/params?search=${encodeURIComponent(q)}&group=${encodeURIComponent(state.paramsGroup)}`
    );
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    const data = await res.json();

    document.getElementById("paramCountInfo").textContent =
      `${data.filtered} / ${data.total} parámetros`;

    // Render groups sidebar
    const grpList = document.getElementById("paramGroupsList");
    grpList.innerHTML = "";
    const allBtn = document.createElement("button");
    allBtn.className = "group-btn" + (state.paramsGroup === "" ? " active" : "");
    allBtn.innerHTML = `<span>Todos los parámetros</span><span class="tabular">${data.total}</span>`;
    allBtn.onclick = () => {
      state.paramsGroup = "";
      loadParameters();
    };
    grpList.appendChild(allBtn);

    data.groups.forEach((g) => {
      const b = document.createElement("button");
      b.className = "group-btn" + (state.paramsGroup === g.name ? " active" : "");
      b.innerHTML = `<span>${escapeHtml(g.name)}</span><span class="tabular">${g.count}</span>`;
      b.onclick = () => {
        state.paramsGroup = g.name;
        loadParameters();
      };
      grpList.appendChild(b);
    });

    // Render rows
    const tbody = document.getElementById("paramsTableBody");
    tbody.innerHTML = data.params
      .map((p) => {
        const dirtyVal = state.dirtyParams.has(p.name) ? state.dirtyParams.get(p.name) : p.value;
        const dirtyCls = state.dirtyParams.has(p.name) ? "param-dirty" : "";
        const safeName = escapeHtml(p.name);
        return `
          <tr class="${dirtyCls}">
            <td><strong style="color:var(--ink);">${safeName}</strong></td>
            <td>
              <input type="number" step="any" value="${escapeHtml(dirtyVal)}" data-param-name="${safeName}" data-orig="${escapeHtml(p.value)}" />
            </td>
            <td style="color:var(--ink-secondary);">${escapeHtml(p.unit || "—")}</td>
            <td style="color:var(--ink-secondary);">${escapeHtml(p.group)}</td>
            <td style="color:var(--ink-secondary);">${escapeHtml(p.description)}</td>
          </tr>
        `;
      })
      .join("");
  } catch (e) {
    toast(`Error cargando parámetros: ${e.message}`, true);
  }
}

// -------------------- WebSocket Telemetry Connection --------------------
function connectTelemetryWS() {
  const proto = location.protocol === "https:" ? "wss:" : "ws:";
  const ws = new WebSocket(`${proto}//${location.host}/ws/telemetry`);
  ws.onmessage = (ev) => {
    try {
      applyTelemetry(JSON.parse(ev.data));
    } catch (_) {}
  };
  ws.onclose = () => setTimeout(connectTelemetryWS, 1200);
}

// -------------------- Event Listeners & Initialization --------------------
async function refreshLinks(preserveSelection = true) {
  const sel = document.getElementById("linkSelect");
  const prevValue = preserveSelection ? sel.value : null;
  const info = await (await fetch("/api/links")).json();
  const links = info.links || [];

  const groups = new Map();
  links.forEach((l) => {
    const grp = l.group || "Enlaces";
    if (!groups.has(grp)) groups.set(grp, []);
    groups.get(grp).push(l);
  });

  sel.innerHTML = "";
  groups.forEach((items, grpName) => {
    const og = document.createElement("optgroup");
    og.label = grpName;
    items.forEach((l) => {
      const opt = document.createElement("option");
      opt.value = l.value;
      opt.textContent = l.label;
      og.appendChild(opt);
    });
    sel.appendChild(og);
  });

  if (prevValue && links.some((l) => l.value === prevValue)) {
    sel.value = prevValue;
  }
  return info;
}

async function bootstrap() {
  initMap();
  renderPFD();

  // Load links & saved scenarios from backend
  try {
    const info = await refreshLinks(false);

    state.savedScenarios = info.scenarios || [];
    const scSel = document.getElementById("savedScenariosSelect");
    if (state.savedScenarios.length) {
      scSel.innerHTML = state.savedScenarios
        .map((s, i) => `<option value="${i}">${s.name} (${s.zones} zonas)</option>`)
        .join("");
    } else {
      scSel.innerHTML = `<option value="">Sin escenarios</option>`;
    }
  } catch (e) {
    toast("Error inicializando enlaces: " + e.message, true);
  }

  document.getElementById("refreshLinksBtn").onclick = async () => {
    try {
      const info = await refreshLinks(true);
      const comCount = (info.links || []).filter((l) => l.group === "Puertos COM").length;
      toast(`Puertos COM detectados: ${comCount}`);
    } catch (e) {
      toast("Error al escanear puertos COM: " + e.message, true);
    }
  };

  document.getElementById("linkSelect").addEventListener("focus", () => {
    if (!state.telemetry.connected) {
      refreshLinks(true).catch(() => {});
    }
  });

  connectTelemetryWS();

  // Top Main Tabs switching
  document.querySelectorAll("[data-main-tab]").forEach((btn) => {
    btn.addEventListener("click", () => {
      document.querySelectorAll("[data-main-tab]").forEach((b) => b.classList.remove("active"));
      btn.classList.add("active");
      const tab = btn.dataset.mainTab;
      state.mainTab = tab;

      document.getElementById("panelFlightData").style.display = tab === "flightData" ? "flex" : "none";
      document.getElementById("panelFlightPlan").style.display = tab === "flightPlan" ? "flex" : "none";
      document.getElementById("panelGeofence").style.display = tab === "geofence" ? "flex" : "none";
      document.getElementById("bottomWpDock").classList.toggle("visible", tab === "flightPlan");
      document.getElementById("paramsView").classList.toggle("visible", tab === "configParams");

      if (tab === "configParams") {
        loadParameters();
      } else {
        setTimeout(() => map.invalidateSize(), 60);
      }
    });
  });

  // Subtabs under PFD
  document.querySelectorAll("[data-subtab]").forEach((btn) => {
    btn.addEventListener("click", () => {
      document.querySelectorAll("[data-subtab]").forEach((b) => b.classList.remove("active"));
      document.querySelectorAll(".subtab-content").forEach((c) => c.classList.remove("active"));
      btn.classList.add("active");
      document.getElementById(`subtab-${btn.dataset.subtab}`).classList.add("active");
    });
  });

  // Map Layer Chips
  document.querySelectorAll("[data-layer]").forEach((chip) => {
    chip.addEventListener("click", () => {
      document.querySelectorAll("[data-layer]").forEach((c) => c.classList.remove("active"));
      chip.classList.add("active");
      Object.values(tileLayers).forEach((tl) => map.removeLayer(tl));
      tileLayers[chip.dataset.layer].addTo(map);
    });
  });

  document.getElementById("followDroneBtn").onclick = (e) => {
    state.followDrone = !state.followDrone;
    e.currentTarget.classList.toggle("active", state.followDrone);
  };
  document.getElementById("centerDroneBtn").onclick = () => {
    map.setView([state.telemetry.lat, state.telemetry.lon], 19);
  };
  document.getElementById("centerEetacBtn").onclick = () => {
    map.setView([41.27641, 1.98865], 19);
  };
  document.getElementById("clearTrailBtn").onclick = () => {
    state.trailCoords = [];
    trailPolyline.setLatLngs([]);
  };

  // Connect / Disconnect
  document.getElementById("connectBtn").onclick = async () => {
    const btn = document.getElementById("connectBtn");
    btn.disabled = true;
    try {
      if (state.telemetry.connected) {
        state.hasCenteredOnGps = false;
        const r = await apiPost("/api/disconnect");
        toast(r.message);
      } else {
        state.hasCenteredOnGps = false;
        const link = document.getElementById("linkSelect").value;
        const baud = parseInt(document.getElementById("baudSelect").value, 10);
        toast(`Conectando a ${link}...`);
        const r = await apiPost("/api/connect", { connection_string: link, baud });
        toast(r.message, !r.ok);
        if (
          r.ok &&
          r.telemetry &&
          (Math.abs(r.telemetry.lat) > 0.001 || Math.abs(r.telemetry.lon) > 0.001)
        ) {
          map.setView([r.telemetry.lat, r.telemetry.lon], 19);
          state.hasCenteredOnGps = true;
        }
      }
    } catch (e) {
      toast(e.message, true);
    } finally {
      btn.disabled = false;
    }
  };

  // Quick & Actions Flight Commands
  const sendCmd = async (action, payload = {}) => {
    try {
      const r = await apiPost("/api/command", { action, payload });
      toast(r.message, !r.ok);
    } catch (e) {
      toast(e.message, true);
    }
  };

  document.getElementById("qArmBtn").onclick = () =>
    sendCmd(state.telemetry.armed ? "disarm" : "arm");
  document.getElementById("qTakeoffBtn").onclick = () =>
    sendCmd("takeoff", { alt: parseFloat(document.getElementById("qTakeoffAlt").value) || 10 });
  document.getElementById("qRtlBtn").onclick = () => sendCmd("rtl");
  document.getElementById("qLandBtn").onclick = () => sendCmd("land");

  document.getElementById("setModeBtn").onclick = () =>
    sendCmd("set_mode", { mode: document.getElementById("modeSelect").value });
  document.getElementById("actArmBtn").onclick = () => sendCmd("arm");
  document.getElementById("actDisarmBtn").onclick = () => sendCmd("disarm", { force: false });
  document.getElementById("changeAltBtn").onclick = () =>
    sendCmd("change_altitude", { alt: parseFloat(document.getElementById("flyAltInput").value) || 15 });

  const speedSlider = document.getElementById("speedSlider");
  speedSlider.oninput = () => {
    document.getElementById("speedValLbl").textContent = `${parseFloat(speedSlider.value).toFixed(1)} m/s`;
  };
  speedSlider.onchange = () => sendCmd("set_speed", { speed: parseFloat(speedSlider.value) });

  document.getElementById("setHeadingBtn").onclick = () =>
    sendCmd("change_heading", { heading: parseFloat(document.getElementById("headingInput").value) || 0 });
  document.getElementById("lockHeadingBtn").onclick = () =>
    sendCmd("fix_heading", { locked: !state.telemetry.headingLocked });

  // 3x3 Navigation Pad
  document.querySelectorAll("[data-go]").forEach((btn) => {
    btn.onclick = () => {
      document.querySelectorAll("[data-go]").forEach((b) => b.classList.remove("active-dir"));
      if (btn.dataset.go !== "Stop") btn.classList.add("active-dir");
      sendCmd("go", { direction: btn.dataset.go });
    };
  });

  // Keyboard WASD + Q/E + Space/Shift Hold-to-Move Flight Control (with Dead-Man Switch)
  const kbdTrackedKeys = new Set(["w", "s", "a", "d", "q", "e", " ", "Shift"]);
  const pressedKeys = new Set();
  let kbdHoldTimer = null;

  const sendManualVel = async (vx, vy, vz, yaw_rate) => {
    try {
      await apiPost("/api/command", {
        action: "manual_vel",
        payload: { vx, vy, vz, yaw_rate },
      });
    } catch (_) {}
  };

  const computeAndSendKbdVel = () => {
    const vx = (pressedKeys.has("w") ? 1 : 0) - (pressedKeys.has("s") ? 1 : 0);
    const vy = (pressedKeys.has("d") ? 1 : 0) - (pressedKeys.has("a") ? 1 : 0);
    const vz = (pressedKeys.has("Shift") ? 1 : 0) - (pressedKeys.has(" ") ? 1 : 0);
    const yawRate = (pressedKeys.has("e") ? 1 : 0) - (pressedKeys.has("q") ? 1 : 0);
    sendManualVel(vx, vy, vz, yawRate);
  };

  const stopKbdHold = () => {
    const hadKeys = pressedKeys.size > 0;
    pressedKeys.clear();
    if (kbdHoldTimer) {
      clearInterval(kbdHoldTimer);
      kbdHoldTimer = null;
    }
    if (hadKeys && state.telemetry.connected && state.telemetry.armed) {
      sendManualVel(0, 0, 0, 0);
    }
  };

  document.getElementById("kbdFlightToggle").addEventListener("change", (ev) => {
    if (!ev.target.checked) stopKbdHold();
  });

  window.addEventListener("blur", stopKbdHold);

  window.addEventListener("keydown", (ev) => {
    if (!document.getElementById("kbdFlightToggle").checked) return;
    if (["INPUT", "SELECT", "TEXTAREA"].includes(document.activeElement.tagName)) return;
    const k = ev.key.length === 1 ? ev.key.toLowerCase() : ev.key;
    if (k === "x") {
      ev.preventDefault();
      stopKbdHold();
      sendCmd("go", { direction: "Stop" });
      return;
    }
    if (!kbdTrackedKeys.has(k)) return;
    ev.preventDefault();
    if (pressedKeys.has(k)) return;
    pressedKeys.add(k);
    computeAndSendKbdVel();
    if (!kbdHoldTimer) {
      kbdHoldTimer = setInterval(() => {
        if (pressedKeys.size === 0 || !document.getElementById("kbdFlightToggle").checked) {
          stopKbdHold();
          return;
        }
        computeAndSendKbdVel();
      }, 200);
    }
  });

  window.addEventListener("keyup", (ev) => {
    const k = ev.key.length === 1 ? ev.key.toLowerCase() : ev.key;
    if (!pressedKeys.has(k)) return;
    pressedKeys.delete(k);
    if (pressedKeys.size === 0) {
      stopKbdHold();
    } else {
      computeAndSendKbdVel();
    }
  });

  // Right-Click Context Menu Actions
  document.getElementById("ctxFlyHere").onclick = () => {
    hideContextMenu();
    if (!state.ctxLatLng) return;
    const { lat, lng } = state.ctxLatLng;
    if (guidedMarker) map.removeLayer(guidedMarker);
    if (guidedLine) map.removeLayer(guidedLine);
    guidedMarker = L.circleMarker([lat, lng], {
      radius: 6,
      color: "#FF4F00",
      fillColor: "#FF4F00",
      fillOpacity: 0.7,
    }).addTo(map);
    guidedLine = L.polyline(
      [[state.telemetry.lat, state.telemetry.lon], [lat, lng]],
      { color: "#FF4F00", weight: 2, dashArray: "5,5" }
    ).addTo(map);
    sendCmd("goto", { lat, lon: lng });
  };

  document.getElementById("ctxAddWp").onclick = () => {
    hideContextMenu();
    if (state.ctxLatLng) {
      addWaypoint(state.ctxLatLng.lat, state.ctxLatLng.lng);
      toast(`Waypoint #${state.waypoints.length} añadido`);
    }
  };

  document.getElementById("ctxSetHome").onclick = () => {
    hideContextMenu();
    if (state.ctxLatLng) {
      sendCmd("set_home", { lat: state.ctxLatLng.lat, lon: state.ctxLatLng.lng });
    }
  };

  document.getElementById("ctxCenterHere").onclick = () => {
    hideContextMenu();
    if (state.ctxLatLng) map.panTo(state.ctxLatLng);
  };

  // Flight Plan Table Delegation
  document.getElementById("wpTableBody").addEventListener("change", (ev) => {
    const idx = parseInt(ev.target.dataset.wpIdx, 10);
    const field = ev.target.dataset.wpField;
    if (Number.isNaN(idx) || !field) return;
    const val = field === "cmd" ? ev.target.value : parseFloat(ev.target.value) || 0;
    state.waypoints[idx][field] = val;
    if (field === "delay") state.waypoints[idx].param1 = val;
    renderWaypoints();
  });

  document.getElementById("wpTableBody").addEventListener("click", (ev) => {
    const delBtn = ev.target.closest("[data-wp-del]");
    if (delBtn) {
      state.waypoints.splice(parseInt(delBtn.dataset.wpDel, 10), 1);
      renderWaypoints();
      return;
    }
    const moveBtn = ev.target.closest("[data-wp-move]");
    if (moveBtn) {
      const idx = parseInt(moveBtn.dataset.wpIdx, 10);
      const dir = parseInt(moveBtn.dataset.wpMove, 10);
      const target = idx + dir;
      if (target >= 0 && target < state.waypoints.length) {
        const tmp = state.waypoints[idx];
        state.waypoints[idx] = state.waypoints[target];
        state.waypoints[target] = tmp;
        renderWaypoints();
      }
    }
  });

  document.getElementById("genGridBtn").onclick = generateSurveyGrid;
  document.getElementById("genOrbitBtn").onclick = generateOrbitMission;
  document.getElementById("clearMissionBtn").onclick = () => {
    state.waypoints = [];
    renderWaypoints();
  };

  document.getElementById("uploadMissionBtn").onclick = async () => {
    try {
      const mission = {
        speed: parseFloat(document.getElementById("fpSpeed").value) || 6,
        takeOffAlt: parseFloat(document.getElementById("fpDefaultAlt").value) || 15,
        waypoints: state.waypoints,
      };
      const r = await apiPost("/api/mission/upload", mission);
      toast(r.message, !r.ok);
    } catch (e) {
      toast(e.message, true);
    }
  };

  document.getElementById("downloadMissionBtn").onclick = async () => {
    try {
      const res = await fetch("/api/mission/download");
      if (!res.ok) throw new Error(`HTTP ${res.status}`);
      const r = await res.json();
      if (!r.ok) return toast(r.message, true);
      state.waypoints = r.mission.waypoints || [];
      if (r.mission.takeOffAlt) document.getElementById("fpDefaultAlt").value = r.mission.takeOffAlt;
      renderWaypoints();
      toast(`Misión descargada (${state.waypoints.length} WPs)`);
    } catch (e) {
      toast(e.message, true);
    }
  };

  document.getElementById("executeMissionBtn").onclick = async () => {
    try {
      if (state.waypoints.length) {
        const up = await apiPost("/api/mission/upload", {
          speed: parseFloat(document.getElementById("fpSpeed").value) || 6,
          takeOffAlt: parseFloat(document.getElementById("fpDefaultAlt").value) || 15,
          waypoints: state.waypoints,
        });
        if (!up.ok) return toast(up.message, true);
      }
      const r = await apiPost("/api/mission/start", { use_flight_plan_exec: false });
      toast(r.message, !r.ok);
    } catch (e) {
      toast(e.message, true);
    }
  };

  document.getElementById("exportWpBtn").onclick = async () => {
    try {
      const r = await apiPost("/api/mission/export", {
        speed: parseFloat(document.getElementById("fpSpeed").value) || 6,
        takeOffAlt: parseFloat(document.getElementById("fpDefaultAlt").value) || 15,
        waypoints: state.waypoints,
      });
      const blob = new Blob([r.content], { type: "text/plain" });
      const url = URL.createObjectURL(blob);
      const a = document.createElement("a");
      a.href = url;
      a.download = "mision_sasp.waypoints";
      a.click();
      setTimeout(() => URL.revokeObjectURL(url), 1000);
    } catch (e) {
      toast(e.message, true);
    }
  };

  document.getElementById("importWpBtn").onclick = () =>
    document.getElementById("importWpFile").click();
  document.getElementById("importWpFile").onchange = async (ev) => {
    const file = ev.target.files[0];
    if (!file) return;
    try {
      const content = await file.text();
      const r = await apiPost("/api/mission/import", { content });
      state.waypoints = r.mission.waypoints || [];
      if (r.mission.takeOffAlt) document.getElementById("fpDefaultAlt").value = r.mission.takeOffAlt;
      renderWaypoints();
      const firstGeo = state.waypoints.find((w) => Math.abs(w.lat || 0) > 0.001 || Math.abs(w.lon || 0) > 0.001);
      if (firstGeo) {
        map.panTo([firstGeo.lat, firstGeo.lon]);
      }
      toast(`Importados ${state.waypoints.length} waypoints`);
    } catch (e) {
      toast(e.message, true);
    } finally {
      ev.target.value = "";
    }
  };

  // Geofence Controls
  document.getElementById("drawIncPolyBtn").onclick = () => {
    state.fenceDrawMode = "incPoly";
    state.activePolyPts = [];
    toast("Haz clic en el mapa para marcar vértices de inclusión (clic derecho o botón Cerrar para terminar)");
  };
  document.getElementById("drawExcPolyBtn").onclick = () => {
    state.fenceDrawMode = "excPoly";
    state.activePolyPts = [];
    toast("Haz clic en el mapa para dibujar obstáculo de exclusión");
  };
  document.getElementById("drawExcCircleBtn").onclick = () => {
    state.fenceDrawMode = "excCircle";
    toast("Haz clic en el mapa donde quieras el centro del círculo");
  };
  document.getElementById("finishPolyBtn").onclick = finishActivePolygon;

  document.getElementById("fenceZonesList").addEventListener("click", (ev) => {
    const btn = ev.target.closest("[data-del-zone]");
    if (btn) {
      state.scenario.splice(parseInt(btn.dataset.delZone, 10), 1);
      renderGeofence();
    }
  });

  document.getElementById("loadScenarioBtn").onclick = () => {
    const idx = parseInt(document.getElementById("savedScenariosSelect").value, 10);
    const item = state.savedScenarios[idx];
    if (!item) return;
    state.scenario = JSON.parse(JSON.stringify(item.scenario));
    renderGeofence();
    const first = state.scenario[0];
    if (first && first.type === "polygon" && first.waypoints.length) {
      map.setView([first.waypoints[0].lat, first.waypoints[0].lon], 19);
    } else if (first && first.type === "circle") {
      map.setView([first.lat, first.lon], 19);
    }
    toast(`Escenario '${item.name}' cargado en el mapa`);
  };

  document.getElementById("uploadFenceBtn").onclick = async () => {
    try {
      const r = await apiPost("/api/geofence/upload", {
        scenario: state.scenario,
        max_alt: parseFloat(document.getElementById("fenceMaxAlt").value) || 60,
        action: document.getElementById("fenceActionSelect").value,
        enabled: document.getElementById("fenceEnabledChk").checked,
      });
      toast(r.message, !r.ok);
    } catch (e) {
      toast(e.message, true);
    }
  };

  document.getElementById("downloadFenceBtn").onclick = async () => {
    try {
      const res = await fetch("/api/geofence/download");
      if (!res.ok) throw new Error(`HTTP ${res.status}`);
      const r = await res.json();
      if (!r.ok) return toast(r.message, true);
      state.scenario = r.scenario || [];
      renderGeofence();
      toast(`Escenario leído (${state.scenario.length} zonas)`);
    } catch (e) {
      toast(e.message, true);
    }
  };

  document.getElementById("clearFenceBtn").onclick = () => {
    state.scenario = [];
    renderGeofence();
  };

  // Parameters Events
  let searchTimer;
  document.getElementById("paramSearchInput").oninput = () => {
    clearTimeout(searchTimer);
    searchTimer = setTimeout(loadParameters, 160);
  };

  document.getElementById("paramsTableBody").addEventListener("input", (ev) => {
    const name = ev.target.dataset.paramName;
    if (!name) return;
    const orig = parseFloat(ev.target.dataset.orig);
    const cur = parseFloat(ev.target.value);
    if (!Number.isNaN(cur) && Math.abs(cur - orig) > 1e-9) {
      state.dirtyParams.set(name, cur);
      ev.target.closest("tr").classList.add("param-dirty");
    } else {
      state.dirtyParams.delete(name);
      ev.target.closest("tr").classList.remove("param-dirty");
    }
    document.getElementById("dirtyCount").textContent = state.dirtyParams.size.toString();
  });

  document.getElementById("saveParamsBtn").onclick = async () => {
    if (state.dirtyParams.size === 0) return toast("No hay cambios pendientes");
    try {
      const updates = Array.from(state.dirtyParams.entries()).map(([ID, Value]) => ({ ID, Value }));
      const r = await apiPost("/api/params/update", { updates });
      if (r.ok) {
        state.dirtyParams.clear();
        document.getElementById("dirtyCount").textContent = "0";
        loadParameters();
      }
      toast(r.message, !r.ok);
    } catch (e) {
      toast(e.message, true);
    }
  };

  document.getElementById("importParamBtn").onclick = () =>
    document.getElementById("importParamFile").click();
  document.getElementById("importParamFile").onchange = async (ev) => {
    const file = ev.target.files[0];
    if (!file) return;
    try {
      const content = await file.text();
      const r = await apiPost("/api/params/import", { content });
      toast(r.message, !r.ok);
      loadParameters();
    } catch (e) {
      toast(e.message, true);
    } finally {
      ev.target.value = "";
    }
  };
}

window.addEventListener("DOMContentLoaded", bootstrap);
