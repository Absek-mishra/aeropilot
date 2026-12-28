/* ============================================================
   Simulation Page — Canvas rendering + control wiring.
   Pathfinding itself runs server-side (Flask /api/pathfind);
   this file only renders the map, handles input, and animates
   the drone along whatever path the API returns.
   ============================================================ */

(() => {
  const canvas = document.getElementById("simCanvas");
  const ctx = canvas.getContext("2d");

  let mapData = null;
  let cell = 20;
  let cols = 44, rows = 26;

  let start = [1, 1];
  let destination = [41, 23];
  let extraObstacles = []; // user-placed, this run only
  let currentPath = [];
  let flownPath = [];          // cells already flown before the last re-route
  let dronePos = null;         // {x, y} in grid-float coords, current position
  let animFrame = null;
  let gpsFrameCounter = 0;

  const CELL_METERS = 25; // must match app.py's CELL_METERS
  let running = false;
  let paused = false;
  let batteryProfile = [];     // battery % at each cell of currentPath
  let pathIndex = 0;
  let subT = 0;
  let lastTs = null;           // previous animation timestamp (ms)
  let pendingReroute = false;  // obstacle dropped while paused
  const CELLS_PER_SEC_PER_UNIT = 1.2; // visual speed: slider 1 = 1.2 cells/s

  const els = {
    startX: document.getElementById("startX"),
    startY: document.getElementById("startY"),
    destX: document.getElementById("destX"),
    destY: document.getElementById("destY"),
    speedSlider: document.getElementById("speedSlider"),
    speedVal: document.getElementById("speedVal"),
    heightSlider: document.getElementById("heightSlider"),
    heightVal: document.getElementById("heightVal"),
    algoSelect: document.getElementById("algoSelect"),
    btnStart: document.getElementById("btnStart"),
    btnPause: document.getElementById("btnPause"),
    btnResume: document.getElementById("btnResume"),
    btnReset: document.getElementById("btnReset"),
    log: document.getElementById("telemetryLog"),
    infoCurrent: document.getElementById("infoCurrent"),
    infoDest: document.getElementById("infoDest"),
    infoDistance: document.getElementById("infoDistance"),
    infoSpeed: document.getElementById("infoSpeed"),
    infoObstacles: document.getElementById("infoObstacles"),
    infoFlightStatus: document.getElementById("infoFlightStatus"),
    infoMission: document.getElementById("infoMission"),
    infoETA: document.getElementById("infoETA"),
    windSpeedSlider: document.getElementById("windSpeedSlider"),
    windSpeedVal: document.getElementById("windSpeedVal"),
    windDirSlider: document.getElementById("windDirSlider"),
    windDirVal: document.getElementById("windDirVal"),
    infoBatteryNow: document.getElementById("infoBatteryNow"),
    infoBattery: document.getElementById("infoBattery"),
    infoReturnHome: document.getElementById("infoReturnHome"),
    weatherSelect: document.getElementById("weatherSelect"),
    gpsAccuracySlider: document.getElementById("gpsAccuracySlider"),
    gpsAccuracyVal: document.getElementById("gpsAccuracyVal"),
    infoGpsReported: document.getElementById("infoGpsReported"),
  };

  // ---------------- Map loading ----------------

  async function loadMap() {
    const res = await fetch("/api/map");
    mapData = await res.json();
    cols = mapData.grid_cols;
    rows = mapData.grid_rows;
    cell = mapData.cell_size;
    canvas.width = cols * cell;
    canvas.height = rows * cell;
    start = mapData.default_start.slice();
    destination = mapData.default_destination.slice();
    els.startX.value = start[0]; els.startY.value = start[1];
    els.destX.value = destination[0]; els.destY.value = destination[1];
    els.speedSlider.value = mapData.default_speed;
    els.heightSlider.value = mapData.default_height;
    els.speedVal.textContent = mapData.default_speed;
    els.heightVal.textContent = mapData.default_height;
    drawScene();
  }

  // ---------------- Drawing ----------------

  function obstacleColor(type) {
    switch (type) {
      case "building": return "#3a5470";
      case "tree": return "#3f8f5c";
      case "pole": return "#a68a4d";
      case "restricted": return "rgba(255,92,92,0.45)";
      default: return "#3a5470";
    }
  }

  function drawGrid() {
    ctx.strokeStyle = "rgba(79,216,232,0.05)";
    ctx.lineWidth = 1;
    for (let x = 0; x <= cols; x++) {
      ctx.beginPath();
      ctx.moveTo(x * cell, 0);
      ctx.lineTo(x * cell, rows * cell);
      ctx.stroke();
    }
    for (let y = 0; y <= rows; y++) {
      ctx.beginPath();
      ctx.moveTo(0, y * cell);
      ctx.lineTo(cols * cell, y * cell);
      ctx.stroke();
    }
  }

  function drawObstacles() {
    if (!mapData) return;
    mapData.obstacles.forEach(o => {
      ctx.fillStyle = obstacleColor(o.type);
      ctx.fillRect(o.x * cell, o.y * cell, o.w * cell, o.h * cell);
      if (o.type === "restricted") {
        ctx.strokeStyle = "rgba(255,92,92,0.8)";
        ctx.setLineDash([4, 3]);
        ctx.strokeRect(o.x * cell + 1, o.y * cell + 1, o.w * cell - 2, o.h * cell - 2);
        ctx.setLineDash([]);
      }
    });
    extraObstacles.forEach(([gx, gy]) => {
      ctx.fillStyle = "#ff5c5c";
      ctx.fillRect(gx * cell, gy * cell, cell, cell);
      ctx.strokeStyle = "#ffffff33";
      ctx.strokeRect(gx * cell + 1, gy * cell + 1, cell - 2, cell - 2);
    });
  }

  function drawMarkers() {
    // start
    ctx.fillStyle = "#52d68a";
    ctx.beginPath();
    ctx.arc(start[0] * cell + cell / 2, start[1] * cell + cell / 2, cell * 0.28, 0, Math.PI * 2);
    ctx.fill();
    // destination
    ctx.strokeStyle = "#ffb454";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(destination[0] * cell + cell / 2, destination[1] * cell + cell / 2, cell * 0.35, 0, Math.PI * 2);
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(destination[0] * cell + cell / 2 - 6, destination[1] * cell + cell / 2);
    ctx.lineTo(destination[0] * cell + cell / 2 + 6, destination[1] * cell + cell / 2);
    ctx.moveTo(destination[0] * cell + cell / 2, destination[1] * cell + cell / 2 - 6);
    ctx.lineTo(destination[0] * cell + cell / 2, destination[1] * cell + cell / 2 + 6);
    ctx.stroke();
  }

  function drawPath() {
    if (!currentPath.length) return;
    ctx.strokeStyle = "#4fd8e8";
    ctx.lineWidth = 2.4;
    ctx.beginPath();
    currentPath.forEach(([gx, gy], i) => {
      const px = gx * cell + cell / 2, py = gy * cell + cell / 2;
      if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    });
    ctx.stroke();
  }

  function drawDrone() {
    if (!dronePos) return;
    const px = dronePos.x * cell + cell / 2, py = dronePos.y * cell + cell / 2;
    ctx.save();
    ctx.shadowColor = "#ffb454";
    ctx.shadowBlur = 12;
    ctx.fillStyle = "#ffb454";
    ctx.beginPath();
    ctx.moveTo(px, py - 8);
    ctx.lineTo(px + 7, py + 6);
    ctx.lineTo(px - 7, py + 6);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }

  function drawScene() {
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    ctx.fillStyle = "#060b15";
    ctx.fillRect(0, 0, canvas.width, canvas.height);
    drawGrid();
    drawObstacles();
    drawPath();
    drawMarkers();
    drawDrone();
  }

  // ---------------- Log ----------------

  function pushLog(text, cls) {
    const wasScrolledDown = els.log.scrollTop + els.log.clientHeight >= els.log.scrollHeight - 4;
    const lines = els.log.querySelectorAll(".log-line");
    lines.forEach(l => l.querySelector(".cursor")?.remove());
    const div = document.createElement("div");
    div.className = "log-line" + (cls ? " " + cls : "");
    div.textContent = text;
    const cursor = document.createElement("span");
    cursor.className = "cursor";
    div.appendChild(cursor);
    els.log.appendChild(div);
    if (wasScrolledDown) els.log.scrollTop = els.log.scrollHeight;
  }

  function logSequence(steps) {
    steps.forEach((s, i) => {
      const cls = s.toLowerCase().includes("no safe") ? "warn" : (s.toLowerCase().includes("found") || s.toLowerCase().includes("reached") ? "ok" : "");
      setTimeout(() => pushLog(s, cls), i * 260);
    });
  }

  // ---------------- Info panel ----------------

  function updateInfoStatic() {
    els.infoDest.textContent = `${destination[0]}, ${destination[1]}`;
    els.infoSpeed.textContent = els.speedSlider.value;
    els.infoObstacles.textContent = extraObstacles.length;
  }

  function setFlightStatus(state, label) {
    els.infoFlightStatus.className = "flight-status " + state;
    els.infoFlightStatus.textContent = label;
  }

  // Battery level at the drone's current position, between two path cells.
  function renderBatteryNow() {
    if (!batteryProfile.length) return;
    const from = batteryProfile[Math.min(pathIndex, batteryProfile.length - 1)];
    const to = batteryProfile[Math.min(pathIndex + 1, batteryProfile.length - 1)];
    els.infoBatteryNow.textContent = `${(from + (to - from) * subT).toFixed(1)}%`;
  }

  // One simulated GPS fix: the true position plus a random error.
  function renderGpsReported() {
    const accuracyM = parseFloat(els.gpsAccuracySlider.value);
    const accuracyCells = accuracyM / CELL_METERS;
    const angle = Math.random() * 2 * Math.PI;
    const radius = Math.random() * accuracyCells;
    const reportedX = dronePos.x + Math.cos(angle) * radius;
    const reportedY = dronePos.y + Math.sin(angle) * radius;
    els.infoGpsReported.textContent = `${reportedX.toFixed(1)}, ${reportedY.toFixed(1)} (\u00b1${accuracyM}m)`;
  }

  function renderFlightPhysics(data) {
    batteryProfile = data.battery_profile_pct || [];
    const fp = data.flight_physics;
    if (!fp) return;
    els.infoBattery.textContent = `${fp.battery_remaining_after_destination_pct}%`;
    if (fp.can_return_home) {
      els.infoReturnHome.textContent = `Yes (${fp.battery_remaining_after_return_pct}% left)`;
    } else {
      els.infoReturnHome.textContent = "No \u2014 insufficient battery";
    }
  }

  // ---------------- API ----------------

  async function requestPath(flown = []) {
    try {
      const res = await fetch("/api/pathfind", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        start: dronePos ? [Math.round(dronePos.x), Math.round(dronePos.y)] : start,
        destination,
        extra_obstacles: extraObstacles,
        flown_path: flown,
        algorithm: els.algoSelect.value,
        speed: els.speedSlider.value,
        wind_speed: els.windSpeedSlider.value,
        wind_direction: els.windDirSlider.value,
        weather: els.weatherSelect.value,
      }),
      });
      if (!res.ok) throw new Error("HTTP " + res.status);
      return await res.json();
    } catch (err) {
      pushLog("Server error: could not calculate a route", "warn");
      return null;
    }
  }

  // ---------------- Animation ----------------

  function stopAnimation() {
    if (animFrame) cancelAnimationFrame(animFrame);
    animFrame = null;
  }

  function animate(ts) {
    if (!running || paused) return;
    // Time-based movement so the drone flies at the same speed on a 60 Hz
    // and a 144 Hz screen. dt is capped so a background tab doesn't teleport it.
    if (ts === undefined) ts = performance.now();
    const dt = lastTs === null ? 1 / 60 : Math.min((ts - lastTs) / 1000, 0.1);
    lastTs = ts;
    if (!currentPath.length || pathIndex >= currentPath.length - 1) {
      running = false;
      setFlightStatus("arrived", "Arrived");
      els.infoMission.textContent = "Mission Complete";
      els.infoETA.textContent = "0s";
      els.infoDistance.textContent = "0 cells";
      renderBatteryNow();
      renderGpsReported(); // final fix, so it matches where the drone landed
      pushLog("Destination Reached", "ok");
      drawScene();
      return;
    }

    const speed = parseFloat(els.speedSlider.value); // cells per second-ish
    const [ax, ay] = currentPath[pathIndex];
    const [bx, by] = currentPath[pathIndex + 1];
    const segLen = Math.hypot(bx - ax, by - ay) || 1;
    subT += (speed * CELLS_PER_SEC_PER_UNIT * dt) / segLen;

    if (subT >= 1) {
      subT = 0;
      pathIndex++;
      dronePos = { x: bx, y: by };
    } else {
      dronePos = { x: ax + (bx - ax) * subT, y: ay + (by - ay) * subT };
    }

    const remaining = currentPath.slice(pathIndex).reduce((acc, p, i, arr) => {
      if (i === 0) return acc;
      const [px, py] = arr[i - 1];
      const [cx, cy] = p;
      return acc + Math.hypot(cx - px, cy - py);
    }, 0);

    renderBatteryNow();
    els.infoCurrent.textContent = `${dronePos.x.toFixed(1)}, ${dronePos.y.toFixed(1)}`;
    els.infoDistance.textContent = `${remaining.toFixed(1)} cells`;
    els.infoETA.textContent = `${(remaining / (speed * CELLS_PER_SEC_PER_UNIT)).toFixed(1)}s`;

    // GPS reported position: the TRUE position (dronePos, used above for
    // actual navigation) is never touched. This is only a DISPLAYED,
    // jittered estimate of what a real GPS receiver would report, updated
    // roughly once per second rather than every frame, matching how real
    // GPS updates arrive as periodic "fixes" rather than continuously.
    // (One fix per 60 frames: the old "=== 1" test re-fired every frame.)
    if (gpsFrameCounter % 60 === 0) {
      renderGpsReported();
    }
    gpsFrameCounter++;

    drawScene();
    animFrame = requestAnimationFrame(animate);
  }

  // ---------------- Controls ----------------

  els.speedSlider.addEventListener("input", () => {
    els.speedVal.textContent = els.speedSlider.value;
    els.infoSpeed.textContent = els.speedSlider.value;
  });
  els.heightSlider.addEventListener("input", () => {
    els.heightVal.textContent = els.heightSlider.value;
  });

  const COMPASS_LABELS = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"];
  function compassLabel(deg) {
    return COMPASS_LABELS[Math.round(deg / 45) % 8];
  }
  els.windSpeedSlider.addEventListener("input", () => {
    els.windSpeedVal.textContent = els.windSpeedSlider.value;
  });
  els.windDirSlider.addEventListener("input", () => {
    const deg = els.windDirSlider.value;
    els.windDirVal.textContent = `${deg}\u00b0 (${compassLabel(deg)})`;
  });
  els.gpsAccuracySlider.addEventListener("input", () => {
    els.gpsAccuracyVal.textContent = els.gpsAccuracySlider.value;
  });

  els.startX.addEventListener("change", () => { start[0] = clampInt(els.startX.value, 0, cols - 1); drawScene(); });
  els.startY.addEventListener("change", () => { start[1] = clampInt(els.startY.value, 0, rows - 1); drawScene(); });
  els.destX.addEventListener("change", () => { destination[0] = clampInt(els.destX.value, 0, cols - 1); updateInfoStatic(); drawScene(); });
  els.destY.addEventListener("change", () => { destination[1] = clampInt(els.destY.value, 0, rows - 1); updateInfoStatic(); drawScene(); });

  function clampInt(v, min, max) { return Math.max(min, Math.min(max, parseInt(v, 10) || 0)); }

  async function startMission() {
    flownPath = [];
    extraObstacles = [];
    dronePos = { x: start[0], y: start[1] };
    pathIndex = 0; subT = 0;
    els.infoMission.textContent = "Mission In Progress";
    setFlightStatus("flying", "Flying");
    updateInfoStatic();
    pushLog("Mission Started");
    pushLog("Reading Map Data");

    gpsFrameCounter = 0;
    pendingReroute = false;
    const data = await requestPath();
    if (!data) {
      setFlightStatus("idle", "Idle");
      els.infoMission.textContent = "Standing By";
      return;
    }
    currentPath = data.path || [];
    if (!currentPath.length) {
      setFlightStatus("blocked", "Blocked");
      els.infoMission.textContent = "No Safe Route";
      pushLog("No Safe Route Available", "warn");
      drawScene();
      return;
    }
    renderFlightPhysics(data);
    pushLog("Safe Route Found", "ok");
    running = true; paused = false;
    stopAnimation();
    lastTs = null;
    animate();
  }

  async function rerouteFromCurrentPosition() {
    if (!running) return;
    pushLog("Obstacle Registered in Path", "warn");
    pushLog("Calculating New Route");
    // Send the part already flown, so its battery use still counts.
    const flown = flownPath.concat(currentPath.slice(0, pathIndex + 1));
    const data = await requestPath(flown);
    if (!data) return; // keep flying the old route if the server failed
    flownPath = flown;
    currentPath = data.path || [];
    pathIndex = 0; subT = 0;
    if (!currentPath.length) {
      running = false;
      setFlightStatus("blocked", "Blocked");
      els.infoMission.textContent = "No Safe Route";
      pushLog("No Safe Route Available", "warn");
      drawScene();
      return;
    }
    renderFlightPhysics(data);
    pushLog("Safe Route Found", "ok");
    pushLog("Mission Continued");
  }

  canvas.addEventListener("click", async (e) => {
    const rect = canvas.getBoundingClientRect();
    const scaleX = canvas.width / rect.width;
    const scaleY = canvas.height / rect.height;
    const gx = Math.floor(((e.clientX - rect.left) * scaleX) / cell);
    const gy = Math.floor(((e.clientY - rect.top) * scaleY) / cell);
    // Ignore repeat clicks on the same cell and clicks on start/destination.
    const duplicate = extraObstacles.some(([ox, oy]) => ox === gx && oy === gy);
    const onMarker = (gx === start[0] && gy === start[1]) ||
                     (gx === destination[0] && gy === destination[1]);
    if (duplicate || onMarker) return;
    extraObstacles.push([gx, gy]);
    els.infoObstacles.textContent = extraObstacles.length;
    drawScene();
    if (running && !paused) {
      await rerouteFromCurrentPosition();
    } else if (running && paused) {
      pendingReroute = true; // re-route as soon as the drone resumes
    }
  });

  els.btnStart.addEventListener("click", startMission);

  els.btnPause.addEventListener("click", () => {
    if (!running) return;
    paused = true;
    setFlightStatus("idle", "Paused");
    els.infoMission.textContent = "Mission Paused";
    pushLog("Mission Paused");
  });

  els.btnResume.addEventListener("click", async () => {
    if (!running || !paused) return;
    setFlightStatus("flying", "Flying");
    els.infoMission.textContent = "Mission In Progress";
    pushLog("Mission Resumed");
    if (pendingReroute) {
      pendingReroute = false;
      await rerouteFromCurrentPosition(); // paused is still true: drone holds still
      if (!running) return;
    }
    paused = false;
    lastTs = null;
    animate();
  });

  els.btnReset.addEventListener("click", () => {
    running = false; paused = false; pendingReroute = false;
    stopAnimation();
    currentPath = [];
    extraObstacles = [];
    dronePos = null;
    pathIndex = 0; subT = 0;
    setFlightStatus("idle", "Idle");
    els.infoMission.textContent = "Standing By";
    els.infoCurrent.textContent = "—";
    els.infoDistance.textContent = "—";
    els.infoETA.textContent = "—";
    batteryProfile = [];
    els.infoBatteryNow.textContent = "—";
    updateInfoStatic();
    els.log.innerHTML = '<div class="log-line">System reset. Press Start to begin mission.<span class="cursor"></span></div>';
    drawScene();
  });

  loadMap();
})();
