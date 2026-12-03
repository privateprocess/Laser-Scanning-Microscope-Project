// Microscope web UI. Talks to webui/server.py: actions are POST /api/<action>
// (JSON), live data arrives as Server-Sent Events from /events.
"use strict";

const $ = (id) => document.getElementById(id);
const HISTORY_MS = 10000;

const state = {
  connected: false,
  busy: null,
  servo: null,
  calibration: null,
  suggested: null,
  telemetry: [],      // recent TLM records for the charts
  sweep: { focus: [], fes: [] },
  scan: null,         // { rows, columns, signal: Float32Array, focus: Float32Array, coords }
  moving: false,      // a jog is in flight (one at a time)
};

// ---------------------------------------------------------------------------
// Server calls and log
// ---------------------------------------------------------------------------

async function api(action, params = {}) {
  showError("");
  try {
    const response = await fetch(`/api/${action}`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(params),
    });
    const reply = await response.json();
    if (!reply.ok) {
      throw new Error(reply.error || response.statusText);
    }
    return reply.result;
  } catch (error) {
    showError(`${action}: ${error.message}`);
    log(`${action} failed: ${error.message}`);
    throw error;
  }
}

function showError(text) {
  $("error").textContent = text;
}

function log(text, time = new Date().toLocaleTimeString()) {
  const box = $("log");
  const atBottom = box.scrollTop + box.clientHeight >= box.scrollHeight - 4;
  box.textContent += `${time}  ${text}\n`;
  if (box.textContent.length > 60000) {
    box.textContent = box.textContent.slice(-40000);
  }
  if (atBottom) {
    box.scrollTop = box.scrollHeight;
  }
}

const fmt = (value, digits = 2) => (value === null || value === undefined || Number.isNaN(value))
  ? "–" : Number(value).toFixed(digits);

function numberOf(id) {
  const value = parseFloat($(id).value);
  return Number.isFinite(value) ? value : null;
}

// ---------------------------------------------------------------------------
// Header, state
// ---------------------------------------------------------------------------

function applyState(s) {
  state.connected = s.connected;
  state.busy = s.busy;
  if (s.servo) {
    state.servo = s.servo;
    showServo(s.servo);
  }
  if (s.calibration !== undefined) {
    state.calibration = s.calibration;
  }
  if (s.suggested) {
    state.suggested = s.suggested;
  }
  showCalibration();
  if (s.sweep && state.sweep.focus.length === 0) {
    state.sweep = { focus: s.sweep.focus_um, fes: s.sweep.fes };
    drawSCurve();
  }
  if (!$("port").value && (s.port || s.default_port)) {
    $("port").value = s.port || s.default_port;
  }
  const conn = $("conn");
  conn.textContent = s.connected ? `connected ${s.port}` : "disconnected";
  conn.className = `chip ${s.connected ? "ok" : "bad"}`;
  const busy = $("busychip");
  busy.textContent = s.busy ? `busy: ${s.busy}` : "idle";
  busy.className = `chip ${s.busy ? "warn" : ""}`;
  $("scan").disabled = !s.connected || s.busy === "scan" || s.busy === "sweep";
  $("sweep").disabled = !s.connected || s.busy === "scan" || s.busy === "sweep";
  $("connect").disabled = s.busy === "connect";
  $("disconnect").disabled = !s.connected;
}

function showLock(locked, lost) {
  const chip = $("lockchip");
  chip.textContent = locked ? "LOCKED" : lost ? "LOCK LOST" : "unlocked";
  chip.className = `chip ${locked ? "ok" : lost ? "bad" : ""}`;
  $("sv-state").textContent = locked ? "servo running" : lost ? "lock was lost" : "";
}

// ---------------------------------------------------------------------------
// Telemetry and charts
// ---------------------------------------------------------------------------

function onTelemetry(t) {
  t.received = performance.now();
  state.telemetry.push(t);
  while (state.telemetry.length && t.received - state.telemetry[0].received > HISTORY_MS) {
    state.telemetry.shift();
  }
  $("r-sx").textContent = `${fmt(t.stage_x_um, 2)} µm`;
  $("r-t").textContent = `${fmt(t.tracking_um, 2)} µm`;
  $("r-f").textContent = `${fmt(t.focus_um, 3)} µm`;
  $("r-fes").textContent = fmt(t.fes, 1);
  $("r-fesrange").textContent = t.samples ? `${t.fes_min} … ${t.fes_max}` : "–";
  $("r-ovr").textContent = `${t.samples} / ${t.overruns}`;
  showLock(t.locked, t.lost);
  if (state.scan && t.state === "BUSY") {
    $("sc-progress").value = t.progress;
  }
  if (state.sweeping) {
    $("sw-progress").textContent = `${t.progress} points`;
  }
  scheduleCharts();
}

let chartsPending = false;
function scheduleCharts() {
  if (!chartsPending) {
    chartsPending = true;
    requestAnimationFrame(() => {
      chartsPending = false;
      drawCharts();
    });
  }
}

function sizeCanvas(canvas) {
  const ratio = window.devicePixelRatio || 1;
  const width = Math.round(canvas.clientWidth * ratio);
  const height = Math.round(canvas.clientHeight * ratio);
  if (canvas.width !== width || canvas.height !== height) {
    canvas.width = width;
    canvas.height = height;
  }
  const g = canvas.getContext("2d");
  g.setTransform(ratio, 0, 0, ratio, 0, 0);
  return { g, w: canvas.clientWidth, h: canvas.clientHeight };
}

const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();

// Line chart of y(x); series = [{ x, y, color, band: [lo, hi]? }], marks = horizontal lines.
function drawChart(canvas, series, { xRange = null, marks = [], verticals = [] } = {}) {
  const { g, w, h } = sizeCanvas(canvas);
  g.clearRect(0, 0, w, h);
  const xs = series.flatMap((s) => s.x);
  const ys = series.flatMap((s) => [...s.y, ...(s.band ? [...s.band[0], ...s.band[1]] : [])])
    .concat(marks).filter((v) => v !== null && Number.isFinite(v));
  if (!xs.length || !ys.length) {
    g.fillStyle = css("--muted");
    g.fillText("no data", 8, 16);
    return;
  }
  let [x0, x1] = xRange || [Math.min(...xs), Math.max(...xs)];
  let y0 = Math.min(...ys);
  let y1 = Math.max(...ys);
  if (x1 === x0) { x1 = x0 + 1; }
  if (y1 === y0) { y0 -= 1; y1 += 1; }
  const pad = (y1 - y0) * 0.08;
  y0 -= pad;
  y1 += pad;
  const left = 54;
  const px = (x) => left + ((x - x0) / (x1 - x0)) * (w - left - 6);
  const py = (y) => h - 14 - ((y - y0) / (y1 - y0)) * (h - 22);

  g.strokeStyle = css("--line");
  g.fillStyle = css("--muted");
  g.font = "11px system-ui";
  g.lineWidth = 1;
  for (let i = 0; i <= 3; i++) {
    const y = y0 + ((y1 - y0) * i) / 3;
    g.beginPath();
    g.moveTo(left, py(y));
    g.lineTo(w, py(y));
    g.stroke();
    g.fillText(Math.abs(y) >= 1000 ? y.toFixed(0) : y.toPrecision(4), 2, py(y) + 4);
  }
  g.fillText(x0.toPrecision(4), left, h - 2);
  const label = x1.toPrecision(4);
  g.fillText(label, w - g.measureText(label).width - 2, h - 2);

  g.setLineDash([4, 3]);
  g.strokeStyle = css("--muted");
  for (const m of marks) {
    if (m !== null && Number.isFinite(m)) {
      g.beginPath(); g.moveTo(left, py(m)); g.lineTo(w, py(m)); g.stroke();
    }
  }
  for (const v of verticals) {
    if (v !== null && Number.isFinite(v)) {
      g.beginPath(); g.moveTo(px(v), 0); g.lineTo(px(v), h - 14); g.stroke();
    }
  }
  g.setLineDash([]);

  for (const s of series) {
    if (s.band) {
      g.fillStyle = s.color + "33";
      g.beginPath();
      let started = false;
      s.x.forEach((x, i) => {
        const y = s.band[1][i];
        if (y === null) { return; }
        started ? g.lineTo(px(x), py(y)) : g.moveTo(px(x), py(y));
        started = true;
      });
      for (let i = s.x.length - 1; i >= 0; i--) {
        if (s.band[0][i] !== null) { g.lineTo(px(s.x[i]), py(s.band[0][i])); }
      }
      g.fill();
    }
    g.strokeStyle = s.color;
    g.lineWidth = 1.5;
    g.beginPath();
    let pen = false;
    s.x.forEach((x, i) => {
      const y = s.y[i];
      if (y === null || !Number.isFinite(y)) { pen = false; return; }
      pen ? g.lineTo(px(x), py(y)) : g.moveTo(px(x), py(y));
      pen = true;
    });
    g.stroke();
  }
}

function drawCharts() {
  const now = performance.now();
  const t = state.telemetry;
  const x = t.map((r) => (r.received - now) / 1000);
  const range = [-HISTORY_MS / 1000, 0];
  const setpoint = state.servo ? state.servo.setpoint : null;
  drawChart($("c-fes"), [{
    x, y: t.map((r) => r.fes), color: "#1f6feb",
    band: [t.map((r) => (r.samples ? r.fes_min : null)), t.map((r) => (r.samples ? r.fes_max : null))],
  }], { xRange: range, marks: [setpoint] });
  drawChart($("c-focus"), [{ x, y: t.map((r) => r.focus_um), color: "#8250df" }], { xRange: range });
  drawChart($("c-xy"), [
    { x, y: t.map((r) => r.stage_x_um), color: "#1f6feb" },
    { x, y: t.map((r) => r.tracking_um), color: "#d1741f" },
  ], { xRange: range });
}

// ---------------------------------------------------------------------------
// Jog and moves
// ---------------------------------------------------------------------------

async function move(params) {
  if (state.moving) { return; }
  state.moving = true;
  try {
    const result = await api("move", params);
    if (result.status !== "COMPLETED") {
      showError(`move: ${result.status}`);
    }
  } finally {
    state.moving = false;
  }
}

function jog(axis, direction) {
  const step = parseFloat($(`step-${axis}`).value) * direction;
  const params = { mode: "rel", [axis]: step };
  if (axis === "sx") { params.speed = numberOf("speed"); }
  move(params);
}

function go(axis) {
  const value = numberOf(`abs-${axis}`);
  if (value === null) { return; }
  const params = { mode: "abs", [axis]: value };
  if (axis === "sx") { params.speed = numberOf("speed"); }
  move(params);
}

document.querySelectorAll("[data-jog]").forEach((button) => {
  button.addEventListener("click", () => jog(button.dataset.jog, Number(button.dataset.dir)));
});
document.querySelectorAll("[data-go]").forEach((button) => {
  button.addEventListener("click", () => go(button.dataset.go));
});

document.addEventListener("keydown", (event) => {
  if (event.key === "Escape") {
    api("stop");
    return;
  }
  const tag = document.activeElement ? document.activeElement.tagName : "";
  if (["INPUT", "SELECT", "TEXTAREA"].includes(tag)) { return; }
  const keys = {
    ArrowLeft: ["sx", -1], ArrowRight: ["sx", 1], ArrowDown: ["t", -1], ArrowUp: ["t", 1],
    PageDown: ["f", -1], PageUp: ["f", 1],
  };
  if (keys[event.key]) {
    event.preventDefault();
    if (!event.repeat || !state.moving) { jog(...keys[event.key]); }
  }
});

// ---------------------------------------------------------------------------
// Focus: sweep, calibration, servo
// ---------------------------------------------------------------------------

function showCalibration() {
  const c = state.calibration;
  $("calib").textContent = c
    ? `zero ${fmt(c.zero_um, 2)} µm · setpoint ${fmt(c.setpoint, 1)} · slope ${fmt(c.slope_counts_per_um, 1)} counts/µm `
      + `(${fmt(c.slope_counts_per_code, 2)}/code) · capture ${fmt(c.capture_um, 1)} µm · swing ±${fmt(c.amplitude, 0)}`
    : "No S-curve yet: run a sweep across focus.";
  $("focus-lock").disabled = !c;
  $("sv-suggest").disabled = !state.suggested;
}

function showServo(s) {
  for (const key of ["kp", "ki", "kd", "setpoint", "lost"]) {
    if (document.activeElement !== $(`sv-${key}`)) {
      $(`sv-${key}`).value = s[key];
    }
  }
  $("sv-sign").value = String(s.sign);
  showLock(s.state === "LOCKED", s.state === "LOST");
}

function drawSCurve() {
  const c = state.calibration;
  drawChart($("c-scurve"), [{ x: state.sweep.focus, y: state.sweep.fes, color: "#1f6feb" }], {
    marks: c ? [c.setpoint] : [], verticals: c ? [c.zero_um] : [],
  });
}

$("sweep").addEventListener("click", () => {
  api("sweep", { start: numberOf("sw-start"), end: numberOf("sw-end"), speed: numberOf("sw-speed") });
});
$("save-sweep").addEventListener("click", () => api("save_sweep"));
$("sv-apply").addEventListener("click", () => {
  const params = {};
  for (const key of ["kp", "ki", "kd", "setpoint", "lost"]) {
    const value = numberOf(`sv-${key}`);
    if (value !== null) { params[key] = value; }
  }
  params.sign = Number($("sv-sign").value);
  api("servo", params).then(showServo);
});
$("sv-suggest").addEventListener("click", () => {
  if (!state.suggested) { return; }
  for (const key of ["kp", "ki", "kd", "setpoint", "lost"]) {
    $(`sv-${key}`).value = Number(state.suggested[key]).toPrecision(4);
  }
  $("sv-sign").value = String(state.suggested.sign);
  log("Suggested gains filled in; press Apply to send them.");
});
$("sv-save").addEventListener("click", () => api("save_calibration"));
$("focus-lock").addEventListener("click", () => api("focus_and_lock").then(showServo));
$("lock").addEventListener("click", () => api("lock", { on: true }).then(showServo));
$("unlock").addEventListener("click", () => api("lock", { on: false }).then(showServo));

// ---------------------------------------------------------------------------
// Scan: live image
// ---------------------------------------------------------------------------

function scanParams() {
  return {
    sx_extent: numberOf("sc-sx"), sx_step: numberOf("sc-sxstep"),
    t_extent: numberOf("sc-t"), t_step: numberOf("sc-tstep"),
    hz: numberOf("sc-hz"), speed: numberOf("sc-speed"),
    origin: $("sc-origin").value, return_to_origin: $("sc-return").value === "1",
    note: $("sc-note").value,
  };
}

function updateEstimate() {
  const p = scanParams();
  if ([p.sx_extent, p.sx_step, p.t_extent, p.t_step, p.hz].some((v) => v === null) || p.sx_step <= 0 || p.t_step <= 0) {
    $("sc-estimate").textContent = "";
    return;
  }
  const rows = Math.floor(Math.abs(p.sx_extent) / p.sx_step + 1e-9) + 1;
  const columns = Math.floor(p.t_extent / p.t_step + 1e-9) + 1;
  const seconds = rows / p.hz + rows * 0.2;  // + flyback settling
  $("sc-estimate").textContent = `${rows} × ${columns} px, about ${Math.ceil(seconds)} s`
    + (p.hz > 3 ? " — rows/s above 3!" : "");
}
document.querySelectorAll("#sc-sx, #sc-sxstep, #sc-t, #sc-tstep, #sc-hz").forEach((input) => {
  input.addEventListener("input", updateEstimate);
});

$("scan").addEventListener("click", () => {
  const p = scanParams();
  if (p.hz > 3) {
    showError("Keep rows/s at 3 or below.");
    return;
  }
  api("scan", p);
});

function startScanImage(info) {
  const count = info.rows * info.columns;
  state.scan = {
    rows: info.rows, columns: info.columns,
    signal: new Float32Array(count).fill(NaN), focus: new Float32Array(count).fill(NaN),
    params: info.params, coords: null, live: true,
  };
  $("sc-progress").max = count;
  $("sc-progress").value = 0;
  $("sc-title").textContent = `Live image: ${info.rows} rows × ${info.columns} columns`
    + (info.locked ? " (focus locked)" : " (focus not locked)");
  const canvas = $("c-image");
  canvas.width = info.rows;
  canvas.height = info.columns;
  sizeImage();
  scheduleImage();
}

// Fit the image to the panel width and at most 520 px high, at its physical
// aspect ratio (rows along stage X, columns along tracking).
function sizeImage() {
  const s = state.scan;
  if (!s) { return; }
  const canvas = $("c-image");
  const p = s.params || {};
  const width = Math.max(1, s.rows * Math.abs(p.sx_step_um || 1));
  const height = Math.max(1, s.columns * Math.abs(p.t_step_um || 1));
  const scale = Math.min(canvas.parentElement.clientWidth / width, 520 / height);
  canvas.style.width = `${Math.max(1, Math.floor(width * scale))}px`;
  canvas.style.height = `${Math.max(1, Math.floor(height * scale))}px`;
}

function channelValues() {
  const s = state.scan;
  const channel = $("sc-channel").value;
  if (channel === "signal") { return s.signal; }
  if (channel === "focus") { return s.focus; }
  const c = state.calibration;
  return s.focus.map((f, i) => (c ? f - (s.signal[i] - c.setpoint) / c.slope_counts_per_um : f));
}

let imagePending = false;
function scheduleImage() {
  if (!imagePending) {
    imagePending = true;
    requestAnimationFrame(() => {
      imagePending = false;
      drawImage();
    });
  }
}

function drawImage() {
  const s = state.scan;
  if (!s) { return; }
  const values = channelValues();
  let lo = Infinity;
  let hi = -Infinity;
  for (const v of values) {
    if (Number.isFinite(v)) { lo = Math.min(lo, v); hi = Math.max(hi, v); }
  }
  const canvas = $("c-image");
  const g = canvas.getContext("2d");
  const image = g.createImageData(s.rows, s.columns);
  for (let row = 0; row < s.rows; row++) {
    for (let column = 0; column < s.columns; column++) {
      const v = values[row * s.columns + column];
      const o = ((s.columns - 1 - column) * s.rows + row) * 4;  // tracking increases upward
      if (Number.isFinite(v)) {
        const level = hi > lo ? Math.round(((v - lo) / (hi - lo)) * 255) : 128;
        image.data[o] = image.data[o + 1] = image.data[o + 2] = level;
        image.data[o + 3] = 255;
      } else {
        image.data[o + 3] = 0;
      }
    }
  }
  g.putImageData(image, 0, 0);
  canvas.dataset.range = Number.isFinite(lo) ? `${lo.toPrecision(5)} … ${hi.toPrecision(5)}` : "";
}

$("sc-channel").addEventListener("change", scheduleImage);

$("c-image").addEventListener("mousemove", (event) => {
  const s = state.scan;
  if (!s) { return; }
  const box = event.target.getBoundingClientRect();
  const row = Math.floor(((event.clientX - box.left) / box.width) * s.rows);
  const column = s.columns - 1 - Math.floor(((event.clientY - box.top) / box.height) * s.columns);
  if (row < 0 || row >= s.rows || column < 0 || column >= s.columns) { return; }
  const k = row * s.columns + column;
  const where = s.coords
    ? `SX ${fmt(s.coords.x[row], 2)} µm, T ${fmt(s.coords.t[column], 2)} µm`
    : `row ${row}, column ${column}`;
  const height = channelValues()[k];
  $("sc-hover").textContent = `${where}\nsignal ${fmt(s.signal[k], 1)} · focus ${fmt(s.focus[k], 3)} µm`
    + ` · height ${fmt(height, 3)}\nrange ${event.target.dataset.range || "–"}`;
});

const flat = (grid) => Float32Array.from(grid.flat(), (v) => (v === null ? NaN : v));

// Show a saved scan (from /api/scan/<folder>) in the image panel.
async function viewScan(folder) {
  const response = await fetch(`/api/scan/${encodeURIComponent(folder)}`);
  if (!response.ok) { return; }
  const saved = await response.json();
  const params = saved.params || { sx_step_um: 1, t_step_um: 1 };
  startScanImage({ rows: saved.rows, columns: saved.columns, params, locked: saved.locked });
  state.scan.live = false;
  state.scan.signal = flat(saved.signal);
  state.scan.focus = flat(saved.focus_um);
  state.scan.coords = { x: saved.stage_x_um, t: saved.tracking_um };
  $("sc-progress").value = state.scan.signal.filter(Number.isFinite).length;
  $("sc-title").textContent = `Saved scan ${saved.folder}: ${saved.rows} × ${saved.columns}, `
    + `${saved.status}${saved.locked ? ", focus locked" : ""}`;
  scheduleImage();
}

async function refreshScans({ showNewest = false } = {}) {
  const scans = await (await fetch("/api/scans")).json();
  $("scans").innerHTML = "";
  for (const scan of scans) {
    const line = document.createElement("div");
    const link = (file, text) => `<a href="/scans/${scan.folder}/${file}" target="_blank">${text}</a>`;
    line.innerHTML = `<a href="#" data-view="${scan.folder}">${scan.folder}</a> ${scan.status || ""}`
      + `${scan.locked ? " locked" : ""} `
      + `${link("signal.png", "signal")} ${link("height.png", "height")} ${link("scan.csv", "csv")}`
      + (scan.note ? ` <span class="muted">${scan.note.replace(/[<>&]/g, "")}</span>` : "");
    $("scans").appendChild(line);
  }
  $("scans").querySelectorAll("[data-view]").forEach((a) => a.addEventListener("click", (event) => {
    event.preventDefault();
    if (state.scan && state.scan.live && state.busy === "scan") { return; }  // don't hide a running scan
    viewScan(a.dataset.view);
  }));
  if (showNewest && scans.length && !state.scan) {
    viewScan(scans[0].folder);
  }
}

// ---------------------------------------------------------------------------
// Header buttons, console, events
// ---------------------------------------------------------------------------

$("connect").addEventListener("click", () => api("connect", { port: $("port").value.trim() || null }));
$("disconnect").addEventListener("click", () => api("disconnect"));
$("stop").addEventListener("click", () => api("stop"));
$("raw-send").addEventListener("click", () => {
  const command = $("raw").value.trim();
  if (command) { api("raw", { command }); }
});
$("raw").addEventListener("keydown", (event) => {
  if (event.key === "Enter") { $("raw-send").click(); }
});

async function loadPorts() {
  try {
    const ports = await (await fetch("/api/ports")).json();
    $("ports").innerHTML = ports.map((p) => `<option value="${p.device}">${p.description}</option>`).join("");
  } catch (error) { /* the list is a convenience */ }
}

function connectEvents() {
  const events = new EventSource("/events");
  const on = (name, handler) => events.addEventListener(name, (e) => handler(JSON.parse(e.data)));
  on("state", applyState);
  on("telemetry", onTelemetry);
  on("log", (entry) => log(entry.text, entry.time));
  on("action_failed", (entry) => showError(`${entry.action}: ${entry.error}`));
  on("sweep_started", () => {
    state.sweeping = true;
    state.sweep = { focus: [], fes: [] };
    $("sw-progress").textContent = "sweeping…";
  });
  on("sweep_point", ([, , focus, fes]) => {
    state.sweep.focus.push(focus);
    state.sweep.fes.push(fes);
    if (state.sweep.focus.length % 16 === 0) { drawSCurve(); }
  });
  on("sweep_done", (result) => {
    state.sweeping = false;
    state.sweep = { focus: result.sweep.focus_um, fes: result.sweep.fes };
    if (result.calibration) {
      state.calibration = result.calibration;
      state.suggested = result.suggested;
    }
    $("sw-progress").textContent = result.error ? result.error : `${result.sweep.codes.length} points`;
    showCalibration();
    drawSCurve();
  });
  on("scan_started", startScanImage);
  on("pixel", ([k, signal, focus]) => {
    if (!state.scan) { return; }
    state.scan.signal[k] = signal === null ? NaN : signal;
    state.scan.focus[k] = focus === null ? NaN : focus;
    scheduleImage();
  });
  on("scan_done", (result) => {
    if (state.scan && result.signal) {
      state.scan.live = false;
      state.scan.signal = flat(result.signal);
      state.scan.focus = flat(result.focus_um);
      state.scan.coords = { x: result.stage_x_um, t: result.tracking_um };
      scheduleImage();
    }
    $("sc-progress").value = result.info.samples_acquired;
    $("sc-title").textContent += ` — ${result.info.status}` + (result.folder ? `, saved ${result.folder}` : "");
    refreshScans();
  });
  events.onerror = () => {
    $("conn").textContent = "UI server unreachable";
    $("conn").className = "chip bad";
  };
}

window.addEventListener("resize", () => { drawCharts(); drawSCurve(); sizeImage(); });
loadPorts();
fetch("/api/state").then((r) => r.json()).then(applyState).catch(() => {});
refreshScans({ showNewest: true });
updateEstimate();
drawCharts();
drawSCurve();
connectEvents();
