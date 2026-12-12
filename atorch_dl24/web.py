"""The human dashboard.

A single self-contained page (no CDN, no build step) served at ``/`` by the
control server.  It polls ``/status`` once a second and posts commands to
``/cmd``, so it drives exactly the same API an agent would use.
"""

INDEX_HTML = r"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>DL24M</title>
<style>
  :root {
    --bg: #0f1216; --panel: #171c22; --line: #263039; --fg: #e6edf3;
    --muted: #8b98a5; --ok: #3fb950; --warn: #d29922; --err: #f85149;
    --accent: #388bfd; --volt: #a371f7;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0; background: var(--bg); color: var(--fg);
    font: 15px/1.4 "Segoe UI", system-ui, sans-serif;
  }
  header {
    display: flex; align-items: baseline; gap: 14px; flex-wrap: wrap;
    padding: 14px 18px; border-bottom: 1px solid var(--line);
  }
  h1 { font-size: 17px; margin: 0; letter-spacing: .08em; text-transform: uppercase; }
  h2 { font-size: 12px; margin: 0 0 6px; color: var(--muted); letter-spacing: .1em; text-transform: uppercase; }
  main { max-width: 780px; margin: 0 auto; padding: 18px; display: grid; gap: 16px; }
  .badge {
    font-size: 12px; font-weight: 700; letter-spacing: .1em; padding: 3px 9px;
    border-radius: 999px; border: 1px solid var(--line); color: var(--muted);
  }
  .badge.on { color: #0b0f13; background: var(--ok); border-color: var(--ok); }
  .badge.off { color: var(--muted); }
  .badge.trip { color: #0b0f13; background: var(--err); border-color: var(--err); }
  .muted { color: var(--muted); font-size: 13px; }
  section { background: var(--panel); border: 1px solid var(--line); border-radius: 10px; padding: 14px; }
  .readout { display: grid; grid-template-columns: 1.6fr 1fr 1fr .9fr; gap: 12px; align-items: end; }
  .readout div { text-align: right; }
  .readout .big { text-align: left; }
  .readout span {
    font-variant-numeric: tabular-nums; font-size: 30px; font-weight: 600; letter-spacing: -.02em;
  }
  .readout .big span { font-size: 48px; }
  .readout small { color: var(--muted); margin-left: 3px; font-size: 12px; }
  canvas { width: 100%; height: 120px; display: block; }
  .row { display: flex; gap: 8px; align-items: center; flex-wrap: wrap; }
  .row + .row { margin-top: 10px; }
  button {
    font: inherit; font-size: 14px; color: var(--fg); background: #1e252c;
    border: 1px solid var(--line); border-radius: 8px; padding: 9px 14px; cursor: pointer;
  }
  button:hover:not(:disabled) { border-color: #3b4754; background: #232c34; }
  button:disabled { opacity: .45; cursor: not-allowed; }
  button.primary { background: var(--accent); border-color: var(--accent); color: #06111f; font-weight: 700; }
  button.on { background: var(--ok); border-color: var(--ok); color: #06170a; font-weight: 700; }
  button.stop { background: #2b1f22; border-color: #4b2b30; }
  button.ghost { background: transparent; }
  input[type=number] {
    font: inherit; font-variant-numeric: tabular-nums; width: 96px; text-align: right;
    padding: 9px 10px; color: var(--fg); background: #0f1419;
    border: 1px solid var(--line); border-radius: 8px;
  }
  input[type=range] { width: 100%; accent-color: var(--accent); }
  label { color: var(--muted); font-size: 13px; }
  .unit { color: var(--muted); margin-left: -4px; }
  pre { margin: 0; max-height: 132px; overflow: auto; font-size: 12px; color: var(--muted); white-space: pre-wrap; }
  .meta { display: flex; justify-content: space-between; gap: 12px; flex-wrap: wrap; font-size: 13px; }
  b { font-variant-numeric: tabular-nums; }
  .err { color: var(--err); }
</style>
</head>
<body>
<header>
  <h1>DL24M</h1>
  <span id="badge" class="badge">connecting</span>
  <span id="conn" class="muted"></span>
  <span id="trips" class="muted"></span>
</header>
<main>
  <section class="readout">
    <div class="big"><span id="p">--</span><small>W</small></div>
    <div><span id="v">--</span><small>V</small></div>
    <div><span id="a">--</span><small>A</small></div>
    <div><span id="t">--</span><small>&deg;C</small></div>
  </section>

  <section>
    <canvas id="chart"></canvas>
  </section>

  <section>
    <div class="row">
      <button id="btn-on" class="on">Load ON</button>
      <button id="btn-off" class="stop">Load OFF</button>
      <span class="muted" id="busy"></span>
    </div>
    <div class="row">
      <label for="w">setpoint</label>
      <input id="w" type="number" step="1" min="0" value="0">
      <span class="unit">W</span>
      <button data-delta="-10">&minus;10</button>
      <button data-delta="-1">&minus;1</button>
      <button data-delta="1">+1</button>
      <button data-delta="10">+10</button>
    </div>
    <div class="row"><input id="slider" type="range" min="0" max="350" step="1" value="0"></div>
    <div class="row">
      <button id="btn-set" class="primary">Set</button>
      <button id="btn-setrun" class="primary">Set &amp; run</button>
      <button id="btn-verify" class="ghost">Verify</button>
      <button id="btn-zero" class="ghost">Zero</button>
    </div>
  </section>

  <section class="meta">
    <div>setpoint <b id="sp">--</b> W &middot; limit <b id="maxw">--</b> W &middot; trip <b id="tripw">--</b> W</div>
    <div class="muted" id="extra"></div>
  </section>

  <section>
    <h2>log</h2>
    <pre id="log"></pre>
  </section>
</main>

<script>
const $ = id => document.getElementById(id);
const history = [];           // power samples
const MAXPTS = 120;
let busy = 0, lastSetpoint = 0, dirty = false;

function log(msg, cls) {
  const el = $("log");
  const stamp = new Date().toLocaleTimeString();
  el.innerHTML = `<span class="${cls || ""}">${stamp}  ${msg}\n</span>` + el.innerHTML;
  el.scrollTop = 0;
}

async function api(cmd, params, label) {
  busy++;
  setBusy(label || cmd);
  try {
    const res = await fetch("/cmd", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(Object.assign({ cmd }, params || {}))
    });
    const data = await res.json();
    if (!data.ok) {
      log(`${cmd}: ${data.error.type} - ${data.error.message}`, "err");
      return null;
    }
    const m = data.result && data.result.measurement;
    if (m) {
      log(`${cmd} ${params && params.watts !== undefined ? params.watts + " W " : ""}` +
          `measured ${m.measured_w} W (${m.match ? "match" : "MISMATCH"})` +
          `${m.tripped ? " TRIPPED" : ""}`, m.match ? "" : "err");
    } else {
      log(`${cmd} ok`);
    }
    applyState(data.state);
    return data;
  } catch (e) {
    log(`${cmd}: ${e}`, "err");
    return null;
  } finally {
    busy--;
    setBusy(busy ? "working..." : "");
  }
}

function setBusy(text) { $("busy").textContent = text; }

function applyState(state) {
  if (!state) return;
  lastSetpoint = state.setpoint_w;
  $("sp").textContent = state.setpoint_w.toFixed(1);
  const badge = $("badge");
  if (state.trips) {
    badge.className = "badge trip"; badge.textContent = "TRIPPED";
  } else if (state.conducting) {
    badge.className = "badge on"; badge.textContent = "ON";
  } else if (state.load === "unknown") {
    badge.className = "badge off"; badge.textContent = "UNKNOWN";
  } else {
    badge.className = "badge off"; badge.textContent = "OFF";
  }
  $("trips").textContent = state.trips ? `trips: ${state.trips}` : "";
  if (!dirty && document.activeElement !== $("w")) {
    $("w").value = Math.round(state.setpoint_w);
    $("slider").value = Math.round(state.setpoint_w);
  }
}

function drawChart() {
  const c = $("chart"), dpr = window.devicePixelRatio || 1;
  const w = c.clientWidth, h = 120;
  c.width = w * dpr; c.height = h * dpr;
  const g = c.getContext("2d");
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, w, h);

  const peak = Math.max(lastSetpoint, 10, ...history) * 1.25;
  const y = val => h - 4 - (val / peak) * (h - 12);

  // setpoint line
  g.strokeStyle = "#3b4754"; g.setLineDash([5, 4]); g.beginPath();
  g.moveTo(0, y(lastSetpoint)); g.lineTo(w, y(lastSetpoint)); g.stroke();
  g.setLineDash([]);

  if (history.length < 2) return;
  const step = w / (MAXPTS - 1);
  const x = i => i * step;

  g.beginPath();
  history.forEach((v, i) => (i ? g.lineTo : g.moveTo).call(g, x(i), y(v)));
  g.lineTo(x(history.length - 1), h - 4); g.lineTo(0, h - 4); g.closePath();
  g.fillStyle = "rgba(56,139,253,.18)"; g.fill();

  g.beginPath();
  history.forEach((v, i) => (i ? g.lineTo : g.moveTo).call(g, x(i), y(v)));
  g.strokeStyle = "#388bfd"; g.lineWidth = 2; g.stroke();
}

async function refresh() {
  try {
    const res = await fetch("/status", { cache: "no-store" });
    const data = await res.json();
    const r = data.result, t = r.telemetry || {};
    $("p").textContent = t.power_w !== undefined ? t.power_w.toFixed(1) : "--";
    $("v").textContent = t.voltage_v !== undefined ? t.voltage_v.toFixed(1) : "--";
    $("a").textContent = t.current_a !== undefined ? t.current_a.toFixed(3) : "--";
    $("t").textContent = t.temperature_c !== undefined ? t.temperature_c.toFixed(0) : "--";
    $("maxw").textContent = r.max_w;
    $("tripw").textContent = r.trip_w;
    $("slider").max = r.max_w;
    $("extra").textContent = [
      r.calibrated ? "calibrated" : "NOT CALIBRATED",
      `cursor ${r.cursor_step_w} W/click`,
      t.capacity_ah !== undefined ? t.capacity_ah.toFixed(2) + " Ah" : "",
      t.energy_wh !== undefined ? t.energy_wh.toFixed(0) + " Wh" : ""
    ].filter(Boolean).join("  ·  ");
    applyState(data.state);
    history.push(t.power_w || 0);
    if (history.length > MAXPTS) history.shift();
    drawChart();
    $("conn").textContent = "live";
    $("conn").className = "muted";
  } catch (e) {
    $("conn").textContent = "no link";
    $("conn").className = "muted err";
  }
}

// ---- wiring
$("btn-on").onclick = () => api("on");
$("btn-off").onclick = () => api("off");
$("btn-set").onclick = () => { dirty = false; api("set", { watts: Number($("w").value), run: false }); };
$("btn-setrun").onclick = () => { dirty = false; api("set", { watts: Number($("w").value), run: true }); };
$("btn-verify").onclick = () => api("verify");
$("btn-zero").onclick = () => { dirty = false; api("set", { watts: 0, verify: false }); };

document.querySelectorAll("[data-delta]").forEach(b => {
  b.onclick = () => {
    const v = Math.max(0, Number($("w").value) + Number(b.dataset.delta));
    $("w").value = v; $("slider").value = v; dirty = true;
  };
});
$("slider").oninput = () => { $("w").value = $("slider").value; dirty = true; };
$("w").oninput = () => { $("slider").value = $("w").value; dirty = true; };

document.addEventListener("keydown", ev => {
  if (ev.target.tagName === "INPUT") return;
  if (ev.code === "Space") {
    ev.preventDefault();
    if ($("badge").textContent === "ON") api("off"); else api("on");
  }
  if (ev.key === "ArrowUp") {
    ev.preventDefault();
    api("set", { watts: lastSetpoint + (ev.shiftKey ? 10 : 1), run: false });
  }
  if (ev.key === "ArrowDown") {
    ev.preventDefault();
    api("set", { watts: Math.max(0, lastSetpoint - (ev.shiftKey ? 10 : 1)), run: false });
  }
});

log("ready - polls once a second; a set takes ~10-20 s");
refresh();
setInterval(refresh, 1000);
</script>
</body>
</html>
"""
