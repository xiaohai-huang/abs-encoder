/**
 * @file gui_page.h
 * @brief Browser page served by the localhost web GUI.
 *
 * Kept apart from the HTTP/API code in gui_main.cpp.  The page is
 * embedded in the binary so the GUI runs from any directory.
 */
#ifndef SIM_TOOLS_GUI_PAGE_H
#define SIM_TOOLS_GUI_PAGE_H

namespace GuiPage
{
const char Html[] = R"HTML(<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Absolute encoder simulation</title>
<style>
:root { color-scheme: dark; }
* { box-sizing: border-box; }
body { margin: 0; background: #1b1d1f; color: #d7dae0; overflow: hidden;
       font: 14px/1.45 system-ui, -apple-system, "Segoe UI", sans-serif; }
header { display: flex; align-items: center; gap: 12px;
         padding: 14px 18px; border-bottom: 1px solid #2c3035; }
h1 { margin: 0; font-size: 16px; font-weight: 600; letter-spacing: .02em; }
.pill { margin-left: auto; padding: 3px 10px; border-radius: 999px;
        background: #2a2e33; color: #9aa3ad; font-size: 12px; }
.pill.ok { background: #173b2a; color: #6fcf97; }
.pill.bad { background: #3b1d1d; color: #e06c75; }
main { display: grid; grid-template-columns: minmax(0, 1fr) 390px;
       gap: 14px; padding: 14px; height: calc(100vh - 52px); }
.viewport { position: relative; min-height: 420px; overflow: hidden;
            background: #16181a; border: 1px solid #2c3035; border-radius: 10px; }
canvas { position: absolute; inset: 0; display: block; width: 100%; height: 100%; }
.panel { display: flex; flex-direction: column; gap: 12px; overflow: auto; }
.card { background: #202327; border: 1px solid #2c3035; border-radius: 10px;
        padding: 12px; }
.card-title { margin-bottom: 8px; color: #8b949e; font-size: 12px;
              text-transform: uppercase; letter-spacing: .08em; }
.big { margin-bottom: 8px; color: #e6edf3; font-weight: 600; font-size: 21px;
       font-family: ui-monospace, SFMono-Regular, Consolas, monospace; }
.kv { display: flex; justify-content: space-between; padding: 2px 0;
      color: #9aa3ad; font-size: 13px; }
.kv b { color: #e6edf3; font-weight: 500;
        font-family: ui-monospace, monospace; }
input[type=range] { width: 100%; accent-color: #4ec9b0; }
button { background: #2b3037; color: #d7dae0; border: 1px solid #3a4048;
         border-radius: 6px; padding: 6px 10px; font: inherit; cursor: pointer; }
button:hover { background: #343a42; }
button.on { background: #1f4d3f; border-color: #2f7a63; color: #8be9c6; }
.row { display: flex; gap: 8px; margin-top: 8px; }
.row > * { flex: 1; }
label { display: block; margin-top: 10px; color: #9aa3ad; font-size: 12px; }
table { width: 100%; border-collapse: collapse;
        font-family: ui-monospace, monospace; font-size: 12px; }
th, td { padding: 5px 4px; border-bottom: 1px solid #2a2e33; text-align: left; }
th { color: #8b949e; font-weight: 500; }
td.num { text-align: right; }
.badge { padding: 1px 6px; border-radius: 4px; background: #2a2e33;
         color: #9aa3ad; font-size: 11px; }
.badge.ok { background: #173b2a; color: #6fcf97; }
.badge.bad { background: #3b1d1d; color: #e06c75; }
#faultRows button { padding: 3px 7px; font-size: 11px; }
@media (max-width: 900px) {
  body { overflow: auto; }
  main { grid-template-columns: 1fr; height: auto; }
  .viewport { min-height: 360px; }
}
</style>
</head>
<body>
<header>
  <h1>Absolute encoder simulation</h1>
  <span class="pill" id="conn">connecting&hellip;</span>
</header>
<main>
  <section class="viewport"><canvas id="gears"></canvas></section>
  <aside class="panel">
    <div class="card">
      <div class="card-title">Input shaft</div>
      <div class="big" id="shaftText">&mdash;</div>
      <input id="angle" type="range" min="0" max="16383" step="1" value="0">
      <div class="row">
        <button id="minusTurn">&minus;1 turn</button>
        <button id="plusTurn">+1 turn</button>
      </div>
      <div class="row">
        <button id="play">Play</button>
        <button id="reverse">Reverse</button>
      </div>
      <label>Speed <span id="speedText">800</span> counts / sample</label>
      <input id="speed" type="range" min="50" max="8000" step="50" value="800">
      <div class="row"><button id="resync">Re-sync decoder</button></div>
    </div>
    <div class="card">
      <div class="card-title">Decoded (firmware)</div>
      <div class="big" id="decodedText">&mdash;</div>
      <div class="kv"><span>valid</span><b id="validText">&mdash;</b></div>
      <div class="kv"><span>status</span><b id="statusText">&mdash;</b></div>
      <div class="kv"><span>counter</span><b id="counterText">&mdash;</b></div>
    </div>
    <div class="card">
      <div class="card-title">Chips (measured)</div>
      <table>
        <thead><tr><th>wheel</th><th>angle</th><th>health</th></tr></thead>
        <tbody id="chipRows"></tbody>
      </table>
    </div>
    <div class="card">
      <div class="card-title">Fault injection</div>
      <table>
        <thead><tr><th>wheel</th><th colspan="3">force</th></tr></thead>
        <tbody id="faultRows"></tbody>
      </table>
    </div>
  </aside>
</main>
<script>
"use strict";
const COLORS = ["#e5c07b", "#56b6c2", "#98c379", "#c678dd"];

let state = null;
let playing = false;
let reverse = false;
let speed = 800;
let lastMove = 0;
let moveInFlight = false;

const canvas = document.getElementById("gears");
const ctx = canvas.getContext("2d");

function positionText(turns, angle) {
  return turns + "t + " + String(angle).padStart(5, "0") + "/" +
         state.config.countsPerTurn;
}

function setConnected(ok) {
  const pill = document.getElementById("conn");
  pill.className = "pill " + (ok ? "ok" : "bad");
  pill.textContent = ok ? "connected" : "disconnected";
}

async function request(path) {
  try {
    const response = await fetch(path, { cache: "no-store" });
    if (!response.ok) throw new Error("HTTP " + response.status);
    applyState(await response.json());
    setConnected(true);
  } catch (error) {
    setConnected(false);
    console.error("request failed", path, error);
  }
}

function applyState(next) {
  state = next;
  document.getElementById("shaftText").textContent =
    positionText(next.shaft.turns, next.shaft.angle);
  const angleSlider = document.getElementById("angle");
  angleSlider.max = next.config.countsPerTurn - 1;
  angleSlider.value = next.shaft.angle;
  document.getElementById("decodedText").textContent =
    positionText(next.position.turns, next.position.angle);
  const valid = document.getElementById("validText");
  valid.textContent = next.position.valid ? "yes" : "no";
  valid.style.color = next.position.valid ? "#6fcf97" : "#e06c75";
  document.getElementById("statusText").textContent =
    "0x" + next.position.status.toString(16).padStart(2, "0");
  document.getElementById("counterText").textContent = String(next.counter);

  if (document.getElementById("chipRows").children.length !==
      next.config.roles.length) {
    buildTables(next);
  }
  updateTables(next);
  draw();
}

function buildTables(next) {
  const roles = next.config.roles;
  const chipRows = document.getElementById("chipRows");
  const faultRows = document.getElementById("faultRows");
  chipRows.innerHTML = "";
  faultRows.innerHTML = "";
  for (let i = 0; i < roles.length; i++) {
    chipRows.insertAdjacentHTML(
      "beforeend",
      "<tr><td>" + roles[i].name + ' <span class="badge">' +
      roles[i].teeth + "t</span></td>" +
      '<td class="num" id="chipAngle' + i + '">&mdash;</td>' +
      '<td id="chipHealth' + i + '">&mdash;</td></tr>');
    faultRows.insertAdjacentHTML(
      "beforeend",
      "<tr><td>" + roles[i].name + "</td>" +
      '<td><button data-i="' + i + '" data-kind="track">track</button></td>' +
      '<td><button data-i="' + i + '" data-kind="crc">crc</button></td>' +
      '<td><button data-i="' + i + '" data-kind="stuck">stuck</button></td></tr>');
  }
  faultRows.onclick = function (event) {
    const button = event.target.closest("button[data-kind]");
    if (!button || !state) return;
    const index = Number(button.dataset.i);
    const kind = button.dataset.kind;
    const on = state.faults[index][kind] ? 0 : 1;
    request("/api/fault?role=" + state.config.roles[index].key +
            "&kind=" + kind + "&value=" + on);
  };
}

function updateTables(next) {
  next.chips.forEach(function (chip, i) {
    document.getElementById("chipAngle" + i).textContent = String(chip.angle);
    const health = document.getElementById("chipHealth" + i);
    if (chip.cause === 0) {
      health.innerHTML = '<span class="badge ok">ok</span>';
    } else {
      const name = chip.cause === 1 ? "magnetic" : "no-frame";
      health.innerHTML = '<span class="badge bad">' + name + "</span>";
    }
  });
  document.querySelectorAll("#faultRows button").forEach(function (button) {
    const index = Number(button.dataset.i);
    button.classList.toggle(
      "on", Boolean(next.faults[index][button.dataset.kind]));
  });
}

function mod(x, m) { return ((x % m) + m) % m; }

/* Phase a driven gear so its teeth sit in the Sun's gaps along the line of
 * centres: a Sun tooth at the contact (sunPhase 0) must face a gear gap
 * (gearPhase 0.5), i.e. sunPhase + gearPhase == 0.5. */
function meshOffset(alpha, sunTeeth, gearTeeth) {
  const sunPitch = Math.PI * 2 / sunTeeth;
  const gearPitch = Math.PI * 2 / gearTeeth;
  const sunPhase = mod(alpha, sunPitch) / sunPitch;
  const gearPhase = mod(alpha + Math.PI, gearPitch) / gearPitch;
  return mod(sunPhase + gearPhase - 0.5, 1) * gearPitch;
}

function drawGear(x, y, radius, teeth, rotation, color, label, angle,
                  labelAngle) {
  const toothDepth = Math.max(3, radius * 0.10);
  const outer = radius + toothDepth;
  const inner = Math.max(4, radius - toothDepth);
  const steps = teeth * 2;

  ctx.save();
  ctx.translate(x, y);
  ctx.rotate(rotation);
  ctx.beginPath();
  for (let i = 0; i < steps; i++) {
    const a = (i / steps) * Math.PI * 2;
    const r = i % 2 === 0 ? outer : inner;
    const px = Math.cos(a) * r;
    const py = Math.sin(a) * r;
    if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
  }
  ctx.closePath();
  ctx.fillStyle = color + "1f";
  ctx.strokeStyle = color;
  ctx.lineWidth = 1.5;
  ctx.fill();
  ctx.stroke();

  ctx.beginPath();
  ctx.arc(0, 0, Math.max(4, radius * 0.16), 0, Math.PI * 2);
  ctx.fillStyle = color;
  ctx.fill();

  ctx.beginPath();
  ctx.moveTo(0, 0);
  ctx.lineTo(inner * 0.9, 0);
  ctx.strokeStyle = "#e6edf3";
  ctx.lineWidth = 1;
  ctx.stroke();
  ctx.restore();

  ctx.fillStyle = "#9aa3ad";
  ctx.font = "12px ui-monospace, SFMono-Regular, Consolas, monospace";
  ctx.textAlign = "center";
  const labelDistance = outer + 24;
  const lx = x + Math.cos(labelAngle) * labelDistance;
  const ly = y + Math.sin(labelAngle) * labelDistance;
  ctx.fillText(label + " \u00b7 " + teeth + "t", lx, ly);
  ctx.fillText(angle + "/" + state.config.countsPerTurn, lx, ly + 16);
}

function draw() {
  const rect = canvas.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  const width = Math.max(1, Math.round(rect.width * dpr));
  const height = Math.max(1, Math.round(rect.height * dpr));
  if (canvas.width !== width || canvas.height !== height) {
    canvas.width = width;
    canvas.height = height;
  }
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  const w = rect.width;
  const h = rect.height;
  ctx.clearRect(0, 0, w, h);
  if (!state) return;

  const roles = state.config.roles;
  const teeth = roles.map(function (role) { return role.teeth; });
  const maxTeeth = Math.max.apply(null, teeth);
  const unit = (Math.min(w, h) * 0.85) / (2 * (teeth[0] + 2 * maxTeeth));
  const cx = w / 2;
  const cy = h / 2;
  const placements = [0, -Math.PI / 2, Math.PI / 6, 5 * Math.PI / 6];

  for (let i = roles.length - 1; i >= 1; i--) {
    const distance = (teeth[0] + teeth[i]) * unit;
    const x = cx + Math.cos(placements[i]) * distance;
    const y = cy + Math.sin(placements[i]) * distance;
    const rotation = -state.wheels[i].angle / state.config.countsPerTurn *
                         Math.PI * 2 +
                     meshOffset(placements[i], teeth[0], teeth[i]);
    drawGear(x, y, teeth[i] * unit, teeth[i], rotation,
             COLORS[i % COLORS.length], roles[i].name,
             state.wheels[i].angle, placements[i]);
  }
  drawGear(cx, cy, teeth[0] * unit, teeth[0],
           state.wheels[0].angle / state.config.countsPerTurn * Math.PI * 2,
           COLORS[0], roles[0].name, state.wheels[0].angle, Math.PI / 2);
}

function syncPlay() {
  const button = document.getElementById("play");
  button.textContent = playing ? "Pause" : "Play";
  button.classList.toggle("on", playing);
}

function syncReverse() {
  document.getElementById("reverse").classList.toggle("on", reverse);
}

document.getElementById("angle").addEventListener("input", function (event) {
  if (!state) return;
  playing = false;
  syncPlay();
  request("/api/set?turns=" + state.shaft.turns + "&sun=" + event.target.value);
});
document.getElementById("minusTurn").addEventListener("click", function () {
  if (state) request("/api/move?counts=-" + state.config.countsPerTurn);
});
document.getElementById("plusTurn").addEventListener("click", function () {
  if (state) request("/api/move?counts=" + state.config.countsPerTurn);
});
document.getElementById("play").addEventListener("click", function () {
  playing = !playing;
  syncPlay();
});
document.getElementById("reverse").addEventListener("click", function () {
  reverse = !reverse;
  syncReverse();
});
document.getElementById("speed").addEventListener("input", function (event) {
  speed = Number(event.target.value);
  document.getElementById("speedText").textContent = String(speed);
});
document.getElementById("resync").addEventListener("click",
  function () { request("/api/reset"); });

function tick(now) {
  requestAnimationFrame(tick);
  draw();
  if (!playing || moveInFlight) return;
  if (now - lastMove < 40) return;
  lastMove = now;
  moveInFlight = true;
  const counts = speed * (reverse ? -1 : 1);
  request("/api/move?counts=" + counts).finally(function () {
    moveInFlight = false;
  });
}

request("/api/sample");
requestAnimationFrame(tick);
</script>
</body>
</html>)HTML";
} // namespace GuiPage

#endif /* SIM_TOOLS_GUI_PAGE_H */
