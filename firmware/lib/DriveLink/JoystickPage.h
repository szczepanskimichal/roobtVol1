// Phone joystick page (HTML + JavaScript), served at http://192.168.4.1
// Sends /drive?l=..&r=.. every 100 ms (tank mixing done on the phone).
#pragma once
#include <Arduino.h>

const char JOYSTICK_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no">
<title>ROVER-01</title>
<style>
  html, body { margin:0; height:100%; background:#111; color:#eee;
               font-family:sans-serif; touch-action:none; user-select:none;
               -webkit-user-select:none; overflow:hidden; }
  #wrap { display:flex; flex-direction:column; align-items:center;
          justify-content:center; height:100%; gap:18px; }
  h1 { margin:0; font-size:22px; letter-spacing:2px; }
  #base { position:relative; width:260px; height:260px; border-radius:50%;
          background:#222; border:3px solid #444; }
  #knob { position:absolute; width:100px; height:100px; border-radius:50%;
          background:#2a8; left:80px; top:80px; box-shadow:0 0 12px #000; }
  #info { font-family:monospace; font-size:18px; }
  #status { font-size:14px; }
  .ok { color:#4c4; } .bad { color:#e44; }
</style>
</head>
<body>
<div id="wrap">
  <h1>ROVER-01</h1>
  <div id="base"><div id="knob"></div></div>
  <div id="info">L=0 R=0</div>
  <div id="status" class="bad">connecting...</div>
</div>
<script>
const base = document.getElementById('base');
const knob = document.getElementById('knob');
const info = document.getElementById('info');
const statusEl = document.getElementById('status');
const R = 130, KNOB = 50, MAXR = R - KNOB;   // joystick geometry (px)
let jx = 0, jy = 0;                           // joystick -100..100 (up = +y)
let dragging = false, busy = false;

function moveKnob(px, py) {                   // px, py relative to center
  const d = Math.hypot(px, py);
  if (d > MAXR) { px = px * MAXR / d; py = py * MAXR / d; }
  knob.style.left = (R - KNOB + px) + 'px';
  knob.style.top  = (R - KNOB + py) + 'px';
  jx = Math.round(px / MAXR * 100);
  jy = Math.round(-py / MAXR * 100);
}
function fromEvent(e) {
  const r = base.getBoundingClientRect();
  moveKnob(e.clientX - (r.left + r.width / 2), e.clientY - (r.top + r.height / 2));
}
base.addEventListener('pointerdown', e => { dragging = true; base.setPointerCapture(e.pointerId); fromEvent(e); });
base.addEventListener('pointermove', e => { if (dragging) fromEvent(e); });
function release() { dragging = false; moveKnob(0, 0); }
base.addEventListener('pointerup', release);
base.addEventListener('pointercancel', release);

// Tank mixing: forward = both +, turn right = left faster, spin = opposite
function mix() {
  let l = jy + jx, r = jy - jx;
  const m = Math.max(Math.abs(l), Math.abs(r));
  if (m > 100) { l = l * 100 / m; r = r * 100 / m; }
  return [Math.round(l), Math.round(r)];
}

// Heartbeat: send every 100 ms, also 0/0, so the robot knows we are alive
setInterval(() => {
  const [l, r] = mix();
  info.textContent = 'L=' + l + ' R=' + r;
  if (busy) return;                           // previous request still pending
  busy = true;
  const ctrl = new AbortController();
  const t = setTimeout(() => ctrl.abort(), 400);
  fetch('/drive?l=' + l + '&r=' + r, { signal: ctrl.signal, cache: 'no-store' })
    .then(res => res.text())
    .then(txt => { statusEl.textContent = 'connected | ' + txt; statusEl.className = txt.indexOf('LOW') >= 0 ? 'bad' : 'ok'; })
    .catch(() => { statusEl.textContent = 'no link'; statusEl.className = 'bad'; })
    .finally(() => { clearTimeout(t); busy = false; });
}, 100);
</script>
</body>
</html>
)rawliteral";
