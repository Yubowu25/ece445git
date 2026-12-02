#pragma once
// The tuning page served at http://192.168.4.1/. Self-contained: the board is
// its own Wi-Fi access point with no internet, so nothing may load from a CDN.
// Kept out of the .ino because the Arduino preprocessor mangles raw strings.

static const char WEB_UI[] = R"HTML(<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>FumeArm</title>
<style>
:root{--bg:#12151a;--card:#1c2129;--line:#2d3440;--fg:#e9edf2;--dim:#93a0b1;--acc:#ff9f43;--ok:#36c98b;--bad:#ff5f5f;--blue:#4da6ff;--green:#5fd38d}
*{box-sizing:border-box}
html{-webkit-text-size-adjust:100%}
body{margin:0;background:var(--bg);color:var(--fg);font:15px/1.4 system-ui,-apple-system,"Segoe UI",Roboto,sans-serif}
header{position:sticky;top:0;z-index:2;display:flex;align-items:center;gap:10px;padding:10px 14px;background:#0d1014;border-bottom:1px solid var(--line)}
header b{font-size:16px}
.badge{padding:2px 10px;border-radius:999px;background:#333c49;font-weight:600;font-size:13px;white-space:nowrap}
.badge.track{background:#14603f}.badge.hold{background:#1d4f86}.badge.busy{background:#7a5410}.badge.fault{background:#8a2323}
#sub{color:var(--dim);font-size:13px;flex:1;min-width:0;overflow:hidden;text-overflow:ellipsis;white-space:nowrap}
.dot{width:10px;height:10px;border-radius:50%;background:var(--bad);flex:none}
.dot.on{background:var(--ok)}
#msg{padding:8px 14px;background:#171c23;border-bottom:1px solid var(--line);min-height:36px}
main{display:grid;gap:12px;padding:12px;max-width:1040px;margin:0 auto}
@media(min-width:780px){main{grid-template-columns:minmax(320px,400px) 1fr;align-items:start}}
.col{display:grid;gap:12px;min-width:0}
.card{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:12px;min-width:0}
details.card>summary{cursor:pointer;font-weight:600;margin:-2px 0}
details.card[open]>summary{margin-bottom:10px}
canvas{display:block;width:100%;height:auto;border-radius:6px;background:#000}
#cv{image-rendering:pixelated;touch-action:manipulation}
.read{margin:8px 0;font-variant-numeric:tabular-nums}
.dim{color:var(--dim)}.small{font-size:12.5px}
.lamps{display:flex;flex-wrap:wrap;gap:6px;margin:8px 0}
.lamp{padding:2px 8px;border-radius:6px;font-size:12.5px;border:1px solid var(--line);color:var(--dim)}
.lamp.on{border-color:#256d4e;color:var(--ok)}.lamp.off{border-color:#7a2b2b;color:var(--bad)}
.lamp.warn{border-color:#8a6a1a;color:var(--acc)}
.btns{display:flex;flex-wrap:wrap;gap:8px;margin:10px 0}
button{font:inherit;color:var(--fg);background:#2a323e;border:1px solid #3a4453;border-radius:8px;padding:9px 13px;cursor:pointer;touch-action:manipulation;user-select:none;-webkit-user-select:none}
button:active{background:#394555}
button.go{background:#17764c;border-color:#1e9160;font-weight:600;flex:1}
button.stop{background:#8a2a2a;border-color:#a83a3a;font-weight:600}
button.ghost{background:none;color:var(--dim)}
button.confirm{background:#d99a1c;border-color:#f0b840;color:#111;font-weight:600}
#joints.off{opacity:.4}
#joghint{color:var(--acc);margin-bottom:8px}
.btns>button{flex:1}
.joint{padding:8px 0;border-top:1px solid var(--line)}
.joint:first-of-type{border-top:0;padding-top:0}
.jh{display:flex;flex-wrap:wrap;gap:8px;align-items:baseline}
.num{font-variant-numeric:tabular-nums;font-weight:600}
.jb{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin:8px 0}
.jl{display:flex;flex-wrap:wrap;gap:6px;align-items:center}
.jl button{padding:6px 10px;font-size:13px}
.grp{margin:14px 0 4px;font-size:12px;letter-spacing:.06em;text-transform:uppercase;color:var(--acc)}
.grp:first-child{margin-top:0}
.par{padding:6px 0}
.par .top{display:flex;justify-content:space-between;gap:8px}
.par input[type=range]{width:100%;margin:6px 0 2px;accent-color:var(--acc)}
.par .help{color:var(--dim);font-size:12.5px}
.par label{display:flex;gap:8px;align-items:center}
ol{margin:6px 0;padding-left:20px}
#log{font-size:12.5px;color:var(--dim);max-height:180px;overflow:auto;white-space:pre-wrap}
.foot{display:flex;justify-content:space-between;align-items:center;gap:8px}
code{background:#0d1014;padding:1px 5px;border-radius:4px}
</style>
</head>
<body>
<header>
  <b>FumeArm</b>
  <span id="mode" class="badge">...</span>
  <span id="sub"></span>
  <span id="link" class="dot" title="connection to the board"></span>
</header>
<div id="msg">Connecting to the board...</div>
<main>
  <section class="card">
    <canvas id="cv" width="320" height="240"></canvas>
    <div class="read" id="spotline">&nbsp;</div>
    <div class="lamps" id="lamps"></div>
    <div class="btns">
      <button id="bTrack" class="go">Track</button>
      <button id="bHold">Hold</button>
      <button id="bRelax" class="stop">Servos off</button>
    </div>
    <canvas id="chart" width="320" height="120"></canvas>
    <div class="dim small" style="margin-top:6px">Last 15 s. Orange: spot distance from aim (0-12 px), dashed lines are the zone radii. Blue / green: base / elbow command across its limits, dots are feedback.</div>
  </section>

  <div class="col">
    <details class="card" id="ptcard" open style="display:none">
      <summary>Pre-tuned arm (no calibration needed)</summary>
      <div id="ptinfo" class="small"></div>
      <div class="btns"><button id="bRecheck">Check the mounting again</button></div>
      <div class="btns"><button class="ghost" data-or="0">Camera +90&deg;</button><button class="ghost" data-or="1">Mirror camera</button><button class="ghost" data-or="2">Reverse elbow</button><button class="ghost" data-or="3">Reverse base</button></div>
      <div class="dim small" style="margin-top:6px">This build works out how the joints move the hot spot from the arm's geometry in the sketch. The first time it tracks, it hops each joint a little to check which way round the camera and servos are mounted, then remembers. The four buttons set that by hand instead. The numbered sections below are optional here: a probe saved in section 3 takes over from the built-in geometry until you clear it.</div>
    </details>

    <details class="card" id="jogcard" open>
      <summary>1 &middot; Jog and travel limits</summary>
      <div id="joghint" class="small"></div>
      <div id="joints"></div>
      <div class="jl" style="margin-top:8px"><button id="bPark">Park pose = here</button><span class="dim small" id="parkinfo"></span></div>
      <div class="dim small" style="margin-top:8px">Press <b>Hold</b> first. Hold a jog button to keep moving. Jog each joint to the furthest safe position each way and mark it; tracking never leaves those limits. <b>Elbow:</b> find the pulse where the arm is dead straight, then keep both elbow limits on one side of it and at least 330 us (30&deg;) away. Do not hold a joint against the end of its travel: if the message line says a joint <b>stopped following</b>, that number is its real end; set the limit about 50 us inside it. The park pose is only used when feedback is not calibrated.</div>
    </details>

    <details class="card">
      <summary>2 &middot; Feedback calibration</summary>
      <div class="btns"><button id="bFb">Run sweep (about 45 s)</button></div>
      <div id="fbinfo" class="small"></div>
      <div class="dim small" style="margin-top:6px">The arm sweeps each joint slowly across its limits and learns what its feedback voltage means. After this, pressing START never makes the arm jump, and an arm that is forced or blocked has its servo power cut.</div>
    </details>

    <details class="card">
      <summary>3 &middot; Probe (teaches the arm which way is which)</summary>
      <div class="btns"><button id="bProbe">Probe here (about 30 s)</button><button id="bClr" class="ghost">Clear probes</button></div>
      <div id="probeinfo" class="small"></div>
      <div class="dim small" style="margin-top:6px">Hot iron still, in view, near the middle of the image, elbow clearly bent, both joints at least 60 us inside their limits. The arm nudges each joint and measures how the spot moves. Repeat with the iron nearer and further from the base for better accuracy across the bench (up to 4).</div>
    </details>

    <details class="card">
      <summary>4 &middot; Aim point</summary>
      <div class="btns"><button id="bAim">Aim = current spot</button><button id="bCentre">Aim = image centre</button></div>
      <label class="small"><input type="checkbox" id="tapAim"> Tap the image to set the aim point</label>
      <div class="dim small" style="margin-top:6px">Where in the image the iron should end up. If the hood is not directly under the camera, hold the iron where you want it under the hood and press <b>Aim = current spot</b>.</div>
    </details>

    <details class="card">
      <summary>5 &middot; Tuning</summary>
      <div id="params" class="dim">Loading...</div>
    </details>

    <details class="card">
      <summary>Log</summary>
      <div id="log"></div>
    </details>

    <div class="foot">
      <span id="saved" class="dim small"></span>
      <button id="bReset" class="ghost">Factory reset</button>
    </div>
  </div>
</main>
<script>
'use strict';
var $ = function (id) { return document.getElementById(id); };
var X = null, S = null, pver = -1, mseq = -1, fails = 0, built = false, hist = [], timers = {}, ptShown = false;
var NAMES = ['Base', 'Elbow'], SERVO = ['servo 2, J9', 'servo 1, J8'];
var off = document.createElement('canvas'); off.width = 32; off.height = 24;
var LUT = (function () {
  var stops = [[0, 0, 4], [40, 11, 84], [101, 21, 110], [159, 42, 99], [212, 72, 66], [245, 125, 21], [250, 193, 39], [252, 255, 164]];
  var lut = [];
  for (var i = 0; i < 256; i++) {
    var x = Math.sqrt(i / 255) * (stops.length - 1), k = Math.min(stops.length - 2, Math.floor(x)), f = x - k;
    lut.push([0, 1, 2].map(function (c) { return Math.round(stops[k][c] + (stops[k + 1][c] - stops[k][c]) * f); }));
  }
  return lut;
})();

function send(q) { return fetch('/c?' + q, {cache: 'no-store'}).catch(function () {}); }
function fx(v, d) { return (v === null || v === undefined || isNaN(v)) ? '-' : Number(v).toFixed(d); }

function getJson(url, ms) {
  var ctl = new AbortController(), t = setTimeout(function () { ctl.abort(); }, ms);
  return fetch(url, {cache: 'no-store', signal: ctl.signal}).then(function (r) { return r.json(); })
    .finally(function () { clearTimeout(t); });
}

function poll() {
  getJson('/s', 1500).then(function (j) {
    X = j; S = j.s; fails = 0; $('link').className = 'dot on';
    render();
  }).catch(function () {
    if (++fails > 3) { $('link').className = 'dot'; $('msg').textContent = 'No reply from the board. Still joined to its Wi-Fi?'; }
  }).finally(function () { setTimeout(poll, 110); });
}

function buildJoints() {
  var html = '';
  for (var j = 0; j < 2; j++) {
    html += '<div class="joint"><div class="jh"><b>' + NAMES[j] + '</b><span class="dim small">' + SERVO[j] + '</span>' +
      '<span><span class="num" id="jv' + j + '">-</span> us</span><span class="dim small" id="jf' + j + '"></span></div><div class="jb">';
    [-25, -5, 5, 25].forEach(function (d) { html += '<button data-j="' + j + '" data-d="' + d + '">' + (d > 0 ? '+' : '&minus;') + Math.abs(d) + '</button>'; });
    html += '</div><div class="jl"><span class="small">limits <span class="num" id="jl' + j + '">-</span></span>' +
      '<button data-lim="' + j + '" data-max="0">Min = here</button><button data-lim="' + j + '" data-max="1">Max = here</button></div></div>';
  }
  $('joints').innerHTML = html;
  Array.prototype.forEach.call($('joints').querySelectorAll('button[data-d]'), function (b) {
    var q = 'a=jog&j=' + b.dataset.j + '&d=' + b.dataset.d, rep = null;
    var stop = function () { if (rep) { clearInterval(rep); rep = null; } };
    b.addEventListener('pointerdown', function (e) { e.preventDefault(); stop(); send(q); rep = setInterval(function () { send(q); }, 200); });
    ['pointerup', 'pointerleave', 'pointercancel'].forEach(function (n) { b.addEventListener(n, stop); });
  });
  Array.prototype.forEach.call($('joints').querySelectorAll('button[data-lim]'), function (b) {
    b.addEventListener('click', function () { send('a=lim&j=' + b.dataset.lim + '&m=' + b.dataset.max); });
  });
}

function loadParams() {
  getJson('/p', 3000).then(function (list) {
    if (!built) {
      var html = '', group = '';
      list.forEach(function (p) {
        if (p.g !== group) { group = p.g; html += '<div class="grp">' + group + '</div>'; }
        var toggle = p.lo === 0 && p.hi === 1 && p.st === 1;
        html += '<div class="par">';
        if (toggle) html += '<label><input type="checkbox" id="p_' + p.k + '"> ' + p.l + '</label>';
        else html += '<div class="top"><span>' + p.l + '</span><span class="num"><span id="v_' + p.k + '"></span> ' + p.u + '</span></div>' +
          '<input type="range" id="p_' + p.k + '" min="' + p.lo + '" max="' + p.hi + '" step="' + p.st + '">';
        html += '<div class="help">' + p.h + '</div></div>';
      });
      $('params').innerHTML = html;
      $('params').className = '';
      list.forEach(function (p) {
        var el = $('p_' + p.k), toggle = el.type === 'checkbox';
        el.addEventListener(toggle ? 'change' : 'input', function () {
          var v = toggle ? (el.checked ? 1 : 0) : Number(el.value);
          if (!toggle) $('v_' + p.k).textContent = v;
          clearTimeout(timers[p.k]);
          timers[p.k] = setTimeout(function () { send('a=set&k=' + p.k + '&v=' + v); }, 150);
        });
      });
      built = true;
    }
    list.forEach(function (p) {
      var el = $('p_' + p.k);
      if (!el || el === document.activeElement) return;
      if (el.type === 'checkbox') el.checked = p.v >= 0.5;
      else { el.value = p.v; $('v_' + p.k).textContent = Number(p.v); }
    });
  }).catch(function () { pver = -1; });
}

function lamp(label, state) { return '<span class="lamp ' + (state === null ? '' : state ? 'on' : 'off') + '">' + label + '</span>'; }

function render() {
  var m = S.mode, cls = 'badge';
  var pt = S.pt || null, checking = pt && pt.chk;
  if (checking) cls += ' busy'; else if (m === 'TRACK') cls += ' track'; else if (m === 'HOLD') cls += ' hold';
  else if (m === 'FAULT') cls += ' fault'; else if (m === 'PROBE' || m === 'FEEDBACK CAL' || m === 'SYNC') cls += ' busy';
  $('mode').className = cls; $('mode').textContent = m;

  var sub = '';
  if (S.gate !== 'ARMED') {
    if (!S.pg) sub = 'no motor power: needs the 15 V wall charger';
    else if (!S.es) sub = 'E-stop open';
    else if (S.gate === 'READY') sub = 'ready: press the START button';
    else if (S.gate === 'LATCHING') sub = 'waiting for the relay';
    else sub = 'release START';
    if (S.stop) sub += ' (last stop code ' + S.stop + ')';
  } else if (S.busy) sub = S.busy;
  else if (pt && pt.st) sub = 'start-up test: moving both joints a little to prove they are free';
  else if (checking) sub = S.tv ? 'checking which way the camera and servos face (' + pt.hops + ' hops): hold the iron still'
                                : 'waiting for a hot spot (the mounting is checked first, with a few small hops)';
  else if (m === 'TRACK') sub = (S.spot === 'MOVING' ? 'moving to the iron' : S.spot === 'CENTRED' ? 'centred, resting' : 'waiting for a hot spot') + (S.atlim ? ' - at a travel limit' : '');
  else if (m === 'RELAXED') sub = pt && pt.nofb ? 'no joint feedback voltage: servos not driven' : 'servo signal off';
  $('sub').textContent = sub;

  if (S.mseq !== mseq) {
    mseq = S.mseq; $('msg').textContent = S.msg;
    var line = (S.up / 1000).toFixed(1) + ' s  ' + S.msg + '\n';
    $('log').textContent = (line + $('log').textContent).slice(0, 4000);
  }
  if (S.pver !== pver) { pver = S.pver; loadParams(); }

  $('lamps').innerHTML = lamp('E-stop', !!S.es) + lamp('Motor power', !!S.pg) + lamp('Relay', !!S.rl) +
    lamp('Camera ' + fx(X.fps, 1) + ' fps', !!S.cam) + lamp('Feedback', S.fbok ? true : null) +
    (pt && !S.probes.length ? lamp(pt.ok ? 'Mounting checked' : 'Mounting unchecked', pt.ok ? true : null)
                            : lamp('Probes ' + S.probes.length, S.probes.length ? true : null)) +
    (S.estep > 0 ? '<span class="lamp warn">Coarse elbow: ' + fx(S.estep, 0) + ' us jumps</span>' : '');

  $('spotline').innerHTML = S.tv
    ? 'Spot <b>' + fx(S.uv[0], 1) + ', ' + fx(S.uv[1], 1) + '</b> &middot; <b>' + fx(S.err, 1) + ' px</b> from aim &middot; peak ' + fx(S.pk, 0) + ' &deg;C' + (S.tc ? ' &middot; at image edge' : '')
    : '<span class="dim">No hot spot' + (S.cam ? ' (hottest pixel ' + fx(S.pk, 0) + ' &deg;C, room ' + fx(S.amb, 0) + ' &deg;C)' : ': ' + (X.camst || 'no camera frames')) + '</span>';

  for (var j = 0; j < 2; j++) {
    $('jv' + j).textContent = S.eng ? fx(S.cmd[j], 0) : 'off';
    $('jl' + j).textContent = fx(S.lim[2 * j], 0) + ' - ' + fx(S.lim[2 * j + 1], 0) + ' us';
    $('jf' + j).textContent = 'feedback ' + fx(S.fbmv[j], 0) + ' mV' + (S.fbok && S.fbus[j] !== null && S.fbmv[j] >= 40 ? ' = ' + fx(S.fbus[j], 0) + ' us' : '');
  }
  $('parkinfo').textContent = fx(S.park[0], 0) + ' / ' + fx(S.park[1], 0) + ' us';
  // Jog does nothing until the servos are driven: say so instead of looking broken.
  $('joints').className = S.eng ? '' : 'off';
  $('joghint').textContent = S.eng ? '' : S.gate !== 'ARMED' ? 'Jog is off: press the physical START button first.'
    : S.mode === 'FAULT' ? 'Jog is off: clear the fault (press Hold).' : 'Jog is off: press Hold above to drive the servos.';
  $('fbinfo').innerHTML = S.fbok
    ? 'Calibrated. Base ' + fx(S.fbfit[0], 2) + ' mV/us, elbow ' + fx(S.fbfit[2], 2) + ' mV/us.' + (S.fbuse ? '' : ' <span class="dim">(no live reading: servo rail off)</span>')
    : '<span class="dim">Not calibrated yet. Raw now: base ' + fx(S.fbmv[0], 0) + ' mV, elbow ' + fx(S.fbmv[1], 0) + ' mV (about 0 until START powers the servos).</span>';
  $('probeinfo').innerHTML = S.probes.length ? '<ol>' + S.probes.map(function (p) {
    return '<li>at elbow ' + fx(p[1], 0) + ' us: base moves spot ' + fx(Math.hypot(p[2], p[4]), 3) + ' px/us, elbow ' + fx(Math.hypot(p[3], p[5]), 3) + ' px/us</li>';
  }).join('') + '</ol>' + (pt ? '<span class="dim">These probes are in use instead of the built-in geometry. Clear them to go back to it.</span>' : '')
    : pt ? '<span class="dim">No probe saved, and none needed: tracking uses the built-in geometry.</span>'
    : '<span class="dim">No probe yet: tracking is disabled until one is saved.</span>';
  if (pt) {
    if (!ptShown) { ptShown = true; $('ptcard').style.display = ''; $('jogcard').open = false; }
    var state = pt.nofb ? 'No joint feedback voltage, so the servos are not driven. Check the green wires on J11 and J12.'
      : S.probes.length ? 'Using the probes saved below instead of the built-in geometry.'
      : checking ? 'Checking the mounting now: ' + pt.hops + ' hops so far. Hold the hot iron still in view.'
      : pt.ok ? 'Mounting checked. Tracking uses the values below.'
      : pt.auto ? 'Mounting not checked yet. It is checked the first time a hot spot is in view while tracking.'
      : 'Self-check is switched off in the sketch: using its values as written.';
    $('ptinfo').innerHTML = '<b>' + state + '</b><br>In use: CAMERA_ROTATION_DEG <span class="num">' + pt.rot + '</span>, CAMERA_MIRROR <span class="num">' + (pt.mir ? 'true' : 'false') +
      '</span>, BASE_DIRECTION <span class="num">' + (pt.bdir > 0 ? '+1' : '-1') + '</span>, ELBOW_DIRECTION <span class="num">' + (pt.edir > 0 ? '+1' : '-1') +
      '</span>, <span class="num">' + fx(pt.mm, 1) + '</span> mm per pixel. Arm straight at elbow <span class="num">' + fx(pt.str, 0) + '</span> us.' +
      '<br>Travel in use: base <span class="num">' + fx(pt.slim[0], 0) + ' - ' + fx(pt.slim[1], 0) + '</span> us, elbow <span class="num">' + fx(pt.slim[2], 0) + ' - ' + fx(pt.slim[3], 0) + '</span> us.' +
      (pt.fit !== null && pt.fit !== undefined ? '<br><span class="dim">Last check: best fit ' + fx(pt.fit, 2) + ', next best ' + fx(pt.alt, 2) + ' (0 = perfect).</span>' : '');
  }
  $('saved').textContent = S.saved ? 'All settings saved on the board' : 'Saving when the arm is at rest...';

  drawView(); drawChart();
}

function drawView() {
  var cv = $('cv'), g = cv.getContext('2d'), k = 10;
  if (X.img) {
    var bin = atob(X.img), og = off.getContext('2d'), id = og.createImageData(32, 24);
    for (var i = 0; i < 768; i++) { var c = LUT[bin.charCodeAt(i) & 255]; id.data[4 * i] = c[0]; id.data[4 * i + 1] = c[1]; id.data[4 * i + 2] = c[2]; id.data[4 * i + 3] = 255; }
    og.putImageData(id, 0, 0);
    g.imageSmoothingEnabled = false;
    g.drawImage(off, 0, 0, 320, 240);
  } else { g.fillStyle = '#000'; g.fillRect(0, 0, 320, 240); }
  var ax = (S.aim[0] + 0.5) * k, ay = (S.aim[1] + 0.5) * k;
  g.lineWidth = 1.5; g.strokeStyle = 'rgba(255,255,255,.9)';
  g.beginPath(); g.moveTo(ax - 7, ay); g.lineTo(ax + 7, ay); g.moveTo(ax, ay - 7); g.lineTo(ax, ay + 7); g.stroke();
  g.beginPath(); g.arc(ax, ay, S.zone[0] * k, 0, 6.2832); g.stroke();
  g.setLineDash([5, 4]); g.beginPath(); g.arc(ax, ay, S.zone[1] * k, 0, 6.2832); g.stroke(); g.setLineDash([]);
  if (S.tv) {
    g.strokeStyle = '#3df0ff'; g.lineWidth = 2;
    g.beginPath(); g.arc((S.uv[0] + 0.5) * k, (S.uv[1] + 0.5) * k, 9, 0, 6.2832); g.stroke();
  }
}

function drawChart() {
  hist.push({e: S.err, c: S.eng ? S.cmd : null, f: S.fbok ? S.fbus : null});
  if (hist.length > 130) hist.shift();
  var cv = $('chart'), g = cv.getContext('2d'), W = cv.width, H = cv.height, n = 130;
  g.fillStyle = '#0d1014'; g.fillRect(0, 0, W, H);
  var ye = function (e) { return H - 4 - Math.min(e, 12) / 12 * (H - 8); };
  g.strokeStyle = 'rgba(255,255,255,.25)'; g.lineWidth = 1; g.setLineDash([4, 4]);
  [S.zone[0], S.zone[1]].forEach(function (z) { g.beginPath(); g.moveTo(0, ye(z)); g.lineTo(W, ye(z)); g.stroke(); });
  g.setLineDash([]);
  var xAt = function (i) { return (i + n - hist.length) * W / (n - 1); };
  var yj = function (us, j) { var lo = S.lim[2 * j], hi = S.lim[2 * j + 1]; return H - 4 - Math.max(0, Math.min(1, (us - lo) / (hi - lo))) * (H - 8); };
  [['#4da6ff', 0], ['#5fd38d', 1]].forEach(function (t) {
    var j = t[1], pen = false;
    g.strokeStyle = t[0]; g.fillStyle = t[0]; g.lineWidth = 1.2; g.beginPath();
    hist.forEach(function (h, i) {
      if (!h.c) { pen = false; return; }
      if (pen) g.lineTo(xAt(i), yj(h.c[j], j)); else g.moveTo(xAt(i), yj(h.c[j], j));
      pen = true;
    });
    g.stroke();
    hist.forEach(function (h, i) { if (h.f && h.f[j] !== null && i % 2 === 0) g.fillRect(xAt(i) - 1, yj(h.f[j], j) - 1, 2, 2); });
  });
  var penE = false;
  g.strokeStyle = '#ff9f43'; g.lineWidth = 2; g.beginPath();
  hist.forEach(function (h, i) {
    if (h.e === null || h.e === undefined) { penE = false; return; }
    if (penE) g.lineTo(xAt(i), ye(h.e)); else g.moveTo(xAt(i), ye(h.e));
    penE = true;
  });
  g.stroke();
}

// Risky actions are confirmed on the page itself: the first tap turns the
// button amber and shows the warning, a second tap within 6 s goes ahead.
// Browser confirm() pop-ups are not used because phone in-app browsers
// silently suppress them, which made the buttons look dead.
var asking = null, askTimer = null;
function cancelAsk() {
  if (!asking) return;
  clearTimeout(askTimer);
  asking.textContent = asking.dataset.label;
  asking.className = asking.dataset.cls;
  asking = null;
}
function twoTap(button, warning, action) {
  if (asking === button) { cancelAsk(); action(); return; }
  cancelAsk();
  asking = button;
  button.dataset.label = button.textContent;
  button.dataset.cls = button.className;
  button.textContent = 'Tap again to confirm';
  button.className += ' confirm';
  $('msg').textContent = warning;
  askTimer = setTimeout(cancelAsk, 6000);
}
// Without usable feedback the first engage jumps to the park pose.
function engage(button, query) {
  if (!S || S.eng || S.fbuse) { cancelAsk(); send(query); return; }
  twoTap(button, 'Servos will snap straight to the park pose (' + fx(S.park[0], 0) + ' / ' + fx(S.park[1], 0) +
    ' us). Put the arm near that pose and keep clear, then tap again.', function () { send(query); });
}

buildJoints();
$('bTrack').onclick = function () { engage($('bTrack'), 'a=track'); };
$('bHold').onclick = function () { if (S && S.mode === 'FAULT') send('a=clear'); else engage($('bHold'), 'a=hold'); };
$('bRelax').onclick = function () { cancelAsk(); send(S && S.mode === 'FAULT' ? 'a=clear' : 'a=relax'); };
$('bPark').onclick = function () { send('a=park'); };
$('bFb').onclick = function () {
  twoTap($('bFb'), 'The arm will sweep both joints across their full travel limits. Clear the whole range, then tap again.', function () { send('a=fbcal'); });
};
$('bProbe').onclick = function () { send('a=probe'); };
$('bClr').onclick = function () {
  twoTap($('bClr'), 'This deletes all saved probes; tracking stops until you probe again. Tap again to delete.', function () { send('a=clrprobes'); });
};
$('bAim').onclick = function () { send('a=aimhere'); };
$('bRecheck').onclick = function () { send('a=recheck'); };
Array.prototype.forEach.call(document.querySelectorAll('button[data-or]'), function (b) {
  b.addEventListener('click', function () {
    twoTap(b, 'This changes which way the arm believes the camera or a servo faces. If it is wrong the arm moves away from the iron: keep clear, then tap again.', function () { send('a=orient&j=' + b.dataset.or); });
  });
});
$('bCentre').onclick = function () { send('a=aim&u=15.5&v=11.5'); };
$('bReset').onclick = function () {
  twoTap($('bReset'), 'This erases limits, calibration, probes and tuning. Tap again to reset everything.', function () { send('a=defaults'); });
};
$('cv').addEventListener('click', function (e) {
  if (!$('tapAim').checked) return;
  var r = e.currentTarget.getBoundingClientRect();
  send('a=aim&u=' + ((e.clientX - r.left) / r.width * 32 - 0.5).toFixed(2) + '&v=' + ((e.clientY - r.top) / r.height * 24 - 0.5).toFixed(2));
});
poll();
</script>
</body>
</html>
)HTML";
