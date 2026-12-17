//! Terminal and HTML trace output. The HTML is self-contained so the trace
//! can be opened on a laptop or a phone browser without a server.

use crate::geom::Vec2;
use crate::sim::Frame;
use std::fs;
use std::io::{self, Write};
use std::path::Path;

fn json_escape(input: &str) -> String {
    let mut out = String::with_capacity(input.len() + 8);
    for ch in input.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if c < ' ' => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out
}

fn path_json(path: &[Vec2]) -> String {
    let mut parts = Vec::with_capacity(path.len());
    for p in path {
        parts.push(format!("[{:.3},{:.3}]", p.x, p.y));
    }
    format!("[{}]", parts.join(","))
}

fn frames_json(frames: &[Frame]) -> String {
    let mut parts = Vec::with_capacity(frames.len());
    for f in frames {
        let camera: Vec<String> = f
            .camera
            .iter()
            .map(|row| format!("\"{}\"", json_escape(row)))
            .collect();
        parts.push(format!(
            concat!(
                "{{",
                "\"t\":{:.2},",
                "\"phase\":\"{}\",",
                "\"drone\":[{:.3},{:.3},{:.3},{:.3}],",
                "\"phone\":[{:.3},{:.3}],",
                "\"phone_u\":{:.3},",
                "\"phone_d\":{:.3},",
                "\"clearance\":{:.3},",
                "\"source\":\"{}\",",
                "\"person\":[{:.3},{:.3},{:.3}],",
                "\"planned\":{},",
                "\"actual\":{},",
                "\"cam\":[{}],",
                "\"msg\":\"{}\"",
                "}}"
            ),
            f.t,
            json_escape(&f.phase),
            f.drone.x,
            f.drone.y,
            f.drone.z,
            f.yaw,
            f.phone.x,
            f.phone.y,
            f.phone_uncertainty,
            f.phone_distance,
            f.clearance,
            f.source,
            f.person.x,
            f.person.y,
            f.person.z,
            path_json(&f.planned),
            path_json(&f.actual),
            camera.join(","),
            json_escape(&f.message),
        ));
    }
    format!("[{}]", parts.join(","))
}

fn summary_json(frames: &[Frame]) -> String {
    let min_phone = frames
        .iter()
        .map(|f| f.phone_distance)
        .fold(f32::INFINITY, f32::min);
    let min_clearance = frames
        .iter()
        .map(|f| f.clearance)
        .fold(f32::INFINITY, f32::min);
    let violations = frames
        .iter()
        .filter(|f| f.phone_distance < 1.45)
        .count();
    let landed = frames.last().map(|f| f.phase == "landed").unwrap_or(false);
    format!(
        "{{\"frames\":{},\"min_phone\":{:.3},\"min_clearance\":{:.3},\"violations\":{},\"landed\":{}}}",
        frames.len(),
        if min_phone.is_finite() { min_phone } else { 0.0 },
        if min_clearance.is_finite() { min_clearance } else { 0.0 },
        violations,
        landed
    )
}

const TEMPLATE: &str = r#"<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>OpenUav flight trace</title>
<style>
  :root { color-scheme: dark; }
  * { box-sizing: border-box; }
  body { margin: 0; background: #0b0f14; color: #dbe4ee; font: 14px/1.45 ui-monospace, SFMono-Regular, Menlo, monospace; }
  header { padding: 18px 22px 10px; border-bottom: 1px solid #1e2937; }
  h1 { margin: 0 0 4px; font-size: 20px; letter-spacing: 0.02em; }
  .sub { color: #8fa3b8; font-size: 13px; }
  main { padding: 18px 22px 30px; display: grid; grid-template-columns: minmax(0, 1.4fr) minmax(300px, 1fr); gap: 18px; }
  @media (max-width: 900px) { main { grid-template-columns: 1fr; } }
  .panel { background: #111821; border: 1px solid #223041; border-radius: 10px; padding: 14px; min-width: 0; }
  .panel h2 { margin: 0 0 10px; font-size: 13px; color: #9fb3c8; font-weight: 600; text-transform: uppercase; letter-spacing: 0.08em; }
  canvas { width: 100%; height: auto; display: block; background: #0a0e13; border-radius: 6px; }
  .controls { display: flex; gap: 10px; align-items: center; margin: 12px 0 4px; flex-wrap: wrap; }
  button { background: #1b2735; color: #dbe4ee; border: 1px solid #31455c; border-radius: 6px; padding: 7px 12px; font: inherit; cursor: pointer; }
  button:hover { background: #243447; }
  input[type=range] { flex: 1; min-width: 160px; accent-color: #f2b544; }
  .readouts { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 8px; margin-top: 12px; }
  .readout { background: #0c1219; border: 1px solid #1d2937; border-radius: 7px; padding: 8px 10px; }
  .readout .k { color: #8fa3b8; font-size: 11px; text-transform: uppercase; letter-spacing: 0.06em; }
  .readout .v { font-size: 16px; margin-top: 2px; }
  .warn { color: #f2b544; }
  .bad { color: #ff7b72; }
  .msg { margin-top: 12px; color: #b9c7d6; min-height: 2.4em; }
  .legend { display: flex; gap: 14px; flex-wrap: wrap; margin-top: 10px; color: #8fa3b8; font-size: 12px; }
  .swatch { display: inline-block; width: 10px; height: 10px; border-radius: 2px; margin-right: 5px; vertical-align: -1px; }
  pre.camera { margin: 0; font-size: 10px; line-height: 1.05; letter-spacing: 0; }
</style>
</head>
<body>
<header>
  <h1>OpenUav flight trace</h1>
  <div class="sub">Planned path in gold, flown path in blue, phone keep-out in dashed blue, AprilTag pad in green.</div>
</header>
<main>
  <div>
    <div class="panel">
      <h2>Top-down plan and flight</h2>
      <canvas id="map" width="900" height="620"></canvas>
      <div class="legend">
        <span><span class="swatch" style="background:#f2b544"></span>planned</span>
        <span><span class="swatch" style="background:#6cb6ff"></span>flown</span>
        <span><span class="swatch" style="background:#4d7cff"></span>phone / BLE fix</span>
        <span><span class="swatch" style="background:#3ddc84"></span>landing pad</span>
        <span><span class="swatch" style="background:#ff6b6b"></span>person</span>
        <span><span class="swatch" style="background:#dbe4ee"></span>drone</span>
      </div>
    </div>
    <div class="panel" style="margin-top:18px">
      <h2>Playback</h2>
      <div class="controls">
        <button id="play">Pause</button>
        <input id="seek" type="range" min="0" max="1000" value="0">
        <span id="time">0.00 s</span>
      </div>
      <div class="readouts">
        <div class="readout"><div class="k">Phase</div><div class="v" id="phase">-</div></div>
        <div class="readout"><div class="k">Drone</div><div class="v" id="drone">-</div></div>
        <div class="readout"><div class="k">Distance to phone</div><div class="v" id="phoned">-</div></div>
        <div class="readout"><div class="k">Obstacle clearance</div><div class="v" id="clear">-</div></div>
      </div>
      <div class="msg" id="msg"></div>
    </div>
  </div>
  <div>
    <div class="panel">
      <h2>Drone camera view</h2>
      <canvas id="cam" width="640" height="320"></canvas>
      <div class="sub" style="margin-top:10px">Coarse first-person render from the simulator. A real build replaces this with the depth camera and detector feed.</div>
    </div>
    <div class="panel" style="margin-top:18px">
      <h2>Run summary</h2>
      <div class="readouts" style="grid-template-columns:1fr">
        <div class="readout"><div class="k">Frames</div><div class="v" id="sframes">-</div></div>
        <div class="readout"><div class="k">Minimum phone distance</div><div class="v" id="sphone">-</div></div>
        <div class="readout"><div class="k">Minimum obstacle clearance</div><div class="v" id="sclear">-</div></div>
        <div class="readout"><div class="k">Keep-out violations</div><div class="v" id="sviol">-</div></div>
        <div class="readout"><div class="k">Landed</div><div class="v" id="sland">-</div></div>
      </div>
    </div>
  </div>
</main>
<script>
const FRAMES = __FRAMES_JSON__;
const SUMMARY = __SUMMARY_JSON__;
const WORLD = { x0: -1.5, y0: -1.5, x1: 13.5, y1: 10.5 };
const obstacles = [
  { min: [-0.15, -0.15], max: [0.15, 9.15] },
  { min: [11.85, -0.15], max: [12.15, 4.5] },
  { min: [11.85, 6.0], max: [12.15, 9.15] },
  { min: [-0.15, -0.15], max: [12.15, 0.15] },
  { min: [-0.15, 8.85], max: [12.15, 9.15] },
  { min: [5.1, 1.5], max: [6.9, 2.5] },
  { min: [8.8, 3.8], max: [9.2, 4.2] },
  { min: [10.35, 6.85], max: [10.65, 7.15] }
];
const phone = [2.0, 2.0];
const pad = [2.0, 5.5];
const padHalf = 0.4;

const map = document.getElementById('map');
const mctx = map.getContext('2d');
const cam = document.getElementById('cam');
const cctx = cam.getContext('2d');
const seek = document.getElementById('seek');
const timeEl = document.getElementById('time');
const playBtn = document.getElementById('play');
const phaseEl = document.getElementById('phase');
const droneEl = document.getElementById('drone');
const phonedEl = document.getElementById('phoned');
const clearEl = document.getElementById('clear');
const msgEl = document.getElementById('msg');

let index = 0;
let playing = true;
let lastFrame = null;

function sx(x) { return (x - WORLD.x0) / (WORLD.x1 - WORLD.x0) * map.width; }
function sy(y) { return (WORLD.y1 - y) / (WORLD.y1 - WORLD.y0) * map.height; }

function drawMap(f) {
  mctx.clearRect(0, 0, map.width, map.height);
  mctx.fillStyle = '#0a0e13';
  mctx.fillRect(0, 0, map.width, map.height);
  mctx.strokeStyle = '#16202b';
  mctx.lineWidth = 1;
  for (let x = 0; x <= 12; x += 1) {
    mctx.beginPath(); mctx.moveTo(sx(x), 0); mctx.lineTo(sx(x), map.height); mctx.stroke();
  }
  for (let y = 0; y <= 8; y += 1) {
    mctx.beginPath(); mctx.moveTo(0, sy(y)); mctx.lineTo(map.width, sy(y)); mctx.stroke();
  }
  mctx.fillStyle = '#101820';
  for (const o of obstacles) {
    mctx.fillRect(sx(o.min[0]), sy(o.max[1]), sx(o.max[0]) - sx(o.min[0]), sy(o.min[1]) - sy(o.max[1]));
    mctx.strokeStyle = '#2a3b4f';
    mctx.strokeRect(sx(o.min[0]), sy(o.max[1]), sx(o.max[0]) - sx(o.min[0]), sy(o.min[1]) - sy(o.max[1]));
  }
  // phone keep-out
  mctx.beginPath();
  mctx.arc(sx(phone[0]), sy(phone[1]), 1.5 / (WORLD.x1 - WORLD.x0) * map.width, 0, Math.PI * 2);
  mctx.strokeStyle = 'rgba(77,124,255,0.7)';
  mctx.setLineDash([6, 5]);
  mctx.stroke();
  mctx.setLineDash([]);
  // pad
  mctx.fillStyle = 'rgba(61,220,132,0.18)';
  mctx.fillRect(sx(pad[0] - padHalf), sy(pad[1] + padHalf), padHalf * 2 / (WORLD.x1 - WORLD.x0) * map.width, padHalf * 2 / (WORLD.y1 - WORLD.y0) * map.height);
  mctx.strokeStyle = '#3ddc84';
  mctx.strokeRect(sx(pad[0] - padHalf), sy(pad[1] + padHalf), padHalf * 2 / (WORLD.x1 - WORLD.x0) * map.width, padHalf * 2 / (WORLD.y1 - WORLD.y0) * map.height);
  // planned path
  if (f.planned.length > 1) {
    mctx.beginPath();
    mctx.moveTo(sx(f.planned[0][0]), sy(f.planned[0][1]));
    for (let i = 1; i < f.planned.length; i++) mctx.lineTo(sx(f.planned[i][0]), sy(f.planned[i][1]));
    mctx.strokeStyle = f.phase === 'preflight' ? '#ffffff' : '#f2b544';
    mctx.lineWidth = f.phase === 'preflight' ? 3 : 2;
    mctx.setLineDash(f.phase === 'preflight' ? [1, 0] : [8, 5]);
    mctx.stroke();
    mctx.setLineDash([]);
  }
  // flown path
  if (f.actual.length > 1) {
    mctx.beginPath();
    mctx.moveTo(sx(f.actual[0][0]), sy(f.actual[0][1]));
    for (let i = 1; i < f.actual.length; i++) mctx.lineTo(sx(f.actual[i][0]), sy(f.actual[i][1]));
    mctx.strokeStyle = 'rgba(108,182,255,0.85)';
    mctx.lineWidth = 2;
    mctx.stroke();
  }
  // phone
  mctx.beginPath(); mctx.arc(sx(phone[0]), sy(phone[1]), 5, 0, Math.PI * 2);
  mctx.fillStyle = '#4d7cff'; mctx.fill();
  mctx.beginPath(); mctx.arc(sx(phone[0]), sy(phone[1]), 12, 0, Math.PI * 2);
  mctx.strokeStyle = 'rgba(77,124,255,0.35)'; mctx.stroke();
  // pad marker
  mctx.beginPath(); mctx.arc(sx(pad[0]), sy(pad[1]), 7, 0, Math.PI * 2);
  mctx.strokeStyle = '#3ddc84'; mctx.stroke();
  // person
  mctx.beginPath(); mctx.arc(sx(f.person[0]), sy(f.person[1]), 8, 0, Math.PI * 2);
  mctx.fillStyle = '#ff6b6b'; mctx.fill();
  // drone
  const dx = sx(f.drone[0]), dy = sy(f.drone[1]);
  mctx.save();
  mctx.translate(dx, dy);
  mctx.rotate(f.drone[3]);
  mctx.beginPath(); mctx.moveTo(0, -10); mctx.lineTo(7, 7); mctx.lineTo(0, 4); mctx.lineTo(-7, 7); mctx.closePath();
  mctx.fillStyle = '#dbe4ee'; mctx.fill();
  mctx.restore();
  // BLE uncertainty ring
  if (f.source === 'ble') {
    mctx.beginPath();
    mctx.arc(sx(f.phone[0]), sy(f.phone[1]), f.phone_u / (WORLD.x1 - WORLD.x0) * map.width, 0, Math.PI * 2);
    mctx.strokeStyle = 'rgba(242,181,68,0.45)';
    mctx.stroke();
  }
}

function drawCamera(f) {
  cctx.clearRect(0, 0, cam.width, cam.height);
  cctx.fillStyle = '#05070a';
  cctx.fillRect(0, 0, cam.width, cam.height);
  const cells = f.cam;
  if (!cells || cells.length === 0) return;
  const cols = cells[0].length;
  const rowCount = cells.length;
  const cw = cam.width / cols;
  const ch = cam.height / rowCount;
  const colors = {
    ' ': '#05070a',
    '.': '#1b2a38',
    ':': '#3c5a70',
    'o': '#b8742a',
    '#': '#c24b2e',
    '@': '#ff8a6b'
  };
  for (let y = 0; y < rowCount; y++) {
    for (let x = 0; x < cols; x++) {
      const cell = cells[y][x] || ' ';
      cctx.fillStyle = colors[cell] || '#05070a';
      cctx.fillRect(x * cw, y * ch, cw + 1, ch + 1);
    }
  }
}

function draw(f) {
  lastFrame = f;
  drawMap(f);
  drawCamera(f);
  phaseEl.textContent = f.phase;
  droneEl.textContent = f.drone[0].toFixed(2) + ', ' + f.drone[1].toFixed(2) + ' m, ' + f.drone[2].toFixed(2) + ' m';
  phonedEl.textContent = f.phone_d.toFixed(2) + ' m';
  clearEl.textContent = f.clearance.toFixed(2) + ' m';
  msgEl.textContent = f.msg;
  seek.value = Math.round((f.t / (FRAMES.length ? FRAMES[FRAMES.length - 1].t : 1)) * 1000);
  timeEl.textContent = f.t.toFixed(2) + ' s';
  document.getElementById('sframes').textContent = SUMMARY.frames;
  document.getElementById('sphone').textContent = SUMMARY.min_phone.toFixed(2) + ' m';
  document.getElementById('sclear').textContent = SUMMARY.min_clearance.toFixed(2) + ' m';
  document.getElementById('sviol').textContent = SUMMARY.violations;
  const sl = document.getElementById('sland');
  sl.textContent = SUMMARY.landed ? 'yes' : 'no';
  sl.className = 'v ' + (SUMMARY.landed ? '' : 'warn');
}

function step() {
  if (index >= FRAMES.length - 1) {
    index = 0;
  }
  index++;
  draw(FRAMES[index]);
}

seek.addEventListener('input', () => {
  const t = (seek.value / 1000) * (FRAMES[FRAMES.length - 1].t);
  let lo = 0, hi = FRAMES.length - 1, found = 0;
  while (lo <= hi) {
    const mid = (lo + hi) >> 1;
    if (FRAMES[mid].t <= t) { found = mid; lo = mid + 1; } else { hi = mid - 1; }
  }
  index = found;
  draw(FRAMES[index]);
});

playBtn.addEventListener('click', () => {
  playing = !playing;
  playBtn.textContent = playing ? 'Pause' : 'Play';
});

setInterval(() => { if (playing) step(); }, 55);
draw(FRAMES[0]);
</script>
</body>
</html>
"#;

pub fn write_html(frames: &[Frame], path: &Path) -> io::Result<()> {
    let json = frames_json(frames);
    let summary = summary_json(frames);
    let html = TEMPLATE
        .replace("__FRAMES_JSON__", &json)
        .replace("__SUMMARY_JSON__", &summary);
    fs::write(path, html)
}

pub fn write_csv(frames: &[Frame], path: &Path) -> io::Result<()> {
    let mut file = fs::File::create(path)?;
    writeln!(
        file,
        "t,phase,x,y,z,yaw,phone_x,phone_y,phone_distance,phone_uncertainty,clearance,person_x,person_y"
    )?;
    for f in frames {
        writeln!(
            file,
            "{:.3},{},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3}",
            f.t,
            f.phase.replace(',', " "),
            f.drone.x,
            f.drone.y,
            f.drone.z,
            f.yaw,
            f.phone.x,
            f.phone.y,
            f.phone_distance,
            f.phone_uncertainty,
            f.clearance,
            f.person.x,
            f.person.y
        )?;
    }
    Ok(())
}