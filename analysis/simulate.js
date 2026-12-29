// Calculated results, using the same arm model as the visualizer.
//   node analysis/simulate.js     writes the calc_*.csv files in data/
const fs = require('fs'), path = require('path');
const D = require('../visualizer/demo.js'), G = require('../visualizer/geometry.js');
const out = (name, rows) => { fs.writeFileSync(path.join(__dirname, '../data', name), rows.map(r => r.join(',')).join('\n') + '\n'); console.log('data/' + name); };

// Seeded, so the files come out the same every time.
let seed = 7;
const rand = () => { seed = (seed * 48271) % 2147483647; return seed / 2147483647; };
const gauss = () => Math.sqrt(-2 * Math.log(rand())) * Math.cos(2 * Math.PI * rand());

// A tap aimed at the middle of a key, with a random heading error on each sensor.
function tap(id, sd) {
  const a = D.solve(D.keyPoint(id));
  for (const s of ['upper', 'fore', 'hand']) a[s].heading += sd * gauss();
  const p = D.toSheet(D.fingertip(a));
  return { du: p.u - G.keyCenter(id).u, dv: p.v - 45, hit: G.whiteKeyAt(p.u, p.v) === id };
}
const keys = G.whiteKeys().map(k => k.id), N = 4000;
const hits = [['heading_error_deg', 'right_key_percent', 'typical_miss_mm']];
for (let sd = 0; sd <= 5.001; sd += 0.25) {
  let n = 0, sq = 0;
  for (let i = 0; i < N; i++) { const t = tap(keys[i % keys.length], sd); n += t.hit; sq += t.du * t.du; }
  hits.push([sd.toFixed(2), (100 * n / N).toFixed(1), Math.sqrt(sq / N).toFixed(1)]);
}
out('calc_right_key_by_error.csv', hits);

const scatter = [['heading_error_deg', 'along_keyboard_mm', 'depth_mm']];
for (const sd of [0.5, 2]) for (let i = 0; i < 150; i++) { const t = tap('F4', sd); scatter.push([sd, (t.du + G.keyCenter('F4').u).toFixed(1), (t.dv + 45).toFixed(1)]); }
out('calc_tap_scatter.csv', scatter);

// One elbow swivel: the forearm rolls and pitches, but its heading never changes.
const RAD = Math.PI / 180, dt = 0.01, T = 3, w = 2 * Math.PI / T;
function swivel(rollAmp, each) {
  let raw = 0, fixed = 0;
  for (let i = 0; i < T / dt; i++) {
    const t = i * dt, roll = rollAmp * Math.cos(w * t) * RAD, pitch = -25 * Math.sin(w * t) * RAD;
    const dPitch = -25 * w * Math.cos(w * t);
    const gy = dPitch * Math.cos(roll), gz = -dPitch * Math.sin(roll);
    raw += gz * dt; fixed += (gy * Math.sin(roll) + gz * Math.cos(roll)) / Math.cos(pitch) * dt;
    if (each) each(t + dt, raw, fixed);
  }
  return [raw, fixed];
}
const sw = [['time_s', 'adding_up_gz_deg', 'corrected_deg']];
swivel(30, (t, a, b) => sw.push([t.toFixed(2), a.toFixed(2), Math.abs(b) < 0.005 ? '0.00' : b.toFixed(2)]));
out('calc_elbow_swivel.csv', sw);
console.log('swivel by roll:', [20, 30, 45, 60].map(r => r + '°→' + swivel(r)[0].toFixed(0) + '°').join('  '));
console.log(hits.slice(1).filter((_, i) => i % 2 === 0).map(r => r.join(' ')).join(' | '));
