// A simulated arm that plays a tune, so the page can be tried without hardware.
//
// The arm model runs forwards: angles in, fingertip out. This runs it
// backwards: it picks the fingertip position for each note, then works out the
// angles that would put it there. Those angles go through the same update()
// as real sensor data.
//
// arm.html?demo        perfect angles
// arm.html?demo=drift  the hand's heading drifts at the rate measured on the
//                      real sensor before the fix: 81 degrees in 42 seconds
(function (root, factory) {
  if (typeof module === 'object' && module.exports)
    module.exports = factory(require('./fk.js'), require('./geometry.js'));
  else root.MGDemo = factory(root.MGFK, root.MGGeom);
})(typeof self !== 'undefined' ? self : this, function (FK, G) {

  const R2D = 180 / Math.PI;
  const DRIFT = 81 / 42;                     // deg/s, measured
  const PIANO = { x: 420, y: -250, z: -82 }; // where arm.html puts the piano
  const HAND_PITCH = -10, CURL = -35;        // degrees
  const NOTE_MS = 500;
  // Twinkle Twinkle Little Star
  const TUNE = 'C C G G A A G - F F E E D D C -'.split(' ').map(n => (n === '-' ? null : n + '4'));

  const add = (a, b) => a.map((v, i) => v + b[i]);
  const sub = (a, b) => a.map((v, i) => v - b[i]);
  const mul = (a, k) => a.map(v => v * k);
  const dot = (a, b) => a.reduce((s, v, i) => s + v * b[i], 0);
  const unit = a => mul(a, 1 / Math.hypot(...a));
  const [UPPER, FORE, HAND, FINGER] = FK.SEGMENTS.map(s => s.len);

  const point = (heading, pitch) => FK.mM(FK.Ry(heading), FK.Rz(pitch));
  const angles = d => ({ heading: Math.atan2(-d[2], d[0]) * R2D, pitch: Math.asin(d[1]) * R2D });

  // The three segment angles that put the fingertip at `tip`.
  function solve(tip) {
    const hand = { heading: Math.atan2(-tip[2], tip[0]) * R2D * 0.5, pitch: HAND_PITCH };
    const R = point(hand.heading, hand.pitch);
    const wrist = sub(sub(tip, FK.mV(R, [HAND, 0, 0])),
                      FK.mV(FK.mM(R, FK.Rz(CURL)), [FINGER, 0, 0]));
    // The elbow sits on a circle around the shoulder-to-wrist line. Take the
    // point on it that hangs down and slightly outwards.
    const L = Math.hypot(...wrist), dir = unit(wrist);
    const along = (UPPER * UPPER - FORE * FORE + L * L) / (2 * L);
    const out = Math.sqrt(Math.max(0, UPPER * UPPER - along * along));
    const pole = [0, -1, 0.45];
    const side = unit(sub(pole, mul(dir, dot(pole, dir))));
    const elbow = add(mul(dir, along), mul(side, out));
    return { upper: angles(unit(elbow)), fore: angles(unit(sub(wrist, elbow))), hand };
  }

  // Where the arm model says the fingertip is, for a set of segment angles.
  function fingertip(a) {
    return FK.fk({ bno: point(a.upper.heading, a.upper.pitch), mpu: point(a.fore.heading, a.fore.pitch),
                   bmi: point(a.hand.heading, a.hand.pitch) }, CURL).tip;
  }

  const toWorld = (u, v, lift) => [PIANO.x + v, PIANO.y + lift, PIANO.z + u];
  const toSheet = p => ({ u: p[2] - PIANO.z, v: p[0] - PIANO.x });
  const keyPoint = id => toWorld(G.keyCenter(id).u, 45, -4);

  // The same JSON the ESP32 sends.
  function packet(a, driftDeg) {
    const h = a.upper.heading / R2D / 2, p = a.upper.pitch / R2D / 2;
    return {
      // arm.html swaps qj and qk to undo how the real sensor is mounted
      qw: Math.cos(h) * Math.cos(p), qi: Math.sin(h) * Math.sin(p),
      qk: Math.sin(h) * Math.cos(p), qj: Math.cos(h) * Math.sin(p),
      roll: 0, pitch: a.fore.pitch, yaw: a.fore.heading,
      hr: 0, hp: a.hand.pitch, hy: a.hand.heading + (driftDeg || 0),
      tap: 0, vel: 0, bno: 1, mpu: 1, bmi: 1, bhz: 200,
    };
  }

  function at(ms) {
    const i = Math.floor(ms / NOTE_MS), f = (ms % NOTE_MS) / NOTE_MS;
    const id = k => { for (let j = k; ; j--) { const n = TUNE[((j % TUNE.length) + TUNE.length) % TUNE.length]; if (n) return n; } };
    const from = keyPoint(id(i - 1)), to = keyPoint(id(i));
    const s = Math.min(1, f / 0.55), e = s * s * (3 - 2 * s);       // glide, then press
    const rest = !TUNE[i % TUNE.length];
    const lift = rest ? 30 : 30 * (1 - Math.max(0, Math.min(1, (f - 0.5) / 0.2))) * Math.min(1, f / 0.15 + 0.2);
    const tip = add(from, mul(sub(to, from), e)); tip[1] += lift;
    return { i, note: rest ? null : id(i), tip, pressed: !rest && f > 0.86 };
  }

  function run({ drift, update, logTrial, setKey, stats }) {
    const t0 = performance.now(); let last = -1;
    const box = document.createElement('div');
    box.style.cssText = 'position:absolute;top:12px;left:14px;font-size:14px;line-height:1.7';
    document.getElementById('scene').appendChild(box);
    setInterval(() => {
      const ms = performance.now() - t0, now = at(ms), off = drift ? DRIFT * ms / 1000 : 0;
      if (now.note) setKey(now.note);
      update(packet(solve(now.tip), off));
      if (now.pressed && now.i !== last) { last = now.i; logTrial(90); }
      const all = stats(), hit = all.filter(x => x.detected === x.intended).length;
      box.textContent = 'Simulated arm. ' + (drift ? 'Hand has drifted ' + off.toFixed(0) + '°. ' : 'No drift. ') +
                        'Right key: ' + hit + ' of ' + all.length;
    }, 10);
  }

  return { run, solve, fingertip, packet, at, keyPoint, toSheet, DRIFT, TUNE };
});
