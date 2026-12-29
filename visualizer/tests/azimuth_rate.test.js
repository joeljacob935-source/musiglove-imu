// Locks the azimuth-rate maths used by the firmware's yaw integration.
//
// SCOPE: this validates the FORMULA, not the firmware. `azimuthRate` below is
// a JS mirror of the C++ `azimuthRate()` in
// firmware/arm_tracker/arm_tracker.ino — if you change one, change both. The
// value here is that the maths is pinned with an executable statement of why
// the obvious implementation is wrong, which a comment alone cannot do.
//
// The bug this guards against: the firmware used to integrate the raw Z gyro
// (`myaw += gz * dt`). For ZYX Euler angles,
//     gz = -dPitch*sin(roll) + dYaw*cos(pitch)*cos(roll)
// so gz contains a pitch-rate term whenever the limb is rolled. Integrating it
// raw invents heading out of pure pitching. The error is path-dependent — it
// cancels over a closed loop only when roll is constant — which is why it hid
// during simple motions and only appeared during an elbow swivel with the hand
// planted, a motion that rolls and pitches together.
const test = require('node:test');
const assert = require('node:assert');

const D = Math.PI / 180, R2D = 180 / Math.PI;

// Mirror of the C++ helper, including the singularity clamp.
function azimuthRate(gyDps, gzDps, rollDeg, pitchDeg) {
  const sr = Math.sin(rollDeg / R2D), cr = Math.cos(rollDeg / R2D);
  let cp = Math.cos(pitchDeg / R2D);
  if (Math.abs(cp) < 0.17) cp = cp < 0 ? -0.17 : 0.17;
  return (gyDps * sr + gzDps * cr) / cp;
}

// Forward model: true ZYX Euler rates -> body-frame gyro, in degrees.
function bodyRates(dRoll, dPitch, dYaw, rollDeg, pitchDeg) {
  const sr = Math.sin(rollDeg * D), cr = Math.cos(rollDeg * D);
  const cp = Math.cos(pitchDeg * D), sp = Math.sin(pitchDeg * D);
  return {
    gx: dRoll - dYaw * sp,
    gy: dPitch * cr + dYaw * cp * sr,
    gz: -dPitch * sr + dYaw * cp * cr,
  };
}

// One elbow swivel: roll and pitch both cycle, 90 deg out of phase, and the
// TRUE heading never changes. Returns integrated yaw for both methods.
function swivel(rollAmp) {
  const dt = 0.01, T = 3.0, w = 2 * Math.PI / T;
  let raw = 0, corrected = 0;
  for (let t = 0; t < T; t += dt) {
    const roll = rollAmp * Math.sin(w * t + Math.PI / 2);
    const pitch = -25 * Math.sin(w * t);
    const dPitch = -25 * w * Math.cos(w * t);   // deg/s
    const { gy, gz } = bodyRates(0, dPitch, 0, roll, pitch);
    raw += gz * dt;
    corrected += azimuthRate(gy, gz, roll, pitch) * dt;
  }
  return { raw, corrected };
}

test('raw gz integration invents heading during a rolled pitch sweep', () => {
  // The bug, stated as an assertion. If someone reverts to `myaw += gz*dt`,
  // this documents exactly what they are reintroducing.
  const { raw } = swivel(30);
  assert.ok(Math.abs(raw) > 20,
    `expected the raw-gz error to be large; got ${raw.toFixed(2)} deg`);
});

test('azimuthRate reports zero heading change when heading did not change', () => {
  for (const amp of [0, 15, 30, 45, 60]) {
    const { corrected } = swivel(amp);
    assert.ok(Math.abs(corrected) < 0.5,
      `roll amplitude ${amp} deg: heading drifted ${corrected.toFixed(3)} deg, expected ~0`);
  }
});

test('azimuthRate recovers a genuine heading change', () => {
  // Guards the opposite failure: a "fix" that just returns 0 would pass the
  // test above. Turn at 40 deg/s while rolled and pitched; expect 40 back.
  const roll = 35, pitch = -20, dYaw = 40;
  const { gy, gz } = bodyRates(0, 0, dYaw, roll, pitch);
  const got = azimuthRate(gy, gz, roll, pitch);
  assert.ok(Math.abs(got - dYaw) < 1e-6,
    `expected ${dYaw} deg/s, got ${got}`);
});

test('the singularity clamp keeps yaw finite when the limb points straight up', () => {
  // cos(pitch) -> 0 makes heading undefined. Without the clamp this divides by
  // ~0 and yaw explodes; the arm briefly passing near vertical must not throw
  // the model across the room.
  const got = azimuthRate(1, 1, 10, 89.9);
  assert.ok(Number.isFinite(got) && Math.abs(got) < 20,
    `expected a clamped finite rate, got ${got}`);
});
