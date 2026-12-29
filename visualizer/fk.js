// Forward kinematics for the arm chain, in real millimetres.
//
// Each IMU reports an ABSOLUTE orientation, so every segment's rotation is a
// world rotation rather than a rotation relative to its parent. A joint is
// therefore just the previous joint plus that segment's own rotated length —
// no rotation accumulation down the chain.
//
// `src` names which sensor drives a segment, which is what makes moving the
// BMI323 from the hand to the finger later a config edit rather than an FK
// rewrite: swap the hand to 'fixed' and give the finger 'bmi'.
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.MGFK = factory();
})(typeof self !== 'undefined' ? self : this, function () {

  const DEG = Math.PI / 180;
  const IDENT = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];

  const mV = (m, v) => [
    m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
    m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
    m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2]];

  function mM(a, b) {
    const r = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
    for (let i = 0; i < 3; i++)
      for (let j = 0; j < 3; j++)
        for (let k = 0; k < 3; k++) r[i][j] += a[i][k] * b[k][j];
    return r;
  }

  function Rx(d) { d *= DEG; const c = Math.cos(d), s = Math.sin(d);
    return [[1, 0, 0], [0, c, -s], [0, s, c]]; }
  function Ry(d) { d *= DEG; const c = Math.cos(d), s = Math.sin(d);
    return [[c, 0, s], [0, 1, 0], [-s, 0, c]]; }
  function Rz(d) { d *= DEG; const c = Math.cos(d), s = Math.sin(d);
    return [[c, -s, 0], [s, c, 0], [0, 0, 1]]; }

  // Lengths are joint-centre to joint-centre, measured on the wearer.
  // `rad` is cosmetic (cylinder thickness) and never enters this maths.
  const SEGMENTS = [
    { name: 'upperarm', len: 350, rad: 45, src: 'bno',   col: [88, 166, 255] },
    { name: 'forearm',  len: 280, rad: 38, src: 'mpu',   col: [240, 136, 62] },
    { name: 'hand',     len: 125, rad: 30, src: 'bmi',   col: [126, 231, 135] },
    { name: 'finger',   len: 75,  rad: 9,  src: 'fixed', col: [210, 153, 34] },
  ];

  // rotations: { bno, mpu, bmi } -> 3x3 world rotation matrices.
  // fingerPitchDeg: fixed curl of the finger in the HAND's frame. Negative
  // points the tip below the hand's forward axis. Rz is the correct axis
  // because every segment's geometry extends along its local +X, so a
  // rotation in the local XY plane is what tilts the tip up or down.
  function fk(rotations, fingerPitchDeg) {
    const joints = [[0, 0, 0]];
    const mats = [];
    let p = [0, 0, 0];
    for (const s of SEGMENTS) {
      let R;
      if (s.src === 'fixed') {
        const parent = mats.length ? mats[mats.length - 1] : IDENT;
        R = mM(parent, Rz(fingerPitchDeg || 0));
      } else {
        R = rotations[s.src] || IDENT;
      }
      mats.push(R);
      p = [p[0] + mV(R, [s.len, 0, 0])[0],
           p[1] + mV(R, [s.len, 0, 0])[1],
           p[2] + mV(R, [s.len, 0, 0])[2]];
      joints.push(p);
    }
    return { joints, tip: p, mats };
  }

  return { SEGMENTS, fk, mM, mV, Rx, Ry, Rz, IDENT };
});
