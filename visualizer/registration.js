// Four-corner registration: recovers where the printed sheet actually sits
// relative to the shoulder, from N fingertip captures taken on known sheet
// landmarks.
//
// The fit is deliberately 4-DOF — yaw about world Y plus a 3D translation —
// not a full 6-DOF rigid fit. The sheet lies flat on a level table, so roll
// and pitch really are zero, and four near-coplanar points make out-of-plane
// rotation badly conditioned: left free, it would invent a fake table tilt to
// absorb real FK error, hiding exactly what the test is trying to measure.
// The out-of-plane spread is reported separately instead.
//
// Constraining the problem to a plane also makes it a closed-form 2D fit, so
// no SVD is needed.
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.MGReg = factory();
})(typeof self !== 'undefined' ? self : this, function () {

  // worldPts: [[x,y,z], ...] fingertip captures, mm.
  // sheetPts: [{u,v}, ...] the known landmark coordinates, same order.
  function fitYawTranslation(worldPts, sheetPts) {
    const n = worldPts.length;
    if (sheetPts.length !== n) {
      throw new Error('registration needs matched point pairs: got ' + n +
                      ' world points and ' + sheetPts.length + ' sheet points');
    }
    if (n < 3) {
      throw new Error('registration needs at least 3 matched point pairs, got ' + n);
    }

    // Sheet-local (u,v) maps to a local 3D frame as (x=v, z=u); solve in that
    // plane against the captured (x,z).
    const a = sheetPts.map(p => ({ x: p.v, z: p.u }));
    const b = worldPts.map(p => ({ x: p[0], z: p[2] }));

    const mean = (arr, k) => arr.reduce((s, p) => s + p[k], 0) / n;
    const ax0 = mean(a, 'x'), az0 = mean(a, 'z');
    const bx0 = mean(b, 'x'), bz0 = mean(b, 'z');

    let S1 = 0, S2 = 0, aa = 0;
    for (let i = 0; i < n; i++) {
      const ax = a[i].x - ax0, az = a[i].z - az0;
      const bx = b[i].x - bx0, bz = b[i].z - bz0;
      S1 += ax * bx + az * bz;   // aligned component
      S2 += az * bx - ax * bz;   // perpendicular component
      aa += ax * ax + az * az;
    }

    const yaw = Math.atan2(S2, S1);
    const c = Math.cos(yaw), s = Math.sin(yaw);

    // Rotating (x,z) by yaw about world Y gives (x*c + z*s, -x*s + z*c),
    // which is exactly what sheetToWorld applies in the visualizer.
    const rot = p => ({ x: p.x * c + p.z * s, z: -p.x * s + p.z * c });
    const ra0 = rot({ x: ax0, z: az0 });
    const tx = bx0 - ra0.x;
    const tz = bz0 - ra0.z;

    const ys = worldPts.map(p => p[1]);
    const ty = ys.reduce((s2, v) => s2 + v, 0) / n;
    const outOfPlane = Math.max(...ys) - Math.min(...ys);

    let sq = 0;
    for (let i = 0; i < n; i++) {
      const r = rot(a[i]);
      const dx = (r.x + tx) - worldPts[i][0];
      const dz = (r.z + tz) - worldPts[i][2];
      const dy = ty - worldPts[i][1];
      sq += dx * dx + dy * dy + dz * dz;
    }
    const rms = Math.sqrt(sq / n);

    // Reported only. Applying it would let a uniform scale error quietly
    // absorb unrelated FK error, which is the opposite of what this is for.
    const optimalScale = aa > 0 ? Math.hypot(S1, S2) / aa : 1;

    return { yaw, x: tx, y: ty, z: tz, rms, optimalScale, outOfPlane, n };
  }

  return { fitYawTranslation };
});
