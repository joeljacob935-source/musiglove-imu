const test = require('node:test');
const assert = require('node:assert');
const FK = require('../fk.js');

const I = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
const close = (a, b, tol = 1e-4) =>
  assert.ok(Math.abs(a - b) <= tol, `expected ${a} ~= ${b}`);
const allIdentity = { bno: I, mpu: I, bmi: I };

test('segment table carries the measured lengths in order', () => {
  assert.deepStrictEqual(FK.SEGMENTS.map(s => s.name),
    ['upperarm', 'forearm', 'hand', 'finger']);
  assert.deepStrictEqual(FK.SEGMENTS.map(s => s.len), [350, 280, 125, 75]);
});

test('straight arm with zero finger curl reaches 830mm along +X', () => {
  const { tip } = FK.fk(allIdentity, 0);
  close(tip[0], 830);
  close(tip[1], 0);
  close(tip[2], 0);
});

test('finger curl of -35 degrees drops the tip below the hand axis', () => {
  const { tip } = FK.fk(allIdentity, -35);
  close(tip[0], 755 + 75 * Math.cos(35 * Math.PI / 180));
  close(tip[1], -75 * Math.sin(35 * Math.PI / 180));
  close(tip[2], 0);
});

test('joints are returned shoulder-first with the origin included', () => {
  const { joints } = FK.fk(allIdentity, 0);
  assert.strictEqual(joints.length, 5);
  assert.deepStrictEqual(joints[0], [0, 0, 0]);
  close(joints[1][0], 350);
  close(joints[2][0], 630);
  close(joints[3][0], 755);
  close(joints[4][0], 830);
});

test('a segment with no sensor data falls back to identity, not NaN', () => {
  const { tip } = FK.fk({ bno: I, mpu: I }, 0);
  close(tip[0], 830);
  assert.ok(Number.isFinite(tip[1]));
});

test('rotating the hand rotates the finger with it', () => {
  // 90 degrees about Y sends the hand+finger from +X into +Z or -Z.
  const rotated = { bno: I, mpu: I, bmi: FK.Ry(90) };
  const { tip } = FK.fk(rotated, 0);
  close(tip[0], 630);
  close(Math.abs(tip[2]), 200); // 125 hand + 75 finger, now along Z
});

test('finger curl is applied in the hand frame, not the world frame', () => {
  // With the hand rolled 180 degrees about its own X axis, a -35 curl must
  // point the tip UP in world terms, not down.
  const flipped = { bno: I, mpu: I, bmi: FK.Rx(180) };
  const { tip } = FK.fk(flipped, -35);
  close(tip[1], 75 * Math.sin(35 * Math.PI / 180));
});

test('sensor-driven segments use absolute rotations, never accumulated', () => {
  // Guards the architecture's central premise. With every ancestor at identity
  // this property is unobservable — an accumulating implementation scores the
  // same — so the ancestors MUST be non-identity here for the test to have any
  // power. Note Rx would not work for the elbow: Rx(45) leaves a +X vector
  // unchanged, so it could not distinguish the two implementations.
  const { joints, tip } = FK.fk({ bno: FK.Ry(90), mpu: FK.Rz(45), bmi: I }, 0);
  const wristToTip = [tip[0] - joints[2][0], tip[1] - joints[2][1], tip[2] - joints[2][2]];
  // bmi is identity, so hand + finger (125 + 75) must lie along world +X no
  // matter what the shoulder and elbow are doing. An implementation that
  // composed each segment with its parent would swing this to [141.4, 141.4, 0].
  close(wristToTip[0], 200);
  close(wristToTip[1], 0);
  close(wristToTip[2], 0);
});
