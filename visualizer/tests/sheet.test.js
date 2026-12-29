const test = require('node:test');
const assert = require('node:assert');
const path = require('path');

const G = require('../geometry.js');
const { buildDrawingModel } = require('../make_piano_sheet.js');

// A4 landscape usable area (page size minus the 5mm margin on every side
// baked into piano_sheet.html's @page rule). This is the binding constraint
// the generated drawing must fit inside -- see make_piano_sheet.js
// for the matching (looser) US Letter check.
const A4_LANDSCAPE_W = 297;
const A4_LANDSCAPE_H = 210;
const PAGE_MARGIN = 5;
const USABLE_W = A4_LANDSCAPE_W - 2 * PAGE_MARGIN; // 287
const USABLE_H = A4_LANDSCAPE_H - 2 * PAGE_MARGIN; // 200

function rectsOverlapPoint(rect, x, y) {
  return x >= rect.x && x <= rect.x + rect.w && y >= rect.y && y <= rect.y + rect.h;
}

test('emits all 8 white key rects and all 5 black key rects', () => {
  const model = buildDrawingModel(G);
  assert.strictEqual(model.whiteRects.length, 8);
  assert.strictEqual(model.blackRects.length, 5);
  assert.deepStrictEqual(model.whiteRects.map(r => r.id),
    ['C4', 'D4', 'E4', 'F4', 'G4', 'A4', 'B4', 'C5']);
  assert.deepStrictEqual(model.blackRects.map(r => r.id),
    ['C#4', 'D#4', 'F#4', 'G#4', 'A#4']);
});

test('the octave span measured from the emitted C4 and C5 rects equals G.OCTAVE_SPAN', () => {
  const model = buildDrawingModel(G);
  const c4 = model.whiteRects.find(r => r.id === 'C4');
  const c5 = model.whiteRects.find(r => r.id === 'C5');
  assert.ok(c4 && c5, 'expected both C4 and C5 rects to be emitted');
  const span = c5.x - c4.x;
  assert.ok(Math.abs(span - G.OCTAVE_SPAN) < 1e-6,
    `expected emitted C4->C5 span ${span} to equal G.OCTAVE_SPAN ${G.OCTAVE_SPAN}`);
});

test('the ruler bar is exactly 100 units long', () => {
  const model = buildDrawingModel(G);
  assert.strictEqual(model.ruler.length, 100);
});

test('every corner dot lies outside every key rect (white and black)', () => {
  const model = buildDrawingModel(G);
  const allKeys = model.whiteRects.concat(model.blackRects);
  for (const corner of model.cornerDots) {
    for (const key of allKeys) {
      assert.ok(!rectsOverlapPoint(key, corner.x, corner.y),
        `corner ${corner.id} at (${corner.x}, ${corner.y}) sits on key ${key.id}`);
    }
  }
});

test('the total drawing fits inside A4 landscape minus the page margin', () => {
  const model = buildDrawingModel(G);
  assert.ok(model.totalWidth <= USABLE_W,
    `drawing width ${model.totalWidth} exceeds A4 landscape usable width ${USABLE_W}`);
  assert.ok(model.totalHeight <= USABLE_H,
    `drawing height ${model.totalHeight} exceeds A4 landscape usable height ${USABLE_H}`);
});
