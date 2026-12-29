#!/usr/bin/env node
// make_piano_sheet.js
//
// Build-time generator for the printable one-octave piano sheet.
//
// Why this exists: the previous piano_sheet.html rendered its keys with a
// <script src="geometry.js"> and a runtime <script> that read
// MGGeom. Opened as a file:// URL (which is how a printable sheet is
// actually used), browsers block that subresource load, MGGeom is
// undefined, the script throws on its first line, and no keys render at
// all -- only the static title/warning/ruler survive. A page whose entire
// purpose is "print me" should not depend on script execution succeeding.
//
// This script is the fix: it runs at build time (in Node, not a browser),
// requires the real geometry module, computes every shape once, and writes
// a fully self-contained HTML file with the drawing as inline SVG. The
// output has zero <script> tags and zero external references, so it opens
// identically from file://, from the bridge, or anywhere
// else.
//
// geometry.js remains the single source of truth. Every physical
// number in the drawing (key spans, corner positions, ruler length's
// relationship to the rest) is derived from MGGeom at generation time --
// nothing is hardcoded here or in the emitted HTML.
//
// Usage: node make_piano_sheet.js

'use strict';

const fs = require('fs');
const path = require('path');

const GEOMETRY_PATH = path.join(
  __dirname, 'geometry.js'
);
const OUTPUT_PATH = path.join(
  __dirname, 'piano_sheet.html'
);

// ---------------------------------------------------------------------
// Layout constants. These are presentation choices for the sheet itself
// (text column width, gaps, font sizes, tick length) -- NOT keyboard
// geometry. Every keyboard/corner/ruler number below instead comes from
// the MGGeom argument passed into buildDrawingModel().
// ---------------------------------------------------------------------
const LAYOUT = {
  pad: 4,          // mm clearance around the whole keyboard block so corner
                    // dots and their labels never touch the SVG edge
  gapText: 6,       // mm gap between the keyboard block and the text column
  textColW: 44,     // mm width of the title/warning text column
  gapRuler: 6,      // mm gap between the main row and the ruler strip
  rulerH: 11,       // mm reserved for the 100mm ruler + ticks + labels
  dimInset: 3,      // mm a dimension line sits in from the margin-band edge
  tick: 1.6,        // mm half-length of a dimension tick mark
  noteInset: 14,    // mm a note label sits in from the white key's front edge
  cornerLabelOff: 3.4, // mm a corner label is offset from its dot, inward
  noteFont: 4.2,
  cornerFont: 4.2,
  dimFont: 2.6,
  titleFont: 4.6,
  warnFont: 2.3,
  rulerFont: 3.1,
};

// -----------------------------------------------------------------------
// buildDrawingModel(G) -- the geometry-to-shapes computation.
//
// Pure function: G in, a plain-data description of every shape out. No
// string templating happens here, which is what makes this testable
// in isolation (see tests/sheet.test.js).
// -----------------------------------------------------------------------
function buildDrawingModel(G) {
  const whites = G.whiteKeys();
  const blacks = G.blackKeys();
  const corners = G.CORNERS;

  const minU = Math.min(...corners.map(c => c.u));
  const maxU = Math.max(...corners.map(c => c.u));
  const minV = Math.min(...corners.map(c => c.v));
  const maxV = Math.max(...corners.map(c => c.v));

  const kbWidth = maxU - minU;
  const kbHeight = maxV - minV;

  // Shift the geometry's (u, v) frame so the keyboard block starts at
  // (LAYOUT.pad, LAYOUT.pad) inside the SVG -- room for corner-dot radii
  // and stroke widths to never clip against the viewBox edge.
  const offsetX = LAYOUT.pad - minU;
  const offsetY = LAYOUT.pad - minV;

  const toRect = (k) => ({
    id: k.id,
    x: k.u0 + offsetX,
    y: k.v0 + offsetY,
    w: k.u1 - k.u0,
    h: k.v1 - k.v0,
  });

  const whiteRects = whites.map(toRect);
  const blackRects = blacks.map(toRect);

  // Note names near the front edge (low v = front, per geometry.js's
  // own frame comment). Black keys occupy only the back portion of each
  // white key, so a small fixed inset from the front edge is clear of them
  // for every white key, always.
  const noteLabels = whiteRects.map(r => ({
    id: r.id,
    x: r.x + r.w / 2,
    y: r.y + LAYOUT.noteInset,
  }));

  const cornerDots = corners.map(c => ({
    id: c.id,
    x: c.u + offsetX,
    y: c.v + offsetY,
  }));

  const kbLeft = LAYOUT.pad;
  const kbTop = LAYOUT.pad;
  const kbRight = LAYOUT.pad + kbWidth;
  const kbBottom = LAYOUT.pad + kbHeight;

  const c4 = whiteRects.find(r => r.id === 'C4');
  const c5 = whiteRects.find(r => r.id === 'C5');
  const oneWhite = whiteRects[0];
  const lastWhite = whiteRects[whiteRects.length - 1];

  // Every dimension line below is drawn inside the margin band that
  // already exists between the drawn keys and the corner-dot box (the
  // CORNER_MARGIN clearance baked into MGGeom.CORNERS) -- so none of them
  // grow the page past kbWidth x kbHeight.
  const dims = {
    // Octave span C4-left -> C5-left, top margin band. The band runs from
    // kbTop (corner edge, nearer the canvas origin) to the key's top edge
    // (farther from the origin) -- inset from the KEY edge, not kbTop, or
    // the tick/label would land outside the corner box (and possibly
    // outside the viewBox entirely).
    octave: {
      x0: c4.x, x1: c5.x, y: oneWhite.y - LAYOUT.dimInset,
      value: G.OCTAVE_SPAN, label: `${G.OCTAVE_SPAN} mm`,
    },
    // White key depth, left margin band (same near/far reasoning as above).
    depth: {
      x: oneWhite.x - LAYOUT.dimInset,
      y0: oneWhite.y, y1: oneWhite.y + oneWhite.h,
      value: G.WHITE_LEN, label: `${G.WHITE_LEN} mm`,
    },
    // One white key's width, bottom margin band (inner line).
    width: {
      x0: oneWhite.x, x1: oneWhite.x + oneWhite.w,
      y: kbBottom - LAYOUT.dimInset - 4,
      value: G.WHITE_PITCH, label: `${G.WHITE_PITCH.toFixed(2)} mm`,
    },
    // Overall corner-dot span, horizontal: bottom margin band (outer line).
    overallU: {
      x0: kbLeft, x1: kbRight, y: kbBottom - LAYOUT.dimInset,
      value: kbWidth, label: `${kbWidth.toFixed(2)} mm`,
    },
    // Overall corner-dot span, vertical: right margin band.
    overallV: {
      y0: kbTop, y1: kbBottom, x: (lastWhite.x + lastWhite.w) + LAYOUT.dimInset,
      value: kbHeight, label: `${kbHeight.toFixed(2)} mm`,
    },
  };

  const ruler = {
    x: kbLeft, y: kbBottom + LAYOUT.gapRuler,
    length: 100, ticks: [0, 50, 100],
  };

  const textCol = { x: kbRight + LAYOUT.gapText, y: kbTop, w: LAYOUT.textColW };

  const totalWidth = kbRight + LAYOUT.gapText + LAYOUT.textColW + LAYOUT.pad;
  const totalHeight = ruler.y + LAYOUT.rulerH + LAYOUT.pad;

  return {
    kbLeft, kbTop, kbRight, kbBottom, kbWidth, kbHeight,
    whiteRects, blackRects, noteLabels, cornerDots, dims, ruler, textCol,
    totalWidth, totalHeight,
  };
}

// -----------------------------------------------------------------------
// renderHTML(model) -- pure string templating, no geometry math.
// -----------------------------------------------------------------------
function esc(s) {
  return String(s).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
}

function fmt(n) {
  // Trim to a sane number of decimals for SVG coordinates without ever
  // rounding a physical dimension by hand -- this only affects rendering
  // precision, not the values used by the drift-guard tests (those read
  // buildDrawingModel()'s raw numbers).
  return Math.round(n * 1000) / 1000;
}

function dimLineH(x0, x1, y, label, f) {
  const t = f.tick;
  return `
  <line x1="${fmt(x0)}" y1="${fmt(y)}" x2="${fmt(x1)}" y2="${fmt(y)}" class="dim"/>
  <line x1="${fmt(x0)}" y1="${fmt(y - t)}" x2="${fmt(x0)}" y2="${fmt(y + t)}" class="dim"/>
  <line x1="${fmt(x1)}" y1="${fmt(y - t)}" x2="${fmt(x1)}" y2="${fmt(y + t)}" class="dim"/>
  <text x="${fmt((x0 + x1) / 2)}" y="${fmt(y - t - 0.6)}" class="dimlbl" text-anchor="middle">${esc(label)}</text>`;
}

function dimLineV(y0, y1, x, label, f) {
  const t = f.tick;
  return `
  <line x1="${fmt(x)}" y1="${fmt(y0)}" x2="${fmt(x)}" y2="${fmt(y1)}" class="dim"/>
  <line x1="${fmt(x - t)}" y1="${fmt(y0)}" x2="${fmt(x + t)}" y2="${fmt(y0)}" class="dim"/>
  <line x1="${fmt(x - t)}" y1="${fmt(y1)}" x2="${fmt(x + t)}" y2="${fmt(y1)}" class="dim"/>
  <text x="${fmt(x + t + 0.6)}" y="${fmt((y0 + y1) / 2)}" class="dimlbl" transform="rotate(90 ${fmt(x + t + 0.6)} ${fmt((y0 + y1) / 2)})" text-anchor="middle">${esc(label)}</text>`;
}

function renderHTML(model) {
  const f = LAYOUT;
  const W = fmt(model.totalWidth);
  const H = fmt(model.totalHeight);

  const whiteEls = model.whiteRects.map(r =>
    `  <rect x="${fmt(r.x)}" y="${fmt(r.y)}" width="${fmt(r.w)}" height="${fmt(r.h)}" class="white"/>`
  ).join('\n');

  const blackEls = model.blackRects.map(r =>
    `  <rect x="${fmt(r.x)}" y="${fmt(r.y)}" width="${fmt(r.w)}" height="${fmt(r.h)}" class="black"/>`
  ).join('\n');

  const noteEls = model.noteLabels.map(n =>
    `  <text x="${fmt(n.x)}" y="${fmt(n.y)}" class="note" text-anchor="middle">${esc(n.id)}</text>`
  ).join('\n');

  const dotR = 1.8;
  const cornerEls = model.cornerDots.map(c => {
    // Push each label toward the interior of the keyboard block, so it
    // stays inside the margin band instead of running off the page edge.
    const dx = c.x < model.kbLeft + model.kbWidth / 2 ? f.cornerLabelOff : -f.cornerLabelOff;
    const dy = c.y < model.kbTop + model.kbHeight / 2 ? f.cornerLabelOff : -f.cornerLabelOff;
    const anchor = dx > 0 ? 'start' : 'end';
    return `  <circle cx="${fmt(c.x)}" cy="${fmt(c.y)}" r="${dotR}" class="dot"/>
  <text x="${fmt(c.x + dx)}" y="${fmt(c.y + dy + 1.4)}" class="cornerlbl" text-anchor="${anchor}">${esc(c.id)}</text>`;
  }).join('\n');

  const d = model.dims;
  const dimEls = [
    dimLineH(d.octave.x0, d.octave.x1, d.octave.y, `OCTAVE_SPAN ${d.octave.label}`, f),
    dimLineV(d.depth.y0, d.depth.y1, d.depth.x, `WHITE_LEN ${d.depth.label}`, f),
    dimLineH(d.width.x0, d.width.x1, d.width.y, `WHITE_PITCH ${d.width.label}`, f),
    dimLineH(d.overallU.x0, d.overallU.x1, d.overallU.y, `corner span ${d.overallU.label}`, f),
    dimLineV(d.overallV.y0, d.overallV.y1, d.overallV.x, `corner span ${d.overallV.label}`, f),
  ].join('\n');

  const r = model.ruler;
  const rulerTicks = r.ticks.map(t => {
    const x = r.x + t;
    return `
  <line x1="${fmt(x)}" y1="${fmt(r.y - 4)}" x2="${fmt(x)}" y2="${fmt(r.y + 1)}" class="rulertick"/>
  <text x="${fmt(x)}" y="${fmt(r.y + 6)}" class="rulerlbl" text-anchor="middle">${t}${t === 100 ? ' mm' : ''}</text>`;
  }).join('\n');
  const rulerEls = `
  <line x1="${fmt(r.x)}" y1="${fmt(r.y)}" x2="${fmt(r.x + r.length)}" y2="${fmt(r.y)}" class="rulerbar"/>${rulerTicks}`;

  const tc = model.textCol;
  const titleY = tc.y + 6;
  // Lines kept short (<=~26 chars) so they stay inside textColW at their
  // respective font sizes -- these are wording/line-break choices, not
  // geometry, so wrapping them by hand here is fine.
  const titleLines = ['MusiGlove', 'octave sheet'];
  const subtitleLines = ['C4-C5, true scale', '1:1 printed mm'];
  const warnLines = [
    'PRINT AT 100%, LANDSCAPE.',
    'Turn OFF "fit to page" /',
    '"shrink to fit".',
    'Verify the 100mm bar',
    'below with a real ruler',
    'before collecting data --',
    'fit-to-page silently',
    'shrinks scale, corrupting',
    'every measurement taken.',
  ];
  const tspans = (lines, lh) => lines.map((line, i) =>
    `<tspan x="${fmt(tc.x)}" dy="${i === 0 ? 0 : lh}">${esc(line)}</tspan>`
  ).join('');
  const titleEls = tspans(titleLines, f.titleFont * 1.2);
  const subtitleEls = tspans(subtitleLines, f.warnFont * 1.35);
  const warnEls = tspans(warnLines, f.warnFont * 1.35);
  const subtitleY = titleY + titleLines.length * f.titleFont * 1.2 + 3;
  const warnBoxY = subtitleY + subtitleLines.length * f.warnFont * 1.35 + 3;
  const warnBoxH = warnLines.length * f.warnFont * 1.35 + 4;
  const warnTextY = warnBoxY + f.warnFont * 1.35 + 1;

  const svg = `<svg xmlns="http://www.w3.org/2000/svg" width="${W}mm" height="${H}mm" viewBox="0 0 ${W} ${H}">
<style>
  .white  { fill: #fff; stroke: #000; stroke-width: 0.3; }
  .black  { fill: #000; stroke: none; }
  .note   { font-family: monospace; font-size: ${f.noteFont}px; fill: #000; }
  .dot    { fill: #fff; stroke: #000; stroke-width: 0.4; }
  .cornerlbl { font-family: monospace; font-weight: bold; font-size: ${f.cornerFont}px; fill: #000; }
  .dim    { stroke: #888; stroke-width: 0.15; }
  .dimlbl { font-family: monospace; font-size: ${f.dimFont}px; fill: #555; }
  .rulerbar  { stroke: #000; stroke-width: 0.5; }
  .rulertick { stroke: #000; stroke-width: 0.3; }
  .rulerlbl  { font-family: monospace; font-size: ${f.rulerFont}px; fill: #000; }
  .title  { font-family: monospace; font-weight: bold; font-size: ${f.titleFont}px; fill: #000; }
  .warn   { font-family: monospace; font-size: ${f.warnFont}px; fill: #000; }
  .warnbox { fill: none; stroke: #000; stroke-width: 0.35; }
</style>

<!-- White keys: C4 D4 E4 F4 G4 A4 B4 C5 -->
${whiteEls}

<!-- Black keys: C#4 D#4 F#4 G#4 A#4 -->
${blackEls}

<!-- Note names, front edge, clear of the black keys -->
${noteEls}

<!-- Calibration corner dots -->
${cornerEls}

<!-- CAD-style dimension annotations -->
${dimEls}

<!-- 100mm print-scale ruler -->
${rulerEls}

<!-- Title + print warning -->
<text x="${fmt(tc.x)}" y="${fmt(titleY)}" class="title">${titleEls}</text>
<text x="${fmt(tc.x)}" y="${fmt(subtitleY)}" class="warn">${subtitleEls}</text>
<rect x="${fmt(tc.x - 1.5)}" y="${fmt(warnBoxY - f.warnFont)}" width="${fmt(tc.w - 1)}" height="${fmt(warnBoxH)}" class="warnbox"/>
<text x="${fmt(tc.x)}" y="${fmt(warnTextY)}" class="warn">${warnEls}</text>
</svg>`;

  return `<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>MusiGlove -- True-Scale Octave Sheet</title>
<style>
  /* This file is generated by make_piano_sheet.js -- do not hand-edit.
     Re-run: node make_piano_sheet.js
     The drawing is an inline SVG sized in millimetres via viewBox, so it
     prints at exact 1:1 scale with no transform. Every dimension in it is
     derived from geometry.js at
     generation time -- that file remains the single source of truth. */
  @page { size: A4 landscape; margin: 5mm; }
  html, body { margin: 0; padding: 0; background: #fff; }
  svg { display: block; }
</style>
</head>
<body>
${svg}
</body>
</html>
`;
}

function main() {
  const G = require(GEOMETRY_PATH);
  const model = buildDrawingModel(G);
  const html = renderHTML(model);
  fs.writeFileSync(OUTPUT_PATH, html);
  process.stdout.write(
    `Wrote ${OUTPUT_PATH}\n` +
    `Drawing size: ${model.totalWidth.toFixed(2)}mm x ${model.totalHeight.toFixed(2)}mm\n`
  );
}

module.exports = { buildDrawingModel, renderHTML, GEOMETRY_PATH, OUTPUT_PATH, LAYOUT };

if (require.main === module) {
  main();
}
