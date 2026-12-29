// Piano geometry in real millimetres — the single source of truth shared by
// the 3D visualizer and the printable true-scale sheet. If these two ever
// disagree, every measurement taken against the printed octave is silently
// wrong, so neither file is allowed its own copy of these numbers.
//
// Sheet-local frame (u, v), both in mm:
//   u — along the keyboard, left to right. C4 starts at u=0, C5 at u=164.
//   v — depth. Front edge of the white keys is v=0, back edge v=150.
// The visualizer maps u -> world Z and v -> world X, with world Y up.
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.MGGeom = factory();
})(typeof self !== 'undefined' ? self : this, function () {

  const OCTAVE_SPAN = 164;            // C4 -> C5, seven white keys
  const WHITE_PITCH = OCTAVE_SPAN / 7; // 23.4286mm
  const WHITE_LEN   = 150;
  const BLACK_LEN   = 95;
  const BLACK_W     = 10;
  const BLACK_RISE  = 10;             // how far a black key sits above white
  const CORNER_MARGIN = 10;

  const WHITE_NAMES = ['C', 'D', 'E', 'F', 'G', 'A', 'B', 'C'];
  const WHITE_COUNT = WHITE_NAMES.length; // 8 — C4..C5 inclusive
  // A black key follows white index i. Real keyboards have no black key
  // between E-F (i=2) or B-C (i=6), which is what this list encodes.
  const BLACK_AFTER = [0, 1, 3, 4, 5];

  function whiteKeys() {
    const keys = [];
    for (let i = 0; i < WHITE_COUNT; i++) {
      keys.push({
        id: WHITE_NAMES[i] + (i === 7 ? '5' : '4'),
        white: true,
        u0: i * WHITE_PITCH,
        u1: (i + 1) * WHITE_PITCH,
        v0: 0,
        v1: WHITE_LEN,
      });
    }
    return keys;
  }

  // Black keys are centred on the white-key boundary. Real pianos offset them
  // by a few mm and the exact table is manufacturer-specific; since black keys
  // are visual-only here and the accuracy test uses white keys, that offset
  // cannot affect a result. Source the real table before making them tappable.
  function blackKeys() {
    return BLACK_AFTER.map(i => ({
      id: WHITE_NAMES[i] + '#4',
      white: false,
      u0: (i + 1) * WHITE_PITCH - BLACK_W / 2,
      u1: (i + 1) * WHITE_PITCH + BLACK_W / 2,
      v0: WHITE_LEN - BLACK_LEN,
      v1: WHITE_LEN,
    }));
  }

  // 10mm clear of the DRAWN key extent on every side. Note the right edge is
  // 8 pitches, not OCTAVE_SPAN: the 164mm span runs C4-left to C5-left, and
  // C5 is a full eighth key reaching u=187.43. Using the span here would put
  // dots 2 and 3 on top of the C5 key.
  const U_MAX = WHITE_COUNT * WHITE_PITCH + CORNER_MARGIN; // 197.4286
  const V_MAX = WHITE_LEN + CORNER_MARGIN;       // 160
  const CORNERS = [
    { id: 1, u: -CORNER_MARGIN, v: -CORNER_MARGIN },
    { id: 2, u: U_MAX,          v: -CORNER_MARGIN },
    { id: 3, u: U_MAX,          v: V_MAX },
    { id: 4, u: -CORNER_MARGIN, v: V_MAX },
  ];

  // Hit test, white keys only — black keys are deliberately not collidable.
  function whiteKeyAt(u, v) {
    if (v < 0 || v > WHITE_LEN) return null;
    for (const k of whiteKeys()) {
      if (u >= k.u0 && u < k.u1) return k.id;
    }
    return null;
  }

  function keyCenter(id) {
    const k = whiteKeys().concat(blackKeys()).find(x => x.id === id);
    if (!k) return null;
    return { u: (k.u0 + k.u1) / 2, v: (k.v0 + k.v1) / 2 };
  }

  return {
    OCTAVE_SPAN, WHITE_PITCH, WHITE_LEN, BLACK_LEN, BLACK_W, BLACK_RISE,
    CORNER_MARGIN, WHITE_NAMES, BLACK_AFTER, CORNERS,
    whiteKeys, blackKeys, whiteKeyAt, keyCenter,
  };
});
