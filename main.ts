// Cube solver for rubiks-cube-solver-01 — REVISER layout.
//
// The solver is a Kociemba two-phase search written from scratch for this
// bounty (no solver library used; the cube model follows the kit's
// generator/subject/cube.mjs header, which defines the input format and the
// moves). This file is the reviser pass over the builder commit: the
// algorithm, budgets, search order and outputs are unchanged, but the code
// is restructured into clear layers instead of one flat script with module
// globals:
//
//   1. Cubie model — the six quarter-turn transforms, the facelet layout,
//      and facelet-string parsing.
//   2. Coordinate codecs — twist / flip / slice / permutation encode and
//      decode, grouped as `Coordinates` and `Permutation`.
//   3. Table registry — `buildTables()` builds the composed move
//      permutations once and returns one object holding the move tables
//      and the BFS pruning tables (the builder built the composed
//      permutations twice, once per use site).
//   4. Relabelings — whole-cube rotations, two per U/D axis, which change
//      which face pair is U/D and hence which subgroup is G1.
//   5. `TwoPhaseSolver` — the IDA* search. All mutable search state
//      (node counter, caps, abort flag, best solution, scratch paths) lives
//      on the solver instance instead of module globals, and the two
//      phases are methods on it.
//   6. Driver — `runSolver()` walks /input and writes /output.
//
// How it works:
// - Phase 1 reaches the subgroup G1 (all edges oriented, all corners
//   oriented, the four middle-slice edges in the middle layer) with an
//   IDA* search over the twist (2187), flip (2048) and slice (495)
//   coordinates, pruned by three BFS distance tables built at startup.
// - Phase 2 solves inside G1 with an IDA* search over the corner
//   permutation (40320), UD-edge permutation (40320) and slice permutation
//   (24), pruned by two BFS tables. Phase 2 is iterative-deepened, so each
//   G1 state yields its shortest phase-2 suffix.
// - The search runs over six whole-cube relabelings (two per U/D axis, the
//   axis being what fixes G1) and over each relabeling's inverse cube (a
//   solution for the inverse, reversed and inverted move by move, solves
//   the cube), keeping the shortest solution found; it stops early for a
//   cube once a solution of 17 moves or fewer is found.
// - Budgets are node counts only, never the wall clock, so two executions
//   write the same bytes. One run over the whole 10-cube set fits the
//   60-second wall with a wide margin (about 14 seconds).
//
// Input: /input/<id>/cube.txt (54-letter facelet string, Kociemba order).
// Output: /output/<id>/solution.txt, moves separated by single spaces.
// Node 22 runs `node /bot/main.ts`; plain JavaScript, standard library only.
import { mkdirSync, readdirSync, readFileSync, writeFileSync, chmodSync } from 'node:fs';
import { join } from 'node:path';

const FACES = 'URFDLB';

// ---------- 1. Cubie model ----------
// Corners URF UFL ULB UBR DFR DLF DBL DRB = 0..7, edges UR UF UL UB DR DF
// DL DB FR FL BL BR = 0..11. A move is face*3 + power (power 0 quarter turn,
// 1 half turn, 2 counter-quarter), faces U R F D L B. Each entry:
// cp[to] = the old position whose piece lands at `to`, co[to] = the twist
// added at `to`, and likewise ep/eo for the edges. (Derived from the
// geometry of a clockwise face turn as seen looking at it.)
const QUARTER_TURNS = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];

// Facelet positions of the eight corners and twelve edges (Kociemba's order).
const CORNER_FACELETS = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELETS = [
  [5, 10], [7, 19], [3, 37], [1, 46],
  [32, 16], [28, 25], [30, 43], [34, 52],
  [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLORS = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLORS = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// Parse a 54-letter facelet string into cubie arrays {cp, co, ep, eo}.
function parseFacelets(s) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELETS[i][ori]] !== 'U' && s[CORNER_FACELETS[i][ori]] !== 'D') ori++;
    if (ori === 3) throw new Error('bad corner ' + i);
    const c1 = s[CORNER_FACELETS[i][(ori + 1) % 3]], c2 = s[CORNER_FACELETS[i][(ori + 2) % 3]];
    const j = CORNER_COLORS.findIndex((cc) => cc[0] === s[CORNER_FACELETS[i][ori]] && cc[1] === c1 && cc[2] === c2);
    if (j < 0) throw new Error('bad corner color ' + i);
    cp[i] = j; co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELETS[i][0]], b = s[EDGE_FACELETS[i][1]];
    let j = EDGE_COLORS.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) { j = EDGE_COLORS.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
    if (j < 0) throw new Error('bad edge ' + i);
    ep[i] = j; eo[i] = o;
  }
  return { cp, co, ep, eo };
}

// ---------- 2. Coordinate codecs ----------
const FACTORIALS = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const POPCOUNT = new Uint8Array(256);
for (let i = 1; i < 256; i++) POPCOUNT[i] = POPCOUNT[i >> 1] + (i & 1);

function binomial(n, k) {
  if (k < 0 || k > n) return 0;
  let r = 1;
  for (let i = 0; i < k; i++) r = (r * (n - i)) / (i + 1);
  return r;
}

// Factorial-number-system rank / unrank of a permutation.
const Permutation = {
  rank(p) {
    let r = 0;
    const n = p.length;
    let used = 0;
    for (let i = 0; i < n; i++) {
      const v = p[i];
      r += (v - POPCOUNT[used & ((1 << v) - 1)]) * FACTORIALS[n - 1 - i];
      used |= 1 << v;
    }
    return r;
  },
  unrank(r, n) {
    let avail = (1 << n) - 1;
    const p = new Array(n);
    for (let i = 0; i < n; i++) {
      const f = FACTORIALS[n - 1 - i];
      const q = (r / f) | 0;
      r -= q * f;
      let b = avail, k = -1;
      for (let j = 0; j <= q; j++) { const lsb = b & -b; k = 31 - Math.clz32(lsb); b ^= lsb; }
      p[i] = k;
      avail ^= 1 << k;
    }
    return p;
  },
};

// Twist (2187), flip (2048) and slice (495) coordinates: each is an
// encode/decode pair over the cubie arrays.
const Coordinates = {
  twist: {
    encode(co) { let t = 0; for (let i = 0; i < 7; i++) t += co[i] * 3 ** i; return t; },
    decode(t) {
      const co = new Array(8);
      let sum = 0;
      for (let i = 0; i < 7; i++) { co[i] = t % 3; t = (t / 3) | 0; sum += co[i]; }
      co[7] = (3 - (sum % 3)) % 3;
      return co;
    },
  },
  flip: {
    encode(eo) { let f = 0; for (let i = 0; i < 11; i++) f += eo[i] * 2 ** i; return f; },
    decode(f) {
      const eo = new Array(12);
      let sum = 0;
      for (let i = 0; i < 11; i++) { eo[i] = f % 2; f = (f / 2) | 0; sum += eo[i]; }
      eo[11] = sum % 2;
      return eo;
    },
  },
  slice: {
    // Binomial rank of the four slots holding middle-slice edges (FR, FL,
    // BL, BR). G1 holds exactly when the slice edges sit in slots 8..11,
    // rank 494.
    encode(ep) {
      const pos = [];
      for (let s = 0; s < 12; s++) if (ep[s] >= 8) pos.push(s);
      return binomial(pos[0], 1) + binomial(pos[1], 2) + binomial(pos[2], 3) + binomial(pos[3], 4);
    },
    decode(r) {
      const pos = new Array(4);
      for (let i = 3; i >= 0; i--) {
        let p = i;
        while (binomial(p + 1, i + 1) <= r) p++;
        pos[i] = p;
        r -= binomial(p, i + 1);
      }
      return pos;
    },
  },
};

// Phase-2 permutation ranks: corner permutation, UD-edge permutation
// (first eight edges) and slice permutation (last four edges, relabelled).
function cornerPermRank(cp) { return Permutation.rank(cp); }
function udEdgeRank(ep) { return Permutation.rank(ep.slice(0, 8)); }
function slicePermRank(ep) { return Permutation.rank(ep.slice(8, 12).map((e) => e - 8)); }

// ---------- 3. Table registry ----------
const ALL_MOVES = [...Array(18).keys()];
const MOVE_FACE = ALL_MOVES.map((m) => (m / 3) | 0);
const OPPOSITE_FACE = [3, 4, 5, 0, 1, 2];
const INVERSE_MOVE = ALL_MOVES.map((m) => ((m / 3) | 0) * 3 + (2 - (m % 3)));
// U U2 U' D D2 D' R2 L2 F2 B2 — the only moves phase 2 ever uses.
const PHASE2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 16, 7];
const moveText = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// Composed move permutations (new[to] = old[perm[to]]), one entry per move.
function buildComposedPerms() {
  const edge = [], corner = [];
  for (let m = 0; m < 18; m++) {
    const face = QUARTER_TURNS[(m / 3) | 0], reps = (m % 3) + 1;
    let ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
    let cp = [0, 1, 2, 3, 4, 5, 6, 7];
    for (let k = 0; k < reps; k++) {
      const ne = new Array(12), nc = new Array(8);
      for (let to = 0; to < 12; to++) ne[to] = ep[face.ep[to]];
      for (let to = 0; to < 8; to++) nc[to] = cp[face.cp[to]];
      ep = ne; cp = nc;
    }
    edge.push(ep); corner.push(cp);
  }
  return { edge, corner };
}

// Coordinate move tables, generated at startup from the composed perms.
function buildMoveTables(composed) {
  const twistMove = new Int32Array(2187 * 18);
  const flipMove = new Int32Array(2048 * 18);
  const sliceMove = new Int32Array(495 * 18);
  const cornerMove = new Int32Array(40320 * 18);
  const edgeMove = new Int32Array(40320 * 18);
  const slicePermMove = new Int32Array(24 * 18);
  for (let m = 0; m < 18; m++) {
    const face = QUARTER_TURNS[(m / 3) | 0], reps = (m % 3) + 1;
    for (let t = 0; t < 2187; t++) {
      let co = Coordinates.twist.decode(t);
      for (let k = 0; k < reps; k++) {
        const nc = new Array(8);
        for (let to = 0; to < 8; to++) nc[to] = (co[face.cp[to]] + face.co[to]) % 3;
        co = nc;
      }
      twistMove[t * 18 + m] = Coordinates.twist.encode(co);
    }
    for (let f = 0; f < 2048; f++) {
      let eo = Coordinates.flip.decode(f);
      for (let k = 0; k < reps; k++) {
        const ne = new Array(12);
        for (let to = 0; to < 12; to++) ne[to] = (eo[face.ep[to]] + face.eo[to]) % 2;
        eo = ne;
      }
      flipMove[f * 18 + m] = Coordinates.flip.encode(eo);
    }
    for (let s = 0; s < 495; s++) {
      const slots = Coordinates.slice.decode(s);
      const inSlice = new Array(12).fill(false);
      for (const p of slots) inSlice[p] = true;
      let cur = inSlice;
      for (let k = 0; k < reps; k++) {
        const nx = new Array(12);
        for (let to = 0; to < 12; to++) nx[to] = cur[face.ep[to]];
        cur = nx;
      }
      const pos = [];
      for (let i = 0; i < 12; i++) if (cur[i]) pos.push(i);
      sliceMove[s * 18 + m] = binomial(pos[0], 1) + binomial(pos[1], 2) + binomial(pos[2], 3) + binomial(pos[3], 4);
    }
  }
  // Corner / UD-edge / slice permutations: only phase-2 moves keep the
  // UD-slice split, so only they get entries (the search never indexes
  // the others).
  for (const m of PHASE2_MOVES) {
    for (let c = 0; c < 40320; c++) {
      const cp = Permutation.unrank(c, 8);
      const nc = new Array(8);
      for (let to = 0; to < 8; to++) nc[to] = cp[composed.corner[m][to]];
      cornerMove[c * 18 + m] = Permutation.rank(nc);
    }
    for (let e = 0; e < 40320; e++) {
      const ep = Permutation.unrank(e, 8);
      const ne = new Array(8);
      for (let to = 0; to < 8; to++) ne[to] = ep[composed.edge[m][to]];
      edgeMove[e * 18 + m] = Permutation.rank(ne);
    }
    for (let s = 0; s < 24; s++) {
      const sp = Permutation.unrank(s, 4);
      const ne = new Array(4);
      for (let to = 0; to < 4; to++) ne[to] = sp[composed.edge[m][8 + to] - 8];
      slicePermMove[s * 18 + m] = Permutation.rank(ne);
    }
  }
  return { twist: twistMove, flip: flipMove, slice: sliceMove, corner: cornerMove, edge: edgeMove, slicePerm: slicePermMove };
}

// One BFS distance table over a pair of coordinates.
function buildPruningTable(sizeA, sizeB, tableA, tableB, startA, startB, moves) {
  const prun = new Int8Array(sizeA * sizeB).fill(-1);
  const queue = new Int32Array(sizeA * sizeB);
  let head = 0, tail = 0;
  const s0 = startA * sizeB + startB;
  prun[s0] = 0;
  queue[tail++] = s0;
  let depth = 0;
  while (head < tail) {
    const levelEnd = tail;
    depth++;
    while (head < levelEnd) {
      const cur = queue[head++];
      const c1 = (cur / sizeB) | 0, c2 = cur % sizeB;
      for (const m of moves) {
        const nx = tableA[c1 * 18 + m] * sizeB + tableB[c2 * 18 + m];
        if (prun[nx] < 0) { prun[nx] = depth; queue[tail++] = nx; }
      }
    }
  }
  return prun;
}

// The whole table set, built once: composed permutations, coordinate move
// tables, and the five BFS pruning tables.
function buildTables() {
  const composed = buildComposedPerms();
  const moves = buildMoveTables(composed);
  const prune = {
    twistFlip: buildPruningTable(2187, 2048, moves.twist, moves.flip, 0, 0, ALL_MOVES),
    sliceTwist: buildPruningTable(495, 2187, moves.slice, moves.twist, 494, 0, ALL_MOVES),
    sliceFlip: buildPruningTable(495, 2048, moves.slice, moves.flip, 494, 0, ALL_MOVES),
    cornerSlice: buildPruningTable(40320, 24, moves.corner, moves.slicePerm, 0, 0, PHASE2_MOVES),
    edgeSlice: buildPruningTable(40320, 24, moves.edge, moves.slicePerm, 0, 0, PHASE2_MOVES),
  };
  return { composed, moves, prune };
}

// ---------- 4. Whole-cube relabelings ----------
// Relabeling a cube (renaming its faces by a rotation) changes which face
// pair is U/D, hence which subgroup is G1, so each relabeling searches
// differently. A relabeled cube's facelets move by the rotation's facelet
// permutation and their letters rename by the same rotation; a solution
// found for the relabeled cube maps back move by move (same power, face
// through the inverse rotation).
function faceletPosition(f, r, c) {
  switch (f) {
    case 0: return [c - 1, 1, 1 - r]; // U
    case 1: return [1, 1 - r, c - 1]; // R
    case 2: return [c - 1, 1 - r, -1]; // F
    case 3: return [c - 1, -1, r - 1]; // D
    case 4: return [-1, 1 - r, 1 - c]; // L
    case 5: return [1 - c, 1 - r, 1]; // B
  }
}
const FACE_NORMALS = [[0, 1, 0], [1, 0, 0], [0, 0, -1], [0, -1, 0], [-1, 0, 0], [0, 0, 1]];
const POSITION_INDEX = new Map();
for (let f = 0; f < 6; f++) for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) {
  const p = faceletPosition(f, r, c), n = FACE_NORMALS[f];
  POSITION_INDEX.set(p.join(',') + '|' + n.join(','), f * 9 + r * 3 + c);
}
function applyMatrix(M, v) {
  return [M[0][0] * v[0] + M[0][1] * v[1] + M[0][2] * v[2], M[1][0] * v[0] + M[1][1] * v[1] + M[1][2] * v[2], M[2][0] * v[0] + M[2][1] * v[1] + M[2][2] * v[2]];
}
function rotationMatrices() {
  const mats = [];
  const axes = [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]];
  for (const ix of axes) for (const iy of axes) {
    if (ix[0] * iy[0] + ix[1] * iy[1] + ix[2] * iy[2] !== 0) continue;
    const iz = [ix[1] * iy[2] - ix[2] * iy[1], ix[2] * iy[0] - ix[0] * iy[2], ix[0] * iy[1] - ix[1] * iy[0]];
    mats.push([[ix[0], iy[0], iz[0]], [ix[1], iy[1], iz[1]], [ix[2], iy[2], iz[2]]]);
  }
  return mats;
}
function describeRotation(M) {
  const perm = new Array(54);
  for (let f = 0; f < 6; f++) for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) {
    const i = f * 9 + r * 3 + c;
    const p2 = applyMatrix(M, faceletPosition(f, r, c));
    const n2 = applyMatrix(M, FACE_NORMALS[f]);
    perm[i] = POSITION_INDEX.get(p2.join(',') + '|' + n2.join(','));
  }
  const MT = [[M[0][0], M[1][0], M[2][0]], [M[0][1], M[1][1], M[2][1]], [M[0][2], M[1][2], M[2][2]]];
  const faceMap = new Array(6);
  for (let F = 0; F < 6; F++) {
    const n = applyMatrix(MT, FACE_NORMALS[F]);
    faceMap[F] = FACE_NORMALS.findIndex((nn) => nn[0] === n[0] && nn[1] === n[1] && nn[2] === n[2]);
  }
  const sigma = new Array(6);
  for (let f = 0; f < 6; f++) {
    const n = applyMatrix(M, FACE_NORMALS[f]);
    sigma[f] = FACE_NORMALS.findIndex((nn) => nn[0] === n[0] && nn[1] === n[1] && nn[2] === n[2]);
  }
  return { perm, faceMap, sigma };
}
function relabelFacelets(s, perm, sigma) {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[perm[i]] = FACES[sigma[FACES.indexOf(s[i])]];
  return out.join('');
}
function mapMoveBack(m, faceMap) {
  return faceMap[(m / 3) | 0] * 3 + (m % 3);
}
// Six rotations, two per U/D axis (the axis is what fixes G1), identity
// axis first so the unrelabeled cube is tried first.
function pickRelabelings() {
  const all = rotationMatrices().map((M) => describeRotation(M));
  const byAxis = new Map();
  for (const R of all) {
    const up = R.faceMap[0], down = R.faceMap[3];
    const key = up < down ? up + ',' + down : down + ',' + up;
    if (!byAxis.has(key)) byAxis.set(key, []);
    byAxis.get(key).push(R);
  }
  const keys = [...byAxis.keys()];
  keys.sort((a, b) => (a === '0,3' ? -1 : b === '0,3' ? 1 : 0));
  const out = [];
  for (const k of keys) {
    const list = byAxis.get(k);
    list.sort((a, b) => (a.perm.every((v, i) => v === i) ? -1 : 0) - (b.perm.every((v, i) => v === i) ? -1 : 0));
    out.push(list[0], list[1]);
  }
  return out;
}

// The inverse of a cubie cube: piece at slot i came from cp[i], so the
// inverse puts piece i at slot cp[i], with the opposite twist.
function invertCubies(c) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[c.cp[i]] = i; co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[c.ep[i]] = i; eo[c.ep[i]] = c.eo[i]; }
  return { cp, co, ep, eo };
}

// ---------- 5. The search ----------
// Budgets: node counts only, so the run is deterministic. Per relabeling
// (and its inverse) at most this many search nodes; phase-1 depth at most
// 11; stop a cube's search once a solution of 17 moves or fewer is found.
const NODES_PER_ORIENTATION = 2000000;
const MAX_PHASE1_DEPTH = 11;
const TARGET_LENGTH = 17;

class TwoPhaseSolver {
  constructor(tables, relabelings) {
    this.tables = tables;
    this.relabelings = relabelings;
    // Mutable search state, held on the instance. `nodes` is never reset
    // between cubes: each orientation's cap is the running total plus its
    // budget, exactly as the builder's module-global counter behaved.
    this.nodes = 0;
    this.nodeCap = Infinity;
    this.abort = false;
    this.capLen = Infinity;
    this.orientBest = null;
    this.orientBestLen = Infinity;
    this.path1 = new Int32Array(24);
    this.path2 = new Int32Array(24);
    this.scratch8 = new Array(8);
    this.scratch12 = new Array(12);
    this.phase2Len = 0;
  }

  // Lower bounds from the pruning tables: the max of the applicable pair
  // distances (each alone is admissible, so the max is too).
  phase1Bound(tw, fl, sl) {
    const p = this.tables.prune;
    const a = p.twistFlip[tw * 2048 + fl];
    const b = p.sliceTwist[sl * 2187 + tw];
    const c = p.sliceFlip[sl * 2048 + fl];
    return a > b ? (a > c ? a : c) : (b > c ? b : c);
  }
  phase2Bound(cp, ep, sp) {
    const p = this.tables.prune;
    const a = p.cornerSlice[cp * 24 + sp];
    const b = p.edgeSlice[ep * 24 + sp];
    return a > b ? a : b;
  }

  // In-place: arr[i] = arr[perm[i]], via the scratch buffer.
  static applyPerm(arr, perm, tmp) {
    for (let i = 0; i < arr.length; i++) tmp[i] = arr[perm[i]];
    for (let i = 0; i < arr.length; i++) arr[i] = tmp[i];
  }

  // Phase-2 DFS with a depth limit; path2[0..phase2Len) holds the moves
  // on success.
  searchPhase2(depth, limit, cp, ep, sp, lastFace) {
    if (((++this.nodes) & 4095) === 0 && this.nodes > this.nodeCap) { this.abort = true; return false; }
    if (cp === 0 && ep === 0 && sp === 0) { this.phase2Len = depth; return true; }
    if (depth === limit) return false;
    if (depth + this.phase2Bound(cp, ep, sp) > limit) return false;
    const mv = this.tables.moves;
    for (let i = 0; i < 10; i++) {
      const m = PHASE2_MOVES[i];
      const f = MOVE_FACE[m];
      if (f === lastFace) continue;
      if (OPPOSITE_FACE[f] === lastFace && f < lastFace) continue;
      this.path2[depth] = m;
      if (this.searchPhase2(depth + 1, limit, mv.corner[cp * 18 + m], mv.edge[ep * 18 + m], mv.slicePerm[sp * 18 + m], f)) return true;
      if (this.abort) return false;
    }
    return false;
  }

  // Shortest phase-2 solution up to cap, or null (iterative deepening
  // from the lower bound, so the first success is the shortest for this
  // G1 state).
  shortestPhase2(cp, ep, sp, lastFace, cap) {
    const lo = this.phase2Bound(cp, ep, sp);
    for (let d2 = lo; d2 <= cap && !this.abort; d2++) {
      if (this.searchPhase2(0, d2, cp, ep, sp, lastFace)) return Array.from(this.path2.slice(0, this.phase2Len));
    }
    return null;
  }

  // Phase-1 DFS to depth d1Limit. Phase 2 is tried only at G1 states
  // reached at exactly that depth (shallower G1 states were tried when d1
  // equalled their depth), which keeps the tree from wandering inside G1.
  searchPhase1(depth, d1Limit, tw, fl, sl, cpArr, epArr, lastFace) {
    if (((++this.nodes) & 4095) === 0 && this.nodes > this.nodeCap) { this.abort = true; return; }
    if (tw === 0 && fl === 0 && sl === 494 && depth === d1Limit) {
      const cpR = cornerPermRank(cpArr), epR = udEdgeRank(epArr), spR = slicePermRank(epArr);
      const lim = this.capLen < this.orientBestLen ? this.capLen : this.orientBestLen;
      const cap2 = lim === Infinity ? 18 : lim - depth - 1;
      if (cap2 >= this.phase2Bound(cpR, epR, spR)) {
        const p2 = this.shortestPhase2(cpR, epR, spR, lastFace, cap2);
        if (p2 !== null) {
          const total = depth + p2.length;
          if (total < this.orientBestLen) {
            this.orientBestLen = total;
            this.orientBest = { moves: Array.from(this.path1.slice(0, depth)).concat(p2), len: total };
          }
        }
        if (this.abort) return;
      }
      return;
    }
    if (depth === d1Limit) return;
    if (depth + this.phase1Bound(tw, fl, sl) > d1Limit) return;
    const mv = this.tables.moves;
    const composed = this.tables.composed;
    for (let i = 0; i < 18; i++) {
      const m = ALL_MOVES[i];
      const f = MOVE_FACE[m];
      if (f === lastFace) continue;
      if (OPPOSITE_FACE[f] === lastFace && f < lastFace) continue;
      TwoPhaseSolver.applyPerm(cpArr, composed.corner[m], this.scratch8);
      TwoPhaseSolver.applyPerm(epArr, composed.edge[m], this.scratch12);
      this.path1[depth] = m;
      this.searchPhase1(depth + 1, d1Limit, mv.twist[tw * 18 + m], mv.flip[fl * 18 + m], mv.slice[sl * 18 + m], cpArr, epArr, f);
      TwoPhaseSolver.applyPerm(cpArr, composed.corner[INVERSE_MOVE[m]], this.scratch8);
      TwoPhaseSolver.applyPerm(epArr, composed.edge[INVERSE_MOVE[m]], this.scratch12);
      if (this.abort) return;
    }
  }

  // One orientation: iterative-deepened phase 1, phase 2 at each G1 state.
  solveOrientation(cube, budget) {
    const { cp, co, ep, eo } = cube;
    const tw = Coordinates.twist.encode(co), fl = Coordinates.flip.encode(eo), sl = Coordinates.slice.encode(ep);
    this.nodeCap = this.nodes + budget;
    this.abort = false;
    for (let d1 = 0; d1 <= MAX_PHASE1_DEPTH && !this.abort; d1++) {
      const lim = this.capLen < this.orientBestLen ? this.capLen : this.orientBestLen;
      if (lim !== Infinity && d1 >= lim) break;
      this.searchPhase1(0, d1, tw, fl, sl, cp.slice(), ep.slice(), -1);
    }
  }

  // Solve one cube: six relabelings, each also tried on its inverse cube
  // (a solution for the inverse, reversed and inverted move by move,
  // solves the cube itself). Returns the move list, or null when nothing
  // was found.
  solve(str) {
    let gBest = null;
    this.capLen = Infinity;
    for (let oi = 0; oi < this.relabelings.length; oi++) {
      if (gBest && gBest.len <= TARGET_LENGTH) break;
      const R = this.relabelings[oi];
      const cube = parseFacelets(relabelFacelets(str, R.perm, R.sigma));
      this.orientBest = null; this.orientBestLen = Infinity;
      this.solveOrientation(cube, NODES_PER_ORIENTATION);
      if (this.orientBest !== null) {
        const mapped = this.orientBest.moves.map((m) => mapMoveBack(m, R.faceMap));
        if (!gBest || this.orientBest.len < gBest.len) { gBest = { moves: mapped, len: this.orientBest.len }; this.capLen = this.orientBest.len; }
      }
      if (!(gBest && gBest.len <= TARGET_LENGTH)) {
        this.orientBest = null; this.orientBestLen = Infinity;
        this.solveOrientation(invertCubies(cube), NODES_PER_ORIENTATION);
        if (this.orientBest !== null) {
          const mapped = this.orientBest.moves.slice().reverse().map((m) => mapMoveBack(INVERSE_MOVE[m], R.faceMap));
          if (!gBest || this.orientBest.len < gBest.len) { gBest = { moves: mapped, len: this.orientBest.len }; this.capLen = this.orientBest.len; }
        }
      }
    }
    return gBest ? gBest.moves : null;
  }
}

// ---------- 6. Driver ----------
function runSolver(inputDir, outputDir, solver) {
  for (const id of readdirSync(inputDir).sort()) {
    const cube = readFileSync(join(inputDir, id, 'cube.txt'), 'utf8').trim();
    const moves = solver.solve(cube);
    mkdirSync(join(outputDir, id), { recursive: true });
    const out = join(outputDir, id, 'solution.txt');
    writeFileSync(out, (moves ?? []).map(moveText).join(' ') + '\n');
    chmodSync(out, 0o644);
  }
}

const TABLES = buildTables();
const RELABELINGS = pickRelabelings();
const SOLVER = new TwoPhaseSolver(TABLES, RELABELINGS);
runSolver(process.env.MAKEFUN_INPUT_DIR ?? '/input', process.env.MAKEFUN_OUTPUT_DIR ?? '/output', SOLVER);
