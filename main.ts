// Rubik's Cube solver: Herbert Kociemba's two-phase algorithm, written fresh in
// this session. One program answers all 10 cubes of a set in a single run.
//
// Idea: phase 1 drives the cube into the subgroup H = <U, D, R2, F2, L2, B2>
// (all corners/edges oriented, slice edges in the middle layer) by iterative
// deepening over three coordinates (corner twist, edge flip, slice position),
// pruned by precomputed distance tables. Phase 2 finishes inside H over three
// more coordinates (corner/edge permutation within H plus slice permutation
// and corner parity), again pruned by tables. The search keeps every solution
// it finds and goes on until a fixed node budget per cube is spent, so the
// answer is the shortest solution found in that budget -- never the first one.
// Everything is budgeted by nodes, never by the clock, so two runs on the
// same set write byte-identical output.
//
// Input:  /input/<id>/cube.txt, a 54-letter facelet string in Kociemba order
//         (faces U, R, F, D, L, B). Also honours MAKEFUN_INPUT_DIR /
//         MAKEFUN_OUTPUT_DIR like the kit starter, for local runs.
// Output: /output/<id>/solution.txt, moves separated by spaces, half-turn metric.

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ------------------------------------------------------------------ faces

const FACES = 'URFDLB';
const FACE_OF = { U: 0, R: 1, F: 2, D: 3, L: 4, B: 5 };

// Corner positions, in the order URF UFL ULB UBR DFR DLF DBL DRB. Each entry
// lists the three facelet indices of that corner, primary (U/D) face first.
const CORNER_FACELETS = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const CORNER_COLORS = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
// Edge positions, in the order UR UF UL UB DR DF DL DB FR FL BL BR.
const EDGE_FACELETS = [
  [5, 10], [7, 19], [3, 37], [1, 46],
  [32, 16], [28, 25], [30, 43], [34, 52],
  [23, 12], [21, 41], [50, 39], [48, 14],
];
const EDGE_COLORS = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// ------------------------------------------------------------------ moves
// The six clockwise quarter turns, as cubie permutations plus orientation
// deltas. newCp[to] = oldCp[CP[face][to]], newCo[to] = oldCo[CP[face][to]] +
// CO[face][to] (mod 3); same for edges with EO (mod 2). These are the
// standard Kociemba move definitions.

const MOVE_CP = [
  [3, 0, 1, 2, 4, 5, 6, 7], // U: UBR URF UFL ULB
  [4, 1, 2, 0, 7, 5, 6, 3], // R: DFR UFL ULB URF DRB DLF DBL UBR
  [1, 5, 2, 3, 0, 4, 6, 7], // F: UFL DLF ULB UBR URF DFR DBL DRB
  [0, 1, 2, 3, 5, 6, 7, 4], // D: URF UFL ULB UBR DLF DBL DRB DFR
  [0, 2, 6, 3, 4, 1, 5, 7], // L: URF ULB DBL UBR DFR UFL DLF DRB
  [0, 1, 3, 7, 4, 5, 2, 6], // B: URF UFL UBR DRB DFR DLF ULB DBL
];
const MOVE_CO = [
  [0, 0, 0, 0, 0, 0, 0, 0],
  [2, 0, 0, 1, 1, 0, 0, 2],
  [1, 2, 0, 0, 2, 1, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0],
  [0, 1, 2, 0, 0, 2, 1, 0],
  [0, 0, 1, 2, 0, 0, 2, 1],
];
const MOVE_EP = [
  [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], // U: UB UR UF UL
  [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], // R: FR UF UL UB BR DF DL DB DR FL BL UR
  [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], // F: UR FL UL UB DR FR DL DB UF DF BL BR
  [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], // D: UR UF UL UB DF DL DB DR
  [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], // L: UR UF BL UB DR DF FL DB FR UL DL BR
  [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], // B: UR UF UL BR DR DF DL BL FR FL UB DB
];
const MOVE_EO = [
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1],
];

// ------------------------------------------------------------------ cube
// A cube is four arrays: cp/co (8 corners), ep/eo (12 edges). Solved means
// cp[i] = i, co[i] = 0, ep[i] = i, eo[i] = 0.

function newCube() {
  return {
    cp: [0, 1, 2, 3, 4, 5, 6, 7],
    co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11],
    eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  };
}

function cloneCube(c) {
  return { cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() };
}

// One clockwise quarter turn of `face` (0..5) applied to cube c, in place.
function quarterTurn(c, face) {
  const p = MOVE_CP[face], o = MOVE_CO[face];
  const ncp = new Array(8), nco = new Array(8);
  for (let i = 0; i < 8; i++) { ncp[i] = c.cp[p[i]]; nco[i] = (c.co[p[i]] + o[i]) % 3; }
  const q = MOVE_EP[face], r = MOVE_EO[face];
  const nep = new Array(12), neo = new Array(12);
  for (let i = 0; i < 12; i++) { nep[i] = c.ep[q[i]]; neo[i] = (c.eo[q[i]] + r[i]) % 2; }
  c.cp = ncp; c.co = nco; c.ep = nep; c.eo = neo;
}

// Move m = face * 3 + power (power 0 = quarter, 1 = half, 2 = counter-quarter).
function applyMove(c, m) {
  const face = (m / 3) | 0;
  const times = (m % 3) + 1;
  for (let k = 0; k < times; k++) quarterTurn(c, face);
}

function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

function moveName(m) {
  return FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];
}

// Parse a 54-letter facelet string (Kociemba order) into cubies, or null.
function cubeFromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let f = 0; f < 6; f++) if (s[9 * f + 4] !== FACES[f]) return null;
  const c = newCube();
  for (let i = 0; i < 8; i++) {
    const fl = CORNER_FACELETS[i];
    let ori = 0;
    while (ori < 3 && s[fl[ori]] !== 'U' && s[fl[ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const key = s[fl[ori]] + s[fl[(ori + 1) % 3]] + s[fl[(ori + 2) % 3]];
    const j = CORNER_COLORS.indexOf(key);
    if (j < 0) return null;
    c.cp[i] = j;
    c.co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const fl = EDGE_FACELETS[i];
    const a = s[fl[0]], b = s[fl[1]];
    let j = EDGE_COLORS.indexOf(a + b);
    let o = 0;
    if (j < 0) { j = EDGE_COLORS.indexOf(b + a); o = 1; }
    if (j < 0) return null;
    c.ep[i] = j;
    c.eo[i] = o;
  }
  return c;
}

// Corner parity: inversions of cp, mod 2.
function cornerParity(c) {
  let s = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (c.cp[j] > c.cp[i]) s++;
  return s % 2;
}

// ------------------------------------------------------------------ coordinates
// Each coordinate is a number naming one aspect of the cube, with a
// get (cube -> number) and a set (number -> cube, other aspects identity).
// Permutation coordinates track a subset of cubies: the index packs a
// combination part (which slots the tracked cubies sit in) and a permutation
// part (their order inside those slots, factorial number system with
// rotations). Twist/flip pack orientations in base 3 / base 2.

function cnk(n, k) {
  if (n < k || k < 0) return 0;
  if (k > n / 2) k = n - k;
  let s = 1;
  for (let i = n, j = 1; i > n - k; i--, j++) { s *= i; s /= j; }
  return s;
}
function fact(n) { let r = 1; for (let i = 2; i <= n; i++) r *= i; return r; }
function rotLeft(a, l, r) { const t = a[l]; for (let i = l; i < r; i++) a[i] = a[i + 1]; a[r] = t; }
function rotRight(a, l, r) { const t = a[r]; for (let i = r; i > l; i--) a[i] = a[i - 1]; a[l] = t; }

// Permutation coordinate over the cubies lo..hi inside an array of n slots
// (arr holds cubie ids, -1 for untracked). Returns a * fact(m+1) + b.
function permIndex(arr, lo, hi, n) {
  const m = hi - lo;
  const our = new Array(m + 1);
  let a = 0, x = 0;
  for (let j = 0; j < n; j++) {
    if (arr[j] >= lo && arr[j] <= hi) { a += cnk(j, x + 1); our[x] = arr[j]; x++; }
  }
  let b = 0;
  for (let j = m; j >= 0; j--) {
    let k = 0;
    while (our[j] !== lo + j) { rotLeft(our, 0, j); k++; }
    b = (j + 1) * b + k;
  }
  return a * fact(m + 1) + b;
}

// Inverse of permIndex: fills `out` (length n, -1 outside the tracked set)
// with the tracked cubies placed per index.
function permFromIndex(idx, lo, hi, n, out) {
  const m = hi - lo;
  const fb = fact(m + 1);
  let b = idx % fb;
  let a = (idx / fb) | 0;
  const our = new Array(m + 1);
  for (let i = 0; i <= m; i++) our[i] = lo + i;
  // Undo the rotation encoding: k_j = digit of b in the mixed radix.
  for (let j = 1; j <= m; j++) {
    let k = b % (j + 1);
    b = (b / (j + 1)) | 0;
    while (k-- > 0) rotRight(our, 0, j);
  }
  for (let i = 0; i < n; i++) out[i] = -1;
  let x = m;
  for (let j = n - 1; j >= 0; j--) {
    const cc = cnk(j, x + 1);
    if (a >= cc) { out[j] = our[x]; a -= cc; x--; }
  }
}

// The same permutation coordinate, but with the combination part counted
// from the far end of the slots: the solved state then has index 0. Used
// for the slice edges (FR, FL, BL, BR), whose solved slots are the last
// four, so that the slice coordinate's origin is the solved cube.
function permIndexEnd(arr, lo, hi, n) {
  const m = hi - lo;
  const our = new Array(m + 1);
  let a = 0, x = 0;
  for (let j = n - 1; j >= 0; j--) {
    if (arr[j] >= lo && arr[j] <= hi) { a += cnk(n - 1 - j, x + 1); our[m - x] = arr[j]; x++; }
  }
  let b = 0;
  for (let j = m; j >= 0; j--) {
    let k = 0;
    while (our[j] !== lo + j) { rotLeft(our, 0, j); k++; }
    b = (j + 1) * b + k;
  }
  return a * fact(m + 1) + b;
}
function permFromIndexEnd(idx, lo, hi, n, out) {
  const m = hi - lo;
  const fb = fact(m + 1);
  let b = idx % fb;
  let a = (idx / fb) | 0;
  const our = new Array(m + 1);
  for (let i = 0; i <= m; i++) our[i] = lo + i;
  for (let j = 1; j <= m; j++) {
    let k = b % (j + 1);
    b = (b / (j + 1)) | 0;
    while (k-- > 0) rotRight(our, 0, j);
  }
  for (let i = 0; i < n; i++) out[i] = -1;
  let x = m;
  for (let j = 0; j < n; j++) {
    const cc = cnk(n - 1 - j, x + 1);
    if (a >= cc) { out[j] = our[m - x]; a -= cc; x--; }
  }
}

function twistOf(c) {
  let v = 0;
  for (let i = 0; i <= 6; i++) v = 3 * v + c.co[i];
  return v;
}
function setTwist(c, t) {
  let parity = 0;
  for (let i = 6; i >= 0; i--) { const o = t % 3; t = (t / 3) | 0; c.co[i] = o; parity += o; }
  c.co[7] = (3 - (parity % 3)) % 3;
}
function flipOf(c) {
  let v = 0;
  for (let i = 0; i <= 10; i++) v = 2 * v + c.eo[i];
  return v;
}
function setFlip(c, f) {
  let parity = 0;
  for (let i = 10; i >= 0; i--) { const o = f % 2; f = (f / 2) | 0; c.eo[i] = o; parity += o; }
  c.eo[11] = (2 - (parity % 2)) % 2;
}

// Sizes of the coordinates.
const N_TWIST = 2187, N_FLIP = 2048, N_FRTOBR = 11880;
const N_URFTODLF = 20160, N_URTODOF = 20160, N_URTOUL = 1320, N_UBTODF = 1320;
const N_SLICE = 495, N_SLICE24 = 24;

// One entry per coordinate: get/set on the cubie cube, plus its move table.
const COORDS = {
  twist: { size: N_TWIST, get: twistOf, set: setTwist, corner: true },
  flip: { size: N_FLIP, get: flipOf, set: setFlip, corner: false },
  frtobr: { size: N_FRTOBR, get: (c) => permIndexEnd(c.ep, 8, 11, 12), set: (c, v) => permFromIndexEnd(v, 8, 11, 12, c.ep), corner: false },
  urftodlf: { size: N_URFTODLF, get: (c) => permIndex(c.cp, 0, 5, 8), set: (c, v) => permFromIndex(v, 0, 5, 8, c.cp), corner: true },
  urtodf: { size: N_URTODOF, get: (c) => permIndex(c.ep, 0, 5, 12), set: (c, v) => permFromIndex(v, 0, 5, 12, c.ep), corner: false },
  urtoul: { size: N_URTOUL, get: (c) => permIndex(c.ep, 0, 2, 12), set: (c, v) => permFromIndex(v, 0, 2, 12, c.ep), corner: false },
  ubtodf: { size: N_UBTODF, get: (c) => permIndex(c.ep, 3, 5, 12), set: (c, v) => permFromIndex(v, 3, 5, 12, c.ep), corner: false },
};

// ------------------------------------------------------------------ tables
// Move table for one coordinate: table[i * 18 + m] = coordinate after move m.
// Built by setting the coordinate on an identity cube, turning, reading back.
// A coordinate's transition depends only on itself, so this is exact.

function buildMoveTable(coord) {
  const table = new Int32Array(coord.size * 18);
  for (let i = 0; i < coord.size; i++) {
    const fresh = newCube();
    coord.set(fresh, i);
    for (let face = 0; face < 6; face++) {
      for (let k = 0; k < 3; k++) {
        quarterTurn(fresh, face);
        table[i * 18 + face * 3 + k] = coord.get(fresh);
      }
      quarterTurn(fresh, face); // fourth turn restores identity for this face
    }
  }
  return table;
}

// Pruning table by breadth-first search from 0: table[i] = fewest moves
// from i to 0 under the given move list and transition function.
function buildPruneTable(size, moves, next) {
  const table = new Uint8Array(size).fill(255);
  table[0] = 0;
  let done = 1;
  for (let depth = 0; done < size; depth++) {
    for (let i = 0; i < size; i++) {
      if (table[i] !== depth) continue;
      for (let k = 0; k < moves.length; k++) {
        const j = next(i, moves[k]);
        if (table[j] === 255) { table[j] = depth + 1; done++; }
      }
    }
  }
  return table;
}

const ALL18 = Array.from({ length: 18 }, (_, m) => m);
// Phase 2 moves only: U, U2, U', R2, F2, D, D2, D', L2, B2.
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
// Parity flip of a phase-2 move (quarter turns of U/D/F/B... ): corner parity
// toggles exactly on the quarter turns U, U', D, D' -- see PARITY_MOVE below.
const PARITY_MOVE = [
  [1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1],
  [0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0],
];

let T = null;
function initTables() {
  if (T) return T;
  const t = {};
  for (const name of Object.keys(COORDS)) t[name] = buildMoveTable(COORDS[name]);
  // Merge table: the URtoDF coordinate (edges UR..DF, valid only inside
  // phase 2, where those six edges sit in the eight U/D slots) from the two
  // half coordinates URtoUL and UBtoDF, each below 336 once the cube is in
  // the subgroup. Pairs that no real cube has get -1.
  t.merge = new Int32Array(336 * 336);
  {
    const a = newCube(), b = newCube();
    for (let x = 0; x < 336; x++) {
      for (let y = 0; y < 336; y++) {
        COORDS.urtoul.set(a, x);
        COORDS.ubtodf.set(b, y);
        let bad = false;
        for (let i = 0; i < 8; i++) {
          if (a.ep[i] !== -1) {
            if (b.ep[i] !== -1) { bad = true; break; }
            b.ep[i] = a.ep[i];
          }
        }
        t.merge[x * 336 + y] = bad ? -1 : COORDS.urtodf.get(b);
      }
    }
  }
  // Phase-1 pruning: (twist, slice) and (flip, slice), slice = frtobr / 24.
  t.sliceTwist = buildPruneTable(N_TWIST * N_SLICE, ALL18, (i, m) => {
    const slice = i % N_SLICE, twist = (i / N_SLICE) | 0;
    return t.twist[twist * 18 + m] * N_SLICE + ((t.frtobr[slice * 24 * 18 + m] / 24) | 0);
  });
  t.sliceFlip = buildPruneTable(N_FLIP * N_SLICE, ALL18, (i, m) => {
    const slice = i % N_SLICE, flip = (i / N_SLICE) | 0;
    return t.flip[flip * 18 + m] * N_SLICE + ((t.frtobr[slice * 24 * 18 + m] / 24) | 0);
  });
  // Phase-2 pruning: (coord, slice24, parity). A phase-2 move keeps the four
  // slice edges inside the slice slots, so the slice24 transition is the
  // frtobr table read at the full coordinate slice24 itself (a = 0 part).
  t.sliceUrfParity = buildPruneTable(N_URFTODLF * N_SLICE24 * 2, MOVES2, (i, m) => {
    const parity = i % 2, slice = ((i / 2) | 0) % N_SLICE24, c = ((i / 2 / N_SLICE24) | 0);
    return (t.urftodlf[c * 18 + m] * N_SLICE24 + t.frtobr[slice * 18 + m]) * 2 + PARITY_MOVE[parity][m];
  });
  t.sliceUrParity = buildPruneTable(N_URTODOF * N_SLICE24 * 2, MOVES2, (i, m) => {
    const parity = i % 2, slice = ((i / 2) | 0) % N_SLICE24, c = ((i / 2 / N_SLICE24) | 0);
    return (t.urtodf[c * 18 + m] * N_SLICE24 + t.frtobr[slice * 18 + m]) * 2 + PARITY_MOVE[parity][m];
  });
  T = t;
  return t;
}

// ------------------------------------------------------------------ search
// Fixed work budget per cube (nodes), never the clock. Tune so the whole
// set stays comfortably inside the 60-second wall on one CPU.
// Longest solution we ever accept.
const MAX_LENGTH = 22;

// Moves allowed after a move of face `last` (6 = no previous move).
// Phase 1: every face except the last one, and the opposite face only after
// its partner (U before D, R before L, F before B) to kill duplicates.
const NEXT1 = Array.from({ length: 7 }, (_, last) => {
  const out = [];
  for (let face = 0; face < 6; face++) {
    if (last === 6 || (face !== last && face !== last - 3)) {
      for (let p = 0; p < 3; p++) out.push(face * 3 + p);
    }
  }
  return out;
});
// Phase 2: same rule, restricted to the subgroup moves.
const NEXT2 = Array.from({ length: 7 }, (_, last) =>
  MOVES2.filter((m) => last === 6 || (((m / 3) | 0) !== last && ((m / 3) | 0) !== last - 3)),
);
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;

// Solve one cube. Returns the shortest solution found within the node
// budget (an array of move numbers), or null if none was found.
function solveCube(cube, budget) {
  const t = initTables();
  const flip0 = flipOf(cube);
  const twist0 = twistOf(cube);
  const frtobr0 = permIndexEnd(cube.ep, 8, 11, 12);
  const slice0 = (frtobr0 / 24) | 0;
  const parity0 = cornerParity(cube);
  const urftodlf0 = permIndex(cube.cp, 0, 5, 8);
  const urtoul0 = permIndex(cube.ep, 0, 2, 12);
  const ubtodf0 = permIndex(cube.ep, 3, 5, 12);

  const path = new Int8Array(48);
  let best = null;
  let bestLen = MAX_LENGTH + 1;
  let nodes = 0;
  let stop = false;
  let firstMode = false;

  const dist1 = (flip, twist, slice) =>
    Math.max(t.sliceFlip[flip * N_SLICE + slice], t.sliceTwist[twist * N_SLICE + slice]);
  const dist2 = (urtodf, urftodlf, slice, parity) =>
    Math.max(
      t.sliceUrParity[(urtodf * N_SLICE24 + slice) * 2 + parity],
      t.sliceUrfParity[(urftodlf * N_SLICE24 + slice) * 2 + parity],
    );

  // Depth-first phase 2 from the subgroup cube reached by path[0..d1).
  function phase2(depth, togo, urtodf, urftodlf, slice, parity, last) {
    if (++nodes > budget) { stop = true; return false; }
    if (togo === 0) return dist2(urtodf, urftodlf, slice, parity) === 0;
    if (dist2(urtodf, urftodlf, slice, parity) > togo) return false;
    const next = NEXT2[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      if (phase2(depth + 1, togo - 1,
        t.urtodf[urtodf * 18 + m], t.urftodlf[urftodlf * 18 + m],
        t.frtobr[slice * 18 + m], PARITY_MOVE[parity][m], (m / 3) | 0)) return true;
      if (stop) return false;
    }
    return false;
  }

  // Try every phase-2 completion of the phase-1 prefix path[0..d1).
  function startPhase2(d1) {
    let urftodlf = urftodlf0, frtobr = frtobr0, parity = parity0;
    let urtoul = urtoul0, ubtodf = ubtodf0;
    for (let i = 0; i < d1; i++) {
      const m = path[i];
      urftodlf = t.urftodlf[urftodlf * 18 + m];
      frtobr = t.frtobr[frtobr * 18 + m];
      parity = PARITY_MOVE[parity][m];
      urtoul = t.urtoul[urtoul * 18 + m];
      ubtodf = t.ubtodf[ubtodf * 18 + m];
    }
    if (frtobr >= N_SLICE24) return; // not in the subgroup after all; skip
    const urtodf = t.merge[urtoul * 336 + ubtodf];
    if (urtodf < 0) return; // impossible half-coordinate pair; skip
    const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    const d2min = dist2(urtodf, urftodlf, frtobr, parity);
    for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
      if (phase2(d1, d2, urtodf, urftodlf, frtobr, parity, last)) {
        best = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        if (firstMode) stop = true;
        return;
      }
      if (stop) return;
    }
  }

  // Depth-first phase 1 to depth `togo`, pruning by the phase-1 tables.
  function phase1(depth, togo, flip, twist, slice, last) {
    if (++nodes > budget) { stop = true; return; }
    if (togo === 0) {
      // In the subgroup, and the last phase-1 move is not itself a phase-2
      // move (that split would be found again with the move in phase 2).
      if (dist1(flip, twist, slice) === 0 && (depth === 0 || !IN_MOVES2[path[depth - 1]])) startPhase2(depth);
      return;
    }
    if (dist1(flip, twist, slice) > togo) return;
    const next = NEXT1[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      phase1(depth + 1, togo - 1,
        t.flip[flip * 18 + m], t.twist[twist * 18 + m],
        (t.frtobr[slice * 24 * 18 + m] / 24) | 0, (m / 3) | 0);
      if (stop) return;
    }
  }

  for (let d1 = 0; d1 < bestLen && !stop; d1++) {
    phase1(0, d1, flip0, twist0, slice0, 6);
  }
  if (best === null) {
    // Nothing inside the budget: one more pass that stops at the first
    // solution of at most MAX_LENGTH moves, with a much larger budget.
    nodes = 0;
    stop = false;
    firstMode = true;
    bestLen = MAX_LENGTH + 1;
    const big = budget * 3;
    const saveBudget = budget;
    budget = big;
    for (let d1 = 0; d1 < bestLen && !stop; d1++) {
      phase1(0, d1, flip0, twist0, slice0, 6);
    }
    budget = saveBudget;
  }
  return best;
}

// ------------------------------------------------------------------ frames
// Work budget per single search (nodes). Each cube gets six searches (three
// rotation frames x the cube and its inverse), so the per-cube work is six
// times this. Fixed nodes, never the clock.
const NODES_PER_SEARCH = 4000000;

// Facelet 3D positions: x right, y up, z toward F.
function faceletPos(i) {
  const f = (i / 9) | 0, r = ((i % 9) / 3) | 0, c = i % 3;
  switch (f) {
    case 0: return [c - 1, 1, r - 1];      // U
    case 1: return [1, 1 - r, 1 - c];      // R
    case 2: return [c - 1, 1 - r, 1];      // F
    case 3: return [c - 1, -1, 1 - r];     // D
    case 4: return [-1, 1 - r, c - 1];     // L
    default: return [1 - c, 1 - r, -1];    // B
  }
}
// Whole-cube rotations (old face -> new face, plus the (x,y,z) map and the
// inverse face map). The three frames put the U/D, R/L and F/B axes in the
// phase-1 role in turn.
const ROTATIONS = [
  { faceMap: [0, 1, 2, 3, 4, 5], xyz: (x, y, z) => [x, y, z], invFace: [0, 1, 2, 3, 4, 5] },
  { faceMap: [2, 0, 1, 5, 3, 4], xyz: (x, y, z) => [z, x, y], invFace: [1, 2, 0, 4, 5, 3] },
  { faceMap: [5, 1, 0, 2, 4, 3], xyz: (x, y, z) => [x, z, -y], invFace: [2, 1, 3, 5, 4, 0] },
];
// Rotate a cubie cube by rot: cubies move to the rotated positions, their
// orientations following the facelets. A facelet is identified by its 3D
// point AND its face normal (the three facelets of one corner share a point).
function rotateCube(c, rot) {
  const NORMALS = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
  const perm = new Array(54);
  {
    const key = new Map();
    for (let i = 0; i < 54; i++) {
      const p = faceletPos(i), n = NORMALS[(i / 9) | 0];
      key.set(p.join(',') + '|' + n.join(','), i);
    }
    for (let i = 0; i < 54; i++) {
      const p = faceletPos(i), n = NORMALS[(i / 9) | 0];
      const q = rot.xyz(p[0], p[1], p[2]);
      const r = rot.xyz(n[0], n[1], n[2]);
      perm[i] = key.get(q.join(',') + '|' + r.join(','));
    }
  }
  const pointOf = (fl) => faceletPos(fl).join(',');
  const cornerAt = new Map(), edgeAt = new Map();
  for (let i = 0; i < 8; i++) cornerAt.set(pointOf(CORNER_FACELETS[i][0]), i);
  for (let i = 0; i < 12; i++) edgeAt.set(pointOf(EDGE_FACELETS[i][0]), i);
  const out = newCube();
  for (let i = 0; i < 8; i++) {
    const p = faceletPos(CORNER_FACELETS[i][0]);
    const q = rot.xyz(p[0], p[1], p[2]);
    const j = cornerAt.get(q.join(','));
    out.cp[j] = c.cp[i];
    for (let n = 0; n < 3; n++) {
      const dest = perm[CORNER_FACELETS[i][n]];
      const m = CORNER_FACELETS[j].indexOf(dest);
      if (n === c.co[i]) out.co[j] = m;
    }
  }
  for (let i = 0; i < 12; i++) {
    const p = faceletPos(EDGE_FACELETS[i][0]);
    const q = rot.xyz(p[0], p[1], p[2]);
    const j = edgeAt.get(q.join(','));
    out.ep[j] = c.ep[i];
    for (let n = 0; n < 2; n++) {
      const dest = perm[EDGE_FACELETS[i][n]];
      const m = EDGE_FACELETS[j].indexOf(dest);
      if (n === c.eo[i]) out.eo[j] = m;
    }
  }
  return out;
}

// compose(a, b) = a after b: newCp[to] = a.cp[b.cp[to]] (and likewise edges).
function compose(a, b) {
  const o = newCube();
  for (let i = 0; i < 8; i++) { o.cp[i] = a.cp[b.cp[i]]; o.co[i] = (a.co[b.cp[i]] + b.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { o.ep[i] = a.ep[b.ep[i]]; o.eo[i] = (a.eo[b.ep[i]] + b.eo[i]) % 2; }
  return o;
}

// Inverse of a cube state: permutation inverted, corner orientations
// negated, edge orientations kept.
function inverseCube(c) {
  const inv = newCube();
  for (let i = 0; i < 8; i++) { inv.cp[c.cp[i]] = i; inv.co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { inv.ep[c.ep[i]] = i; inv.eo[c.ep[i]] = c.eo[i]; }
  return inv;
}

// Reverse a move list, inverting every move.
function invertMoves(moves) {
  const out = new Array(moves.length);
  for (let i = 0; i < moves.length; i++) {
    const m = moves[moves.length - 1 - i];
    out[i] = ((m / 3) | 0) * 3 + (m % 3 === 0 ? 2 : m % 3 === 2 ? 0 : 1);
  }
  return out;
}

// Solve one cube in all six frames (three rotations x the cube and its
// inverse) and keep the shortest solution. A frame is the conjugate
// R^-1 c R for the rotation's transformation R; a solution t of the frame
// maps back to a solution of the cube by renaming every move's face with
// the rotation's inverse face map.
function solveBest(cube, budget) {
  const solved = newCube();
  let bestSol = null;
  const consider = (sol) => {
    if (sol !== null && (bestSol === null || sol.length < bestSol.length)) bestSol = sol;
  };
  for (const rot of ROTATIONS) {
    const R = rotateCube(solved, rot);
    const Rinv = inverseCube(R);
    const frame = compose(compose(Rinv, cube), R);
    consider(unmapMoves(solveCube(frame, budget), rot));
    const frameInv = inverseCube(frame);
    const solInv = solveCube(frameInv, budget);
    if (solInv !== null) consider(unmapMoves(invertMoves(solInv), rot));
  }
  return bestSol;
}
// Rename every move's face with the rotation's inverse face map.
function unmapMoves(moves, rot) {
  if (moves === null) return null;
  return moves.map((m) => rot.invFace[(m / 3) | 0] * 3 + (m % 3));
}

// ------------------------------------------------------------------ driver

const INPUT_DIR = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUTPUT_DIR = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

initTables();
for (const id of readdirSync(INPUT_DIR).sort()) {
  const facelets = readFileSync(join(INPUT_DIR, id, 'cube.txt'), 'utf8').trim();
  const cube = cubeFromFacelets(facelets);
  let moves = [];
  if (cube !== null) {
    const sol = solveBest(cube, NODES_PER_SEARCH);
    if (sol !== null) moves = sol;
  }
  mkdirSync(join(OUTPUT_DIR, id), { recursive: true });
  writeFileSync(join(OUTPUT_DIR, id, 'solution.txt'), moves.map(moveName).join(' ') + '\n');
}
