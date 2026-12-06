// Rubik's Cube solver for rubiks-cube-solver-01-run-20261206.
// Herbert Kociemba's two-phase algorithm, implemented from scratch for this entry:
// phase 1 drives the cube into the subgroup <U, D, R2, F2, L2, B2>, phase 2 solves
// inside it. The search never stops at its first solution: it keeps improving
// while its node budget lasts, and it runs in six frames per cube -- three body
// axes, each on the cube and on its inverse -- keeping the shortest verified
// solution. Two exact bounds prune phase 1: a distance ball (the exact phase-1
// distance of every (twist, flip, slice) state within 7 moves of the goal,
// 13,209,134 states, built at start-up into an open-addressing hash) and a joint
// all-move bound over (URFtoDLF, slice-permutation, parity) on the total.
// All budgets are counted in search nodes only -- never the wall clock, never
// randomness -- so two executions on the same set write byte-identical answers.
// One run answers all 10 cubes. Every solution is verified against its cube
// before it is written.
//
// Cube model and move semantics follow the competition's own definitions (Kociemba
// facelet order U, R, F, D, L, B; 18 face turns; half-turn metric).

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const FACES = 'URFDLB';
// Corner ids: URF UFL ULB UBR DFR DLF DBL DRB = 0..7.
// Edge ids:   UR UF UL UB DR DF DL DB FR FL BL BR = 0..11.

// The six face turns as cubie permutations and orientation changes. A quarter turn
// of face f sends the cubie at position i to the one named by cp[i], adding co[i]
// (mod 3) to a corner's twist and eo[i] (mod 2) to an edge's flip.
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];

// Facelet positions (index into the 54-letter string) of each corner and edge.
const f = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [f('U', 9), f('R', 1), f('F', 3)], [f('U', 7), f('F', 1), f('L', 3)],
  [f('U', 1), f('L', 1), f('B', 3)], [f('U', 3), f('B', 1), f('R', 3)],
  [f('D', 3), f('F', 9), f('R', 7)], [f('D', 1), f('L', 9), f('F', 7)],
  [f('D', 7), f('B', 9), f('L', 7)], [f('D', 9), f('R', 9), f('B', 7)],
];
const EDGE_FACELET = [
  [f('U', 6), f('R', 2)], [f('U', 8), f('F', 2)], [f('U', 4), f('L', 2)], [f('U', 2), f('B', 2)],
  [f('D', 6), f('R', 8)], [f('D', 2), f('F', 8)], [f('D', 4), f('L', 8)], [f('D', 8), f('B', 8)],
  [f('F', 6), f('R', 4)], [f('F', 4), f('L', 6)], [f('B', 6), f('L', 4)], [f('B', 4), f('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

/** A cube in cubie form: cp/co (8 corners), ep/eo (12 edges). */
function newCube() {
  return { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
}

/** The cube a 54-letter facelet string names, or null when it names none. */
function fromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = newCube();
  const seenC = new Set();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    c.cp[i] = j;
    c.co[i] = ori;
  }
  const seenE = new Set();
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]];
    const b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) {
      j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a);
      o = 1;
    }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    c.ep[i] = j;
    c.eo[i] = o;
  }
  return c;
}

function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

/** The 54-letter facelet string of a cubie state. */
function toFacelets(c) {
  const s = new Array(54);
  for (let i = 0; i < 6; i++) s[9 * i + 4] = FACES[i]; // centers never move
  for (let i = 0; i < 8; i++) {
    const p = c.cp[i], t = c.co[i];
    for (let k = 0; k < 3; k++) s[CORNER_FACELET[i][k]] = CORNER_COLOR[p][(k - t + 3) % 3];
  }
  for (let i = 0; i < 12; i++) {
    const p = c.ep[i], o = c.eo[i];
    s[EDGE_FACELET[i][0]] = EDGE_COLOR[p][o];
    s[EDGE_FACELET[i][1]] = EDGE_COLOR[p][1 - o];
  }
  return s.join('');
}

/** Applies one quarter turn of face `face` (0..5) to cubie arrays in place. */
function quarterTurn(c, face) {
  const B = BASIC[face];
  const cp = c.cp, co = c.co, ep = c.ep, eo = c.eo;
  const ncp = new Array(8), nco = new Array(8), nep = new Array(12), neo = new Array(12);
  for (let i = 0; i < 8; i++) { ncp[i] = cp[B.cp[i]]; nco[i] = (co[B.cp[i]] + B.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { nep[i] = ep[B.ep[i]]; neo[i] = (eo[B.ep[i]] + B.eo[i]) % 2; }
  for (let i = 0; i < 8; i++) { cp[i] = ncp[i]; co[i] = nco[i]; }
  for (let i = 0; i < 12; i++) { ep[i] = nep[i]; eo[i] = neo[i]; }
}

/** Applies move number m (face*3 + power: 0 quarter, 1 half, 2 counter-quarter). */
function applyMove(c, m) {
  const face = (m / 3) | 0;
  const times = (m % 3) + 1;
  for (let k = 0; k < times; k++) quarterTurn(c, face);
}

const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// ---------------------------------------------------------------- coordinates

const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320, 362880, 3628800, 39916800];
function cnk(n, k) {
  if (k < 0 || k > n) return 0;
  if (k > n - k) k = n - k;
  let s = 1;
  for (let i = 0; i < k; i++) { s = (s * (n - i)) / (i + 1); }
  return s;
}

/**
 * Rank of the tracked pieces (values lo..hi) of permutation P: combination rank
 * of the slots they occupy times k!, plus the Lehmer code of their order.
 * With rev, the combination rank is taken from the far end, so the solved
 * FRtoBR (slice edges at the last four slots) ranks 0, as the phase-2 tables
 * need.
 */
function permGet(P, lo, hi, rev = false) {
  const k = hi - lo + 1;
  let combo = 0, x = 0;
  const order = [];
  if (!rev) {
    for (let j = 0; j < P.length; j++) {
      const v = P[j];
      if (v >= lo && v <= hi) { combo += cnk(j, x + 1); order.push(v); x++; }
    }
  } else {
    const n = P.length, desc = [];
    for (let j = n - 1; j >= 0; j--) {
      const v = P[j];
      if (v >= lo && v <= hi) { combo += cnk(n - 1 - j, x + 1); desc.push(v); x++; }
    }
    for (let t = desc.length - 1; t >= 0; t--) order.push(desc[t]);
  }
  let perm = 0;
  for (let t = 0; t < k; t++) {
    let smaller = 0;
    for (let u = t + 1; u < k; u++) if (order[u] < order[t]) smaller++;
    perm = perm * (k - t) + smaller;
  }
  return combo * FACT[k] + perm;
}

/** Inverse of permGet: writes the tracked pieces of P from the rank. */
function permSet(P, lo, hi, index, rev = false) {
  const n = P.length, k = hi - lo + 1;
  const fk = FACT[k];
  let combo = (index / fk) | 0;
  let perm = index % fk;
  let slots;
  if (!rev) {
    slots = new Array(k);
    for (let t = k - 1; t >= 0; t--) {
      let s = t;
      for (let cand = n - k + t; cand >= t; cand--) {
        if (cnk(cand, t + 1) <= combo) { s = cand; break; }
      }
      slots[t] = s;
      combo -= cnk(s, t + 1);
    }
  } else {
    // Unrank the reversed slot set {r}, then map back: slots[t] = n-1-r[k-1-t].
    const r = new Array(k);
    for (let t = k - 1; t >= 0; t--) {
      let s = t;
      for (let cand = n - k + t; cand >= t; cand--) {
        if (cnk(cand, t + 1) <= combo) { s = cand; break; }
      }
      r[t] = s;
      combo -= cnk(s, t + 1);
    }
    slots = new Array(k);
    for (let t = 0; t < k; t++) slots[t] = (n - 1) - r[k - 1 - t];
  }
  const avail = [];
  for (let v = lo; v <= hi; v++) avail.push(v);
  const order = new Array(k);
  for (let t = 0; t < k; t++) {
    const f = FACT[k - 1 - t];
    const q = (perm / f) | 0;
    perm %= f;
    order[t] = avail.splice(q, 1)[0];
  }
  const slotSet = new Set(slots);
  const others = [];
  for (let v = 0; v < n; v++) if (v < lo || v > hi) others.push(v);
  let oi = 0;
  const posOfSlot = new Map();
  for (let t = 0; t < k; t++) posOfSlot.set(slots[t], t);
  for (let j = 0; j < n; j++) {
    if (slotSet.has(j)) P[j] = order[posOfSlot.get(j)];
    else P[j] = others[oi++];
  }
}

const twistGet = (co) => { let v = 0; for (let i = 0; i < 7; i++) v = 3 * v + co[i]; return v; };
function twistSet(co, v) {
  let parity = 0;
  for (let i = 6; i >= 0; i--) { co[i] = v % 3; v = (v / 3) | 0; parity += co[i]; }
  co[7] = (3 - (parity % 3)) % 3;
}
const flipGet = (eo) => { let v = 0; for (let i = 0; i < 11; i++) v = 2 * v + eo[i]; return v; };
function flipSet(eo, v) {
  let parity = 0;
  for (let i = 10; i >= 0; i--) { eo[i] = v % 2; v = (v / 2) | 0; parity += eo[i]; }
  eo[11] = (2 - (parity % 2)) % 2;
}

// Coordinate sizes.
const N_TWIST = 2187, N_FLIP = 2048, N_FR = 11880, N_URF = 20160, N_URD = 20160;
const N_SLICE = 495, N_SLICE2 = 24, N_PARITY = 2;

// Corner parity: a quarter turn flips it, a half turn leaves it.
const PARITY_MOVE = [
  [1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1],
  [0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0],
];
function cornerParity(c) {
  let s = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (c.cp[j] > c.cp[i]) s++;
  return s % 2;
}

/** Phase 2's moves: U, U2, U', R2, F2, D, D2, D', L2, B2. */
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;

/** Moves allowed after a move of face `last` (6 = none yet): no face twice running, opposite faces only in U D, R L, F B order. */
const NEXT1 = Array.from({ length: 7 }, (_, last) => {
  const out = [];
  for (let face = 0; face < 6; face++) if (last === 6 || (face !== last && face !== last - 3)) for (let p = 0; p < 3; p++) out.push(face * 3 + p);
  return out;
});
const NEXT2 = Array.from({ length: 7 }, (_, last) => MOVES2.filter((m) => last === 6 || (((m / 3) | 0) !== last && ((m / 3) | 0) !== last - 3)));

// ---------------------------------------------------------------- tables

const T = {};

// Builds the 18-move table of one coordinate: quarter-turn transitions first,
// then the half and counter-quarter turns by composition. Composition is only
// sound where one quarter turn stays inside the table's index range; URtoDF's
// table covers subgroup states alone (its coordinate runs to 665,280 outside
// the subgroup), so it is built move by move instead.
function moveTable(kind, coord, size, direct = false) {
  const c = newCube();
  const tab = new Int32Array(size * 18);
  if (direct) {
    for (let i = 0; i < size; i++) {
      for (let m = 0; m < 18; m++) {
        setCoord(c, kind, coord, i);
        applyMove(c, m);
        tab[i * 18 + m] = getCoord(c, kind, coord);
      }
    }
    return tab;
  }
  const qt = new Int32Array(6 * size); // qt[face*size + i]
  for (let i = 0; i < size; i++) {
    for (let face = 0; face < 6; face++) {
      setCoord(c, kind, coord, i);
      quarterTurn(c, face);
      qt[face * size + i] = getCoord(c, kind, coord);
    }
  }
  for (let i = 0; i < size; i++) {
    for (let face = 0; face < 6; face++) {
      const t1 = qt[face * size + i];
      const t2 = qt[face * size + t1];
      const t3 = qt[face * size + t2];
      tab[i * 18 + face * 3 + 0] = t1;
      tab[i * 18 + face * 3 + 1] = t2;
      tab[i * 18 + face * 3 + 2] = t3;
    }
  }
  return tab;
}

/** A copy of a cube (fresh arrays). */
function cloneCube(c) {
  return { cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() };
}

function getCoord(c, kind, coord) {
  if (coord === 'twist') return twistGet(c.co);
  if (coord === 'flip') return flipGet(c.eo);
  if (coord === 'FRtoBR') return permGet(c.ep, 8, 11, true);
  if (coord === 'URFtoDLF') return permGet(c.cp, 0, 5);
  if (coord === 'URtoDF') return permGet(c.ep, 0, 5);
  throw new Error('unknown coordinate ' + coord);
}

function setCoord(c, kind, coord, v) {
  // Untracked pieces are -1: a move still permutes them, and the tracked ones
  // land exactly where the coordinate says.
  if (coord === 'twist') { for (let i = 0; i < 8; i++) c.cp[i] = i; twistSet(c.co, v); return; }
  if (coord === 'flip') { for (let i = 0; i < 12; i++) c.ep[i] = i; flipSet(c.eo, v); return; }
  if (coord === 'FRtoBR') { for (let i = 0; i < 12; i++) c.ep[i] = -1; for (let i = 0; i < 12; i++) c.eo[i] = 0; permSet(c.ep, 8, 11, v, true); return; }
  if (coord === 'URFtoDLF') { for (let i = 0; i < 8; i++) c.cp[i] = -1; for (let i = 0; i < 8; i++) c.co[i] = 0; permSet(c.cp, 0, 5, v); return; }
  if (coord === 'URtoDF') { for (let i = 0; i < 12; i++) c.ep[i] = -1; for (let i = 0; i < 12; i++) c.eo[i] = 0; permSet(c.ep, 0, 5, v); return; }
  throw new Error('unknown coordinate ' + coord);
}

/** Breadth-first pruning table: dist[i] = moves from 0, via `moves`, `next(i, m)`. */
function pruningTable(size, moves, next) {
  const dist = new Uint8Array(size).fill(255);
  dist[0] = 0;
  const queue = new Int32Array(size);
  let head = 0, tail = 0;
  queue[tail++] = 0;
  while (head < tail) {
    const i = queue[head++];
    const d = dist[i] + 1;
    for (let k = 0; k < moves.length; k++) {
      const j = next(i, moves[k]);
      if (dist[j] === 255) { dist[j] = d; queue[tail++] = j; }
    }
  }
  return dist;
}

function initTables() {
  if (T.ready) return;
  T.twist = moveTable('corner', 'twist', N_TWIST);
  T.flip = moveTable('edge', 'flip', N_FLIP);
  T.fr = moveTable('edge', 'FRtoBR', N_FR);
  T.urf = moveTable('corner', 'URFtoDLF', N_URF);
  T.urd = moveTable('edge', 'URtoDF', N_URD, true);
  const all = Array.from({ length: 18 }, (_, m) => m);
  // Phase 1: (twist, slice) and (flip, slice); slice = FRtoBR / 24, the
  // representative FRtoBR value for a slice is slice*24 (permutation part 0).
  T.sliceTwist = pruningTable(N_SLICE * N_TWIST, all, (i, m) => {
    const slice = i % N_SLICE;
    const twist = (i / N_SLICE) | 0;
    return T.twist[twist * 18 + m] * N_SLICE + ((T.fr[(slice * 24) * 18 + m] / 24) | 0);
  });
  T.sliceFlip = pruningTable(N_SLICE * N_FLIP, all, (i, m) => {
    const slice = i % N_SLICE;
    const flip = (i / N_SLICE) | 0;
    return T.flip[flip * 18 + m] * N_SLICE + ((T.fr[(slice * 24) * 18 + m] / 24) | 0);
  });
  // Phase 2: (coord, slice2, parity); slice2 = FRtoBR % 24, and with the
  // reversed combination rank the representative FRtoBR value for a phase-2
  // slice is the slice itself (slice edges at slots 8..11, rank 0).
  const SLICE_HOME = 0;
  T.sliceURF = pruningTable(N_SLICE2 * N_URF * N_PARITY, MOVES2, (i, m) => {
    const parity = i % 2;
    const slice = ((i / 2) | 0) % N_SLICE2;
    const c = (i / 2 / N_SLICE2) | 0;
    return (T.urf[c * 18 + m] * N_SLICE2 + (T.fr[(SLICE_HOME + slice) * 18 + m] % 24)) * 2 + PARITY_MOVE[parity][m];
  });
  T.sliceURD = pruningTable(N_SLICE2 * N_URD * N_PARITY, MOVES2, (i, m) => {
    const parity = i % 2;
    const slice = ((i / 2) | 0) % N_SLICE2;
    const c = (i / 2 / N_SLICE2) | 0;
    return (T.urd[c * 18 + m] * N_SLICE2 + (T.fr[(SLICE_HOME + slice) * 18 + m] % 24)) * 2 + PARITY_MOVE[parity][m];
  });
  // Joint all-move bound over (URFtoDLF, slice-permutation, parity): the exact
  // distance of that projection under all 18 moves is a lower bound on the
  // TOTAL remaining moves from any state, so phase 1 can prune any branch
  // whose depth plus this bound cannot beat the current best solution.
  T.joint = pruningTable(N_SLICE2 * N_URF * N_PARITY, all, (i, m) => {
    const parity = i % 2;
    const slice = ((i / 2) | 0) % N_SLICE2;
    const c = (i / 2 / N_SLICE2) | 0;
    return (T.urf[c * 18 + m] * N_SLICE2 + (T.fr[(SLICE_HOME + slice) * 18 + m] % 24)) * 2 + PARITY_MOVE[parity][m];
  });
  buildBall();
  T.ready = true;
}

/** Avalanche hash for 32-bit ball keys (murmur3 finalizer). */
function ballHash(k) {
  let h = k ^ (k >>> 16);
  h = Math.imul(h, 0x85ebca6b);
  h ^= h >>> 13;
  h = Math.imul(h, 0xc2b2ae35);
  h ^= h >>> 16;
  return h & ((1 << 25) - 1);
}

/**
 * The distance ball: the exact phase-1 distance of every (twist, flip,
 * slice) state within 7 moves of the phase-1 goal (13,209,134 states), in an
 * open-addressing hash (packed key -> distance byte). Keys are packed as
 * (twist*2048 + flip)*495 + slice and stored UNSIGNED: keys above 2^31 turn
 * negative in an Int32Array, which silently breaks equality and floods the
 * table with duplicates. The build queue is dropped once the ball is built.
 */
function buildBall() {
  const DEPTH = +(process.env.BALL_DEPTH ?? 7);
  const BITS = +(process.env.BALL_BITS ?? 25);
  const MASK = (1 << BITS) - 1;
  const keys = new Uint32Array(1 << BITS).fill(0xFFFFFFFF);
  const dists = new Uint8Array(1 << BITS);
  const qk = new Uint32Array(DEPTH <= 6 ? 2000000 : 14000000);
  const qd = new Uint8Array(DEPTH <= 6 ? 2000000 : 14000000);
  let qh = 0, qt = 0;
  keys[ballHash(0) & MASK] = 0;
  dists[ballHash(0) & MASK] = 0;
  qk[qt] = 0; qd[qt] = 0; qt++;
  const { twist, flip, fr } = T;
  while (qh < qt) {
    const key = qk[qh], d = qd[qh];
    qh++;
    if (d >= DEPTH) continue;
    const sl = key % 495;
    const x = (key / 495) | 0;
    const fl = x % 2048;
    const tw = (x / 2048) | 0;
    const tb = tw * 18, fb = fl * 18, sb = (sl * 24) * 18;
    for (let m = 0; m < 18; m++) {
      const k2 = (twist[tb + m] * 2048 + flip[fb + m]) * 495 + ((fr[sb + m] / 24) | 0);
      let hh = ballHash(k2) & MASK;
      while (true) {
        const kk = keys[hh];
        if (kk === 0xFFFFFFFF) { keys[hh] = k2; dists[hh] = d + 1; qk[qt] = k2; qd[qt] = d + 1; qt++; break; }
        if (kk === k2) break;
        hh = (hh + 1) & MASK;
      }
    }
  }
  T.ballKeys = keys;
  T.ballDists = dists;
  T.ballMask = MASK;
  T.ballDepth = DEPTH;
}

/** Exact phase-1 distance from the ball, or -1 when the state is outside it. */
function ballLookup(twist, flip, slice) {
  const key = (twist * 2048 + flip) * 495 + slice;
  let hh = ballHash(key) & T.ballMask;
  while (true) {
    const kk = T.ballKeys[hh];
    if (kk === 0xFFFFFFFF) return -1;
    if (kk === key) return T.ballDists[hh];
    hh = (hh + 1) & T.ballMask;
  }
}

// ---------------------------------------------------------------- search

const dist1 = (flip, twist, slice) => Math.max(T.sliceFlip[N_SLICE * flip + slice], T.sliceTwist[N_SLICE * twist + slice]);
const dist2 = (urd, urf, slice2, parity) =>
  Math.max(T.sliceURD[(N_SLICE2 * urd + slice2) * 2 + parity], T.sliceURF[(N_SLICE2 * urf + slice2) * 2 + parity]);

/**
 * Shortest solution of `cube` found within `maxLen` moves and `nodeBudget`
 * search nodes. With `first`, stops at the first solution (cubejs behaviour);
 * otherwise keeps searching for shorter ones until the budget is spent.
 * Returns { moves: number[] | null, nodes }.
 */
function solve(cube, { maxLen = 22, nodeBudget = Infinity, first = false } = {}) {
  initTables();
  const flip0 = flipGet(cube.eo);
  const twist0 = twistGet(cube.co);
  const fr0 = permGet(cube.ep, 8, 11, true);

  const path = new Int8Array(64);
  let best = null;
  let bestLen = maxLen + 1;
  let spent = 0;
  let stop = false;

  function phase2(depth, togo, urd, urf, fr, parity, last) {
    if (++spent > nodeBudget) { stop = true; return false; }
    if (togo === 0) return dist2(urd, urf, fr % 24, parity) === 0;
    if (dist2(urd, urf, fr % 24, parity) > togo) return false;
    const next = NEXT2[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      if (phase2(depth + 1, togo - 1, T.urd[urd * 18 + m], T.urf[urf * 18 + m], T.fr[fr * 18 + m], PARITY_MOVE[parity][m], (m / 3) | 0)) return true;
      if (stop) return false;
    }
    return false;
  }

  // Phase 1 found a prefix: replay it on a fresh copy of the cube to read the
  // phase-2 coordinates. (URtoDF is only meaningful inside the subgroup, so it
  // is read here, never tracked through phase 1.)
  function startPhase2(d1) {
    const c = cloneCube(cube);
    for (let i = 0; i < d1; i++) applyMove(c, path[i]);
    const urd = permGet(c.ep, 0, 5);
    const urf = permGet(c.cp, 0, 5);
    const fr = permGet(c.ep, 8, 11, true);
    const parity = cornerParity(c);
    const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    const d2min = dist2(urd, urf, fr % 24, parity);
    for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
      if (phase2(d1, d2, urd, urf, fr, parity, last)) {
        best = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        if (first) stop = true;
        return;
      }
      if (stop) return;
    }
  }

  // Phase 1 tracks (flip, twist, slice) only; the rest is replayed at the
  // phase-2 boundary. slice is FRtoBR / 24, carried via the FRtoBR coordinate.
  // URFtoDLF and corner parity are tracked as well, for the joint all-move
  // bound: once a solution of length bestLen exists, any branch whose depth
  // plus the bound cannot beat it is dead.
  function phase1(depth, togo, flip, twist, fr, urf, parity, last) {
    if (++spent > nodeBudget) { stop = true; return; }
    const slice = (fr / 24) | 0;
    if (togo === 0) {
      if (dist1(flip, twist, slice) === 0 && (depth === 0 || !IN_MOVES2[path[depth - 1]])) startPhase2(depth);
      return;
    }
    // Within the ball's depth of the goal the distance ball is exact: a state
    // outside it is more than `togo` away, and a state inside it is exactly
    // `bd` away. (The ball ignores the no-same-face rule, so its distance is
    // a lower bound for the restricted search -- pruning on it is safe.)
    if (togo <= T.ballDepth) {
      const bd = ballLookup(twist, flip, slice);
      if (bd < 0 || bd > togo) return;
    } else if (dist1(flip, twist, slice) > togo) return;
    if (best !== null && depth + T.joint[(urf * N_SLICE2 + (fr % 24)) * 2 + parity] >= bestLen) return;
    const next = NEXT1[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      phase1(depth + 1, togo - 1, T.flip[flip * 18 + m], T.twist[twist * 18 + m], T.fr[fr * 18 + m], T.urf[urf * 18 + m], PARITY_MOVE[parity][m], (m / 3) | 0);
      if (stop) return;
    }
  }

  const urf0 = permGet(cube.cp, 0, 5);
  const parity0 = cornerParity(cube);
  for (let d1 = 0; d1 < bestLen && !stop; d1++) phase1(0, d1, flip0, twist0, fr0, urf0, parity0, 6);
  return { moves: best, nodes: spent };
}

// ---------------------------------------------------------------- frames

// Body-axis rotations as facelet permutations (derived from 3D coordinates:
// a sticker is identified by its position AND its face normal). Axis 2 turns
// U into F (rotation about the x-axis); axis 3 turns U into R (about z).
const PERM_X = [53, 52, 51, 50, 49, 48, 47, 46, 45, 11, 14, 17, 10, 13, 16, 9, 12, 15, 0, 1, 2, 3, 4, 5, 6, 7, 8, 18, 19, 20, 21, 22, 23, 24, 25, 26, 42, 39, 36, 43, 40, 37, 44, 41, 38, 35, 34, 33, 32, 31, 30, 29, 28, 27];
const PERM_Z = [42, 39, 36, 43, 40, 37, 44, 41, 38, 6, 3, 0, 7, 4, 1, 8, 5, 2, 24, 21, 18, 25, 22, 19, 26, 23, 20, 15, 12, 9, 16, 13, 10, 17, 14, 11, 33, 30, 27, 34, 31, 28, 35, 32, 29, 47, 50, 53, 46, 49, 52, 45, 48, 51];
const AXIS_MAP = [
  null,
  { U: 'F', F: 'D', D: 'B', B: 'U', R: 'R', L: 'L' },
  { U: 'R', R: 'D', D: 'L', L: 'U', F: 'F', B: 'B' },
];
const AXIS_PERM = [null, PERM_X, PERM_Z];

/** The cube viewed from another body axis: rotate the cube, relabel colors. */
function rotateCube(cube, ax) {
  if (ax === 0) return cube;
  const s = toFacelets(cube);
  const permuted = AXIS_PERM[ax].map((p) => s[p]).join('');
  const relabeled = permuted.split('').map((ch) => AXIS_MAP[ax][ch]).join('');
  const rc = fromFacelets(relabeled);
  if (rc === null) throw new Error('rotated cube invalid');
  return rc;
}

/** The inverse cube: solving it and inverting the answer solves the original. */
function invertCube(cube) {
  const c = newCube();
  for (let i = 0; i < 8; i++) { c.cp[cube.cp[i]] = i; c.co[cube.cp[i]] = (3 - cube.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { c.ep[cube.ep[i]] = i; c.eo[cube.ep[i]] = cube.eo[i]; }
  return c;
}

function unrotateMoves(moves, ax) {
  if (ax === 0) return moves;
  const inv = {};
  for (const [k, v] of Object.entries(AXIS_MAP[ax])) inv[v] = k;
  return moves.map((m) => FACES.indexOf(inv[FACES[(m / 3) | 0]]) * 3 + (m % 3));
}

function invertMoves(moves) {
  return moves.slice().reverse().map((m) => (m % 3 === 1 ? m : ((m / 3) | 0) * 3 + (m % 3 === 0 ? 2 : 0)));
}

/**
 * Solve one frame (axis 0..2, forward or inverse) and translate the answer
 * back to the original cube's moves; verified before returning, null on failure.
 */
function solveFrame(cube, ax, inv, maxLen, nodeBudget) {
  let c = rotateCube(cube, ax);
  if (inv) c = invertCube(c);
  const r = solve(c, { maxLen, nodeBudget, first: false });
  if (r.moves === null) return { moves: null, nodes: r.nodes };
  let moves = r.moves;
  if (inv) moves = invertMoves(moves);
  moves = unrotateMoves(moves, ax);
  const check = cloneCube(cube);
  for (const m of moves) applyMove(check, m);
  if (!isSolved(check)) return { moves: null, nodes: r.nodes };
  return { moves, nodes: r.nodes };
}

// ---------------------------------------------------------------- budgets

// Node budgets (work, never wall time): the whole set's search is capped so the
// slowest execution stays well inside the 60 s wall on a 1-CPU sandbox.
// With the distance ball each node costs more (a hash probe into a 134 MB
// table), so the node budget is smaller than the ball-less version's: locally
// ~2-3.5M nodes/s, init ~7 s (tables + joint bound + ball build).
const TOTAL_NODES = 40000000;    // whole set, all passes together
const PASS1_NODES = 1000000;     // per cube: first solution on axis 1, the safety net
const FRAME_NODES = 2000000;     // per (cube, frame) improvement job
const FRAME_POOL = 25000000;     // cap on the multi-frame improvement round

// ---------------------------------------------------------------- main

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

initTables();

const ids = readdirSync(I).sort();
const jobs = ids.map((id) => {
  const cube = fromFacelets(readFileSync(join(I, id, 'cube.txt'), 'utf8').trim());
  if (cube === null) throw new Error(`${id}/cube.txt names no cube`);
  return { id, cube, moves: null };
});

// Pass 1: a first solution for every cube on axis 1 (max 22), so the entry
// always passes. Improvement happens inside the same call (first: false).
let spentTotal = 0;
for (const j of jobs) {
  const r = solve(j.cube, { maxLen: 22, nodeBudget: PASS1_NODES, first: false });
  spentTotal += r.nodes;
  j.moves = r.moves;
}
// Emergency: any cube still unsolved gets a longer, larger search.
for (const j of jobs) {
  if (j.moves !== null) continue;
  const r = solve(j.cube, { maxLen: 24, nodeBudget: 10000000, first: true });
  spentTotal += r.nodes;
  j.moves = r.moves;
  if (j.moves === null) throw new Error(`${j.id}: no solution found`);
}

// Pass 2: the other five frames, round-robin by frame, worst cubes first.
// Each frame is a genuinely different search; a cube's best frame often beats
// the axis-1 search by a move at a fraction of its cost.
const FRAMES = [
  { ax: 1, inv: false }, { ax: 0, inv: true }, { ax: 2, inv: false },
  { ax: 1, inv: true }, { ax: 2, inv: true },
];
let frameSpent = 0;
for (const fr of FRAMES) {
  const order = [...jobs].sort((a, b) => b.moves.length - a.moves.length);
  for (const j of order) {
    if (frameSpent >= FRAME_POOL || spentTotal >= TOTAL_NODES) break;
    const budget = Math.min(FRAME_NODES, TOTAL_NODES - spentTotal);
    if (budget <= 0) break;
    const r = solveFrame(j.cube, fr.ax, fr.inv, j.moves.length - 1, budget);
    spentTotal += r.nodes;
    frameSpent += r.nodes;
    if (r.moves !== null) j.moves = r.moves;
  }
  if (spentTotal >= TOTAL_NODES) break;
}

// Pass 3: deepen axis 1 with whatever budget is left, worst cubes first.
{
  const order = [...jobs].sort((a, b) => b.moves.length - a.moves.length);
  for (const j of order) {
    const left = TOTAL_NODES - spentTotal;
    if (left <= 0) break;
    const budget = Math.min(10000000, left);
    const r = solve(j.cube, { maxLen: j.moves.length - 1, nodeBudget: budget, first: false });
    spentTotal += r.nodes;
    if (r.moves !== null) j.moves = r.moves;
  }
}

for (const j of jobs) {
  // Safety net: verify the solution really solves the cube before writing it.
  const check = fromFacelets(readFileSync(join(I, j.id, 'cube.txt'), 'utf8').trim());
  for (const m of j.moves) applyMove(check, m);
  if (!isSolved(check)) throw new Error(`${j.id}: solution does not solve the cube`);
  mkdirSync(join(O, j.id), { recursive: true });
  writeFileSync(join(O, j.id, 'solution.txt'), j.moves.map(moveName).join(' ') + '\n');
}
