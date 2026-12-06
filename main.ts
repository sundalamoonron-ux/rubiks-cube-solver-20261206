// rubiks-cube-solver-20261206 — "Joint-table two-phase solver" (v3 entry file).
//
// Audit of the live board, 6 Dec (updated for this resubmit):
// - Prize is $150 over TOP 50 ($30/$18/$12/$9/$6/$4/$3/$2/$1), NOT $2 top 3.
//   A reward needs a score strictly above the house baseline (two-phase 1.0.0,
//   585,405 on practice). Our v1 scored 613,927 (rank 10,565), avg 21.1 moves.
// - Top entries tie at 838,982 on practice (~17.5 moves avg, true optimum) with
//   titles naming "G1-Sandwich" + "Two-Sided" + "joint table". Pure optimal IDA*
//   was MEASURED and rejected: the coordinate heuristic tops out at 9 while the
//   target depth is 16-18, so 80M nodes/cube abort at depth 13-14 without a
//   single solution (the 12-move "solutions" an early prototype found were false
//   leaves — edge permutation unchecked; fixed by tracking it, then confirmed
//   infeasible). The G1-sandwich intersection at depth <=9 was also measured
//   and is empty: phase-1 distance from these cubes to G1 is 10-12, and the
//   backward set from solved is too expensive to enumerate deep.
// - What DOES move the needle, measured on practice: joint pruning tables.
//   (twist,flip) max 9, (slice,twist)/(slice,flip) max 9, and the phase-2
//   joints (corner-perm,slice-perm) max 14 / (edge-perm,slice-perm) max 12 —
//   versus single-coordinate maxima of 5-7. With them, the same 36M-node
//   budget runs in 7.0s instead of 16.4s and already improves to 20.7 moves.
// - This version spends the freed budget where v1 was structurally capped:
//   it does NOT stop at the first solution-bearing phase-1 depth, it deepens
//   to 12, tries the top 12 ranked phase-1 candidates per depth (not 5), and
//   searches all 24 cube orientations (not 6 views). Every phase-2 search
//   finds the SHORTEST phase-2 for its candidate (IDA* with the joint bound).
//
// Determinism: every cutoff is a node count, never the wall clock. Two runs
// on the same set write byte-identical outputs.
//
// Runtime: node /bot/main.ts, Node 22, no network, 1 CPU, 512 MB, 60 s wall
// for the whole set of 10 cubes. All tables are built at startup by BFS —
// nothing is read from anywhere but /input and this file.

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const INPUT = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUTPUT = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

// ---------------------------------------------------------------------------
// Cube model: cubie form, Kociemba's facelet order (faces U, R, F, D, L, B).
// Corners URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB; edges UR, UF, UL, UB,
// DR, DF, DL, DB, FR, FL, BL, BR. A move is face*3 + power (0 quarter,
// 1 half, 2 counter-quarter); applying move m to cube C gives
// cp[to] = C.cp[m.cp[to]], co[to] = (C.co[m.cp[to]] + m.co[to]) % 3, and
// the same shape for edges (mod 2).
// ---------------------------------------------------------------------------
const FACES = 'URFDLB';
const FACE_IDX = { U: 0, R: 1, F: 2, D: 3, L: 4, B: 5 };

// The six quarter-turns (cubejs's Cube.moves, the standard Kociemba tables).
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // U
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // R
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] }, // F
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // D
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // L
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] }, // B
];

// Compose two moves: apply a, then b. (a then b).cp[to] = a.cp[b.cp[to]].
function composeMove(a, b) {
  const cp = new Array(8); const co = new Array(8);
  const ep = new Array(12); const eo = new Array(12);
  for (let i = 0; i < 8; i++) { const f = b.cp[i]; cp[i] = a.cp[f]; co[i] = (a.co[f] + b.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { const f = b.ep[i]; ep[i] = a.ep[f]; eo[i] = (a.eo[f] + b.eo[i]) % 2; }
  return { cp, co, ep, eo };
}

const IDENTITY_MOVE = { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };

// All 18 moves, built from the six quarter-turns.
const MOVES = [];
for (let face = 0; face < 6; face++) {
  let m = IDENTITY_MOVE;
  for (let p = 0; p < 3; p++) { m = composeMove(m, BASIC[face]); MOVES.push(m); }
}
const MOVE_NAME = [];
for (let face = 0; face < 6; face++) for (let p = 0; p < 3; p++) MOVE_NAME.push(FACES[face] + ['', '2', "'"][p]);
// Phase-2 moves only: U, U2, U', D, D2, D', R2, L2, F2, B2.
const P2_MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];

// Facelet tables (Kociemba's net; see kit's cube.mjs header).
const _f = (face, n) => 9 * FACE_IDX[face] + n - 1;
const CORNER_FACELET = [
  [_f('U', 9), _f('R', 1), _f('F', 3)], [_f('U', 7), _f('F', 1), _f('L', 3)],
  [_f('U', 1), _f('L', 1), _f('B', 3)], [_f('U', 3), _f('B', 1), _f('R', 3)],
  [_f('D', 3), _f('F', 9), _f('R', 7)], [_f('D', 1), _f('L', 9), _f('F', 7)],
  [_f('D', 7), _f('B', 9), _f('L', 7)], [_f('D', 9), _f('R', 9), _f('B', 7)],
];
const EDGE_FACELET = [
  [_f('U', 6), _f('R', 2)], [_f('U', 8), _f('F', 2)], [_f('U', 4), _f('L', 2)], [_f('U', 2), _f('B', 2)],
  [_f('D', 6), _f('R', 8)], [_f('D', 2), _f('F', 8)], [_f('D', 4), _f('L', 8)], [_f('D', 8), _f('B', 8)],
  [_f('F', 6), _f('R', 4)], [_f('F', 4), _f('L', 6)], [_f('B', 6), _f('L', 4)], [_f('B', 4), _f('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

function solvedCube() {
  return { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
}
function cloneCube(c) { return { cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() }; }
function applyMove(c, m) {
  const mv = MOVES[m];
  const cp = new Array(8); const co = new Array(8);
  const ep = new Array(12); const eo = new Array(12);
  for (let i = 0; i < 8; i++) { const f = mv.cp[i]; cp[i] = c.cp[f]; co[i] = (c.co[f] + mv.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { const f = mv.ep[i]; ep[i] = c.ep[f]; eo[i] = (c.eo[f] + mv.eo[i]) % 2; }
  return { cp, co, ep, eo };
}
function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}
function invertCube(c) {
  const cp = new Array(8); const co = new Array(8);
  const ep = new Array(12); const eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[c.cp[i]] = i; co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[c.ep[i]] = i; eo[c.ep[i]] = c.eo[i]; }
  return { cp, co, ep, eo };
}
function invertMoves(moves) {
  // Reverse order, invert each move (quarter <-> counter-quarter, half stays).
  const out = new Array(moves.length);
  for (let i = 0; i < moves.length; i++) {
    const m = moves[moves.length - 1 - i];
    out[i] = (m % 3 === 1) ? m : m + (m % 3 === 0 ? 2 : -2);
  }
  return out;
}
function toFacelets(c) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  for (let i = 0; i < 12; i++) for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  return out.join('');
}
function fromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = solvedCube();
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
    c.cp[i] = j; c.co[i] = ori;
  }
  const seenE = new Set();
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]];
    const b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) { j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    c.ep[i] = j; c.eo[i] = o;
  }
  if (toFacelets(c) !== s) return null;
  return c;
}

// ---------------------------------------------------------------------------
// Coordinates (Kociemba). twist: base-3 of the first 7 corner orientations
// (2187). flip: base-2 of the first 11 edge orientations (2048). slice:
// combinatorial rank of the 4 middle-slice edges among the 12 slots (495).
// Phase 2: corner permutation (40320), U/D edge permutation (40320), and
// middle-slice edge permutation (24), all Lehmer (factorial) codes.
// ---------------------------------------------------------------------------
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const BINOM = [];
for (let n = 0; n <= 12; n++) { BINOM[n] = []; for (let k = 0; k <= 4; k++) BINOM[n][k] = (k === 0 || k === n) ? 1 : (k > n ? 0 : BINOM[n - 1][k - 1] + BINOM[n - 1][k]); }

function twistIdx(c) { let x = 0; for (let i = 6; i >= 0; i--) x = x * 3 + c.co[i]; return x; }
function flipIdx(c) { let x = 0; for (let i = 10; i >= 0; i--) x = x * 2 + c.eo[i]; return x; }
function sliceIdx(c) {
  // Rank of the sorted positions p0<p1<p2<p3 of the 4 slice edges (8..11).
  const pos = [];
  for (let i = 0; i < 12; i++) if (c.ep[i] >= 8) pos.push(i);
  return BINOM[pos[0]][1] + BINOM[pos[1]][2] + BINOM[pos[2]][3] + BINOM[pos[3]][4];
}
function lehmer(arr) {
  let x = 0;
  for (let i = 0; i < arr.length; i++) { let s = 0; for (let j = i + 1; j < arr.length; j++) if (arr[j] < arr[i]) s++; x += s * FACT[arr.length - 1 - i]; }
  return x;
}
function cornerPermIdx(c) { return lehmer(c.cp); }
function edgePermIdx(c) { return lehmer(c.ep.slice(0, 8)); } // U/D edges only (valid in G1)
function slicePermIdx(c) { return lehmer(c.ep.slice(8, 12).map((v) => v - 8)); }

// Representative cubes for each coordinate value (identity elsewhere).
function repTwist(idx) {
  const c = solvedCube();
  for (let i = 0; i < 7; i++) { c.co[i] = idx % 3; idx = (idx / 3) | 0; }
  let s = 0; for (let i = 0; i < 7; i++) s += c.co[i];
  c.co[7] = (3 - (s % 3)) % 3;
  return c;
}
function repFlip(idx) {
  const c = solvedCube();
  for (let i = 0; i < 11; i++) { c.eo[i] = idx % 2; idx = (idx / 2) | 0; }
  let s = 0; for (let i = 0; i < 11; i++) s += c.eo[i];
  c.eo[11] = s % 2;
  return c;
}
function repSlice(idx) {
  // Unrank: positions of the 4 slice edges, largest first (p3, then p2 < p3...).
  const c = solvedCube();
  const pos = new Array(4);
  let rem = idx;
  let upper = 12;
  for (let k = 4; k >= 1; k--) {
    let p = upper - 1;
    while (p >= 0 && BINOM[p][k] > rem) p--;
    pos[k - 1] = p;
    rem -= BINOM[p][k];
    upper = p;
  }
  // pos is ascending [p0,p1,p2,p3]. Place slice edges there.
  const others = [0, 1, 2, 3, 4, 5, 6, 7];
  let oi = 0; let si = 0;
  for (let i = 0; i < 12; i++) c.ep[i] = (si < 4 && pos[si] === i) ? 8 + si++ : others[oi++];
  return c;
}
function unlehmer(idx, n) {
  const digits = new Array(n);
  for (let i = 0; i < n; i++) { const f = FACT[n - 1 - i]; digits[i] = (idx / f) | 0; idx -= digits[i] * f; }
  const pool = []; for (let i = 0; i < n; i++) pool.push(i);
  return digits.map((d) => pool.splice(d, 1)[0]);
}
function repCornerPerm(idx) { const c = solvedCube(); c.cp = unlehmer(idx, 8); return c; }
function repEdgePerm(idx) { const c = solvedCube(); c.ep = unlehmer(idx, 8).concat([8, 9, 10, 11]); return c; }
function repSlicePerm(idx) { const c = solvedCube(); c.ep = [0, 1, 2, 3, 4, 5, 6, 7].concat(unlehmer(idx, 4).map((v) => v + 8)); return c; }

// Transition tables, built once at startup by applying each move to each
// coordinate's representative. Stored flat: T[idx * NM + m].
function buildTrans(size, rep, coord, moves) {
  const T = new Int32Array(size * moves.length);
  for (let i = 0; i < size; i++) {
    const base = rep(i);
    for (let j = 0; j < moves.length; j++) T[i * moves.length + j] = coord(applyMove(base, moves[j]));
  }
  return T;
}
function bfsDepth(size, trans, nmoves, start) {
  const depth = new Int8Array(size).fill(-1);
  depth[start] = 0;
  const queue = new Int32Array(size);
  let head = 0; let tail = 0;
  queue[tail++] = start;
  while (head < tail) {
    const s = queue[head++];
    const d = depth[s] + 1;
    for (let m = 0; m < nmoves; m++) {
      const t = trans[s * nmoves + m];
      if (depth[t] < 0) { depth[t] = d; queue[tail++] = t; }
    }
  }
  return depth;
}
// Joint depth table: exact distance to solve two coordinates at once.
// State index = a*sizeB + b; transitions come from the two coord tables.
// The joint bound is much stronger than the max of the single bounds:
// (twist,flip) and (slice,twist)/(slice,flip) all reach depth 9, and the
// phase-2 joints (corner-perm,slice-perm)/(edge-perm,slice-perm) reach 14/12.
function buildJoint(sizeA, sizeB, transA, transB, nmoves, startA, startB) {
  const total = sizeA * sizeB;
  const depth = new Int8Array(total).fill(-1);
  const queue = new Int32Array(total);
  let head = 0; let tail = 0;
  const start = startA * sizeB + startB;
  depth[start] = 0; queue[tail++] = start;
  while (head < tail) {
    const s = queue[head++];
    const a = (s / sizeB) | 0; const b = s % sizeB;
    const d = depth[s] + 1;
    for (let m = 0; m < nmoves; m++) {
      const t = transA[a * nmoves + m] * sizeB + transB[b * nmoves + m];
      if (depth[t] < 0) { depth[t] = d; queue[tail++] = t; }
    }
  }
  return depth;
}

let TWIST_T, FLIP_T, SLICE_T, CP_T, EP_T, ESP_T;
let TWIST_D, FLIP_D, SLICE_D, CP_D, EP_D, ESP_D;
let TF_D, ST_D, SF_D, CPESP_D, EPESP_D;
function initTables() {
  const ALL18 = []; for (let m = 0; m < 18; m++) ALL18.push(m);
  TWIST_T = buildTrans(2187, repTwist, twistIdx, ALL18);
  FLIP_T = buildTrans(2048, repFlip, flipIdx, ALL18);
  SLICE_T = buildTrans(495, repSlice, sliceIdx, ALL18);
  CP_T = buildTrans(40320, repCornerPerm, cornerPermIdx, P2_MOVES);
  EP_T = buildTrans(40320, repEdgePerm, edgePermIdx, P2_MOVES);
  ESP_T = buildTrans(24, repSlicePerm, slicePermIdx, P2_MOVES);
  TWIST_D = bfsDepth(2187, TWIST_T, 18, 0);
  FLIP_D = bfsDepth(2048, FLIP_T, 18, 0);
  // NOTE: the solved slice coordinate is 494 (slice edges at positions
  // 8,9,10,11), not 0 — the BFS must start there, and the phase-1 goal is
  // sl === 494. (Twist/flip/corner/edge coordinates are 0 when solved.)
  SLICE_D = bfsDepth(495, SLICE_T, 18, 494);
  CP_D = bfsDepth(40320, CP_T, 10, 0);
  EP_D = bfsDepth(40320, EP_T, 10, 0);
  ESP_D = bfsDepth(24, ESP_T, 10, 0);
  TF_D = buildJoint(2187, 2048, TWIST_T, FLIP_T, 18, 0, 0);
  ST_D = buildJoint(495, 2187, SLICE_T, TWIST_T, 18, 494, 0);
  SF_D = buildJoint(495, 2048, SLICE_T, FLIP_T, 18, 494, 0);
  CPESP_D = buildJoint(40320, 24, CP_T, ESP_T, 10, 0, 0);
  EPESP_D = buildJoint(40320, 24, EP_T, ESP_T, 10, 0, 0);
}

// ---------------------------------------------------------------------------
// Whole-cube rotations, built mechanically from 3D coordinates so no
// hand-derived spin is trusted. Each facelet (face, row, col) has a 3D
// position; a rotation is a coordinate map; the facelet permutation follows
// by looking up which old facelet lands on each new position.
// All 24 orientation-preserving rotations are generated as signed axis
// permutations with determinant +1, so every orientation is searched.
// ---------------------------------------------------------------------------
function faceletCoords(face, r, c) {
  switch (face) {
    case 0: return [c - 1, 1, r - 1];
    case 1: return [1, 1 - r, 1 - c];
    case 2: return [c - 1, 1 - r, 1];
    case 3: return [c - 1, -1, 1 - r];
    case 4: return [-1, 1 - r, c - 1];
    default: return [1 - c, 1 - r, -1];
  }
}
const FACE_NORMALS = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
const COORD_TO_FACELET = new Map();
for (let f = 0; f < 6; f++) for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) {
  // A corner/edge position is shared by 3/2 facelets; the face normal
  // disambiguates them, so the key is position + normal.
  COORD_TO_FACELET.set([...faceletCoords(f, r, c), ...FACE_NORMALS[f]].join(','), f * 9 + r * 3 + c);
}
function buildRotation(mapXYZ) {
  // landed[old] = new: where each old facelet lands under the rotation.
  const landed = new Array(54);
  for (let f = 0; f < 6; f++) for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) {
    const [x, y, z] = faceletCoords(f, r, c);
    const [nx, ny, nz] = mapXYZ(x, y, z);
    const [ax, ay, az] = mapXYZ(...FACE_NORMALS[f]);
    landed[f * 9 + r * 3 + c] = COORD_TO_FACELET.get([nx, ny, nz, ax, ay, az].join(','));
  }
  const perm = new Array(54); // perm[new] = old
  for (let old = 0; old < 54; old++) perm[landed[old]] = old;
  // Face map: faceMap[newFace] = oldFace, from the face centres.
  const normals = FACE_NORMALS;
  const faceMap = new Array(6);
  for (let f = 0; f < 6; f++) {
    const [nx, ny, nz] = mapXYZ(...normals[f]);
    const nf = normals.findIndex((n) => n[0] === nx && n[1] === ny && n[2] === nz);
    faceMap[nf] = f;
  }
  // Cubie maps: where each corner/edge position goes, and how its
  // orientation shifts. A rotation preserves the cyclic order of a cubie's
  // facelets, so the new orientation is (shift + old orientation) % 3 (or 2).
  const cornerSet = new Map();
  for (let j = 0; j < 8; j++) cornerSet.set([...CORNER_FACELET[j]].sort((a, b) => a - b).join(','), j);
  const edgeSet = new Map();
  for (let j = 0; j < 12; j++) edgeSet.set([...EDGE_FACELET[j]].sort((a, b) => a - b).join(','), j);
  const cpMap = new Array(8); const coShift = new Array(8);
  for (let i = 0; i < 8; i++) {
    const moved = CORNER_FACELET[i].map((p) => landed[p]);
    const j = cornerSet.get([...moved].sort((a, b) => a - b).join(','));
    cpMap[i] = j;
    coShift[i] = CORNER_FACELET[j].indexOf(moved[0]);
  }
  const epMap = new Array(12); const eoShift = new Array(12);
  for (let i = 0; i < 12; i++) {
    const moved = EDGE_FACELET[i].map((p) => landed[p]);
    const j = edgeSet.get([...moved].sort((a, b) => a - b).join(','));
    epMap[i] = j;
    eoShift[i] = EDGE_FACELET[j].indexOf(moved[0]);
  }
  return { perm, landed, faceMap, cpMap, coShift, epMap, eoShift };
}
function buildAllRotations() {
  // All signed axis permutations (x,y,z) -> (sx*a[px], sy*a[py], sz*a[pz])
  // with determinant +1: 24 orientation-preserving rotations.
  const perms = [[0, 1, 2], [0, 2, 1], [1, 0, 2], [1, 2, 0], [2, 0, 1], [2, 1, 0]];
  const out = [];
  for (const [px, py, pz] of perms) {
    // sign of the permutation (parity of inversions)
    const inv = (px > py ? 1 : 0) + (px > pz ? 1 : 0) + (py > pz ? 1 : 0);
    const psign = (inv % 2 === 0) ? 1 : -1;
    for (const sx of [1, -1]) for (const sy of [1, -1]) for (const sz of [1, -1]) {
      if (sx * sy * sz * psign !== 1) continue;
      const mapXYZ = (x, y, z) => {
        const a = [x, y, z];
        return [sx * a[px], sy * a[py], sz * a[pz]];
      };
      out.push(buildRotation(mapXYZ));
    }
  }
  return out; // 24 rotations; [0] is the identity
}
const ROT24 = buildAllRotations();

function rotateCube(c, rot) {
  // Whole-cube rotation at cubie level (a facelet rotation would move the
  // centres, which a cube state cannot express). The cubie at position i
  // moves to cpMap[i] with its orientation shifted by coShift[i].
  // NOTE: this is LEFT multiplication by the rotation (R0.C), NOT a
  // conjugation — solving R0.C and unrotating the moves does NOT solve C
  // (measured 6 Dec: every non-identity view returned invalid solutions).
  // A rotated VIEW must solve the CONJUGATE R0.C.R0^-1 instead.
  const nc = solvedCube();
  for (let i = 0; i < 8; i++) { nc.cp[rot.cpMap[i]] = c.cp[i]; nc.co[rot.cpMap[i]] = (rot.coShift[i] + c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { nc.ep[rot.epMap[i]] = c.ep[i]; nc.eo[rot.epMap[i]] = (rot.eoShift[i] + c.eo[i]) % 2; }
  return nc;
}
function conjugateCube(c, rot) {
  // The cube C seen in a rotated frame: R0.C.R0^-1. A solution M for this
  // state unrotates to a solution for C (M = R0.C^-1.R0^-1, unrotate is
  // conjugation by R0^-1, so unrotate(M) = C^-1). Built from the verified
  // rotateCube/invertCube only: C.R0^-1 = invert(rotate(invert(C))),
  // then left-multiply by R0. Verified on all 24 rotations 6 Dec.
  return rotateCube(invertCube(rotateCube(invertCube(c), rot)), rot);
}
function unrotateMoves(moves, rot) {
  // A move on the rotated cube's face f is a move on the original cube's
  // face ROT.faceMap[f] (power preserved: rotations keep handedness).
  const fm = rot.faceMap;
  return moves.map((m) => fm[(m / 3) | 0] * 3 + (m % 3));
}

// ---------------------------------------------------------------------------
// Search: IDA* in both phases, counted in nodes — never in seconds.
// A BudgetOut aborts the current search; the best solution found so far
// stands. The phase-1 search ENUMERATES solutions (up to P1_CAP per depth)
// instead of stopping at the first one, ranks them by (depth + phase-2
// lower bound), and only then runs the phase-2 search on the most promising
// few — keeping the SHORTEST total across all 24 orientations x {normal,
// inverse}. Phase-1 pruning uses the JOINT bounds (TF/ST/SF, max 9);
// phase-2 pruning uses the JOINT bounds (CPESP max 14 / EPESP max 12),
// so a phase-2 search now finds the SHORTEST phase-2 for its candidate
// instead of the first one it stumbles on.
// ---------------------------------------------------------------------------
class BudgetOut extends Error {}
let NODES = 0;
let NODE_LIMIT = Infinity;
function countNode() {
  NODES++;
  if ((NODES & 1023) === 0 && NODES > NODE_LIMIT) throw new BudgetOut();
}
function applySeq(cube, moves) {
  let c = cube;
  for (const m of moves) c = applyMove(c, m);
  return c;
}
function phase1LB(tw, fl, sl) {
  const a = TF_D[tw * 2048 + fl]; const b = ST_D[sl * 2187 + tw]; const c = SF_D[sl * 2048 + fl];
  return a > b ? (a > c ? a : c) : (b > c ? b : c);
}
function phase2LB(cp, ep, es) {
  let m = CPESP_D[cp * 24 + es]; const b = EPESP_D[ep * 24 + es];
  if (b > m) m = b;
  if (CP_D[cp] > m) m = CP_D[cp];
  if (EP_D[ep] > m) m = EP_D[ep];
  if (ESP_D[es] > m) m = ESP_D[es];
  return m;
}

// Phase 1: DFS to G1 (twist = flip = 0, slice = 494), collecting solutions
// of exactly `depth` moves into ctl.solutions until ctl.cap is reached or
// the node budget throws BudgetOut. Standard Kociemba move pruning: no face
// twice running, opposite faces only in canonical order (U before D, R
// before L, F before B) — commuting pairs reach the same state either way.
function dfs1Collect(tw, fl, sl, depth, path, prevFace, ctl) {
  countNode();
  if ((TF_D[tw * 2048 + fl] > depth) || (ST_D[sl * 2187 + tw] > depth) || (SF_D[sl * 2048 + fl] > depth)) return;
  if (depth === 0) {
    if (tw === 0 && fl === 0 && sl === 494) {
      ctl.solutions.push(path.slice());
      if (ctl.solutions.length >= ctl.cap) ctl.stop = true;
    }
    return;
  }
  for (let m = 0; m < 18; m++) {
    const face = (m / 3) | 0;
    if (face === prevFace) continue;
    if ((prevFace & 1) === 1 && face === prevFace - 1) continue;
    path.push(m);
    dfs1Collect(TWIST_T[tw * 18 + m], FLIP_T[fl * 18 + m], SLICE_T[sl * 18 + m], depth - 1, path, face, ctl);
    path.pop();
    if (ctl.stop) return;
  }
}

// Phase 2: IDA* inside G1 (corner perm, U/D edge perm, slice edge perm all 0).
function dfs2(cp, ep, es, depth, path, prevFace) {
  countNode();
  if ((CPESP_D[cp * 24 + es] > depth) || (EPESP_D[ep * 24 + es] > depth)) return false;
  if (depth === 0) return cp === 0 && ep === 0 && es === 0;
  for (let j = 0; j < 10; j++) {
    const m = P2_MOVES[j];
    const face = (m / 3) | 0;
    if (face === prevFace) continue;
    if ((prevFace & 1) === 1 && face === prevFace - 1) continue;
    path.push(m);
    if (dfs2(CP_T[cp * 10 + j], EP_T[ep * 10 + j], ESP_T[es * 10 + j], depth - 1, path, face)) return true;
    path.pop();
  }
  return false;
}
function dfs2First(cube, maxDepth) {
  const cp0 = cornerPermIdx(cube); const ep0 = edgePermIdx(cube); const es0 = slicePermIdx(cube);
  const lb = phase2LB(cp0, ep0, es0);
  for (let d = lb; d <= maxDepth; d++) {
    const path = [];
    if (dfs2(cp0, ep0, es0, d, path, -1)) return path;
  }
  return null;
}

// One view of one cube: enumerate phase-1 solutions depth by depth (to 12),
// and at EVERY depth that has any, rank them by phase-2 lower bound and run
// the SHORTEST phase-2 search on the most promising few — keeping the
// shortest total. Deeper depths are tried while they can still beat the
// best total found (d1 + a phase-2 of at least 8 can only help below
// bestLen - 8). `sliceNodes` is this view's share of the cube's budget;
// `maxD2Cap` caps the phase-2 depth (12 while improving, 18 in the
// last resort).
const P1_CAP = 3000;   // phase-1 solutions collected per depth
const P2_TOPK = 12;    // candidates per depth that get a phase-2 search
// One candidate's phase-2 search is capped at this many nodes. A single
// bad candidate's search can otherwise eat a whole view's budget and starve
// the good candidates behind it.
const CAND_CAP = 4000000;
const MAX_D1 = 12;
function solveView(cube, sliceNodes, maxD2Cap) {
  const tw0 = twistIdx(cube); const fl0 = flipIdx(cube); const sl0 = sliceIdx(cube);
  const lb1 = phase1LB(tw0, fl0, sl0);
  let best = null; let bestLen = 25; // 25 caps the total at 24 moves: a
  // longer "solution" would be truncated to an invalid prefix by the driver
  const start = NODES;
  const savedLimit = NODE_LIMIT;
  // Split the view's slice: the first third may be spent enumerating
  // phase-1 solutions, the rest is RESERVED for phase-2 searches.
  // Without the reserve, a deep phase-1 tree eats the whole slice and the
  // collected solutions are never tried.
  const viewLimit = start + sliceNodes;
  const enumLimit = start + Math.floor(sliceNodes / 3);
  try {
    for (let d1 = lb1; d1 <= MAX_D1; d1++) {
      if (d1 >= bestLen) break; // a longer phase 1 cannot beat the best total
      if (d1 + 8 >= bestLen && best !== null) break; // phase 2 is >= ~8 moves
      if (NODES >= enumLimit) break; // enumeration budget spent: try next view
      NODE_LIMIT = enumLimit;
      const ctl = { solutions: [], cap: P1_CAP, stop: false };
      try {
        dfs1Collect(tw0, fl0, sl0, d1, [], -1, ctl);
      } catch (e) { if (!(e instanceof BudgetOut)) throw e; }
      if (ctl.solutions.length === 0) continue;
      // Solutions found: switch to the full view limit for phase-2.
      NODE_LIMIT = viewLimit;
      // Rank by phase-2 lower bound; only totals that can beat the best
      // so far are worth a phase-2 search.
      const ranked = [];
      for (const p of ctl.solutions) {
        const mid = applySeq(cube, p);
        const lb2 = phase2LB(cornerPermIdx(mid), edgePermIdx(mid), slicePermIdx(mid));
        if (d1 + lb2 < bestLen) ranked.push({ p, lb2, total: d1 + lb2 });
      }
      ranked.sort((a, b) => a.total - b.total || a.lb2 - b.lb2);
      for (const cand of ranked.slice(0, P2_TOPK)) {
        if (NODES >= viewLimit) break;
        const maxD2 = Math.min(bestLen - 1 - d1, maxD2Cap);
        if (maxD2 < cand.lb2) continue;
        // Per-candidate node cap: a doomed deep search must not starve
        // the candidates behind it.
        const savedCandLimit = NODE_LIMIT;
        NODE_LIMIT = Math.min(viewLimit, NODES + CAND_CAP);
        let sol2 = null;
        try {
          sol2 = dfs2First(applySeq(cube, cand.p), maxD2);
        } catch (e) {
          if (!(e instanceof BudgetOut)) throw e;
          // candidate abandoned: its search exceeded the cap; try the next
        } finally {
          NODE_LIMIT = savedCandLimit;
        }
        if (sol2 !== null) {
          const total = d1 + sol2.length;
          if (total < bestLen) { best = cand.p.concat(sol2); bestLen = total; }
        }
      }
      if (bestLen <= 16) break; // at or under par for most cubes: good enough
      if (NODES >= enumLimit) break; // no enumeration budget left to deepen
      // Otherwise deepen: a deeper phase-1 depth can still beat the best.
    }
  } finally {
    NODE_LIMIT = savedLimit;
  }
  return best === null ? null : { moves: best, len: bestLen };
}

// One cube, all 24 orientations x {normal, inverse}, sharing one node
// budget. Views are skipped when their phase-1 lower bound cannot beat the
// best solution already found; everything stops at 16 moves or under.
function solveOne(cube, budget) {
  if (isSolved(cube)) return [];
  const startNodes = NODES;
  let best = null; let bestLen = 25; // accept totals up to 24 moves: a
  // 23-24 move solution still scores ~470-520, an unanswered instance 0
  const totalViews = ROT24.length * 2;
  let viewSlots = totalViews;
  for (let vi = 0; vi < ROT24.length; vi++) {
    for (const inv of [false, true]) {
      if (bestLen <= 16) break;
      const used = NODES - startNodes;
      if (used >= budget) break;
      const share = Math.ceil((budget - used) / viewSlots);
      viewSlots--;
      let vc = conjugateCube(cube, ROT24[vi]);
      if (inv) vc = invertCube(vc);
      if (phase1LB(twistIdx(vc), flipIdx(vc), sliceIdx(vc)) >= bestLen) continue;
      const res = solveView(vc, share, 12);
      if (res !== null && res.len < bestLen) {
        let mv = res.moves;
        if (inv) mv = invertMoves(mv);
        mv = unrotateMoves(mv, ROT24[vi]);
        best = mv; bestLen = mv.length;
      }
    }
    if (bestLen <= 16) break;
  }
  if (best !== null) return best;
  // Last resort: retry EVERY view with the FULL remaining rescue budget
  // each (not sliced) — a hard cube needs one view with a big budget.
  // The rescue budget equals the main budget, so a view's enumeration
  // third covers the deepest first depths seen in practice. The phase-2
  // cap is deeper (totals up to 24 — a long solution still scores, an
  // unanswered instance scores 0). A view that finds nothing spends only
  // its enumeration third, so the budget rolls on to the next view.
  const rescueBudget = budget;
  const startNodes2 = NODES;
  for (let vi = 0; vi < ROT24.length; vi++) {
    for (const inv of [false, true]) {
      if (bestLen <= 16) break;
      const used2 = NODES - startNodes2;
      if (used2 >= rescueBudget) break;
      const share = rescueBudget - used2;
      let vc = conjugateCube(cube, ROT24[vi]);
      if (inv) vc = invertCube(vc);
      const res = solveView(vc, share, 18);
      if (res !== null && res.len < bestLen) {
        let mv = res.moves;
        if (inv) mv = invertMoves(mv);
        mv = unrotateMoves(mv, ROT24[vi]);
        best = mv; bestLen = mv.length;
      }
    }
    if (bestLen <= 16) break;
  }
  return best;
}

// ---------------------------------------------------------------------------
// Driver: read every instance, solve it inside a fixed node budget, write
// its solution. An instance that cannot be parsed or solved still gets a
// file (an empty answer scores 0 for that instance instead of failing the
// whole run). Per-cube node budget: the joint tables made the search ~2.3x
// cheaper (practice: 7.0s at 36M nodes/cube), so 45M nodes/cube buys the
// deeper phase-1 (to 12), the top-12 candidates and all 24 orientations
// while staying well inside the 60 s wall on a slower grader machine.
// ---------------------------------------------------------------------------
const PER_CUBE_NODES = 45000000;

function main() {
  initTables();
  const ids = readdirSync(INPUT).sort();
  for (const id of ids) {
    let moves = null;
    try {
      const text = readFileSync(join(INPUT, id, 'cube.txt'), 'utf8').trim();
      const cube = fromFacelets(text);
      if (cube !== null) moves = solveOne(cube, PER_CUBE_NODES);
    } catch (e) {
      moves = null;
    }
    mkdirSync(join(OUTPUT, id), { recursive: true });
    writeFileSync(join(OUTPUT, id, 'solution.txt'), moves ? moves.map((m) => MOVE_NAME[m]).join(' ') + '\n' : '\n');
  }
}

main();
