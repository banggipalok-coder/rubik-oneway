// rubik-oneway: a Rubik's Cube solver for make.fun's rubiks-cube-solver-01.
//
// Method: Herbert Kociemba's two-phase algorithm, implemented here from the
// geometry of the cube up. Phase 1 drives a cube into the subgroup
// <U, D, R2, F2, L2, B2> (oriented corners and edges, slice edges in the
// slice); phase 2 solves it inside that subgroup. Coordinates, move tables
// and pruning tables are all generated at startup from the cubie model
// below; nothing is loaded from disk besides the input cubes.
//
// Three things make it stronger than a plain first-solution two-phase
// solver:
//   * the search keeps going after its first solution, enumerating phase-1
//     entries in increasing depth and accepting only strictly shorter
//     complete solutions, until a fixed node budget is spent;
//   * phase 1 is pruned by three projection tables (twist+slice, flip+slice
//     and twist+flip), phase 2 by two (corner/slice/parity and
//     edge/slice/parity); and
//   * each cube is searched from six symmetry views: the phase-1 subgroup
//     built around each of the three axes (by rotating the whole cube), each
//     on the cube and on its inverse, which has the same optimal length but
//     a different search tree. Moves found in a view are mapped back to the
//     original cube.
//
// Determinism: the budget is counted in search nodes, never in time. The
// program reads no clock and no randomness, so two runs write identical
// bytes. Input: /input/<id>/cube.txt (54 facelets, faces U R F D L B).
// Output: /output/<id>/solution.txt (moves in half-turn metric).
// Local run: MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// Total search-node budget for the whole set of cubes (deterministic work,
// not time), shared equally between cubes and then between the six views of
// each cube. Sized to finish comfortably inside the 60-second wall on one
// CPU, table generation included.
const TOTAL_NODES = 700_000_000;

// ---------------------------------------------------------------- geometry
// Faces are numbered U=0 R=1 F=2 D=3 L=4 B=5. Coordinates: x toward R,
// y toward U, z toward F. A move is face*3+power, power 0 = clockwise
// quarter turn seen from outside that face, 1 = half, 2 = counter-clockwise.
const FACE_LETTER = 'URFDLB';
const FACE_DIR = [
  [0, 1, 0], [1, 0, 0], [0, 0, 1],
  [0, -1, 0], [-1, 0, 0], [0, 0, -1],
];

// Corner positions, in the order URF UFL ULB UBR DFR DLF DBL DRB, each with
// its three faces listed starting from the U/D face and going around the
// corner. A corner's orientation is the index in this list of the face its
// U/D-coloured sticker sits on.
const CORNER_POS = [
  [1, 1, 1], [-1, 1, 1], [-1, 1, -1], [1, 1, -1],
  [1, -1, 1], [-1, -1, 1], [-1, -1, -1], [1, -1, -1],
];
const CORNER_FACES = [
  [0, 1, 2], [0, 2, 4], [0, 4, 5], [0, 5, 1],
  [3, 2, 1], [3, 4, 2], [3, 5, 4], [3, 1, 5],
];

// Edge positions UR UF UL UB DR DF DL DB FR FL BL BR, faces listed with the
// primary face first (U/D for the first eight, F/B for the slice edges
// FR FL BL BR). An edge's orientation is 0 when its primary-coloured sticker
// (U/D colour, resp. F/B colour) sits on the position's primary face.
const EDGE_POS = [
  [1, 1, 0], [0, 1, 1], [-1, 1, 0], [0, 1, -1],
  [1, -1, 0], [0, -1, 1], [-1, -1, 0], [0, -1, -1],
  [1, 0, 1], [-1, 0, 1], [-1, 0, -1], [1, 0, -1],
];
const EDGE_FACES = [
  [0, 1], [0, 2], [0, 4], [0, 5],
  [3, 1], [3, 2], [3, 4], [3, 5],
  [2, 1], [2, 4], [5, 4], [5, 1],
];

// Index of a sticker in the 54-letter facelet string: faces in U R F D L B
// order, nine each, row by row as the face is seen from outside, with F at
// the bottom of U's picture and at the top of D's.
function faceletIndex(pos, face) {
  const [x, y, z] = pos;
  let row, col;
  if (face === 0) { row = z + 1; col = x + 1; }        // U: F side is the bottom row
  else if (face === 3) { row = 1 - z; col = x + 1; }   // D: F side is the top row
  else if (face === 1) { row = 1 - y; col = 1 - z; }   // R: F side is the left column
  else if (face === 4) { row = 1 - y; col = z + 1; }   // L: B side is the left column
  else if (face === 2) { row = 1 - y; col = x + 1; }   // F
  else { row = 1 - y; col = 1 - x; }                   // B: R side is the left column
  return face * 9 + row * 3 + col;
}

// Rotate vector v by a clockwise quarter turn as seen from the tip of the
// unit axis n (i.e. -90 degrees about n): v' = n (n.v) - n x v.
function turnVector(v, n) {
  const d = v[0] * n[0] + v[1] * n[1] + v[2] * n[2];
  return [
    n[0] * d - (n[1] * v[2] - n[2] * v[1]),
    n[1] * d - (n[2] * v[0] - n[0] * v[2]),
    n[2] * d - (n[0] * v[1] - n[1] * v[0]),
  ];
}

const sameVec = (a, b) => a[0] === b[0] && a[1] === b[1] && a[2] === b[2];
const faceOfDir = (d) => FACE_DIR.findIndex((f) => sameVec(f, d));

// ------------------------------------------------------------- cubie model
// A cube state is cp/co (which corner cubie sits at each corner position,
// and its orientation) and ep/eo for edges. A move has the same shape:
// applying move m to state s gives, at each position i, the cubie formerly
// at m.cp[i] with orientation s.co[m.cp[i]] + m.co[i] (mod 3), likewise
// edges mod 2. The six quarter turns are derived from the geometry: cubies
// in the turned layer move to the rotated position, and the orientation
// delta is where the cubie's primary sticker ends up.
function quarterTurn(face) {
  const n = FACE_DIR[face];
  const inLayer = (pos) => pos[0] * n[0] + pos[1] * n[1] + pos[2] * n[2] === 1;
  const build = (positions, facesOf) => {
    const perm = new Int8Array(positions.length);
    const delta = new Int8Array(positions.length);
    for (let i = 0; i < positions.length; i++) {
      // Source position: the one that rotates onto position i.
      let src = i;
      if (inLayer(positions[i])) {
        for (let j = 0; j < positions.length; j++) {
          if (inLayer(positions[j]) && sameVec(turnVector(positions[j], n), positions[i])) { src = j; break; }
        }
      }
      perm[i] = src;
      // The source cubie's primary sticker direction after the turn.
      let dir = FACE_DIR[facesOf[src][0]];
      if (inLayer(positions[src])) dir = turnVector(dir, n);
      delta[i] = facesOf[i].indexOf(faceOfDir(dir));
    }
    return [perm, delta];
  };
  const [cp, co] = build(CORNER_POS, CORNER_FACES);
  const [ep, eo] = build(EDGE_POS, EDGE_FACES);
  return { cp, co, ep, eo };
}

// Compose: the move that does a first, then b.
function composeMove(a, b) {
  const cp = new Int8Array(8), co = new Int8Array(8);
  const ep = new Int8Array(12), eo = new Int8Array(12);
  for (let i = 0; i < 8; i++) { cp[i] = a.cp[b.cp[i]]; co[i] = (a.co[b.cp[i]] + b.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[i] = a.ep[b.ep[i]]; eo[i] = (a.eo[b.ep[i]] + b.eo[i]) % 2; }
  return { cp, co, ep, eo };
}

// MOVES[face*3+power] for all 18 moves.
const MOVES = [];
for (let face = 0; face < 6; face++) {
  const q = quarterTurn(face);
  const half = composeMove(q, q);
  MOVES.push(q, half, composeMove(half, q));
}

function solvedState() {
  return {
    cp: Int8Array.from([0, 1, 2, 3, 4, 5, 6, 7]), co: new Int8Array(8),
    ep: Int8Array.from([0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]), eo: new Int8Array(12),
  };
}

const tmpCp = new Int8Array(8), tmpCo = new Int8Array(8);
const tmpEp = new Int8Array(12), tmpEo = new Int8Array(12);
function applyMoveInPlace(s, m) {
  const mv = MOVES[m];
  for (let i = 0; i < 8; i++) { tmpCp[i] = s.cp[mv.cp[i]]; tmpCo[i] = (s.co[mv.cp[i]] + mv.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { tmpEp[i] = s.ep[mv.ep[i]]; tmpEo[i] = (s.eo[mv.ep[i]] + mv.eo[i]) % 2; }
  s.cp.set(tmpCp); s.co.set(tmpCo); s.ep.set(tmpEp); s.eo.set(tmpEo);
}

// Facelet string of a state: the sticker of cubie c that has colour of its
// home face facesOf[c][k] sits on face facesOf[pos][(k + orientation) mod n].
function toFacelets(s) {
  const out = new Array(54);
  for (let f = 0; f < 6; f++) out[f * 9 + 4] = FACE_LETTER[f];
  for (let i = 0; i < 8; i++) {
    for (let k = 0; k < 3; k++) {
      out[faceletIndex(CORNER_POS[i], CORNER_FACES[i][(k + s.co[i]) % 3])] = FACE_LETTER[CORNER_FACES[s.cp[i]][k]];
    }
  }
  for (let i = 0; i < 12; i++) {
    for (let k = 0; k < 2; k++) {
      out[faceletIndex(EDGE_POS[i], EDGE_FACES[i][(k + s.eo[i]) % 2])] = FACE_LETTER[EDGE_FACES[s.ep[i]][k]];
    }
  }
  return out.join('');
}

// Parse a facelet string into a state, or null if it names no cube.
function parseFacelets(str) {
  if (!/^[URFDLB]{54}$/.test(str)) return null;
  const s = solvedState();
  const usedC = new Set(), usedE = new Set();
  for (let i = 0; i < 8; i++) {
    const cols = CORNER_FACES[i].map((f) => str[faceletIndex(CORNER_POS[i], f)]);
    const ori = cols.findIndex((c) => c === 'U' || c === 'D');
    if (ori < 0) return null;
    let cubie = -1;
    for (let c = 0; c < 8; c++) {
      const home = CORNER_FACES[c].map((f) => FACE_LETTER[f]);
      if (home[0] === cols[ori] && home[1] === cols[(ori + 1) % 3] && home[2] === cols[(ori + 2) % 3]) cubie = c;
    }
    if (cubie < 0 || usedC.has(cubie)) return null;
    usedC.add(cubie);
    s.cp[i] = cubie;
    s.co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const cols = EDGE_FACES[i].map((f) => str[faceletIndex(EDGE_POS[i], f)]);
    let cubie = -1;
    for (let c = 0; c < 12; c++) {
      const home = EDGE_FACES[c].map((f) => FACE_LETTER[f]);
      if ((home[0] === cols[0] && home[1] === cols[1]) || (home[0] === cols[1] && home[1] === cols[0])) cubie = c;
    }
    if (cubie < 0 || usedE.has(cubie)) return null;
    usedE.add(cubie);
    s.ep[i] = cubie;
    s.eo[i] = cols[0] === FACE_LETTER[EDGE_FACES[cubie][0]] ? 0 : 1;
  }
  return toFacelets(s) === str ? s : null;
}

// The inverse cube: solving it and reversing/inverting the moves solves s.
function inverseState(s) {
  const t = solvedState();
  for (let i = 0; i < 8; i++) { t.cp[s.cp[i]] = i; t.co[s.cp[i]] = (3 - s.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { t.ep[s.ep[i]] = i; t.eo[s.ep[i]] = s.eo[i]; }
  return t;
}

// ------------------------------------------------------- symmetry rotations
// All 24 whole-cube rotations, as signed axis permutations with determinant
// +1. For each: where each face goes, and the induced facelet permutation
// with colour relabelling, so a rotated cube can be parsed and solved as an
// ordinary cube and its solution mapped back face by face.
const ROTATIONS = [];
{
  const perms = [[0, 1, 2], [0, 2, 1], [1, 0, 2], [1, 2, 0], [2, 0, 1], [2, 1, 0]];
  const permSign = (p) => {
    let inv = 0;
    for (let i = 0; i < 3; i++) for (let j = i + 1; j < 3; j++) if (p[i] > p[j]) inv++;
    return inv % 2 === 0 ? 1 : -1;
  };
  // Every sticker of the cube: position, outward face.
  const stickers = [];
  for (let i = 0; i < 8; i++) for (const f of CORNER_FACES[i]) stickers.push([CORNER_POS[i], f]);
  for (let i = 0; i < 12; i++) for (const f of EDGE_FACES[i]) stickers.push([EDGE_POS[i], f]);
  for (let f = 0; f < 6; f++) stickers.push([FACE_DIR[f], f]);

  for (const p of perms) {
    for (let mask = 0; mask < 8; mask++) {
      const sign = [0, 1, 2].map((i) => (mask & (1 << i) ? -1 : 1));
      if (permSign(p) * sign[0] * sign[1] * sign[2] !== 1) continue;
      const rotVec = (v) => [sign[0] * v[p[0]], sign[1] * v[p[1]], sign[2] * v[p[2]]];
      const faceMap = FACE_DIR.map((d) => faceOfDir(rotVec(d))); // old face -> new face
      const invFaceMap = new Array(6);
      faceMap.forEach((nf, of) => { invFaceMap[nf] = of; });
      // newString[dest[i]] = relabel[oldString[i]]
      const dest = new Int8Array(54);
      for (const [pos, f] of stickers) {
        dest[faceletIndex(pos, f)] = faceletIndex(rotVec(pos), faceMap[f]);
      }
      const relabel = {};
      for (let f = 0; f < 6; f++) relabel[FACE_LETTER[f]] = FACE_LETTER[faceMap[f]];
      ROTATIONS.push({ faceMap, invFaceMap, dest, relabel });
    }
  }
  // Views whose phase-1 axis (image of U) is a new axis come first: the
  // axis is what changes the subgroup, so spread those views early.
  const axisOf = (r) => Math.min(r.faceMap[0], (r.faceMap[0] + 3) % 6);
  ROTATIONS.sort((a, b) => axisOf(a) - axisOf(b));
}

function rotateFacelets(str, rot) {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[rot.dest[i]] = rot.relabel[str[i]];
  return out.join('');
}

// -------------------------------------------------------------- coordinates
// Phase 1 coordinates: corner twist (3^7), edge flip (2^11) and the slice
// combination (which 4 of the 12 edge positions hold the slice edges,
// C(12,4)=495). Phase 1 is done when all three are zero.
// Phase 2 coordinates: permutation of the six U/D corners (6! ways among
// the 8 corner positions with the other two fixed by parity of the whole:
// C(8,6)*6! = 20160), likewise the six U/D edges, the slice edges'
// permutation (C(12,4)*4! = 11880), and corner permutation parity.

const BINOM = [];
for (let n = 0; n <= 12; n++) {
  BINOM.push(new Array(13).fill(0));
  BINOM[n][0] = 1;
  for (let k = 1; k <= n; k++) BINOM[n][k] = BINOM[n - 1][k - 1] + BINOM[n - 1][k];
}
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];

function twistCoord(s) {
  let v = 0;
  for (let i = 0; i < 7; i++) v = v * 3 + s.co[i];
  return v;
}
function setTwist(s, v) {
  let sum = 0;
  for (let i = 6; i >= 0; i--) { s.co[i] = v % 3; sum += s.co[i]; v = (v / 3) | 0; }
  s.co[7] = (3 - (sum % 3)) % 3;
}
function flipCoord(s) {
  let v = 0;
  for (let i = 0; i < 11; i++) v = v * 2 + s.eo[i];
  return v;
}
function setFlip(s, v) {
  let sum = 0;
  for (let i = 10; i >= 0; i--) { s.eo[i] = v % 2; sum += s.eo[i]; v = (v / 2) | 0; }
  s.eo[11] = (2 - (sum % 2)) % 2;
}

// Coordinate of a subset of cubies inside a permutation: colex rank of the
// positions they occupy, times k!, plus the Lehmer rank of their order.
function subsetCoord(perm, subset, inSet) {
  const k = subset.length;
  let comb = 0, found = 0;
  const seq = subsetCoord.seq;
  for (let i = 0; i < perm.length; i++) {
    if (inSet[perm[i]]) { comb += BINOM[i][found + 1]; seq[found++] = perm[i]; }
  }
  let rank = 0;
  for (let i = 0; i < k; i++) {
    let smaller = 0;
    for (let j = i + 1; j < k; j++) if (seq[j] < seq[i]) smaller++;
    rank += smaller * FACT[k - 1 - i];
  }
  return comb * FACT[k] + rank;
}
subsetCoord.seq = new Int8Array(12);

// Inverse of subsetCoord: write a permutation realising the coordinate,
// filling the remaining positions with the other cubies in order.
function setSubset(perm, subset, coord) {
  const n = perm.length, k = subset.length;
  let rank = coord % FACT[k];
  let comb = (coord / FACT[k]) | 0;
  const positions = new Array(k);
  for (let i = k; i >= 1; i--) {
    let p = i - 1;
    while (BINOM[p + 1][i] <= comb) p++;
    positions[i - 1] = p;
    comb -= BINOM[p][i];
  }
  const rest = subset.slice();
  const seq = [];
  for (let i = 0; i < k; i++) {
    const f = FACT[k - 1 - i];
    const idx = (rank / f) | 0;
    rank -= idx * f;
    seq.push(rest.splice(idx, 1)[0]);
  }
  const fillers = [];
  for (let c = 0; c < n; c++) if (!subset.includes(c)) fillers.push(c);
  let fi = 0, si = 0;
  for (let i = 0; i < n; i++) {
    perm[i] = si < k && positions[si] === i ? seq[si++] : fillers[fi++];
  }
}

const SLICE_EDGES = [8, 9, 10, 11];
const UD_CORNERS = [0, 1, 2, 3, 4, 5];
const UD_EDGES = [0, 1, 2, 3, 4, 5];
const inSetOf = (subset, n) => {
  const a = new Uint8Array(n);
  for (const c of subset) a[c] = 1;
  return a;
};
const SLICE_IN = inSetOf(SLICE_EDGES, 12);
const UD_CORNER_IN = inSetOf(UD_CORNERS, 8);
const UD_EDGE_IN = inSetOf(UD_EDGES, 12);

// The slice coordinate relabels the combination part (494 - comb) so that
// slice edges sitting in the slice is combination 0, and the solved cube is
// coordinate 0; the permutation rank of the slice edges is kept as is.
function sliceCoord(s) {                                        // 0..11879
  const raw = subsetCoord(s.ep, SLICE_EDGES, SLICE_IN);
  return (494 - ((raw / 24) | 0)) * 24 + (raw % 24);
}
function setSlice(s, c) {
  setSubset(s.ep, SLICE_EDGES, (494 - ((c / 24) | 0)) * 24 + (c % 24));
}
const corner6Coord = (s) => subsetCoord(s.cp, UD_CORNERS, UD_CORNER_IN); // 0..20159
// The six U/D edges UR..DF: inside the phase-2 subgroup they occupy U/D
// edge positions only, so this coordinate is below C(8,6)*6! = 20160 there
// (outside the subgroup it can be larger and is not used).
const edge6Coord = (s) => subsetCoord(s.ep, UD_EDGES, UD_EDGE_IN);
function cornerParity(s) {
  let inv = 0;
  for (let i = 0; i < 8; i++) for (let j = i + 1; j < 8; j++) if (s.cp[i] > s.cp[j]) inv++;
  return inv % 2;
}

// ------------------------------------------------------------------- tables
const N_TWIST = 2187, N_FLIP = 2048, N_SLICE = 11880, N_SLICE_COMB = 495;
const N_PERM6 = 20160, N_SLICE_PERM = 24;

// Move table for one coordinate: table[coord*18 + move] = new coordinate.
// Built by realising each coordinate as a cube, turning each face a quarter
// at a time, and reading the coordinate back.
function buildMoveTable(size, setCoord, getCoord) {
  const table = new Int32Array(size * 18);
  const s = solvedState();
  for (let c = 0; c < size; c++) {
    setCoord(s, c);
    for (let face = 0; face < 6; face++) {
      for (let power = 0; power < 3; power++) {
        applyMoveInPlace(s, face * 3);
        table[c * 18 + face * 3 + power] = getCoord(s);
      }
      applyMoveInPlace(s, face * 3); // fourth quarter restores the cube
    }
  }
  return table;
}

const twistMove = buildMoveTable(N_TWIST, setTwist, twistCoord);
const flipMove = buildMoveTable(N_FLIP, setFlip, flipCoord);
const sliceMove = buildMoveTable(N_SLICE, setSlice, sliceCoord);
const corner6Move = buildMoveTable(N_PERM6, (s, c) => setSubset(s.cp, UD_CORNERS, c), corner6Coord);
const edge6Move = buildMoveTable(N_PERM6, (s, c) => setSubset(s.ep, UD_EDGES, c), edge6Coord);
// Slice combination after a move, indexed [comb*18 + move].
const sliceCombMove = new Int32Array(N_SLICE_COMB * 18);
for (let comb = 0; comb < N_SLICE_COMB; comb++) {
  for (let m = 0; m < 18; m++) sliceCombMove[comb * 18 + m] = (sliceMove[comb * 24 * 18 + m] / 24) | 0;
}

// Phase 2 moves: U, U2, U', R2, F2, D, D2, D', L2, B2.
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;

// Breadth-first pruning tables: exact distance to coordinate 0 in a
// combined coordinate space. These distances are admissible heuristics
// (never overestimate the moves still needed). Two shapes are needed:
// a pair of coordinates over all 18 moves, and a phase-2 triple
// (perm6, slice permutation, parity) over the 10 subgroup moves. A quarter
// turn flips parity, a half turn keeps it.
const parityAfter = (parity, m) => parity ^ (m % 3 === 1 ? 0 : 1);

function buildPruningPair(sizeA, sizeB, moveA, moveB) {
  const size = sizeA * sizeB;
  const dist = new Uint8Array(size).fill(255);
  const queue = new Int32Array(size);
  dist[0] = 0;
  queue[0] = 0;
  let head = 0, tail = 1;
  while (head < tail) {
    const i = queue[head++];
    const d = dist[i] + 1;
    const a = (i / sizeB) | 0, b = i - a * sizeB;
    const aBase = a * 18, bBase = b * 18;
    for (let m = 0; m < 18; m++) {
      const j = moveA[aBase + m] * sizeB + moveB[bBase + m];
      if (dist[j] === 255) { dist[j] = d; queue[tail++] = j; }
    }
  }
  return dist;
}

function buildPruningPhase2(perm6Move) {
  const size = N_PERM6 * N_SLICE_PERM * 2;
  const dist = new Uint8Array(size).fill(255);
  const queue = new Int32Array(size);
  dist[0] = 0;
  queue[0] = 0;
  let head = 0, tail = 1;
  while (head < tail) {
    const i = queue[head++];
    const d = dist[i] + 1;
    const parity = i & 1;
    const rest = i >> 1;
    const slicePerm = rest % N_SLICE_PERM;
    const perm6 = (rest / N_SLICE_PERM) | 0;
    const pBase = perm6 * 18, sBase = slicePerm * 18;
    for (let k = 0; k < MOVES2.length; k++) {
      const m = MOVES2[k];
      const j = (perm6Move[pBase + m] * N_SLICE_PERM + sliceMove[sBase + m]) * 2 + parityAfter(parity, m);
      if (dist[j] === 255) { dist[j] = d; queue[tail++] = j; }
    }
  }
  return dist;
}

// Phase 1 heuristics: (twist, slice), (flip, slice) and (twist, flip).
const pruneTwistSlice = buildPruningPair(N_TWIST, N_SLICE_COMB, twistMove, sliceCombMove);
const pruneFlipSlice = buildPruningPair(N_FLIP, N_SLICE_COMB, flipMove, sliceCombMove);
const pruneTwistFlip = buildPruningPair(N_TWIST, N_FLIP, twistMove, flipMove);

// Phase 2 heuristics: (corner6, slice, parity) and (edge6, slice, parity).
const pruneCornerSlice = buildPruningPhase2(corner6Move);
const pruneEdgeSlice = buildPruningPhase2(edge6Move);

// ------------------------------------------------------------------- search
// Move-order restrictions that cut duplicate sequences without losing any
// solution length: never turn the same face twice in a row (the two turns
// merge into one), turn opposite faces only in the order U before D, R
// before L, F before B (they commute), and after an opposite pair do not
// turn either of those faces again (U D U is D U2). `last`/`prev` are the
// faces of the previous two moves, or 6 for none.
function moveAllowed(face, last, prev) {
  if (face === last) return false;
  if (last >= 3 && last < 6 && face === last - 3) return false;
  if (prev !== 6 && Math.abs(prev - last) === 3 && face === prev) return false;
  return true;
}

// Allowed next moves by (last face, previous face), last/prev in 0..6 with
// 6 meaning none: NEXT1 for phase 1 (all 18 moves), NEXT2 for phase 2
// (subgroup moves only).
const NEXT1 = [], NEXT2 = [];
for (let last = 0; last < 7; last++) {
  for (let prev = 0; prev < 7; prev++) {
    const all = [], sub = [];
    for (let face = 0; face < 6; face++) {
      if (!moveAllowed(face, last, prev)) continue;
      for (let power = 0; power < 3; power++) {
        const m = face * 3 + power;
        all.push(m);
        if (IN_MOVES2[m]) sub.push(m);
      }
    }
    NEXT1.push(Int8Array.from(all));
    NEXT2.push(Int8Array.from(sub));
  }
}

// Search one view of one cube for a solution shorter than ctx.bestLen,
// spending at most ctx.budget nodes. On finding one, ctx.bestLen drops and
// ctx.bestViewMoves holds the moves in this view's frame; the search then
// continues for something shorter still until the budget is spent or the
// phase-1 depths are exhausted (which proves nothing shorter exists in
// this view).
function searchView(state, ctx) {
  const flip0 = flipCoord(state);
  const twist0 = twistCoord(state);
  const slice0 = sliceCoord(state);
  const comb0 = (slice0 / 24) | 0;
  const path = new Int8Array(32);
  const scratch = solvedState();
  const budget = ctx.budget;
  let nodes = 0;
  let aborted = false;

  // Phase 1 heuristic: the largest of the three projection distances.
  const dist1 = (flip, twist, comb) => Math.max(
    pruneFlipSlice[flip * N_SLICE_COMB + comb],
    pruneTwistSlice[twist * N_SLICE_COMB + comb],
    pruneTwistFlip[twist * N_FLIP + flip],
  );
  // Phase 2 heuristic likewise.
  const dist2 = (edge6, corner6, slicePerm, parity) => Math.max(
    pruneEdgeSlice[(edge6 * N_SLICE_PERM + slicePerm) * 2 + parity],
    pruneCornerSlice[(corner6 * N_SLICE_PERM + slicePerm) * 2 + parity],
  );

  // Phase 2: depth-first inside the subgroup, exact remaining depth.
  // Returns true when a solution was recorded.
  function phase2(depth, togo, edge6, corner6, slicePerm, parity, last, prev) {
    if (++nodes > budget) { aborted = true; return false; }
    const d = dist2(edge6, corner6, slicePerm, parity);
    if (d === 0) {
      ctx.bestLen = depth;
      ctx.bestViewMoves = Array.from(path.subarray(0, depth));
      return true;
    }
    if (togo === 0 || d > togo) return false;
    const next = NEXT2[last * 7 + prev];
    const eBase = edge6 * 18, cBase = corner6 * 18, sBase = slicePerm * 18;
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      if (phase2(depth + 1, togo - 1,
        edge6Move[eBase + m], corner6Move[cBase + m],
        sliceMove[sBase + m], parityAfter(parity, m), (m / 3) | 0, last)) return true;
      if (aborted) return false;
    }
    return false;
  }

  // A phase-1 sequence of length d1 sits in path[0..d1-1]; work out the
  // phase-2 coordinates it leads to and try to finish below ctx.bestLen.
  function tryPhase2(d1) {
    scratch.cp.set(state.cp); scratch.co.set(state.co);
    scratch.ep.set(state.ep); scratch.eo.set(state.eo);
    for (let i = 0; i < d1; i++) applyMoveInPlace(scratch, path[i]);
    const edge6 = edge6Coord(scratch);
    const corner6 = corner6Coord(scratch);
    const slice = sliceCoord(scratch); // in the subgroup: below 24
    const parity = cornerParity(scratch);
    const d2min = dist2(edge6, corner6, slice, parity);
    const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    const prev = d1 < 2 ? 6 : (path[d1 - 2] / 3) | 0;
    for (let d2 = d2min; d1 + d2 < ctx.bestLen && !aborted; d2++) {
      if (phase2(d1, d2, edge6, corner6, slice, parity, last, prev)) return;
    }
  }

  // Phase 1: exact-depth depth-first search into the subgroup.
  function phase1(depth, togo, flip, twist, comb, last, prev) {
    if (++nodes > budget) { aborted = true; return; }
    if (togo === 0) {
      // In the subgroup exactly when all three coordinates are zero. The
      // last phase-1 move must not be a subgroup move: such a move belongs
      // to phase 2, and requiring this makes the split canonical.
      if (flip === 0 && twist === 0 && comb === 0 &&
          (depth === 0 || !IN_MOVES2[path[depth - 1]])) {
        tryPhase2(depth);
      }
      return;
    }
    let d = pruneTwistFlip[twist * N_FLIP + flip];
    if (d <= togo) {
      const a = pruneFlipSlice[flip * N_SLICE_COMB + comb];
      if (a > d) d = a;
      const b = pruneTwistSlice[twist * N_SLICE_COMB + comb];
      if (b > d) d = b;
    }
    if (d > togo) return;
    const next = NEXT1[last * 7 + prev];
    const fBase = flip * 18, tBase = twist * 18, cBase = comb * 18;
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      phase1(depth + 1, togo - 1,
        flipMove[fBase + m], twistMove[tBase + m],
        sliceCombMove[cBase + m], (m / 3) | 0, last);
      if (aborted) return;
    }
  }

  for (let d1 = dist1(flip0, twist0, comb0); d1 < ctx.bestLen && !aborted; d1++) {
    phase1(0, d1, flip0, twist0, comb0, 6, 6);
  }
  ctx.nodes = nodes;
}

// Map moves found in a view back to the original cube: undo the rotation
// face by face; for an inverse view, reverse the sequence and invert each
// turn (quarter <-> counter-quarter, half stays).
function mapBack(moves, rot, inv) {
  const mapped = moves.map((m) => rot.invFaceMap[(m / 3) | 0] * 3 + (m % 3));
  if (!inv) return mapped;
  return mapped.reverse().map((m) => ((m / 3) | 0) * 3 + (2 - (m % 3)));
}

// Solve one cube within a node budget, searching symmetry views in turn.
// Each view gets an equal slice of the budget; a view only ever searches
// for solutions strictly shorter than the best found so far.
function solveCube(state, budget) {
  // Interleave rotations by which face U maps to, so early views already
  // cover every phase-1 axis and direction. The first six views are the
  // three axes, each on the cube and on its inverse.
  const byUImage = [[], [], [], [], [], []];
  for (const rot of ROTATIONS) byUImage[rot.faceMap[0]].push(rot);
  const orderedRots = [];
  for (let k = 0; k < 4; k++) for (let f = 0; f < 6; f++) orderedRots.push(byUImage[f][k]);
  const views = [];
  for (const rot of orderedRots) {
    for (const inv of [false, true]) {
      const base = inv ? inverseState(state) : state;
      views.push({ rot, inv, state: parseFacelets(rotateFacelets(toFacelets(base), rot)) });
    }
  }
  const chosen = views.slice(0, 6);
  const ctx = { bestLen: 23, bestViewMoves: null, nodes: 0, budget: 0 };
  let bestMoves = null;
  let used = 0;
  const slice = Math.max(1, Math.floor(budget / chosen.length));
  for (const view of chosen) {
    if (ctx.bestLen <= 14 || used >= budget) break;
    ctx.nodes = 0;
    ctx.budget = Math.min(slice, budget - used);
    ctx.bestViewMoves = null;
    searchView(view.state, ctx);
    used += Math.min(ctx.nodes, ctx.budget);
    if (ctx.bestViewMoves) bestMoves = mapBack(ctx.bestViewMoves, view.rot, view.inv);
  }
  return { moves: bestMoves, nodes: used, bestLen: ctx.bestLen };
}

const moveName = (m) => FACE_LETTER[(m / 3) | 0] + ['', '2', "'"][m % 3];

// ---------------------------------------------------------------------- main
const inputDir = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const outputDir = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
const ids = readdirSync(inputDir).sort();
const cubes = ids.map((id) => {
  const text = readFileSync(join(inputDir, id, 'cube.txt'), 'utf8').trim();
  const state = parseFacelets(text);
  if (state === null) throw new Error(`${id}/cube.txt names no cube`);
  return state;
});

// The node budget is shared equally over the set; nodes a cube does not
// spend (it reached 14 moves, or a view proved nothing shorter exists)
// carry over to the cubes after it.
let remaining = TOTAL_NODES;
for (let i = 0; i < ids.length; i++) {
  const share = Math.floor(remaining / (ids.length - i));
  const { moves, nodes } = solveCube(cubes[i], share);
  remaining -= nodes;
  if (moves === null) throw new Error(`no solution found for ${ids[i]}`);
  mkdirSync(join(outputDir, ids[i]), { recursive: true });
  writeFileSync(join(outputDir, ids[i], 'solution.txt'), moves.map(moveName).join(' ') + '\n');
}
