// Multi-view Kociemba two-phase Rubik's Cube solver for make.fun rubiks-cube-solver-01.
// Built on make.fun's two-phase 1.0.0 tables (cubejs 1.3.2 port, MIT — see NOTICE).
// Deterministic: fixed node budgets only (no wall clock). Searches several whole-cube
// orientations and the inverse, keeping the shortest half-turn-metric solution.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { Cube, FACES, moveName } from './cube.mjs';
import { initTables, solve } from './twophase.mjs';

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

const FACE_IDX = { U: 0, R: 1, F: 2, D: 3, L: 4, B: 5 };

const rotCW = (x) => {
  const m = [6, 3, 0, 7, 4, 1, 8, 5, 2];
  return m.map((i) => x[i]);
};
const rotCCW = (x) => {
  const m = [2, 5, 8, 1, 4, 7, 0, 3, 6];
  return m.map((i) => x[i]);
};
const rot180 = (x) => {
  const m = [8, 7, 6, 5, 4, 3, 2, 1, 0];
  return m.map((i) => x[i]);
};

function facesOf(s) {
  const out = [];
  for (let i = 0; i < 6; i++) out.push(s.slice(9 * i, 9 * i + 9).split(''));
  return out;
}
function joinFaces(faces) {
  return faces.map((f) => f.join('')).join('');
}

function rotateX(s) {
  const f = facesOf(s);
  const U = f[0].slice(),
    R = f[1].slice(),
    F = f[2].slice(),
    D = f[3].slice(),
    L = f[4].slice(),
    B = f[5].slice();
  return joinFaces([F, rotCW(R), D, rot180(B), rotCCW(L), rot180(U)]);
}

function rotateY(s) {
  const f = facesOf(s);
  f[0] = rotCW(f[0]);
  f[3] = rotCCW(f[3]);
  const F = f[2],
    R = f[1],
    B = f[5],
    L = f[4];
  f[4] = F;
  f[5] = L;
  f[1] = B;
  f[2] = R;
  return joinFaces(f);
}

function rotateZ(s) {
  const f = facesOf(s);
  f[2] = rotCW(f[2]);
  f[5] = rotCCW(f[5]);
  const U = f[0].slice(),
    R = f[1].slice(),
    D = f[3].slice(),
    L = f[4].slice();
  f[1] = rotCW(U);
  f[3] = rotCW(R);
  f[4] = rotCW(D);
  f[0] = rotCW(L);
  return joinFaces(f);
}

function orientView(rotated) {
  const chi = {};
  const chiInv = {};
  for (let i = 0; i < 6; i++) {
    const color = rotated[9 * i + 4];
    chi[color] = FACES[i];
    chiInv[FACES[i]] = color;
  }
  const remapped = rotated
    .split('')
    .map((c) => chi[c])
    .join('');
  return {
    facelets: remapped,
    remap: (m) => {
      const face = FACES[(m / 3) | 0];
      const power = m % 3;
      return FACE_IDX[chiInv[face]] * 3 + power;
    },
  };
}

function invertCube(c) {
  const inv = new Cube();
  for (let i = 0; i < 8; i++) {
    inv.cp[c.cp[i]] = i;
    inv.co[c.cp[i]] = (3 - c.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    inv.ep[c.ep[i]] = i;
    inv.eo[c.ep[i]] = c.eo[i];
  }
  return inv;
}

function invertMoves(moves) {
  const out = new Array(moves.length);
  for (let i = 0; i < moves.length; i++) {
    const m = moves[moves.length - 1 - i];
    const face = (m / 3) | 0;
    const power = m % 3;
    out[i] = face * 3 + (power === 1 ? 1 : power === 0 ? 2 : 0);
  }
  return out;
}

function viewsFor(facelets) {
  return [facelets, rotateX(facelets), rotateY(facelets), rotateZ(facelets)].map(orientView);
}

const PASS1_NODES = 400000;
const PASS2_NODES = 2500000;
const PASS3_NODES = 10000000;

function searchCube(facelets, targetLen, nodes) {
  let best = null;
  let bestLen = targetLen + 1;

  const trySolve = (cube, remap, invert) => {
    if (bestLen <= 14) return;
    const maxLength = Math.min(22, bestLen - 1);
    if (maxLength < 0) return;
    const { moves } = solve(cube, { maxLength, nodes, first: false });
    if (!moves) return;
    let seq = moves.slice();
    if (remap) seq = seq.map(remap);
    if (invert) seq = invertMoves(seq);
    if (seq.length < bestLen) {
      best = seq;
      bestLen = seq.length;
    }
  };

  for (const v of viewsFor(facelets)) {
    const cube = Cube.fromFacelets(v.facelets);
    if (!cube) continue;
    trySolve(cube, v.remap, false);
    trySolve(invertCube(cube), v.remap, true);
  }
  return best;
}

function verify(facelets, moves) {
  const cube = Cube.fromFacelets(facelets);
  if (!cube) return false;
  return cube.apply(moves).isSolved();
}

initTables();

for (const id of readdirSync(I).sort()) {
  const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
  const cube0 = Cube.fromFacelets(facelets);
  if (cube0 === null) throw new Error(id + '/cube.txt names no cube');

  let best = searchCube(facelets, 22, PASS1_NODES);
  if (!best || best.length > 19) {
    const deeper = searchCube(facelets, best ? best.length - 1 : 22, PASS2_NODES);
    if (deeper && (!best || deeper.length < best.length)) best = deeper;
  }
  if (!best || best.length > 17) {
    const deeper = searchCube(facelets, best ? best.length - 1 : 22, PASS3_NODES);
    if (deeper && (!best || deeper.length < best.length)) best = deeper;
  }
  if (!best) {
    const { moves } = solve(cube0, { maxLength: 22, first: true });
    best = moves ?? [];
  }
  if (!verify(facelets, best)) throw new Error(id + ': solution failed verification');

  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), best.map(moveName).join(' ') + '\n');
}
