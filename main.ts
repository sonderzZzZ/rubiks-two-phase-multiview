// Two-phase Rubik's Cube solver (Herbert Kociemba's algorithm) for make.fun's rubiks-cube-solver-01.
// The search core is solver.c, compiled to solver.wasm by build.sh (no libc, no imports). It builds its own tables at
// start-up: a phase-1 distance table over (flip, slice) symmetry classes x twist, a corner pattern table, and the
// usual phase-2 tables. This file reads the cubes, makes six views of each (three axes, each for the cube and its
// inverse), runs one search over all six with a fixed node budget per set (deterministic: it never reads the clock),
// maps the shortest solution back to the cube's own frame and verifies it by replaying it before writing it.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { Cube, FACES, moveName } from './cube.mjs';

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
const SET_NODES = 18_000_000; // search nodes for the whole set, shared across its cubes
const PHASE2_CAP = 12;

const wasm = new WebAssembly.Instance(new WebAssembly.Module(readFileSync(new URL('./solver.wasm', import.meta.url)))).exports;
const mem = () => new Uint8Array(wasm.memory.buffer);
const i32 = (g) => new Int32Array(wasm.memory.buffer, g.value, 1)[0];
wasm.init();

// ---- views ------------------------------------------------------------------------------------
const rot = (x, m) => m.map((i) => x[i]);
const CW = [6, 3, 0, 7, 4, 1, 8, 5, 2], CCW = [2, 5, 8, 1, 4, 7, 0, 3, 6], R180 = [8, 7, 6, 5, 4, 3, 2, 1, 0];
const facesOf = (s) => [0, 1, 2, 3, 4, 5].map((i) => s.slice(9 * i, 9 * i + 9).split(''));
const joinF = (f) => f.map((x) => x.join('')).join('');
function rotateX(s) { const [U, R, F, D, L, B] = facesOf(s); return joinF([F, rot(R, CW), D, rot(B, R180), rot(L, CCW), rot(U, R180)]); }
function rotateZ(s) { const f = facesOf(s); const U = f[0], R = f[1], D = f[3], L = f[4]; f[2] = rot(f[2], CW); f[5] = rot(f[5], CCW); f[1] = rot(U, CW); f[3] = rot(R, CW); f[4] = rot(D, CW); f[0] = rot(L, CW); return joinF(f); }
function orient(rotated) {
  const chi = {}, inv = {};
  for (let i = 0; i < 6; i++) { chi[rotated[9 * i + 4]] = FACES[i]; inv[FACES[i]] = rotated[9 * i + 4]; }
  const map = Array.from({ length: 18 }, (_, m) => FACES.indexOf(inv[FACES[(m / 3) | 0]]) * 3 + (m % 3));
  const unmap = []; map.forEach((o, m) => (unmap[o] = m));
  return { unmap, facelets: rotated.split('').map((c) => chi[c]).join(''), map };
}
function inverse(c) {
  const r = { cp: [], co: [], ep: [], eo: [] };
  for (let i = 0; i < 8; i++) { r.cp[c.cp[i]] = i; r.co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { r.ep[c.ep[i]] = i; r.eo[c.ep[i]] = c.eo[i]; }
  return r;
}
const invMoves = (ms) => ms.slice().reverse().map((m) => m - (m % 3) + (2 - (m % 3)));

function makeViews(facelets) {
  const out = [];
  for (const r of [facelets, rotateX(facelets), rotateZ(facelets)]) {
    const o = orient(r), c = Cube.fromFacelets(o.facelets);
    for (const inv of [false, true]) {
      const s = inv ? inverse(c) : { cp: c.cp, co: c.co, ep: c.ep, eo: c.eo };
      out.push({ s, map: o.map, unmap: o.unmap, inv });
    }
  }
  for (const v of out) {
    const others = out.filter((w) => w !== v && w.inv === v.inv);
    v.others = others.map((w) => ({ w, m: Int32Array.from(v.map.map((o) => w.unmap[o])) }));
  }
  return out;
}


function search(views, budget, startLen, first) {
  const M = mem();
  const st = wasm.IN_STATE.value, mp = wasm.IN_MAP.value, sb = wasm.IN_SIB.value;
  views.forEach((v, i) => {
    M.set([...v.s.cp, ...v.s.co, ...v.s.ep, ...v.s.eo], st + i * 40);
    v.others.forEach((o, j) => { M.set(o.m, mp + i * 36 + j * 18); M[sb + i * 2 + j] = views.indexOf(o.w); });
  });
  wasm.solve(budget, startLen, PHASE2_CAP, first, 63);
  const used = new Float64Array(wasm.memory.buffer, wasm.OUT_NODES.value, 1)[0];
  const len = i32(wasm.OUT_LEN);
  if (len < 0) return { ms: null, used };
  const v = views[i32(wasm.OUT_VIEW)];
  let ms = Array.from(mem().subarray(wasm.OUT_MOVES.value, wasm.OUT_MOVES.value + len)).map((m) => v.map[m]);
  if (v.inv) ms = invMoves(ms);
  return { ms, used };
}

const ids = readdirSync(I).filter((d) => /^i\d+$/.test(d)).sort();
let left = SET_NODES;
ids.forEach((id, k) => {
  const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
  const cube = Cube.fromFacelets(facelets);
  if (cube === null) throw new Error(id + '/cube.txt names no cube');
  const views = makeViews(facelets);
  const budget = Math.max(100_000, Math.floor(left / (ids.length - k)));
  let r = search(views, budget, 99, 0);
  left -= r.used;
  if (!r.ms) r = search(views, 50_000_000, 99, 1); // never reached in practice: first solution of any length
  if (!cube.apply(r.ms).isSolved()) throw new Error(id + ': solution failed verification');
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), r.ms.map(moveName).join(' ') + '\n');
});
