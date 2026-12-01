// Two-phase Rubik's Cube solver (Kociemba's algorithm) for make.fun rubiks-cube-solver-01. The search runs in
// solver.wasm, solver.c compiled (see its header). Each cube is searched in six views (three axes, cube and
// inverse) under a fixed node budget per set, so runs are deterministic; every answer is replayed before it is written.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input', O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
const SET_NODES = 21e6; // search nodes for the whole set
const F = 'URFDLB';
const w = new WebAssembly.Instance(new WebAssembly.Module(readFileSync(new URL('./solver.wasm', import.meta.url)))).exports;
w.init();
const mem = () => new Uint8Array(w.memory.buffer), i32 = (g) => new Int32Array(w.memory.buffer, g.value, 1)[0];

// facelets of the corners and edges (Kociemba's order), and the six face turns
const CF = [[8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11], [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51]];
const EF = [[5, 10], [7, 19], [3, 37], [1, 46], [32, 16], [28, 25], [30, 43], [34, 52], [23, 12], [21, 41], [50, 39], [48, 14]];
const CN = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'], EN = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];
const T = (s) => s.split('').map(Number);
const B = [['30124567', '00000000', '3012456789ab', '000000000000'], ['41207563', '20011002', '8123b56749a0', '000000000000'],
  ['15230467', '12002100', '0923486715ab', '010001001100'], ['01235674', '00000000', '0123567489ab', '000000000000'],
  ['02634157', '01200210', '01a34597826b', '000000000000'], ['01374526', '00120021', '012b456a8937', '000100010011']]
  .map(([cp, co, ep, eo]) => ({ cp: T(cp), co: T(co), ep: ep.split('').map((c) => parseInt(c, 16)), eo: T(eo) }));
const mul = (a, b) => ({ cp: b.cp.map((p) => a.cp[p]), co: b.cp.map((p, i) => (a.co[p] + b.co[i]) % 3), ep: b.ep.map((p) => a.ep[p]), eo: b.ep.map((p, i) => a.eo[p] ^ b.eo[i]) });
const ID = { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: Array(8).fill(0), ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: Array(12).fill(0) };
const MV = []; for (const b of B) { let s = ID; for (let p = 0; p < 3; p++) MV.push((s = mul(s, b))); }
const apply = (c, ms) => ms.reduce((s, m) => mul(s, MV[m]), c);
const solved = (c) => c.cp.every((v, i) => v === i && !c.co[i]) && c.ep.every((v, i) => v === i && !c.eo[i]);
function parse(f) { // facelet string to cubies, or null
  const c = { cp: [], co: [], ep: [], eo: [] };
  for (let i = 0; i < 8; i++) {
    let o = 0; while (o < 3 && f[CF[i][o]] !== 'U' && f[CF[i][o]] !== 'D') o++;
    const j = CN.indexOf(f[CF[i][o % 3]] + f[CF[i][(o + 1) % 3]] + f[CF[i][(o + 2) % 3]]);
    if (o > 2 || j < 0) return null; c.cp[i] = j; c.co[i] = o;
  }
  for (let i = 0; i < 12; i++) {
    const a = f[EF[i][0]] + f[EF[i][1]], j = EN.indexOf(a), k = EN.indexOf(a[1] + a[0]);
    if (j < 0 && k < 0) return null; c.ep[i] = j < 0 ? k : j; c.eo[i] = j < 0 ? 1 : 0;
  }
  return c;
}
// whole-cube views: rotate the facelets, rename the faces by their centres, and map the view's moves back
const R = (x, m) => m.map((i) => x[i]), CW = T('630741852'), CCW = T('258147036'), H = T('876543210');
const faces = (s) => [0, 1, 2, 3, 4, 5].map((i) => s.slice(9 * i, 9 * i + 9).split(''));
const rx = (s) => { const [U, Rr, Fr, D, L, Bk] = faces(s); return [Fr, R(Rr, CW), D, R(Bk, H), R(L, CCW), R(U, H)].flat().join(''); };
const rz = (s) => { const [U, Rr, Fr, D, L, Bk] = faces(s); return [R(L, CW), R(U, CW), R(Fr, CW), R(Rr, CW), R(D, CW), R(Bk, CCW)].flat().join(''); };
const inverse = (c) => { const r = { cp: [], co: [], ep: [], eo: [] };
  c.cp.forEach((p, i) => { r.cp[p] = i; r.co[p] = (3 - c.co[i]) % 3; }); c.ep.forEach((p, i) => { r.ep[p] = i; r.eo[p] = c.eo[i]; }); return r; };
const invMoves = (ms) => ms.slice().reverse().map((m) => m - (m % 3) + 2 - (m % 3));
function views(f) {
  const out = [];
  for (const r of [f, rx(f), rz(f)]) {
    const name = {}, back = {};
    for (let i = 0; i < 6; i++) { name[r[9 * i + 4]] = F[i]; back[F[i]] = r[9 * i + 4]; }
    const map = Array.from({ length: 18 }, (_, m) => F.indexOf(back[F[(m / 3) | 0]]) * 3 + (m % 3)), unmap = [];
    map.forEach((o, m) => (unmap[o] = m));
    const c = parse(r.split('').map((x) => name[x]).join(''));
    for (const inv of [false, true]) out.push({ s: inv ? inverse(c) : c, map, unmap, inv });
  }
  for (const v of out) v.others = out.filter((u) => u !== v && u.inv === v.inv).map((u) => ({ u, m: v.map.map((o) => u.unmap[o]) }));
  return out;
}
function search(vs, budget) {
  const M = mem(), st = w.IN_STATE.value, mp = w.IN_MAP.value, sb = w.IN_SIB.value;
  vs.forEach((v, i) => { M.set([...v.s.cp, ...v.s.co, ...v.s.ep, ...v.s.eo], st + i * 40);
    v.others.forEach((o, j) => { M.set(o.m, mp + i * 36 + j * 18); M[sb + i * 2 + j] = vs.indexOf(o.u); }); });
  w.solve(budget, 99, 12, 0, 63);
  const used = new Float64Array(w.memory.buffer, w.OUT_NODES.value, 1)[0], len = i32(w.OUT_LEN);
  if (len < 0) return { ms: null, used };
  const v = vs[i32(w.OUT_VIEW)], ms = Array.from(mem().subarray(w.OUT_MOVES.value, w.OUT_MOVES.value + len), (m) => v.map[m]);
  return { ms: v.inv ? invMoves(ms) : ms, used };
}
const ids = readdirSync(I).filter((d) => /^i\d+$/.test(d)).sort();
let left = SET_NODES;
ids.forEach((id, k) => {
  const f = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim(), c = parse(f);
  if (!c) throw new Error(id + '/cube.txt names no cube');
  const vs = views(f);
  let r = search(vs, Math.max(1e5, Math.floor(left / (ids.length - k))));
  left -= r.used;
  if (!r.ms) r = search(vs, 5e7);
  if (!solved(apply(c, r.ms))) throw new Error(id + ': answer fails its replay');
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), r.ms.map((m) => F[(m / 3) | 0] + ['', '2', "'"][m % 3]).join(' ') + '\n');
});
