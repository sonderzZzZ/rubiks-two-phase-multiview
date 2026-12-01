# Two-phase Rubik's Cube solver (WebAssembly core)

Entry for make.fun's [Build the best Rubik's Cube solver, 29 November 2026](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129).

Herbert Kociemba's two-phase algorithm. The search core is `solver.c`, compiled to `solver.wasm` with `build.sh`
(Zig's C compiler, `wasm32-freestanding`, no libc and no imports). At start-up it builds its own tables:

- a phase-1 distance table over the 64,430 (flip, UD-slice) classes under the 16 symmetries that keep the U-D axis, times
  the 2,187 corner twists, exact to depth 8 by breadth-first search (every other state is at least 9 from phase 2);
- a corner pattern table (permutation classes under the 8 U-D rotations x twist, exact, 11.5 M entries);
- the usual phase-2 tables (corner permutation x slice permutation, UD-edge permutation x slice permutation).

Each cube is searched in six views at once (three axes, each for the cube and its inverse), phase-1 depth rising; the
other two axes' phase-1 tables and the corner table bound the total length, so every search after the first solution
only looks for shorter ones. The work is a fixed node budget for the set (no clock), so two runs answer the same.
`main.ts` maps the best solution back to the cube's frame and replays it with `cube.mjs` before writing it.

Run: `MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts`. Practice set: 822,408 (house baseline
564,967), 16.7 moves on average, about 14 s on one core.
