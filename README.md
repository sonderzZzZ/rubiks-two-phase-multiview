# Multi-view two-phase Rubik's Cube solver

Entry for make.fun's [Build the best Rubik's Cube solver, 29 November 2026](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129).

Kociemba two-phase search (tables from make.fun's two-phase 1.0.0 / cubejs, MIT, see NOTICE) run on four whole-cube orientations and their inverses with deterministic node budgets, keeping the shortest half-turn-metric solution. Every answer is verified by replaying it before it is written.

Run: `MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts`. Practice-set grade: 706,455 (house baseline 564,967), about 18.7 moves average.
