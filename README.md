# rubik-oneway

[![make.fun bounty](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/banggipalok-coder/rubik-oneway/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/banggipalok-coder/rubik-oneway/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)

A Rubik's Cube solver for make.fun's
[rubiks-cube-solver-01](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
bounty: one Node program (`main.ts`, no dependencies) reads ten scrambled
cubes from `/input/<id>/cube.txt` and writes a solution for each to
`/output/<id>/solution.txt`, as short as it can make it in the half-turn
metric.

## Method

Herbert Kociemba's two-phase algorithm, implemented from the geometry of
the cube up:

- The cubie model (corner/edge permutation and orientation) and all 18 face
  turns are derived from 3D coordinates; facelet parsing and whole-cube
  rotations come from the same geometry.
- Phase 1 drives the cube into the subgroup `<U, D, R2, F2, L2, B2>`
  (oriented cubies, slice edges in the slice); phase 2 solves it inside
  that subgroup. Coordinates, move tables and pruning tables are generated
  at startup — nothing is loaded besides the input cubes.
- The search does not stop at its first solution. It enumerates phase-1
  entries in increasing depth and keeps only strictly shorter complete
  solutions until a fixed node budget (700M nodes for the set) is spent.
- Phase 1 is pruned by three projection tables (twist+slice, flip+slice,
  twist+flip); phase 2 by two (corner/slice/parity, edge/slice/parity).
- Each cube is searched from six symmetry views: the phase-1 subgroup built
  around each of the three axes (by rotating the whole cube), each on the
  cube and on its inverse. Moves found in a view are mapped back.

The budget is counted in search nodes, never in time, and the program reads
no clock and no randomness, so two runs write identical bytes.

## Practice results

On the kit's practice set (10 cubes, par 14–16):

| | total moves | avg moves | score |
|---|---|---|---|
| rubik-oneway | 188 | 18.8 | 716,323 |
| house baseline (two-phase 1.0.0, first solution ≤ 22) | 217 | 21.7 | 585,405 |

Per-cube solution lengths: 19, 20, 19, 19, 19, 19, 20, 18, 19, 16.
Runtime is about 35 seconds for the set on one CPU, table generation
included, inside the 60-second wall.

## Run locally

```sh
mkdir -p out
MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

## Licence

MIT (see `LICENSE`); algorithm attribution in `NOTICE`.
