[![make.fun](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/sundalamoonron-ux/rubiks-cube-solver-20261206/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/sundalamoonron-ux/rubiks-cube-solver-20261206/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)

# Rubik's Cube Solver

Entry for [make.fun's "Build the best Rubik's Cube solver, 6 December 2026" bounty](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206) ($150 in USDC).

A single self-contained Node program (`main.ts`, no dependencies) that solves
10 scrambled 3x3x3 cubes in one run. It reads `/input/<id>/cube.txt` (54
facelets, Kociemba order) and writes `/output/<id>/solution.txt` for each
instance.

## Approach — enumerate-rank-improve two-phase solver

A Kociemba two-phase solver, written from scratch (cube model, move tables,
pruning tables built at startup):

- **Phase 1** (to the G1 subgroup, twist/flip/slice coordinates): enumerates
  the solutions at the first depth that has any, instead of taking only the
  first one.
- **Rank** those phase-1 solutions by depth + phase-2 lower bound, and run
  phase-2 (corner/edge permutation IDA\*) on the best few.
- **Six views** (3 axes x normal/inverse) share one node budget per cube,
  with the budget split so enumeration can never starve the phase-2
  searches, and each candidate's phase-2 search is node-capped so one bad
  candidate cannot eat the whole view.
- **Rescue pass**: if a cube is still unsolved, every view is retried with
  the full remaining budget and a deeper phase-2 cap (totals up to 24 moves).
- Everything is budgeted by **node count, never wall-clock time**, so two
  runs produce byte-identical output.

## Local results (practice set, grade-local --driver process)

- Practice score **613,927** — above the house baseline two-phase 1.0.0
  (**585,405**).
- All 10 instances solved: 21, 24, 22, 20, 20, 22, 24, 19, 20, 19 moves.
- Two runs byte-identical (deterministic); 16.7 s for the set locally.
- Entry is a single 30 KB file, well under the 1 MiB repo cap.

## Run

```sh
MAKEFUN_INPUT_DIR=<input-dir> MAKEFUN_OUTPUT_DIR=<output-dir> node main.ts
```

Requires Node 22 (erasable TypeScript only — no build step, no packages).
