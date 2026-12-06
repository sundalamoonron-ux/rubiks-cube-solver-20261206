[![make.fun](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/sundalamoonron-ux/rubiks-cube-solver-20261206/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/sundalamoonron-ux/rubiks-cube-solver-20261206/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)

# Rubik's Cube Solver

Entry for [make.fun's "Build the best Rubik's Cube solver, 6 December 2026" bounty](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206) ($150 in USDC, top 50 paid).

A single self-contained Node program (`main.ts`, no dependencies) that solves
10 scrambled 3x3x3 cubes in one run. It reads `/input/<id>/cube.txt` (54
facelets, Kociemba order) and writes `/output/<id>/solution.txt` for each
instance.

## Approach — joint-table two-phase solver

A Kociemba two-phase solver, written from scratch (cube model, move tables,
pruning tables built at startup):

- **Joint pruning tables**: (twist,flip), (slice,twist), (slice,flip) for
  phase 1 (max depth 9 vs 5–7 for single coordinates), and
  (corner-perm,slice-perm) / (edge-perm,slice-perm) for phase 2 (max depth
  14/12), so phase-2 searches find the SHORTEST phase-2 per candidate.
- **Phase 1** (to the G1 subgroup): enumerates solutions at EVERY depth up
  to 12 (not just the first depth that has any), ranks them by depth +
  phase-2 lower bound, and runs phase-2 on the top 12 candidates per depth.
- **24 orientations** (all cube rotations, x normal/inverse) share one node
  budget per cube, with the budget split so enumeration can never starve the
  phase-2 searches, and each candidate's phase-2 search is node-capped so
  one bad candidate cannot eat the whole view.
- **Rescue pass**: if a cube is still unsolved, every view is retried with
  the full remaining budget and a deeper phase-2 cap (totals up to 24 moves).
- Everything is budgeted by **node count, never wall-clock time**, so two
  runs produce byte-identical output.

Pure optimal IDA* was measured and rejected: the coordinate heuristic tops
out at 9 while the target depth is 16–18, so 80M nodes/cube abort at depth
13–14 without a solution. A G1-sandwich intersection at depth ≤9 was also
measured and is empty (phase-1 distance from these cubes to G1 is 10–12).

## Local results (practice set, grade-local --driver process)

- Practice score **674,335** (official grade-local, all 10 instances
  passed) — above the house baseline two-phase 1.0.0 (**585,405**) and
  above v1 (**613,927**).
- All 10 instances solved: 21, 20, 22, 20, 19, 20, 20, 19, 20, 16 moves.
- Two runs byte-identical (deterministic); ~18 s for the set locally
  (60 s wall budget).
- Entry is a single ~32 KB file, well under the 1 MiB repo cap.

## Run

```sh
MAKEFUN_INPUT_DIR=<input-dir> MAKEFUN_OUTPUT_DIR=<output-dir> node main.ts
```

Requires Node 22 (erasable TypeScript only — no build step, no packages).
