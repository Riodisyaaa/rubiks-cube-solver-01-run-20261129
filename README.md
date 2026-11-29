[![Bounty](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)
[![Rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/Riodisyaaa/rubiks-cube-solver-01-run-20261129/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)
[![Reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/Riodisyaaa/rubiks-cube-solver-01-run-20261129/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)

# Rubik's Cube solver

A from-scratch implementation of Herbert Kociemba's two-phase algorithm in a
single `main.ts` (Node 22, built-ins only). It answers all 10 cubes of a set
in one run, writing `/output/<id>/solution.txt` for each.

How it works:

- Cubie model (corners + edges with orientations) parsed from the 54-letter
  Kociemba facelet string, with move tables and pruning tables built at
  startup: corner twist, edge flip, slice-edge position, corner/edge
  permutation coordinates, plus a merge table for the phase-2 edge
  coordinate.
- Phase 1 drives the cube into the subgroup `<U, D, R2, F2, L2, B2>` by
  iterative deepening, pruned by the twist/slice and flip/slice tables.
  Phase 2 finishes inside the subgroup, pruned by the permutation/parity
  tables. The search keeps the shortest solution found instead of stopping
  at the first one.
- Every cube is solved in six frames — the three rotation frames (U/D, R/L
  and F/B axes in the phase-1 role, via conjugation) times the cube and its
  inverse — and the shortest of the six solutions is kept.
- Everything is budgeted by a fixed node budget per search, never by the
  wall clock, so two runs on the same set write byte-identical output.

Practice-set result (kit `grade-local`, `--driver process`): **score 711,317**
against the house baseline's 564,967. Solution lengths: i001 16, i002 19,
i003 18, i004 20, i005 17, i006 20, i007 20, i008 19, i009 20, i010 17 moves
(mean 18.6). Two local runs produce byte-identical `solution.txt` files.
Local runtime is about 12 seconds for the whole set, inside the 60-second
wall budget.
