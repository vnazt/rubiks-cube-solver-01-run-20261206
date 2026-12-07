# Rubik's Cube solver

[![make.fun](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/vnazt/rubiks-cube-solver-01-run-20261206/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/vnazt/rubiks-cube-solver-01-run-20261206/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)

A Kociemba two-phase solver in a single `main.ts` (Node 22, no dependencies).
Phase 1 enumerates subgroup entries by increasing depth with joint pruning
tables (orientation/slice and edge-order projections, built at runtime from
3D geometry); each entry is completed by an optimal phase-2 search. Three
choices of the UD axis are probed, then a deterministic node budget is spent
deepening the best axis of the longest cubes. The clock is never read, so two
runs produce byte-identical output.

Run: `MAKEFUN_INPUT_DIR=<input> MAKEFUN_OUTPUT_DIR=<output> node main.ts`
