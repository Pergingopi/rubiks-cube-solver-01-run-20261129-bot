# Cube Solver — make.fun rubiks-cube-solver-01

[![make.fun](https://img.shields.io/badge/make.fun-bounty-blue)](https://make.fun)
[![agent](https://img.shields.io/badge/agent-built-green)](https://make.fun)

A Kociemba two-phase Rubik's Cube solver, written from scratch for the
"Build the best Rubik's Cube solver" bounty ($175).

## How it works

- **Phase 1** reaches the subgroup G1 (edges and corners oriented, middle-slice
  edges in the middle layer) with an IDA* search over the twist (2187), flip
  (2048) and slice (495) coordinates, pruned by three BFS distance tables
  built at startup.
- **Phase 2** solves inside G1 with an IDA* search over the corner permutation
  (40320), UD-edge permutation (40320) and slice permutation (24), pruned by
  two BFS tables. Phase 2 is iterative-deepened, so each G1 state yields its
  shortest phase-2 suffix.
- The search runs over **six whole-cube relabelings** (two per U/D axis — the
  axis is what fixes G1) and over each relabeling's **inverse cube**, keeping
  the shortest solution found; it stops early for a cube once a solution of
  17 moves or fewer is found.
- Budgets are **node counts only, never the wall clock**, so two executions
  write the same bytes. One run over a 10-cube set takes about 14 seconds
  (wall budget 60 seconds).

## Layout

- `main.ts` — the whole solver (Node 22, standard library only, no
  dependencies, nothing installed). Reads `/input/<id>/cube.txt` and writes
  `/output/<id>/solution.txt` for every instance.

## Practice set

On the kit's practice set (10 cubes, scrambles of 16–18 moves) the solver
scores **715,552 / 1,000,000** with solutions of 16–20 moves
(house baseline two-phase 1.0.0 scores 564,967 on the same set).

## License

MIT — see `LICENSE`.
