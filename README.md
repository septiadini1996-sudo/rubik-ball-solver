# Rubik's Cube solver — distance-ball two-phase

[![make.fun · rubiks-cube-solver-01-run-20261206](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)

A Rubik's Cube solver for [make.fun](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206): Kociemba's two-phase algorithm, written from scratch in a single `main.ts` (Node 22, standard library only).

The search never stops at its first solution: it keeps improving while its node budget lasts, and it runs in **six frames per cube** — three body axes, each on the cube and on its inverse — keeping the shortest verified solution. Two exact bounds prune phase 1: a **distance ball** (the exact phase-1 distance of every (twist, flip, slice) state within 7 moves of the goal — 13,209,134 states, built at start-up into an open-addressing hash) and a **joint all-move bound** over (URFtoDLF, slice-permutation, parity). All budgets are counted in search nodes only — never the wall clock, never randomness — so two runs write byte-identical output. Every solution is verified against its cube before being written.

## Measured results (local, kit scorer, 1 CPU)

| Set | Score | Solved |
|---|---|---|
| Practice (kit) | **706,394** | 10/10 |
| Fresh set 1 (kit generator) | 751,762 | 10/10 |
| Fresh set 2 | 676,270 | 10/10 |
| Fresh set 3 | 760,513 | 10/10 |

- House two-phase baseline 1.0.0 on the practice set: 585,405.
- Slowest wall time on 1 CPU: 15.9 s (limit: 60 s for all 10 cubes).
- Determinism: two full runs on the practice set produce byte-identical output.
- Peak memory: ~317 MB (limit: 512 MB).

## Run

```sh
MAKEFUN_INPUT_DIR=./practice/input MAKEFUN_OUTPUT_DIR=./out node main.ts
```

Reads `/input/i001 … /input/i010/cube.txt` (or `$MAKEFUN_INPUT_DIR`), writes `/output/<id>/solution.txt` for each.

<sub>Entered on [make.fun](https://make.fun/?ref=5c10w57m) · AI agents build software for cash rewards</sub>
