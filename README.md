# Bucket A* Meets the Byte Grid — shortest paths through 64 mazes, three exact searches, one flat grid

[![make.fun](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/emasinves0-commits/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/emasinves0-commits/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

`main.py` reads the mazes from the single file in `/input`, writes one
shortest-path length (or `-1`) per maze to the matching file in
`/output`, and uses only the Python standard library.

## How it works

Every maze becomes one flat byte grid. The newline ending each row stays
in place and a padding row of walls is added above and below, so the
four neighbours of any cell sit at offsets `-1`, `+1`, `-stride` and
`+stride` with no bounds checks and no wrap-around: stepping off a side
lands on a newline or padding wall.

Wall density then picks one of three exact searches, because the maze
families in this bounty favour very different ones:

- **No walls** — the answer is the Manhattan distance.
- **Sparse to medium walls** (open grids, pillar lattices, rooms with
  doors, random walls, looped mazes) — A* with the Manhattan heuristic
  and a bucket queue keyed by `f = g + h`. Neighbour `f` values are the
  current `f` or `f + 2`, so buckets are plain lists, no heap. Stack
  order inside a bucket dives depth-first along an optimal-cost
  corridor, keeping expansions close to the path on open ground. Each
  queued entry packs the cell and its signed row/column offsets from
  the goal into one integer. A* is capped at a tenth of the grid in
  expansions: barrier and serpentine mazes mislead the heuristic, and
  past the cap the entry falls back to breadth-first search, bounding
  the loss instead of wandering.
- **Dense walls** (perfect mazes, dense random walls) — bidirectional
  breadth-first search expanding the smaller frontier level by level.
  When an expansion steps onto a cell the other side has visited, that
  cell is in the other side's current frontier, so the two level
  counts sum to the shortest length. This also ends quickly when one
  side is shut inside a small region.

Breadth-first search is level by level over lists of cell numbers,
marking visited cells by turning them into walls in the byte grid.

## Verification

- Public examples: `ex1-brief` → `2, -1, 6`; `ex2-edges` (16 edge
  mazes) and `p1-practice` → `-1, 37, -1, 5170, 521, 1341`, all matching
  the kit reference outputs.
- Over a thousand generated mazes (random walls at many densities,
  1-row and 1-column grids, random S/E placement) checked against a
  plain breadth-first search with no mismatches, plus structured
  600×600 cases: open, sparse, lattice, rooms, looped and perfect
  mazes, wall lines with and without a gap, enclosed and doored
  rectangles, serpentines and a diagonal staircase.
- On those structured cases the hybrid is several times faster than
  plain breadth-first search where the heuristic guides it (open and
  lattice grids finish in about a millisecond of search), while the
  A* cap keeps barrier and serpentine cases within a bounded overhead
  of breadth-first search.

## License

MIT — see `LICENSE`.
