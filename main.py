"""Fastest-path solver for grid mazes.

The input file holds several mazes separated by one empty line.  For each
maze we write the number of moves in a shortest S-to-E path, or -1.

Three exact searches share one flat byte grid.  The grid keeps the newline
at the end of every row and gains one padding row of walls above and
below, so the four neighbours of a cell are always at offsets -1, +1,
-stride and +stride and no bounds checks are needed: a step off the side
lands on a newline or a padding wall, never on the next row.

Which search runs depends on the wall density, because the hidden mazes
mix shapes that favour very different searches:

* No walls at all: the answer is the Manhattan distance.
* Sparse to medium walls (open grids, lattices, rooms with doors,
  random walls, looped mazes): A* with the Manhattan heuristic and a
  bucket queue keyed by f = g + h.  Neighbour f values are the current
  f or f + 2, so buckets are plain lists and no heap is needed.  Inside
  a bucket the stack order dives depth-first along an optimal-cost
  corridor, which keeps expansions close to the path on open ground.
  A* is capped: on barrier and serpentine mazes the heuristic misleads
  and expansions explode, so past the cap we abandon it and run plain
  breadth-first search instead, bounding the loss.
* Dense walls (perfect mazes, dense random walls): bidirectional
  breadth-first search, expanding the smaller frontier one level at a
  time.  When a level expansion steps onto a cell the other side has
  visited, that cell sits in the other side's current frontier (had it
  been visited earlier, the other side would already have expanded it
  and met this side), so the two level counts sum to the answer.  This
  also finishes quickly when one side is shut in a small region.

Breadth-first search itself is level by level over lists of cell
numbers, marking visited cells by turning them into walls in the byte
grid, so each cell costs four byte comparisons and at most one append.
"""

import os

WALL = 35   # '#'
OPEN = 46   # '.'
FROM_S = 65  # 'A', visited by the search out of S
FROM_E = 66  # 'B', visited by the search out of E


def padded_grid(maze, stride):
    """Return the maze as a mutable byte grid with wall rows top/bottom."""
    tail = b"" if maze.endswith(b"\n") else b"\n"
    return bytearray(b"#" * stride + maze + tail + b"#" * stride)


def breadth_first(maze, stride, start, goal):
    """Level-by-level BFS from start; start/goal are unpadded offsets."""
    grid = padded_grid(maze, stride)
    start += stride
    goal += stride
    grid[start] = WALL
    grid[goal] = OPEN
    frontier = [start]
    distance = 0
    while frontier:
        distance += 1
        nxt = []
        append = nxt.append
        for cell in frontier:
            neighbour = cell - 1
            if grid[neighbour] == OPEN:
                grid[neighbour] = WALL
                append(neighbour)
            neighbour = cell + 1
            if grid[neighbour] == OPEN:
                grid[neighbour] = WALL
                append(neighbour)
            neighbour = cell - stride
            if grid[neighbour] == OPEN:
                grid[neighbour] = WALL
                append(neighbour)
            neighbour = cell + stride
            if grid[neighbour] == OPEN:
                grid[neighbour] = WALL
                append(neighbour)
        if goal in nxt:
            return distance
        frontier = nxt
    return -1


def bidirectional(maze, stride, start, goal):
    """Bidirectional BFS, always expanding the smaller frontier."""
    grid = padded_grid(maze, stride)
    start += stride
    goal += stride
    grid[start] = FROM_S
    grid[goal] = FROM_E
    front_s = [start]
    front_e = [goal]
    depth_s = 0
    depth_e = 0
    while front_s and front_e:
        if len(front_s) <= len(front_e):
            depth_s += 1
            nxt = []
            append = nxt.append
            for cell in front_s:
                neighbour = cell - 1
                code = grid[neighbour]
                if code == OPEN:
                    grid[neighbour] = FROM_S
                    append(neighbour)
                elif code == FROM_E:
                    return depth_s + depth_e
                neighbour = cell + 1
                code = grid[neighbour]
                if code == OPEN:
                    grid[neighbour] = FROM_S
                    append(neighbour)
                elif code == FROM_E:
                    return depth_s + depth_e
                neighbour = cell - stride
                code = grid[neighbour]
                if code == OPEN:
                    grid[neighbour] = FROM_S
                    append(neighbour)
                elif code == FROM_E:
                    return depth_s + depth_e
                neighbour = cell + stride
                code = grid[neighbour]
                if code == OPEN:
                    grid[neighbour] = FROM_S
                    append(neighbour)
                elif code == FROM_E:
                    return depth_s + depth_e
            front_s = nxt
        else:
            depth_e += 1
            nxt = []
            append = nxt.append
            for cell in front_e:
                neighbour = cell - 1
                code = grid[neighbour]
                if code == OPEN:
                    grid[neighbour] = FROM_E
                    append(neighbour)
                elif code == FROM_S:
                    return depth_s + depth_e
                neighbour = cell + 1
                code = grid[neighbour]
                if code == OPEN:
                    grid[neighbour] = FROM_E
                    append(neighbour)
                elif code == FROM_S:
                    return depth_s + depth_e
                neighbour = cell - stride
                code = grid[neighbour]
                if code == OPEN:
                    grid[neighbour] = FROM_E
                    append(neighbour)
                elif code == FROM_S:
                    return depth_s + depth_e
                neighbour = cell + stride
                code = grid[neighbour]
                if code == OPEN:
                    grid[neighbour] = FROM_E
                    append(neighbour)
                elif code == FROM_S:
                    return depth_s + depth_e
            front_e = nxt
    return -1


def a_star(maze, stride, start, goal, start_row, start_col,
           goal_row, goal_col, cap):
    """Bucket-queue A*; return None if expansions pass the cap.

    A queued entry packs the cell number and its signed row/column
    offsets from the goal into one integer, so expanding a cell needs
    no division and the neighbour entries are small integer additions.
    A cell may be queued more than once (first discovery need not be
    cheapest); it is closed when first popped, which bucket order by
    f guarantees is with its cheapest g, and later copies are skipped.
    """
    grid = padded_grid(maze, stride)
    start += stride
    goal += stride
    grid[start] = WALL
    grid[goal] = OPEN
    col_offset = start_col - goal_col
    row_offset = start_row - goal_row
    first_f = abs(col_offset) + abs(row_offset)
    key = (start << 24) | ((col_offset + 2048) << 12) | (row_offset + 2048)
    buckets = [[] for _ in range(256)]
    buckets[0].append(key)
    index = 0
    expansions = 0
    while index < len(buckets):
        bucket = buckets[index]
        while bucket:
            key = bucket.pop()
            cell = key >> 24
            if cell == goal:
                return index + first_f
            if grid[cell] == OPEN:
                grid[cell] = WALL
                expansions += 1
                if expansions == cap:
                    return None
            elif cell != start:
                continue
            col_offset = ((key >> 12) & 4095) - 2048
            row_offset = (key & 4095) - 2048
            low = key & 16777215
            neighbour = cell - 1
            if grid[neighbour] == OPEN:
                slot = index if col_offset > 0 else index + 2
                try:
                    buckets[slot].append((neighbour << 24) + low - 4096)
                except IndexError:
                    buckets.extend([] for _ in range(slot - len(buckets) + 256))
                    buckets[slot].append((neighbour << 24) + low - 4096)
            neighbour = cell + 1
            if grid[neighbour] == OPEN:
                slot = index if col_offset < 0 else index + 2
                try:
                    buckets[slot].append((neighbour << 24) + low + 4096)
                except IndexError:
                    buckets.extend([] for _ in range(slot - len(buckets) + 256))
                    buckets[slot].append((neighbour << 24) + low + 4096)
            neighbour = cell - stride
            if grid[neighbour] == OPEN:
                slot = index if row_offset > 0 else index + 2
                try:
                    buckets[slot].append((neighbour << 24) + low - 1)
                except IndexError:
                    buckets.extend([] for _ in range(slot - len(buckets) + 256))
                    buckets[slot].append((neighbour << 24) + low - 1)
            neighbour = cell + stride
            if grid[neighbour] == OPEN:
                slot = index if row_offset < 0 else index + 2
                try:
                    buckets[slot].append((neighbour << 24) + low + 1)
                except IndexError:
                    buckets.extend([] for _ in range(slot - len(buckets) + 256))
                    buckets[slot].append((neighbour << 24) + low + 1)
        index += 1
    return -1


def solve_maze(maze):
    newline = maze.find(b"\n")
    stride = newline + 1 if newline >= 0 else len(maze) + 1
    start = maze.find(83)  # 'S'
    goal = maze.find(69)   # 'E'
    walls = maze.count(WALL)
    cells = len(maze) - maze.count(10)
    start_row, start_col = divmod(start, stride)
    goal_row, goal_col = divmod(goal, stride)
    manhattan = abs(start_row - goal_row) + abs(start_col - goal_col)
    if walls == 0:
        return manhattan
    if cells <= 6000:
        return breadth_first(maze, stride, start, goal)
    if walls * 100 <= cells * 45:
        # A tenth of the grid is well past the expansions A* needs when
        # the heuristic guides it, and early enough to abandon it when
        # a barrier or serpentine makes it wander.
        cap = max(6000, cells // 10)
        answer = a_star(maze, stride, start, goal, start_row, start_col,
                        goal_row, goal_col, cap)
        if answer is not None:
            return answer
        return breadth_first(maze, stride, start, goal)
    return bidirectional(maze, stride, start, goal)


def main():
    name = os.listdir("/input")[0]
    with open("/input/" + name, "rb") as handle:
        data = handle.read()
    answers = [str(solve_maze(maze)) for maze in data.split(b"\n\n")]
    with open("/output/" + name[:-3] + ".out", "wb") as handle:
        handle.write(("\n".join(answers) + "\n").encode())


if __name__ == "__main__":
    main()
