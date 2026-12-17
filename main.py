"""Fastest exact maze shortest-path solver (Python 3.13, stdlib only).

One test file holds several mazes separated by a blank line.  For each maze
print the number of moves in a shortest 4-directional path from S to E, or
-1 when E is unreachable.  Ranking is by total CPU time among entries that
pass every hidden test, so the solver is a hybrid that picks, per maze, the
search whose cost model fits that maze:

* A small probe flood from E first: if E sits in a tiny enclosed region the
  answer is -1 (or the distance, if S is in there too) without searching
  the whole grid.
* A* with a Manhattan heuristic and Dial buckets (f only ever takes the
  values f and f+2 for a neighbour, so no heap is needed).  Buckets are
  LIFO, which breaks f-ties toward larger g, i.e. depth-first toward E:
  on open, pillared and lightly-walled grids this expands roughly one cell
  per step of the path instead of the whole rectangle between S and E.
  It starts with a dict of distances (no O(cells) setup when it finishes
  after a few thousand expansions) and converts to a flat list if it runs
  long.  Two aborts bound the waste when A* is the wrong tool: an expansion
  cap, and a detour cap (f rising far above the Manhattan distance means a
  corridor / serpentine / trap, where plain BFS is far cheaper).
* Bitset BFS: the whole grid as one Python int, one BFS level per big-int
  shift/or/and step, for square-ish mazes where A* gave up.  If the
  frontier stays tiny (corridors) or the path twists far past the Manhattan
  distance, it switches mid-search to cell BFS, continuing from the exact
  frontier and visited set the bitset reached, so no work is repeated.
* Cell BFS over a bytearray grid (walls and visited cells both 0, newline
  bytes double as the side walls and two guard rows cap the top and
  bottom, so neighbour steps need no bounds checks and never wrap) for
  dense / perfect / corridor mazes and wide grids.

All parsing is done with C-level bytes operations (find / count /
translate / int(..., 2)); the file is read once and the answers written
once.  The program is deterministic.
"""

import os

# '#' and '\n' -> '0' (wall), '.', 'S', 'E' -> '1' (open): a binary string
# whose character positions match the maze bytes, newline included as the
# extra wall column that stops left/right steps wrapping to the next row.
_TO_BITS = bytes.maketrans(b"#\n.SE", b"00111")
# Same mapping to 0/1 bytes for the bytearray grid.
_TO_01 = bytes.maketrans(b"#\n.SE", b"\x00\x00\x01\x01\x01")
_BITS_TO_01 = bytes.maketrans(b"01", b"\x00\x01")


def _cell_bfs(grid, width, target, frontier, dist):
    """Level-by-level BFS on a 0/1 bytearray; visited cells are zeroed.

    ``frontier`` holds the cells at distance ``dist`` from the start and
    ``target`` is still 1 in the grid until some level generates it, which
    is exactly when its distance is known.  Returns the distance to the
    target, or -1 when the frontier dies out.
    """
    g = grid
    w = width
    while frontier:
        dist += 1
        nxt = []
        append = nxt.append
        for p in frontier:
            q = p - 1
            if g[q]:
                g[q] = 0
                append(q)
            q = p + 1
            if g[q]:
                g[q] = 0
                append(q)
            q = p - w
            if g[q]:
                g[q] = 0
                append(q)
            q = p + w
            if g[q]:
                g[q] = 0
                append(q)
        if not g[target]:
            return dist
        frontier = nxt
    return -1


def _astar(grid, width, start, target, sr, sc, er, ec, cap):
    """A* (Manhattan heuristic, Dial buckets, LIFO tie-break toward E).

    Returns the exact distance, -1 if unreachable, or None when aborted
    (expansion cap reached, or f rose more than 384 above the Manhattan
    distance, which marks corridor/trap mazes where BFS wins).  A neighbour
    step changes the heuristic by exactly one, so its f is either the
    current f (stepping toward E) or f + 2 (stepping away).
    """
    h0 = abs(sr - er) + abs(sc - ec)
    # f never passes h0 + 384 (the detour abort below) and neighbours land
    # at f or f + 2, so h0 + 388 buckets cover every push this search makes
    # before it either finishes or aborts; the extend path stays as a guard.
    buckets = [[] for _ in range(h0 + 388)]
    buckets[h0].append(start)
    f = h0
    expansions = 0
    nbuckets = len(buckets)
    bk = buckets
    w = width

    # Phase 1: dict distances, no O(cells) initialisation.
    dist = {start: 0}
    dist_get = dist.get
    g = grid
    while f < nbuckets:
        if f > h0 + 384:
            return None
        bucket = bk[f]
        while bucket:
            p = bucket.pop()
            gv = dist_get(p)
            if gv is None or gv < 0:
                continue  # stale entry, or already closed
            if p == target:
                return gv
            dist[p] = -1
            expansions += 1
            if expansions > cap:
                return None
            if expansions == 8000:
                # Phase 2 below takes over with a flat list; hand it the
                # live buckets, current f and every known distance.
                return _astar_list(grid, width, target, er, ec, cap,
                                   buckets, f, expansions, dist, h0)
            r, c = divmod(p, w)
            ng = gv + 1
            f2 = f + 2
            if f2 >= nbuckets:
                bk.extend([] for _ in range(f2 - nbuckets + 1024))
                nbuckets = len(bk)
            q = p - 1
            if g[q]:
                v = dist_get(q)
                if v is None or v > ng:
                    dist[q] = ng
                    bk[f if c > ec else f2].append(q)
            q = p + 1
            if g[q]:
                v = dist_get(q)
                if v is None or v > ng:
                    dist[q] = ng
                    bk[f if c < ec else f2].append(q)
            q = p - w
            if g[q]:
                v = dist_get(q)
                if v is None or v > ng:
                    dist[q] = ng
                    bk[f if r > er else f2].append(q)
            q = p + w
            if g[q]:
                v = dist_get(q)
                if v is None or v > ng:
                    dist[q] = ng
                    bk[f if r < er else f2].append(q)
        f += 1
    return -1


def _astar_list(grid, width, target, er, ec, cap, buckets, f, expansions,
                dist_dict, h0):
    """A* phase 2: same search, distances in a flat list.

    List encoding: 0 = wall or closed, 1 = open and unseen, otherwise
    g + 2 for a cell whose best known distance is g.
    """
    dist = list(grid)
    for p, gv in dist_dict.items():
        dist[p] = 0 if gv < 0 else gv + 2
    bk = buckets
    nbuckets = len(bk)
    w = width
    d = dist
    while f < nbuckets:
        if f > h0 + 384:
            return None
        bucket = bk[f]
        while bucket:
            p = bucket.pop()
            v = d[p]
            if v <= 1:
                continue
            if p == target:
                return v - 2
            d[p] = 0
            expansions += 1
            if expansions > cap:
                return None
            r, c = divmod(p, w)
            nd = v + 1  # neighbour's g + 2, since v is this cell's g + 2
            f2 = f + 2
            if f2 >= nbuckets:
                bk.extend([] for _ in range(f2 - nbuckets + 1024))
                nbuckets = len(bk)
            q = p - 1
            v = d[q]
            if v == 1 or v > nd:
                d[q] = nd
                bk[f if c > ec else f2].append(q)
            q = p + 1
            v = d[q]
            if v == 1 or v > nd:
                d[q] = nd
                bk[f if c < ec else f2].append(q)
            q = p - w
            v = d[q]
            if v == 1 or v > nd:
                d[q] = nd
                bk[f if r > er else f2].append(q)
            q = p + w
            v = d[q]
            if v == 1 or v > nd:
                d[q] = nd
                bk[f if r < er else f2].append(q)
        f += 1
    return -1


def _bitset_bfs(maze, width, start, target, manhattan):
    """BFS with the grid as one big int, switching to cell BFS if needed.

    Bit p of the mask is byte p of the maze (the binary string is reversed
    before int(..., 2) so positions line up).  ``remaining`` is the set of
    open cells not yet visited; each level expands the frontier by one step
    in all four directions with shifts.  The newline wall column (width =
    columns + 1) stops horizontal steps wrapping between rows, and shifts
    past either end simply fall off the int.
    """
    length = len(maze)
    remaining = int(maze.translate(_TO_BITS)[::-1], 2)
    frontier = 1 << start
    target_bit = 1 << target
    remaining ^= frontier
    dist = 0
    tiny_frontier = max(8, length // 8000)
    while frontier:
        dist += 1
        frontier = ((frontier << 1) | (frontier >> 1)
                    | (frontier << width) | (frontier >> width)) & remaining
        if dist >= manhattan and frontier & target_bit:
            return dist
        remaining ^= frontier
        if not frontier:
            return -1
        if dist & 63 == 0:
            # A frontier that stays tiny means corridors: each further
            # big-int level costs O(cells) to advance a handful of cells,
            # while cell BFS advances them for almost nothing.  A path
            # twisting far past the Manhattan distance is the same story.
            if dist > 96 and frontier.bit_count() <= tiny_frontier:
                break
            if dist > manhattan * 4 + 1024:
                break
    # Continue with cell BFS from exactly this frontier / visited set.
    # ``remaining`` rendered back to per-cell 0/1 bytes is the grid with
    # every visited cell already zeroed.
    bits = format(remaining, "b").zfill(length).encode()[::-1]
    grid = bytearray(width) + bytearray(bits.translate(_BITS_TO_01)) \
        + bytearray(width)
    cells = []
    f = frontier
    while f:
        low = f & -f
        cells.append(low.bit_length() - 1 + width)
        f ^= low
    return _cell_bfs(grid, width, target + width, cells, dist)


def _probe_exit(grid, width, start, target, cap):
    """Flood from E, but only up to ``cap`` cells.

    Returns the distance if S is inside that small region, -1 if the
    region closes without S (E is enclosed: no path), or None if the
    region is bigger than the cap and the real search should decide.
    """
    g = bytearray(grid)
    g[target] = 0
    frontier = [target]
    dist = 0
    seen = 1
    w = width
    while frontier:
        dist += 1
        nxt = []
        append = nxt.append
        for p in frontier:
            q = p - 1
            if g[q]:
                g[q] = 0
                append(q)
            q = p + 1
            if g[q]:
                g[q] = 0
                append(q)
            q = p - w
            if g[q]:
                g[q] = 0
                append(q)
            q = p + w
            if g[q]:
                g[q] = 0
                append(q)
        if not g[start]:
            return dist
        seen += len(nxt)
        if seen > cap:
            return None
        frontier = nxt
    return -1


def solve_maze(maze):
    """Exact shortest-path length for one maze (bytes, rows joined by \\n)."""
    newline = maze.find(b"\n")
    if newline < 0:
        rows = 1
        cols = len(maze)
    else:
        cols = newline
        rows = maze.count(b"\n") + 1
    width = cols + 1  # newline bytes act as a wall column on the right
    start = maze.find(b"S")
    target = maze.find(b"E")
    sr, sc = divmod(start, width)
    er, ec = divmod(target, width)
    manhattan = abs(sr - er) + abs(sc - ec)
    cells = rows * cols

    # Padded 0/1 grid: guard rows of zeros above and below, so steps off
    # the top/bottom edge land on 0 and steps off the sides land on the
    # newline column.  No bounds checks anywhere below.
    grid = bytearray(width) + bytearray(maze.translate(_TO_01)) \
        + bytearray(width)
    start_p = start + width
    target_p = target + width

    if cells <= 4000:
        grid[start_p] = 0
        return _cell_bfs(grid, width, target_p, [start_p], 0)

    probed = _probe_exit(grid, width, start_p, target_p, 2500)
    if probed is not None:
        return probed

    density = maze.count(b"#") / cells
    aspect = max(rows, cols) / min(rows, cols)
    if density <= 0.45:
        # A* first; the cap bounds the waste on mazes where it expands
        # far more than the path length (wide random grids especially).
        cap = max(6000, int(cells * (0.06 if aspect <= 1.8 else 0.03)))
        answer = _astar(grid, width, start_p, target_p,
                        sr + 1, sc, er + 1, ec, cap)
        if answer is not None:
            return answer
        if aspect <= 1.8:
            return _bitset_bfs(maze, width, start, target, manhattan)
    grid[start_p] = 0
    return _cell_bfs(grid, width, target_p, [start_p], 0)


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    name = sorted(os.listdir(in_dir))[0]
    with open(os.path.join(in_dir, name), "rb") as fh:
        data = fh.read()
    answers = [solve_maze(maze) for maze in data.rstrip(b"\n").split(b"\n\n")]
    out_name = name[:-3] + ".out" if name.endswith(".in") else name + ".out"
    with open(os.path.join(out_dir, out_name), "wb") as fh:
        fh.write(("\n".join(map(str, answers)) + "\n").encode())


if __name__ == "__main__":
    main()
