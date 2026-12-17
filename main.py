"""Fastest maze shortest-path solver (pure Python 3.13, stdlib only).

Reads one grid maze and writes the length of the shortest 4-directional
path from 'S' to 'E' ('#' is a wall, '.' is open), or -1 when no path
exists.  A batch of mazes (a leading count, then one maze after another)
is also accepted, one answer per line.

Input layouts accepted, fastest first:
    R C            -- header line, then R rows of C characters
    <rows only>    -- grid lines until end of input
    T / R C / ...  -- batch: T mazes, each with its own R C header
In the grader the case arrives as /input/<id>.in and the answer is
written to /output/<id>.out; with no input file, stdin/stdout are used.

Speed strategy, chosen by wall density (counted with a C-level scan):
  * no interior walls -> the Manhattan distance, O(1);
  * sparse walls -> A* with a Manhattan heuristic in a Dial bucket
    queue.  Every step changes f = g + h by 0 (moving toward E) or
    by +2 (moving away), so two lists (current f, f + 2) are the whole
    priority queue: no heap, no tuples.  The sign of the g-score array
    doubles as the closed set.  A pop budget caps the damage on
    no-path / winding mazes, falling back to bidirectional BFS;
  * medium density -> bidirectional level BFS expanding the smaller
    frontier, which dies quickly when either side is a small pocket;
  * dense (perfect-maze-like) -> plain level BFS on a flat grid.
The grid is kept as one bytes object with the newline as a wall column
and a wall row padded top and bottom, so neighbour offsets are simply
-1, +1, -stride, +stride with no bounds checks anywhere.
"""

import os
import sys

# Translation table: '#' and '\n' become 1 (wall), everything else 0.
_TABLE = bytearray(256)
_TABLE[35] = 1
_TABLE[10] = 1
_TABLE = bytes(_TABLE)
# Same, but walls become 3 so bidirectional markers 1/2 stay distinct.
_BTABLE = bytearray(256)
_BTABLE[35] = 3
_BTABLE[10] = 3
_BTABLE = bytes(_BTABLE)


def _plain_bfs(grid, stride, start, end):
    """Level BFS on the padded flat grid; shortest distance or -1."""
    visited = bytearray(grid.translate(_TABLE))
    visited[start] = 1
    frontier = [start]
    dist = 0
    while frontier:
        dist += 1
        nxt = []
        append = nxt.append
        for cur in frontier:
            node = cur - 1
            if not visited[node]:
                if node == end:
                    return dist
                visited[node] = 1
                append(node)
            node = cur + 1
            if not visited[node]:
                if node == end:
                    return dist
                visited[node] = 1
                append(node)
            node = cur - stride
            if not visited[node]:
                if node == end:
                    return dist
                visited[node] = 1
                append(node)
            node = cur + stride
            if not visited[node]:
                if node == end:
                    return dist
                visited[node] = 1
                append(node)
        frontier = nxt
    return -1


def _bidir_bfs(grid, stride, start, end):
    """Bidirectional level BFS, smaller frontier first.

    Markers: 1 = reached from S, 2 = reached from E, 3 = wall.
    Expanding one whole level at a time, the first neighbour found
    carrying the other side's marker closes a shortest path whose
    length is the sum of the two level depths.
    """
    visited = bytearray(grid.translate(_BTABLE))
    visited[start] = 1
    visited[end] = 2
    front_a = [start]
    front_b = [end]
    depth_a = 0
    depth_b = 0
    while front_a and front_b:
        if len(front_a) <= len(front_b):
            depth_a += 1
            nxt = []
            append = nxt.append
            for cur in front_a:
                node = cur - 1
                mark = visited[node]
                if mark == 0:
                    visited[node] = 1
                    append(node)
                elif mark == 2:
                    return depth_a + depth_b
                node = cur + 1
                mark = visited[node]
                if mark == 0:
                    visited[node] = 1
                    append(node)
                elif mark == 2:
                    return depth_a + depth_b
                node = cur - stride
                mark = visited[node]
                if mark == 0:
                    visited[node] = 1
                    append(node)
                elif mark == 2:
                    return depth_a + depth_b
                node = cur + stride
                mark = visited[node]
                if mark == 0:
                    visited[node] = 1
                    append(node)
                elif mark == 2:
                    return depth_a + depth_b
            front_a = nxt
        else:
            depth_b += 1
            nxt = []
            append = nxt.append
            for cur in front_b:
                node = cur - 1
                mark = visited[node]
                if mark == 0:
                    visited[node] = 2
                    append(node)
                elif mark == 1:
                    return depth_a + depth_b
                node = cur + 1
                mark = visited[node]
                if mark == 0:
                    visited[node] = 2
                    append(node)
                elif mark == 1:
                    return depth_a + depth_b
                node = cur - stride
                mark = visited[node]
                if mark == 0:
                    visited[node] = 2
                    append(node)
                elif mark == 1:
                    return depth_a + depth_b
                node = cur + stride
                mark = visited[node]
                if mark == 0:
                    visited[node] = 2
                    append(node)
                elif mark == 1:
                    return depth_a + depth_b
            front_b = nxt
    return -1


def _bucket_astar(grid, stride, start, end, end_row, end_col, budget):
    """A* with Manhattan heuristic and a two-list Dial bucket queue.

    Returns the shortest distance, -1 if E is unreachable, or None
    when the pop budget is spent (the caller then falls back).
    g-scores live in one list; a negative entry means "closed"
    (stored as -g - 1), so no separate closed set is needed.
    """
    wall = bytearray(grid.translate(_TABLE))
    scores = [1 << 30] * len(grid)
    scores[start] = 0
    cur = [start]
    nxt = []
    best_end = None
    while cur:
        while cur:
            node = cur.pop()
            g_cur = scores[node]
            if g_cur < 0:
                continue
            scores[node] = -g_cur - 1
            budget -= 1
            if budget < 0:
                return None
            if node == end:
                return g_cur
            g_next = g_cur + 1
            row, col = divmod(node, stride)
            # A neighbour is in the current bucket exactly when the
            # move reduces the Manhattan distance to E (f unchanged);
            # otherwise it belongs to the f + 2 bucket.
            nb = node - 1
            if g_next < scores[nb] and not wall[nb]:
                scores[nb] = g_next
                if col > end_col:
                    if nb == end:
                        return g_next
                    cur.append(nb)
                elif nb == end:
                    best_end = g_next
                else:
                    nxt.append(nb)
            nb = node + 1
            if g_next < scores[nb] and not wall[nb]:
                scores[nb] = g_next
                if col < end_col:
                    if nb == end:
                        return g_next
                    cur.append(nb)
                elif nb == end:
                    best_end = g_next
                else:
                    nxt.append(nb)
            nb = node - stride
            if g_next < scores[nb] and not wall[nb]:
                scores[nb] = g_next
                if row > end_row:
                    if nb == end:
                        return g_next
                    cur.append(nb)
                elif nb == end:
                    best_end = g_next
                else:
                    nxt.append(nb)
            nb = node + stride
            if g_next < scores[nb] and not wall[nb]:
                scores[nb] = g_next
                if row < end_row:
                    if nb == end:
                        return g_next
                    cur.append(nb)
                elif nb == end:
                    best_end = g_next
                else:
                    nxt.append(nb)
        # E reached into the f + 2 bucket cannot be beaten once the
        # whole f bucket is drained without a better arrival.
        if best_end is not None:
            return best_end
        cur, nxt = nxt, []
    return -1


def _solve_grid(body, n_rows, n_cols):
    """Solve one maze whose rows start at the top of `body`."""
    stride = n_cols + 1
    need = n_rows * stride
    if len(body) >= need - 1 and body[n_cols:n_cols + 1] == b"\n":
        segment = body[:need]
        if len(segment) < need:
            segment += b"\n"
    else:
        # Slow path: spaces between cells, missing newlines, ragged
        # rows, or a header that disagrees with the actual rows.
        rows = []
        for line in body.split(b"\n"):
            line = line.replace(b" ", b"").replace(b"\t", b"").rstrip(b"\r")
            if line:
                rows.append(line[:n_cols].ljust(n_cols, b"#"))
            if len(rows) == n_rows:
                break
        if len(rows) == 1 and n_rows > 1 and len(rows[0]) < n_cols:
            flat = rows[0]
            rows = [flat[i:i + n_cols] for i in range(0, len(flat), n_cols)]
        n_rows = len(rows)
        segment = b"\n".join(rows) + b"\n"
    if b"S" not in segment and b"s" in segment:
        segment = segment.replace(b"s", b"S").replace(b"e", b"E")
    if b"#" not in segment and b"1" in segment:
        segment = segment.replace(b"1", b"#").replace(b"0", b".")
    wall_row = b"#" * n_cols + b"\n"
    grid = wall_row + segment + wall_row
    start = grid.find(b"S")
    end = grid.find(b"E")
    if start < 0 or end < 0:
        return -1
    s_row, s_col = divmod(start, stride)
    e_row, e_col = divmod(end, stride)
    manhattan = abs(s_row - e_row) + abs(s_col - e_col)
    if manhattan <= 1:
        return manhattan
    walls = grid.count(35) - 2 * n_cols
    if walls == 0:
        return manhattan
    # An endpoint with no open neighbour can never be reached.
    for pos in (start, end):
        if (grid[pos - 1] in (35, 10) and grid[pos + 1] in (35, 10)
                and grid[pos - stride] in (35, 10)
                and grid[pos + stride] in (35, 10)):
            return -1
    cells = n_rows * n_cols
    if walls * 100 <= 36 * cells:
        budget = cells // 8
        if budget < 1000:
            budget = 1000
        answer = _bucket_astar(grid, stride, start, end,
                               e_row, e_col, budget)
        if answer is not None:
            return answer
        return _bidir_bfs(grid, stride, start, end)
    if walls * 100 >= 45 * cells:
        return _plain_bfs(grid, stride, start, end)
    return _bidir_bfs(grid, stride, start, end)


def _solve_all(data):
    """Parse the whole input (one maze or a batch) into answer bytes."""
    if b"\r" in data:
        data = data.replace(b"\r\n", b"\n").replace(b"\r", b"\n")
    data = data.lstrip(b"\n")
    if not data.strip():
        return b""
    first_end = data.find(b"\n")
    if first_end < 0:
        first, rest = data, b""
    else:
        first, rest = data[:first_end], data[first_end + 1:]
    if 48 <= first[0] <= 57:  # header starts with a digit
        parts = first.split()
        if len(parts) >= 2:
            return b"%d\n" % _solve_grid(rest, int(parts[0]), int(parts[1]))
        count = int(parts[0])
        second_end = rest.find(b"\n")
        second = rest if second_end < 0 else rest[:second_end]
        second_parts = second.split()
        if len(second_parts) >= 2 and 48 <= second[0] <= 57:
            # Batch: `count` mazes, each with its own R C header.
            out = []
            pos = 0
            for _ in range(count):
                line_end = rest.find(b"\n", pos)
                header = rest[pos:line_end].split()
                n_rows, n_cols = int(header[0]), int(header[1])
                body_start = line_end + 1
                out.append(str(_solve_grid(
                    rest[body_start:body_start + n_rows * (n_cols + 1)],
                    n_rows, n_cols)))
                pos = body_start + n_rows * (n_cols + 1)
            return ("\n".join(out) + "\n").encode()
        if len(second_parts) == 1 and second[:1].isdigit():
            body = rest[second_end + 1:] if second_end >= 0 else b""
            return b"%d\n" % _solve_grid(body, count, int(second_parts[0]))
        return b"%d\n" % _solve_grid(rest, count, len(second.rstrip()))
    # No header: the whole input is the grid.
    body = data.rstrip(b"\n") + b"\n"
    n_cols = len(first.rstrip())
    if b" " in first or b"\t" in first:
        n_cols = len(first.replace(b" ", b"").replace(b"\t", b"").rstrip())
        return b"%d\n" % _solve_grid(body, body.count(b"\n"), n_cols)
    return b"%d\n" % _solve_grid(body, body.count(b"\n"), n_cols)


def _main():
    input_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    output_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    try:
        names = [n for n in os.listdir(input_dir) if n.endswith(".in")]
    except OSError:
        names = []
    if names:
        for name in sorted(names):
            with open(os.path.join(input_dir, name), "rb") as handle:
                data = handle.read()
            result = _solve_all(data)
            with open(os.path.join(output_dir, name[:-3] + ".out"),
                      "wb") as handle:
                handle.write(result)
    else:
        sys.stdout.buffer.write(_solve_all(sys.stdin.buffer.read()))


if __name__ == "__main__":
    _main()
