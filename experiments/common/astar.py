"""
Grid graph, A* and waypoint selection on the maze (team interface
astar(起點格, 終點格, 被擋的格) -> waypoint 清單).

Diffuser only draws paths that look like its training data; it never decides on its own to take a
different corridor. When every best-of-N sample hits the new obstacle we delete the blocked cells from
the free-cell graph of env.maze_arr, run A* to find the other corridor, and hand Diffuser junction
cells along that route as intermediate goals.

Cells are (row, col) = (i, j) into maze_arr, matching observation (x, y) via maze_utils.xy_to_cell.
"""
import heapq
from collections import deque

from experiments.common import maze_utils as mu


def astar(maze_arr, start, goal, blocked=()):
    """Shortest 4-connected cell path start -> goal (inclusive) avoiding walls and `blocked`, or None.
    Manhattan heuristic (admissible on a 4-connected unit grid), deterministic tie-breaking."""
    start, goal = tuple(start), tuple(goal)
    blocked = set(map(tuple, blocked))
    if not mu.is_free(maze_arr, start) or not mu.is_free(maze_arr, goal) or goal in blocked:
        return None

    def h(c):
        return abs(c[0] - goal[0]) + abs(c[1] - goal[1])

    g = {start: 0}
    prev = {start: None}
    heap = [(h(start), 0, start)]
    closed = set()
    while heap:
        _, gc, c = heapq.heappop(heap)
        if c in closed:
            continue
        if c == goal:
            break
        closed.add(c)
        for d in mu.NEIGHBORS4:
            n = (c[0] + d[0], c[1] + d[1])
            if not mu.is_free(maze_arr, n) or n in blocked:
                continue
            ng = gc + 1
            if ng < g.get(n, 1 << 30):
                g[n] = ng
                prev[n] = c
                heapq.heappush(heap, (ng + h(n), ng, n))
    if goal not in prev:
        return None
    path, c = [], goal
    while c is not None:
        path.append(c)
        c = prev[c]
    return path[::-1]


def degree(maze_arr, cell, blocked=()):
    blocked = set(map(tuple, blocked))
    return sum(mu.is_free(maze_arr, (cell[0] + d[0], cell[1] + d[1])) and
               (cell[0] + d[0], cell[1] + d[1]) not in blocked for d in mu.NEIGHBORS4)


def is_junction(maze_arr, cell):
    """路口格: a free cell with >= 3 free neighbours in the original maze (where corridors split)."""
    return degree(maze_arr, cell) >= 3


def is_turn(path, k):
    """Path cell k is a corner (direction changes there)."""
    if k <= 0 or k >= len(path) - 1:
        return False
    a, b, c = path[k - 1], path[k], path[k + 1]
    return (b[0] - a[0], b[1] - a[1]) != (c[0] - b[0], c[1] - b[1])


def bfs_dist(maze_arr, src, blocked=()):
    """Cell -> 4-connected distance from src (walls and `blocked` excluded)."""
    blocked = set(map(tuple, blocked))
    src = tuple(src)
    dist = {src: 0}
    q = deque([src])
    while q:
        c = q.popleft()
        for d in mu.NEIGHBORS4:
            n = (c[0] + d[0], c[1] + d[1])
            if mu.is_free(maze_arr, n) and n not in blocked and n not in dist:
                dist[n] = dist[c] + 1
                q.append(n)
    return dist


def natural_route_is_safe(maze_arr, a, b, blocked, _cache=None):
    """True if EVERY shortest path from a to b in the obstacle-free maze avoids `blocked`.

    The frozen Diffuser imitates the dataset, which roughly follows shortest routes in the original
    maze, so a leg a -> b is only trusted when no shortest a -> b route goes through a blocked cell:
    a blocked c lies on some shortest route iff d(a, c) + d(c, b) == d(a, b)."""
    cache = _cache if _cache is not None else {}

    def dist_from(x):
        if x not in cache:
            cache[x] = bfs_dist(maze_arr, x)
        return cache[x]

    da, db = dist_from(tuple(a)), dist_from(tuple(b))
    if tuple(b) not in da:
        return False
    dab = da[tuple(b)]
    return all(not (c in da and c in db and da[c] + db[c] == dab) for c in map(tuple, blocked))


def select_waypoints(maze_arr, path, blocked, mode='greedy'):
    """Pick waypoint cells along an A* `path` (path[0] = current cell, path[-1] = goal cell).

    The returned list ends with the goal cell; earlier entries are intermediate subgoals.
      'junctions' : every junction cell on the route (literal "路口格當 waypoint"; many short legs).
      'greedy'    : as few junction cells as possible. From the current waypoint, jump to the farthest
                    junction (or the goal) whose natural shortest route from here avoids the blocked cells,
                    so Diffuser's own preference already follows the detour on each leg. Falls back to the
                    farthest safe cell of any kind, then to the next cell, so it always makes progress.
      'turns'     : every corner of the route (for comparison).
    """
    path = [tuple(c) for c in path]
    goal = path[-1]
    if len(path) <= 1:
        return [goal]
    if mode == 'junctions':
        wps = [c for c in path[1:-1] if is_junction(maze_arr, c)]
        return wps + [goal]
    if mode == 'turns':
        wps = [path[k] for k in range(1, len(path) - 1) if is_turn(path, k)]
        return wps + [goal]
    assert mode == 'greedy', f'unknown waypoint mode {mode}'

    cache = {}
    wps, i = [], 0
    while i < len(path) - 1:
        nxt = None
        for prefer_junction in (True, False):
            for j in range(len(path) - 1, i, -1):
                c = path[j]
                if prefer_junction and j != len(path) - 1 and not is_junction(maze_arr, c):
                    continue
                # route i -> j along the A* path must itself be a shortest route (no wiggles) ...
                if bfs_dist_cached(maze_arr, path[i], cache).get(c) != j - i:
                    continue
                # ... and Diffuser's natural choice between them must avoid the obstacle
                if natural_route_is_safe(maze_arr, path[i], c, blocked, cache):
                    nxt = j
                    break
            if nxt is not None:
                break
        if nxt is None:
            nxt = i + 1
        wps.append(path[nxt])
        i = nxt
    return wps


def bfs_dist_cached(maze_arr, src, cache):
    src = tuple(src)
    if src not in cache:
        cache[src] = bfs_dist(maze_arr, src)
    return cache[src]


def route(maze_arr, start_cell, goal_cell, blocked, mode='greedy'):
    """Convenience: A* + waypoint selection. Returns (path or None, waypoint cells)."""
    path = astar(maze_arr, start_cell, goal_cell, blocked)
    if path is None:
        return None, []
    return path, select_waypoints(maze_arr, path, blocked, mode)
