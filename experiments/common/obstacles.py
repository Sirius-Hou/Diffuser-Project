"""
Mid-episode obstacles and the pre-collision check  collides(trajectory, obstacles) -> bool.

The frozen network has no obstacle input (TemporalUnet.forward ignores `cond`), so obstacles live
only in our code and are checked *outside* the network, on the plan it produced.

Scenario rules (proposal / discussion draft section 1):
  * an obstacle covers all or part of one maze cell;
  * it appears at a given control step `t_appear` and then stays fixed;
  * once it appears its position is known exactly (perfect sensing), but the planner is not told in advance;
  * entering it counts as a collision (it is NOT a MuJoCo geom, so the ball is not physically stopped;
    the episode loop decides what to do on contact, by default the episode ends as a failure).

Coordinates are qpos / observation coordinates (see maze_utils: cell (i, j) spans
[i-0.7, i+0.3] x [j-0.7, j+0.3]).  Walls are NOT checked here (discussion draft: "不檢查牆").
"""
from dataclasses import dataclass, field

import numpy as np

from experiments.common import maze_utils as mu


@dataclass
class Obstacle:
    """Axis-aligned box inside one cell.

    `frac` = (u0, u1, v0, v1): the covered part of the cell along axis 0 (row, qpos[0]) and
    axis 1 (column, qpos[1]), as fractions of the cell in [0, 1]. (0, 1, 0, 1) = whole cell.
    """
    cell: tuple
    t_appear: int = 0
    frac: tuple = (0.0, 1.0, 0.0, 1.0)
    name: str = ''
    lo: np.ndarray = field(init=False)
    hi: np.ndarray = field(init=False)

    def __post_init__(self):
        self.cell = tuple(int(c) for c in self.cell)
        u0, u1, v0, v1 = map(float, self.frac)
        assert 0.0 <= u0 < u1 <= 1.0 and 0.0 <= v0 < v1 <= 1.0, f'bad frac {self.frac}'
        base = np.array([self.cell[0] + mu.CELL_LO, self.cell[1] + mu.CELL_LO])
        self.lo = base + np.array([u0, v0])
        self.hi = base + np.array([u1, v1])

    @property
    def full(self):
        return tuple(self.frac) == (0.0, 1.0, 0.0, 1.0)

    def active(self, t):
        return t >= self.t_appear

    def distance(self, xy):
        """Euclidean distance from point(s) [..., 2] to the box (0 inside)."""
        xy = np.asarray(xy, dtype=np.float64)
        d = np.maximum(np.maximum(self.lo - xy, 0.0), xy - self.hi)
        return np.linalg.norm(d, axis=-1)

    def contains(self, xy, inflate=0.0):
        """True where a disc of radius `inflate` centred at xy overlaps the box."""
        d = self.distance(xy)
        return d <= inflate if inflate > 0 else d == 0.0

    def to_dict(self):
        return dict(name=self.name, cell=list(self.cell), t_appear=int(self.t_appear), frac=list(self.frac),
                    lo=self.lo.tolist(), hi=self.hi.tolist())

    @staticmethod
    def from_dict(d):
        return Obstacle(cell=tuple(d['cell']), t_appear=int(d.get('t_appear', 0)),
                        frac=tuple(d.get('frac', (0.0, 1.0, 0.0, 1.0))), name=d.get('name', ''))


def active_obstacles(obstacles, t):
    return [o for o in obstacles if o.active(t)]


def first_collision_index(xys, obstacles, inflate=mu.BALL_RADIUS, start=0):
    """Index (into xys) of the first point whose ball overlaps any obstacle, searching from `start`.
    Consecutive plan points are ~0.03-0.05 apart (< ball radius), so point checks are enough;
    we still check segment midpoints to be safe. Returns None if no collision."""
    xys = np.asarray(xys, dtype=np.float64)[start:, :2]
    if len(xys) == 0 or not obstacles:
        return None
    hit = np.zeros(len(xys), dtype=bool)
    mid = np.zeros(len(xys), dtype=bool)
    mids = 0.5 * (xys[1:] + xys[:-1])
    for o in obstacles:
        hit |= o.contains(xys, inflate)
        if len(mids):
            mid[1:] |= o.contains(mids, inflate)
    idx = np.where(hit | mid)[0]
    return int(idx[0]) + start if len(idx) else None


def collides(xys, obstacles, inflate=mu.BALL_RADIUS, start=0):
    """Team interface  會不會撞(軌跡, 障礙物) -> 是／否 : does the plan from index `start` on hit an obstacle?"""
    return first_collision_index(xys, obstacles, inflate, start) is not None


def collision_points(xys, obstacles, inflate=mu.BALL_RADIUS):
    xys = np.asarray(xys, dtype=np.float64)[:, :2]
    hit = np.zeros(len(xys), dtype=bool)
    for o in obstacles:
        hit |= o.contains(xys, inflate)
    return int(hit.sum())


def blocked_cells(obstacles, maze_arr=None, min_gap=2 * mu.BALL_RADIUS + 0.05):
    """Cells to delete from the A* grid.

    A full-cell obstacle always blocks its cell. A partial one blocks it only if, for some direction
    the corridor runs through the cell, the free strip left beside the box is narrower than `min_gap`
    (ball diameter + margin; cells are 1.0 wide). Travelling along axis 1 needs a gap along axis 0
    (max(u0, 1-u1)) and vice versa. Without `maze_arr` both directions are assumed. Because A* is only
    called after best-of-N failed, being conservative is fine; `min_gap=inf` blocks every obstacle cell."""
    cells = []
    for o in obstacles:
        u0, u1, v0, v1 = o.frac
        gap_for_axis = {1: max(u0, 1.0 - u1), 0: max(v0, 1.0 - v1)}
        if maze_arr is None:
            axes = (0, 1)
        else:
            axes = [a for a in (0, 1) if any(
                mu.is_free(maze_arr, (o.cell[0] + s * (a == 0), o.cell[1] + s * (a == 1))) for s in (-1, 1))]
        if o.full or any(gap_for_axis[a] < min_gap for a in axes):
            cells.append(o.cell)
    return sorted(set(cells))
