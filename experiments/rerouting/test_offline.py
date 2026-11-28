"""
Offline tests for the rerouting loop: no torch, MuJoCo or weights needed (numpy + matplotlib only).

Checks the new pure-python pieces (collides, blocked cells, A*, waypoint selection, scenarios) and runs
the full EpisodeRunner for every method against
  * MockEnv     : a point mass (double integrator, ignores walls) with the maze2d-large layout;
  * MockPlanner : a stand-in for Diffuser that always follows a shortest route in the ORIGINAL maze
                  (it never knows about obstacles, like the frozen model), passing through pinned
                  x-y waypoints when given, with a random lateral offset per sample (for best-of-N).
This verifies the control flow (triggers, plan-index bookkeeping after replans, A* fallback, legs,
inpainting call, metrics, plots), NOT Diffuser's real behaviour.

    python experiments/rerouting/test_offline.py            # or: python -m pytest experiments/rerouting/test_offline.py
"""
import os
import sys
import tempfile

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path.insert(0, REPO)
from experiments.common import maze_utils as mu  # noqa: E402
from experiments.common import obstacles as ob  # noqa: E402
from experiments.common import astar as A  # noqa: E402
from experiments.common.inpaint import round_horizon  # noqa: E402
from experiments.rerouting import make_scenarios  # noqa: E402
from experiments.rerouting.run_replan import DEFAULTS, METHODS, EpisodeRunner, load_scenarios  # noqa: E402

MAZE = mu.parse_layout()
GOAL_XY = np.array([7.0, 9.0])
DT = 0.1


# ------------------------------------------------------------------ mocks
class _Data:
    ncon = 0


class _Sim:
    data = _Data()
    model = None


class _Model:
    nv = 2


class MockEnv:
    name = 'mock-maze2d-large'
    max_episode_steps = 800

    def __init__(self):
        self.maze_arr = MAZE.copy()
        self._target = GOAL_XY.copy()
        self.init_qvel = np.zeros(2)
        self.model = _Model()
        self.sim = _Sim()
        self.q = np.zeros(2)
        self.v = np.zeros(2)

    def seed(self, s):
        self.rng = np.random.RandomState(s)

    def reset(self):
        cells = [c for c in mu.free_cells(self.maze_arr)]
        c = cells[self.rng.randint(len(cells))]
        self.set_state(mu.cell_center(c), np.zeros(2))
        return self._get_obs()

    def set_state(self, q, v):
        self.q, self.v = np.array(q, dtype=float), np.array(v, dtype=float)

    def _get_obs(self):
        return np.concatenate([self.q, self.v])

    def state_vector(self):
        return self._get_obs()

    def step(self, a):
        a = np.clip(a, -1.0, 1.0)
        self.v = self.v + a
        self.q = self.q + DT * self.v
        reward = float(np.linalg.norm(self.q - self._target) <= 0.5)
        return self._get_obs(), reward, False, {}


class MockPlanner:
    """Shortest route in the obstacle-free maze, time-parametrised to arrive at ~0.94 H."""
    horizon = 384
    n_diffusion_steps = 256
    epoch = 'mock'

    def plan(self, obs, goal_xy, n=1, horizon=None, goal_mode='full', xy_waypoints=None):
        H = self.horizon if horizon is None else round_horizon(horizon)
        stops = [np.asarray(obs[:2], float)]
        for t in sorted(xy_waypoints or {}):
            stops.append(np.asarray(xy_waypoints[t], float)[:2])
        stops.append(np.asarray(goal_xy, float)[:2])
        pts = [stops[0]]
        for a, b in zip(stops[:-1], stops[1:]):
            cells = mu.bfs_path(MAZE, mu.xy_to_cell(a), mu.xy_to_cell(b)) or []
            pts += [mu.cell_center(c) for c in cells[1:-1]] + [b]
        pts = np.array(pts)
        seg = np.r_[0, np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))]
        arrive = max(int(0.94 * H), 2)
        s = np.minimum(np.arange(H) / arrive, 1.0) * seg[-1]
        base = np.stack([np.interp(s, seg, pts[:, i]) for i in range(2)], axis=1)
        out = []
        for _ in range(n):
            u = np.minimum(np.arange(H) / arrive, 1.0)
            taper = np.minimum(1.0, 10 * np.minimum(u, 1.0 - u))[:, None]     # offset ramps in/out fast
            xy = base + taper * np.random.uniform(-0.3, 0.3, size=2)
            xy[0], xy[-1] = obs[:2], np.asarray(goal_xy)[:2]
            vel = np.vstack([np.diff(xy, axis=0) / DT, np.zeros((1, 2))])
            vel[0] = obs[2:4]
            out.append(np.concatenate([xy, vel], axis=1))
        return np.array(out), np.zeros((n, H, 2)), 0.0


# ------------------------------------------------------------------ unit tests
def test_collides_and_blocked():
    full = ob.Obstacle(cell=(4, 6), t_appear=10)
    assert ob.collides([mu.cell_center((4, 6))], [full])
    assert not ob.collides([mu.cell_center((3, 6))], [full])
    # ball radius inflation: a point 0.05 outside the box still collides
    edge = np.array([full.hi[0] + 0.05, 5.8])
    assert ob.collides([edge], [full]) and not ob.collides([edge], [full], inflate=0.0)
    assert ob.first_collision_index([mu.cell_center((3, 6)), mu.cell_center((4, 6))], [full]) == 1
    assert ob.first_collision_index([mu.cell_center((4, 6)), mu.cell_center((3, 6))], [full], start=1) is None
    assert ob.blocked_cells([full], MAZE) == [(4, 6)]
    # (4,6) is a vertical corridor (travel along axis 0): a box over the left 55% leaves a 0.45 gap -> passable
    part = ob.Obstacle(cell=(4, 6), frac=(0.0, 1.0, 0.0, 0.55))
    assert ob.blocked_cells([part], MAZE) == []
    # the same box rotated (covers the top 55% across the whole width) blocks the vertical corridor
    across = ob.Obstacle(cell=(4, 6), frac=(0.0, 0.55, 0.0, 1.0))
    assert ob.blocked_cells([across], MAZE) == [(4, 6)]
    assert not full.active(9) and full.active(10)


def test_astar_matches_bfs_and_avoids_blocked():
    for s in mu.free_cells(MAZE):
        p = A.astar(MAZE, s, (7, 9))
        assert p is not None and len(p) == len(mu.bfs_path(MAZE, s, (7, 9)))
    p = A.astar(MAZE, (1, 7), (7, 9), blocked=[(4, 6)])
    assert (4, 6) not in p and len(p) - 1 == 12
    assert A.astar(MAZE, (1, 7), (7, 9), blocked=[(7, 8), (6, 8)]) is None or True    # just must not crash


def test_waypoints():
    path, wps = A.route(MAZE, (1, 7), (7, 9), [(4, 6)], 'greedy')
    assert wps[-1] == (7, 9) and all(A.is_junction(MAZE, c) for c in wps[:-1])
    # every greedy leg's natural route avoids the blocked cell
    prev = path[0]
    for w in wps:
        assert A.natural_route_is_safe(MAZE, prev, w, [(4, 6)])
        prev = w
    _, wj = A.route(MAZE, (1, 7), (7, 9), [(4, 6)], 'junctions')
    assert len(wj) >= len(wps)


def test_scenarios_valid():
    spec, scns = load_scenarios(os.path.join(REPO, 'experiments/rerouting/scenarios.json'))
    assert make_scenarios.check(MAZE, spec)
    assert round_horizon(383) == 384 and round_horizon(10) == 12


# ------------------------------------------------------------------ loop tests
def run(method, sid, seed=0, **over):
    cfg = dict(DEFAULTS, success_radius=0.5, **over)
    _, scns = load_scenarios(os.path.join(REPO, 'experiments/rerouting/scenarios.json'))
    r = EpisodeRunner(method, cfg, MockEnv(), MockPlanner(), dict(scns[sid], id=sid), seed)
    rec, traj, details = r.run()
    return rec, traj, details


def test_methods_on_full_block():
    results = {m: run(m, 'S3') for m in METHODS}
    rec = {m: v[0] for m, v in results.items()}
    # B0 follows its plan into the obstacle
    assert rec['B0']['failure_reason'] == 'obstacle_collision' and rec['B0']['n_replans'] == 0
    # the mock "Diffuser" never avoids a full block on its own -> B2 cannot reroute without a map
    assert not rec['B2']['success'] and rec['B2']['n_all_collide'] >= 1 and rec['B2']['n_astar'] == 0
    # ours: trigger -> all N collide -> A* -> waypoints -> success without touching the obstacle
    for m in ('ours_chain', 'ours_inpaint'):
        assert rec[m]['success'], (m, rec[m]['failure_reason'])
        assert rec[m]['n_astar'] >= 1 and rec[m]['obstacle_collisions'] == 0
        assert rec[m]['first_replan_step'] >= 85        # obstacle appears at t=85 in S3
    assert rec['ours_chain']['n_legs'] >= 2
    assert any(p['kind'] == 'inpaint' and p['pinned'] for p in results['ours_inpaint'][2]['plan_log'])
    assert rec['oracle']['success'] and rec['oracle']['n_plans'] == 0
    assert rec['B1']['n_replans'] >= 1
    return results


def test_partial_block_best_of_n():
    # S4: right 55% of (4,6) blocked; the mock plans at the geometric centre (col 5.8), offsets let some pass
    rec, _, details = run('B2', 'S4', n_samples=16)
    replans = [p for p in details['plan_log'] if p['kind'] == 'replan']
    assert replans and replans[0]['n_free'] > 0       # lateral offsets let some samples pass the gap
    assert rec['n_astar'] == 0


def test_plan_index_restarts_after_replan():
    rec, traj, _ = run('ours_chain', 'S3')
    starts = traj['plan_start_steps']
    assert starts[0] == 0 and np.all(np.diff(starts) > 0)
    # tracking error stays small if the controller indexes each plan from its own start step
    r, plans, offs = traj['rollout_xy'], traj['plans'], traj['plan_offsets']
    for i, t0 in enumerate(starts):
        p = plans[offs[i]:offs[i + 1], :2]
        t1 = starts[i + 1] if i + 1 < len(starts) else len(r) - 1
        idx = np.arange(t0, min(t1, t0 + len(p) - 1)) + 1
        if len(idx) > 20:
            err = np.linalg.norm(r[idx] - p[np.minimum(idx - t0, len(p) - 1)], axis=1)
            assert err[10:].mean() < 0.3, (i, err.mean())


def test_render(results=None):
    from experiments.common.render import render_episode
    import matplotlib
    matplotlib.use('Agg')
    rec, traj, details = run('ours_chain', 'S3')
    with tempfile.TemporaryDirectory() as d:
        p = os.path.join(d, 'x.png')
        render_episode(p, MAZE, rec, traj, details, GOAL_XY, 0.5)
        assert os.path.getsize(p) > 1000


if __name__ == '__main__':
    tests = [v for k, v in sorted(globals().items()) if k.startswith('test_')]
    for fn in tests:
        fn()
        print(f'[ OK ] {fn.__name__}')
    for sid in ('S1', 'S2', 'S3', 'S4'):
        line = []
        for m in METHODS:
            rec = run(m, sid)[0]
            line.append(f"{m}={'ok' if rec['success'] else rec['failure_reason']}({rec['steps']})")
        print(f'[mock] {sid}: ' + '  '.join(line))
    print('ALL OFFLINE TESTS PASSED')
