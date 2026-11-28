"""
Rerouting episode loop: frozen Diffuser + mid-episode corridor blockage.

Replaces the original main loop (scripts/plan_maze2d.py: plan once at t == 0, follow sequence[t+1]
forever) with  "check every k steps whether the rest of the plan hits a new obstacle, replan only then".
scripts/plan_maze2d.py and experiments/b0_baseline/ are untouched and remain B0.

Methods (each adds one component; B0 -> B1 -> B2 -> ours is the ablation ladder):
  B0            plan once at t = 0, never replan (follows the plan into the obstacle)
  B1            replan every k steps unconditionally, best-of-N (pick a collision-free sample)
  B2            every k steps check collides(rest of plan); replan only then, best-of-N, no maze map
  ours_chain    B2, and if all N samples collide: A* on the maze grid without the blocked cells,
                junction cells as waypoints, Diffuser plans leg by leg (subgoal chaining)
  ours_inpaint  same, but ONE plan to the goal with the waypoints' x-y pinned mid-horizon (inpainting)
  oracle        no Diffuser: A* on the known map (obstacles included from t = 0) + PD. Reference only

The model, weights, diffusion math, normalizer and config pickles are frozen. Every method starts from
the same N=1, H=384 plan at t = 0 for a given seed (paired comparison).

    bash experiments/common/setup/run.sh python experiments/rerouting/run_replan.py --config experiments/rerouting/configs/smoke.json
    ... --methods B0 B2 ours_chain --scenarios S1 --k 25 --N 8 --seeds 0 1 --set waypoint_mode=junctions
"""
import argparse
import json
import os
import sys
import time

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path.insert(0, REPO)
from experiments.common import maze_utils as mu  # noqa: E402
from experiments.common import obstacles as ob  # noqa: E402
from experiments.common import astar as astar_mod  # noqa: E402
from experiments.common.inpaint import round_horizon  # noqa: E402
from experiments.common.control import set_all_seeds, waypoint_action  # noqa: E402

METHODS = {
    'B0': dict(trigger='never', reroute=None, guide=None),
    'B1': dict(trigger='periodic', reroute=None, guide=None),
    'B2': dict(trigger='predict', reroute=None, guide=None),
    'ours_chain': dict(trigger='predict', reroute='astar', guide='chain'),
    'ours_inpaint': dict(trigger='predict', reroute='astar', guide='inpaint'),
    'oracle': dict(trigger='oracle', reroute=None, guide=None),
}

DEFAULTS = dict(
    check_every=25,             # k: control steps between collision checks (B2/ours) or replans (B1)
    n_samples=8,                # N: best-of-N batch size for replans
    replan_horizon=384,         # H for best-of-N replans (B1/B2/ours); the trained horizon
    check_on_appear=False,      # also check in the step the obstacle appears (else wait for t % k == 0)
    collision_inflate=mu.BALL_RADIUS,
    waypoint_mode='greedy',     # greedy | junctions | turns   (see experiments/common/astar.py)
    blocked_min_gap=float('inf'),   # A* runs only after ALL N samples hit the obstacle, i.e. this planner
                                    # cannot thread the gap: treat every obstacle cell as blocked (doc: best-of-N
                                    # succeeds = partial, all collide = switch corridor). Set 0.25 to let A*
                                    # keep partially blocked cells with a gap > ball diameter.
    leg_steps_per_cell=30.0,    # leg horizon = steps_per_cell * cells / arrival_frac (risk R3; B0 F1)
    arrival_frac=0.94,          # B0 F1: plans reach the goal at ~360 of 384 steps
    leg_h_min=48,
    leg_h_max=384,
    waypoint_radius=0.5,        # leg done when the ball is this close to its waypoint ...
    leg_grace=60,               # ... or this many steps after the leg plan ran out
    leg_end='full',             # how a leg's end waypoint is pinned: 'full' = (x, y, 0, 0) like the original
                                #   (ball slows to a stop at each waypoint, risk R3) | 'xy' = position only
    inpaint_horizon='fixed',    # fixed (384) | scaled (by A* length) for ours_inpaint
    inpaint_window=0,           # pin each waypoint's x-y on steps t_i-w .. t_i+w (0 = single step, as in the doc)
    stop_on_collision=True,     # obstacle is virtual: end the episode at the first entry (failure)
    stop_on_success=True,       # end the episode as soon as the goal is reached (saves replans)
    oracle_kp=10.0,             # tuned on the real sim (no obstacle, 5 starts): all reach the goal, no wall contact
    oracle_kd=1.0,
    oracle_switch_radius=0.4,
)


def load_scenarios(path):
    spec = json.load(open(path))
    return spec, spec['scenarios']


def make_obstacles(scn):
    return [ob.Obstacle.from_dict(dict(o, name=o.get('name', f'obs{i}'))) for i, o in enumerate(scn['obstacles'])]


# --------------------------------------------------------------------------------------------- #
class EpisodeRunner:
    """One episode of one method. Holds the current plan and the plan's start step, so the controller
    tracks plan index (t - plan_t0); after a replan that index restarts from the replan step."""

    def __init__(self, method, cfg, env, planner, scenario, seed):
        self.name = method
        self.m = METHODS[method]
        self.cfg = cfg
        self.env = env
        self.planner = planner
        self.maze = env.maze_arr
        self.scn = scenario
        self.seed = seed
        self.obstacles = make_obstacles(scenario)
        self.events = []
        self.plan_log = []
        self.plans = []              # (t0, plan array) for every plan the agent actually followed
        self.legs = []               # remaining subgoals (chain mode): dicts(xy, cell, is_goal, cells)
        self.route_cells = None      # last A* route (for plots)
        self.plan_time = 0.0
        self.n_plan_calls = 0
        self.n_samples_total = 0
        self.n_replans = 0
        self.n_checks = 0
        self.n_triggers = 0
        self.n_all_collide = 0
        self.n_astar = 0
        self.n_no_route = 0
        self.n_legs = 0

    # ---------------- planning primitives ----------------
    def _sample(self, obs, goal_xy, n, horizon=None, goal_mode='full', xy_waypoints=None):
        H = None if horizon is None or horizon == self.planner.horizon else horizon
        obs_s, _, dt = self.planner.plan(obs, goal_xy, n=n, horizon=H, goal_mode=goal_mode,
                                         xy_waypoints=xy_waypoints)
        self.plan_time += dt
        self.n_plan_calls += 1
        self.n_samples_total += n
        return obs_s, dt

    def _score(self, plan, known):
        """Sort key: collision-free first; among colliding, later first hit; then fewer wall touches."""
        hit = ob.first_collision_index(plan[:, :2], known, self.cfg['collision_inflate'])
        walls = mu.count_points_in_wall(self.maze, plan[:, :2], mu.BALL_RADIUS)
        return (hit is not None, -(hit if hit is not None else 0), walls, mu.path_length(plan[:, :2])), hit

    def _best_of(self, cands, known):
        scored = [self._score(c, known) for c in cands]
        i = min(range(len(cands)), key=lambda j: scored[j][0])
        n_free = sum(s[1] is None for s in scored)
        return cands[i], n_free, scored[i][1]

    def _set_plan(self, plan, t):
        self.plan, self.plan_t0 = plan, t
        self.plans.append((t, plan))

    def _leg_horizon(self, n_cells):
        c = self.cfg
        h = c['leg_steps_per_cell'] * max(n_cells, 1) / c['arrival_frac']
        return round_horizon(min(max(h, c['leg_h_min']), c['leg_h_max']))

    # ---------------- decisions ----------------
    def initial_plan(self, obs):
        plans, dt = self._sample(obs, self.goal, n=1)              # same as B0 (and scripts/plan_maze2d.py)
        self._set_plan(plans[0], 0)
        self.plan_log.append(dict(t=0, kind='initial', H=int(len(plans[0])), N=1, time_s=dt))

    def replan(self, obs, t, reason):
        """best-of-N from the current state; if every sample hits a known obstacle and the method has a
        map, reroute with A* + waypoints. B1/B2 keep the least-bad sample and try again next check."""
        known = ob.active_obstacles(self.obstacles, t)
        self.n_replans += 1
        self.legs = []
        N = self.cfg['n_samples']
        cands, dt = self._sample(obs, self.goal, n=N, horizon=self.cfg['replan_horizon'])
        best, n_free, hit = self._best_of(cands, known)
        entry = dict(t=t, kind='replan', reason=reason, H=int(len(best)), N=N, n_free=n_free, time_s=dt)
        if n_free > 0 or self.m['reroute'] is None:
            if n_free == 0:
                self.n_all_collide += 1
                entry['all_collide'] = True
            self._set_plan(best, t)
            self.plan_log.append(entry)
            return
        # ---- full blockage: every sample collides -> A* on the grid without the blocked cells
        self.n_all_collide += 1
        entry['all_collide'] = True
        self.plan_log.append(entry)
        blocked = ob.blocked_cells(known, self.maze, self.cfg['blocked_min_gap'])
        cur = mu.xy_to_cell(obs[:2])
        self.n_astar += 1
        path, wps = astar_mod.route(self.maze, cur, self.goal_cell, blocked, self.cfg['waypoint_mode'])
        if path is None:
            self.n_no_route += 1
            self.events.append(dict(t=t, type='no_route', blocked=[list(c) for c in blocked]))
            self._set_plan(best, t)
            return
        self.route_cells = path
        self.events.append(dict(t=t, type='astar', blocked=[list(c) for c in blocked],
                                path=[list(map(int, c)) for c in path], waypoints=[list(map(int, c)) for c in wps]))
        idx = {c: k for k, c in enumerate(path)}
        legs, prev = [], 0
        for c in wps:
            is_goal = (c == self.goal_cell)
            legs.append(dict(cell=c, xy=self.goal.copy() if is_goal else mu.cell_center(c),
                             is_goal=is_goal, cells=idx[c] - prev))
            prev = idx[c]
        if self.m['guide'] == 'chain':
            self.legs = legs
            self.plan_leg(obs, t)
        else:
            self.plan_inpaint(obs, t, path, legs)

    def plan_leg(self, obs, t):
        """Subgoal chaining: plan from the current state to the next waypoint (only its ends pinned)."""
        leg = self.legs[0]
        known = ob.active_obstacles(self.obstacles, t)
        H = self._leg_horizon(leg['cells'])
        # the final goal is always pinned like the original (x, y, 0, 0); intermediate leg ends follow `leg_end`
        mode = 'full' if leg['is_goal'] else self.cfg['leg_end']
        N = self.cfg['n_samples']
        cands, dt = self._sample(obs, leg['xy'], n=N, horizon=H, goal_mode=mode)
        best, n_free, _ = self._best_of(cands, known)
        self._set_plan(best, t)
        self.n_legs += 1
        self.plan_log.append(dict(t=t, kind='leg', target_cell=list(map(int, leg['cell'])), is_goal=leg['is_goal'],
                                  H=int(H), N=N, n_free=n_free, time_s=dt))

    def plan_inpaint(self, obs, t, path, legs):
        """One plan to the goal; intermediate waypoints pinned on x-y at times proportional to A* distance."""
        total = max(len(path) - 1, 1)
        H = self.planner.horizon if self.cfg['inpaint_horizon'] == 'fixed' else self._leg_horizon(total)
        xy, k = {}, 0
        for leg in legs[:-1]:
            k += leg['cells']
            ti = int(round(self.cfg['arrival_frac'] * (H - 1) * k / total))
            w = int(self.cfg['inpaint_window'])
            for tj in range(ti - w, ti + w + 1):
                xy[min(max(tj, 1), H - 2)] = leg['xy']
        known = ob.active_obstacles(self.obstacles, t)
        N = self.cfg['n_samples']
        cands, dt = self._sample(obs, self.goal, n=N, horizon=H, xy_waypoints=xy)
        best, n_free, _ = self._best_of(cands, known)
        self._set_plan(best, t)
        self.plan_log.append(dict(t=t, kind='inpaint', H=int(H), N=N, n_free=n_free, time_s=dt,
                                  pinned={int(a): list(map(float, b)) for a, b in xy.items()}))

    # ---------------- controller ----------------
    def action(self, t, state):
        return waypoint_action(self.plan, t - self.plan_t0, state)

    # ---------------- oracle ----------------
    def oracle_setup(self, obs):
        blocked = ob.blocked_cells(self.obstacles, self.maze, min_gap=np.inf)
        cur = mu.xy_to_cell(obs[:2])
        path = astar_mod.astar(self.maze, cur, self.goal_cell, blocked) or \
            astar_mod.astar(self.maze, cur, self.goal_cell, ob.blocked_cells(self.obstacles, self.maze))
        self.route_cells = path
        self.oracle_targets = [mu.cell_center(c) for c in (path[1:] if path else [])] or [self.goal.copy()]
        self.oracle_targets[-1] = self.goal.copy()
        self.oracle_i = 0
        self.plan, self.plan_t0 = np.zeros((0, 4)), 0
        self.events.append(dict(t=0, type='oracle_route', path=[list(map(int, c)) for c in (path or [])]))

    def oracle_action(self, state):
        c = self.cfg
        xy, vel = state[:2], state[2:4]
        while self.oracle_i < len(self.oracle_targets) - 1 and \
                np.linalg.norm(self.oracle_targets[self.oracle_i] - xy) < c['oracle_switch_radius']:
            self.oracle_i += 1
        tgt = self.oracle_targets[self.oracle_i]
        return np.clip(c['oracle_kp'] * (tgt - xy) - c['oracle_kd'] * vel, -1.0, 1.0)

    # ---------------- episode ----------------
    def reset(self):
        env = self.env
        set_all_seeds(self.seed)
        env.seed(self.seed)
        obs = env.reset()
        if self.scn.get('start_cell') is not None:
            # same distribution as d4rl reset_model, but from the scenario's start cell
            qpos = mu.cell_center(tuple(self.scn['start_cell'])) + np.random.uniform(-0.1, 0.1, size=2)
            qvel = env.init_qvel + np.random.randn(env.model.nv) * 0.1
            env.set_state(qpos, qvel)
            obs = env._get_obs()
        self.goal = np.array(env._target, dtype=np.float64)
        self.goal_cell = mu.xy_to_cell(self.goal)
        return obs

    def run(self):
        cfg, env = self.cfg, self.env
        radius = cfg['success_radius']
        t_ep0 = time.perf_counter()
        obs = self.reset()
        start_xy = obs[:2].copy()
        oracle = self.m['trigger'] == 'oracle'
        if oracle:
            self.oracle_setup(obs)
        else:
            self.initial_plan(obs)

        k = cfg['check_every']
        rollout = [obs[:2].copy()]
        contact, total_reward = [], 0.0
        first_success_t = coll_t = None
        appeared = set()
        for t in range(env.max_episode_steps):
            state = env.state_vector().copy()
            known = ob.active_obstacles(self.obstacles, t)
            new = [o for o in known if o.name not in appeared]
            for o in new:
                appeared.add(o.name)
                self.events.append(dict(t=t, type='obstacle_appears', obstacle=o.to_dict()))

            if not oracle:
                trig = self.m['trigger']
                if trig == 'periodic' and t > 0 and t - self.plan_t0 >= k:
                    self.replan(state, t, 'periodic')
                elif trig == 'predict' and known and (t % k == 0 or (new and cfg['check_on_appear'])):
                    self.n_checks += 1
                    hit = ob.first_collision_index(self.plan[:, :2], known, cfg['collision_inflate'],
                                                   start=min(t - self.plan_t0, len(self.plan) - 1))
                    if hit is not None:
                        self.n_triggers += 1
                        self.events.append(dict(t=t, type='collision_predicted', plan_index=int(hit),
                                                steps_ahead=int(hit - (t - self.plan_t0))))
                        self.replan(state, t, 'predicted_collision')
                if self.legs and not self.legs[0]['is_goal']:
                    leg = self.legs[0]
                    done = np.linalg.norm(state[:2] - leg['xy']) <= cfg['waypoint_radius']
                    late = (t - self.plan_t0) >= len(self.plan) - 1 + cfg['leg_grace']
                    if done or late:
                        self.events.append(dict(t=t, type='waypoint_reached' if done else 'waypoint_timeout',
                                                cell=list(map(int, leg['cell']))))
                        self.legs.pop(0)
                        self.plan_leg(state, t)

            action = self.oracle_action(state) if oracle else self.action(t, state)
            obs, reward, terminal, _ = env.step(action)
            total_reward += reward
            xy = obs[:2].copy()
            rollout.append(xy)
            contact.append(mu.wall_contact(env))
            known = ob.active_obstacles(self.obstacles, t + 1)
            if coll_t is None and any(o.contains(xy, mu.BALL_RADIUS) for o in known):
                coll_t = t + 1
                self.events.append(dict(t=t + 1, type='obstacle_collision', xy=xy.tolist()))
                if cfg['stop_on_collision']:
                    break
            if first_success_t is None and coll_t is None and np.linalg.norm(xy - self.goal) <= radius:
                first_success_t = t + 1
                if cfg['stop_on_success']:
                    break
            if terminal:
                break
        episode_time = time.perf_counter() - t_ep0
        return self.record(start_xy, np.array(rollout), np.array(contact, dtype=bool), total_reward,
                           first_success_t, coll_t, episode_time)

    # ---------------- metrics ----------------
    def record(self, start_xy, rollout, contact, total_reward, first_success_t, coll_t, episode_time):
        maze, cfg, goal = self.maze, self.cfg, self.goal
        dists = np.linalg.norm(rollout - goal, axis=1)
        success = first_success_t is not None
        start_cell = mu.xy_to_cell(start_xy)
        blocked_all = ob.blocked_cells(self.obstacles, maze, np.inf)
        shortest = mu.bfs_path(maze, start_cell, self.goal_cell)
        detour = mu.bfs_path(maze, start_cell, self.goal_cell, blocked=blocked_all)
        stalled = len(rollout) > 101 and mu.path_length(rollout[-101:]) < 0.1
        late_contact = bool(contact[-100:].any()) if len(contact) else False
        last_plan = self.plan if len(self.plan) else np.zeros((1, 4))
        if success:
            reason = ''
        elif coll_t is not None:
            reason = 'obstacle_collision'
        elif self.n_no_route:
            reason = 'no_route'
        elif stalled and late_contact:
            reason = 'stuck_on_wall'
        elif stalled:
            reason = 'stalled_off_goal'
        else:
            reason = 'timeout_still_moving'
        times = [p['time_s'] for p in self.plan_log]
        replan_steps = [p['t'] for p in self.plan_log if p['kind'] != 'initial']
        obs_dicts = [o.to_dict() for o in self.obstacles]
        rec = dict(
            method=self.name, env=self.env.name, seed=self.seed, scenario=self.scn['id'],
            obstacle=';'.join(f"{o.cell[0]},{o.cell[1]}@{o.t_appear}{'' if o.full else 'p'}" for o in self.obstacles),
            start_x=float(start_xy[0]), start_y=float(start_xy[1]),
            start_cell=f'{start_cell[0]},{start_cell[1]}', goal_cell=f'{self.goal_cell[0]},{self.goal_cell[1]}',
            start_goal_euclid=float(np.linalg.norm(start_xy - goal)),
            shortest_path_cells=len(shortest) - 1 if shortest else None,
            detour_path_cells=len(detour) - 1 if detour else None,
            # outcome (proposal: success = within 0.5 of the goal in 800 steps without obstacle collision)
            success=bool(success), first_success_step=first_success_t,
            final_dist_to_goal=float(dists[-1]), min_dist_to_goal=float(dists.min()),
            reached_goal_ignoring_collision=bool(dists.min() <= cfg['success_radius']),
            steps=len(rollout) - 1,
            d4rl_return=float(total_reward),
            # cost
            planning_time_s=float(self.plan_time), planning_time_max_s=float(max(times) if times else 0.0),
            n_plans=self.n_plan_calls, n_samples=self.n_samples_total, n_replans=self.n_replans,
            n_checks=self.n_checks, n_triggers=self.n_triggers, n_all_collide=self.n_all_collide,
            n_astar=self.n_astar, n_no_route=self.n_no_route, n_legs=self.n_legs,
            first_replan_step=replan_steps[0] if replan_steps else None,
            episode_time_s=float(episode_time),
            # path
            path_length=mu.path_length(rollout),
            path_length_to_success=mu.path_length(rollout[:first_success_t + 1]) if success else None,
            exec_cells_visited=len(mu.cell_sequence(rollout)),
            # contacts
            wall_contact_steps=int(contact.sum()), wall_contact_events=mu.contact_events(contact),
            obstacle_collisions=int(coll_t is not None), obstacle_collision_step=coll_t,
            last_plan_wall_points=mu.count_points_in_wall(maze, last_plan[:, :2]),
            stalled_last100=bool(stalled),
            failure_reason=reason,
            # config echo (so concatenated CSVs stay self-describing)
            k=cfg['check_every'], N=cfg['n_samples'], waypoint_mode=cfg['waypoint_mode'],
            diffusion_epoch=getattr(self.planner, 'epoch', None),
        )
        offsets = np.cumsum([0] + [len(p) for _, p in self.plans])
        traj = dict(
            rollout_xy=rollout, contact=contact,
            plans=np.concatenate([p for _, p in self.plans]) if self.plans else np.zeros((0, 4)),
            plan_offsets=offsets, plan_start_steps=np.array([t for t, _ in self.plans], dtype=np.int64),
            route_cells=np.array(self.route_cells if self.route_cells else np.zeros((0, 2)), dtype=np.int64),
        )
        details = dict(events=self.events, plan_log=self.plan_log, obstacles=obs_dicts)
        return rec, traj, details


# --------------------------------------------------------------------------------------------- #
def parse_value(v):
    try:
        return json.loads(v)
    except json.JSONDecodeError:
        return v


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', required=True)
    ap.add_argument('--methods', nargs='*', choices=list(METHODS))
    ap.add_argument('--scenarios', nargs='*', help='scenario ids from the scenario file')
    ap.add_argument('--seeds', type=int, nargs='*')
    ap.add_argument('--k', type=int, help='check / replan period (overrides check_every)')
    ap.add_argument('--N', type=int, help='best-of-N batch size (overrides n_samples)')
    ap.add_argument('--set', nargs='*', default=[], metavar='KEY=VALUE', help='override any config key')
    ap.add_argument('--out')
    ap.add_argument('--tag', default='')
    ap.add_argument('--no_png', action='store_true')
    args = ap.parse_args()

    cfg = dict(DEFAULTS)
    cfg.update(json.load(open(args.config)))
    for kv in args.set:
        key, val = kv.split('=', 1)
        assert key in cfg, f'unknown config key {key!r} (known: {sorted(cfg)})'   # like utils/setup add_extras
        cfg[key] = parse_value(val)
    if args.k is not None:
        cfg['check_every'] = args.k
    if args.N is not None:
        cfg['n_samples'] = args.N
    methods = args.methods or cfg['methods']
    spec, scenarios = load_scenarios(os.path.join(REPO, cfg['scenario_file']))
    scn_ids = args.scenarios or cfg.get('scenarios') or list(scenarios)
    seeds = args.seeds or cfg.get('seeds') or list(range(cfg['seed_start'], cfg['seed_start'] + cfg['n_episodes']))
    out = os.path.join(REPO, args.out or cfg['out'])
    os.makedirs(os.path.join(out, 'episodes'), exist_ok=True)
    save_png = cfg.get('save_png', True) and not args.no_png
    if save_png:
        import matplotlib
        matplotlib.use('Agg')

    from experiments.common.planner import FrozenDiffuserPlanner, load_env
    from experiments.b0_baseline.run_b0 import git_commit
    t0 = time.perf_counter()
    needs_model = any(m != 'oracle' for m in methods)
    planner = FrozenDiffuserPlanner(cfg['env'], cfg['diffusion_loadpath'], cfg['diffusion_epoch'], cfg['device'],
                                    threads=cfg.get('torch_threads', 0)) if needs_model else None
    env = load_env(cfg['env'])
    assert np.array_equal(env.maze_arr, mu.parse_layout()) or cfg['env'] != 'maze2d-large-v1', \
        'env.maze_arr differs from maze_utils.LARGE_MAZE_LAYOUT; scenarios were built on the latter'
    print(f"[replan] methods={methods} scenarios={scn_ids} seeds={seeds} k={cfg['check_every']} "
          f"N={cfg['n_samples']}", flush=True)

    meta = dict(config=cfg, config_path=os.path.relpath(os.path.abspath(args.config), REPO),
                methods=methods, scenarios={s: scenarios[s] for s in scn_ids}, seeds=seeds,
                git_commit=git_commit(), started=time.strftime('%Y-%m-%d %H:%M:%S'),
                python=sys.version.split()[0], max_episode_steps=env.max_episode_steps,
                target=list(map(float, env._target)), **(planner.meta() if planner else {}))
    with open(os.path.join(out, f'run_meta{args.tag}.json'), 'w') as f:
        json.dump(meta, f, indent=2)

    for sid in scn_ids:
        scn = dict(scenarios[sid], id=sid)
        for method in methods:
            for seed in seeds:
                runner = EpisodeRunner(method, cfg, env, planner, scn, seed)
                rec, traj, details = runner.run()
                stem = os.path.join(out, 'episodes', f'{sid}_{method}_seed{seed:03d}{args.tag}')
                with open(stem + '.json', 'w') as f:
                    json.dump(dict(rec, **details), f, indent=2, default=float)
                np.savez_compressed(stem + '.npz', **traj)
                if save_png:
                    from experiments.common.render import render_episode
                    render_episode(stem + '.png', env.maze_arr, rec, traj, details, runner.goal,
                                   cfg['success_radius'])
                print(f"[replan] {sid} {method:12s} seed {seed:3d} | success={rec['success']!s:5} "
                      f"| steps={rec['steps']:3d} | replans={rec['n_replans']} astar={rec['n_astar']} "
                      f"legs={rec['n_legs']} | plan {rec['planning_time_s']:.1f}s | {rec['failure_reason']}",
                      flush=True)
    print(f'[replan] done in {time.perf_counter() - t0:.1f}s -> {os.path.relpath(out, REPO)}', flush=True)


if __name__ == '__main__':
    main()
