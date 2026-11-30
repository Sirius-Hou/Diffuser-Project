"""
P1 (location control) and P2 (noised-detour start past the budget). Design and rules: PROTOCOL.md.

    bash experiments/common/setup/run.sh python experiments/ken_diagnostics/run_new.py --exp p1 --part 0 3 --threads 5

One JSON per scenario in results/<exp>/; finished scenarios are skipped, so a run can be resumed.
"""
import argparse
import collections
import json
import os
import random
import sys

import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path[:0] = [REPO, os.path.join(REPO, 'experiments/blocked/diag')]
from diffuser.models.helpers import apply_conditioning  # noqa: E402
from experiments.common import maze_utils as mu  # noqa: E402
from experiments.common import obstacles as ob  # noqa: E402
from experiments.common.planner import FrozenDiffuserPlanner, load_env, set_all_seeds, waypoint_action  # noqa: E402
import budget_sampling as B  # noqa: E402
from denoise_probe import point_at, polyline  # noqa: E402

BUDGET = os.path.join(REPO, 'experiments/blocked/results/diag/budget')
WIN, STRIDE = 384, 192
N_P2, KS, LENGTHS = 16, (64, 128, 192), (384, 576)


def published():
    return [dict(s, exp=e) for e in ('e1', 'e1r')
            for s in json.load(open(os.path.join(BUDGET, e, 'scenarios.json')))['scenarios']]


def p1_scenarios(maze):
    used = {(tuple(s['A']), tuple(s['G'])) for s in published()}
    by = collections.defaultdict(list)
    for c in B.e1_candidates(maze):
        if 2 <= c['extra'] <= 4:
            by[tuple(c['b']), 'S' if c['total'] <= 13 else 'L' if c['total'] >= 17 else 'M'].append(c)
    cells = sorted({b for b, _ in list(by) if len(by[b, 'S']) >= 8 and len(by[b, 'L']) >= 14})
    rng, out = random.Random(20261130), []
    for b in cells:
        for g in 'SML':
            mine = sorted((c for c in by[b, g] if (tuple(c['A']), tuple(c['G'])) not in used),
                          key=lambda c: (c['A'], c['G']))
            for c in rng.sample(mine, min(2, len(mine))):
                out.append(dict(c, id=f'p1_{len(out):02d}', group=g))
    return out


def execute(env, plan, obstacle, start, goal):
    env.reset()
    env.set_state(np.array(start, dtype=float), np.zeros(2))
    for t in range(800):
        env.step(waypoint_action(plan, t, env.state_vector().copy()))
        xy = env.state_vector()[:2]
        if ob.ball_hits(xy, obstacle):
            return dict(exec='hit', steps=t + 1)
        if np.linalg.norm(xy - goal) <= 0.5:
            return dict(exec='success', steps=t + 1)
    return dict(exec='timeout', steps=800)


def warm_start(planner, x0, cond, k):
    """Noise x0 [n, L, D] to k steps left, then denoise. L > 384: overlapping windows (Alec's stitch, end mode x0)."""
    dif, A = planner.diffusion, planner.diffusion.action_dim
    n, L, _ = x0.shape
    starts = list(range(0, L - WIN + 1, STRIDE))
    w = torch.ones(WIN)
    w[0] = w[-1] = 1e-3
    wsum = torch.zeros(L)
    for s in starts:
        wsum[s:s + WIN] += w
    x, prev = apply_conditioning(dif.q_sample(x0, torch.full((n,), k - 1, dtype=torch.long)), cond, A), None
    with torch.no_grad():
        for i in reversed(range(k)):
            t = torch.full((n,), i, dtype=torch.long)
            acc = torch.zeros_like(x)
            for s in starts:
                xw = x[:, s:s + WIN].clone()
                if prev is not None and s > 0:
                    xw[:, 0, A:] = prev[:, s, A:]
                if prev is not None and s + WIN < L:
                    xw[:, -1, A:] = prev[:, s + WIN - 1, A:]
                out = dif.predict_start_from_noise(xw, t=t, noise=dif.model(xw, cond, t)).clamp(-1., 1.)
                acc[:, s:s + WIN] += w[None, :, None] * out
            prev = acc / wsum[None, :, None]
            mean, _, logvar = dif.q_posterior(x_start=prev, x_t=x, t=t)
            noise = torch.randn_like(x)
            x = apply_conditioning(mean + float(i > 0) * (0.5 * logvar).exp() * noise, cond, A)
    return x


def run_p2(planner, env, maze, s, idx):
    norm, A = planner.policy.normalizer, planner.diffusion.action_dim
    a, g, b = mu.cell_center(tuple(s['A'])), mu.cell_center(tuple(s['G'])), tuple(s['b'])
    obst = ob.Obstacle.full(b)
    pts, cum = polyline([tuple(c) for c in mu.bfs_path(maze, tuple(s['A']), tuple(s['G']), [b])])
    arms = {}
    for L in LENGTHS:
        ref = np.array([point_at(pts, cum, min(t / (L - 25), 1.0) * cum[-1]) for t in range(L)])
        obs = np.c_[ref, np.r_[np.diff(ref, axis=0), np.zeros((1, 2))] / env.dt]
        arms[f'L{L}_ref'] = [dict(B.score(maze, obs, obst, b, 0.05), **execute(env, obs, obst, a, g))]
        x0 = np.concatenate([norm.normalize(np.zeros((L, A)), 'actions'), norm.normalize(obs, 'observations')], -1)
        x0 = torch.tensor(x0, dtype=torch.float32)[None].repeat(N_P2, 1, 1)
        cond = planner.policy._format_conditions({0: np.r_[a, 0., 0.], L - 1: np.r_[g, 0., 0.]}, N_P2)
        for k_i, k in enumerate(KS):
            set_all_seeds(980000 + 1000 * idx + 10 * k_i + int(L == 576))
            plans = norm.unnormalize(warm_start(planner, x0, cond, k)[..., A:].numpy(), 'observations')
            rec = [dict(B.score(maze, p, obst, b, 0.05), **execute(env, p, obst, a, g)) for p in plans]
            arms[f'L{L}_k{k}'] = rec
            print(f"[p2] {s['id']} L{L} k{k} valid {sum(r['valid'] for r in rec)} "
                  f"success {sum(r['exec'] == 'success' for r in rec)} /{len(rec)}", flush=True)
    return dict(arms=arms)


def run_p1(planner, s, idx):
    set_all_seeds(970000 + 1000 * idx)
    obst, rec = ob.Obstacle.full(tuple(s['b'])), []
    for _ in range(2):
        plans, _, _ = planner.plan(np.r_[mu.cell_center(tuple(s['A'])), 0., 0.], mu.cell_center(tuple(s['G'])),
                                   n=16, horizon=384)
        rec += [B.score(planner_maze, p, obst, tuple(s['b']), 0.05) for p in plans]
    print(f"[p1] {s['id']} {s['group']} b {s['b']} total {s['total']} valid {sum(r['valid'] for r in rec)}/32", flush=True)
    return dict(samples=rec)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--exp', choices=['p1', 'p2'], required=True)
    ap.add_argument('--part', type=int, nargs=2, default=(0, 1), help='worker index and number of workers')
    ap.add_argument('--threads', type=int, default=0)
    ap.add_argument('--out', default=os.path.join(HERE, 'results'))
    ap.add_argument('--list', action='store_true')
    args = ap.parse_args()
    env = load_env('maze2d-large-v1')
    env.seed(0)
    env.reset()
    planner_maze = env.maze_arr
    scen = p1_scenarios(planner_maze) if args.exp == 'p1' else [s for s in published() if s['group'].startswith('L')]
    if args.list:
        for s in scen:
            print(s['id'], s['group'], s['A'], s['G'], s['b'], s['total'], s['extra'])
        sys.exit()
    out = os.path.join(args.out, args.exp)
    os.makedirs(out, exist_ok=True)
    planner = FrozenDiffuserPlanner('maze2d-large-v1', 'diffusion/H384_T256', 'latest', 'cpu', threads=args.threads)
    for i, s in enumerate(scen):
        dst = os.path.join(out, s['id'] + '.json')
        if i % args.part[1] != args.part[0] or os.path.exists(dst):
            continue
        res = run_p1(planner, s, i) if args.exp == 'p1' else run_p2(planner, env, planner_maze, s, i)
        with open(dst, 'w') as f:
            json.dump(dict(s, **res), f)
