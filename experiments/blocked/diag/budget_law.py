"""
Budget law across horizons (item 7, local branch alec/report/ieee, 2026-11-28; rules in PREREGISTRATION_ext.md).

Hypothesis: a frozen Diffuser trained on H-step windows plans paths whose length is set by the data, about
v * H cells (v = typical distance the ball moves per step in that dataset), so routes much longer than v * H
cannot be drawn in one plan. The three pretrained maze2d models have different H (U-Maze 128, Medium 256,
Large 384), so the law predicts each model's limit from its own data before the model is sampled.

  --mode windows  : data only. Median step length v and the arc length of every H-step training window
                    (stride 25), per maze; prediction v * H.
  --mode sample   : ball at rest at the centre of A, goal G (inpainted at rest), no obstacle. For every BFS
                    distance d, up to --pairs (A, G) pairs, --n samples each. A plan is intact if it has at most
                    5 points inside walls and no jump of 0.5 or more (as the time-budget E0 experiment).
  --mode summarize: per maze and distance: intact share, median plan arc length; the checks of the
                    pre-registration.

    bash experiments/common/setup/run_mac.sh python experiments/blocked/diag/budget_law.py --mode windows
    bash experiments/common/setup/run_mac.sh python experiments/blocked/diag/budget_law.py --mode sample --device mps
    python3 experiments/blocked/diag/budget_law.py --mode summarize
"""
import argparse
import glob
import json
import os
import random
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, REPO)
OUT = os.path.join(REPO, 'experiments/blocked/results/diag/budget_law')
MAZES = (('maze2d-umaze-v1', 'diffusion/H128_T64'), ('maze2d-medium-v1', 'diffusion/H256_T256'),
         ('maze2d-large-v1', 'diffusion/H384_T256'))
PICK_SEED = 20261128
SAMPLE_SEED = 880000


def short(env):
    return env.split('-')[1]


def windows(env_name, loadpath):
    from experiments.common.planner import FrozenDiffuserPlanner
    planner = FrozenDiffuserPlanner(env_name, loadpath, 'latest', 'cpu')
    ds, H = planner.experiment.dataset, planner.horizon
    obs, lengths = ds.fields.observations, ds.fields.path_lengths
    steps, arcs = [], []
    for i in range(len(lengths)):
        xy = obs[i, :lengths[i], :2]
        st = np.linalg.norm(np.diff(xy, axis=0), axis=1)
        steps.append(st)
        cum = np.r_[0.0, np.cumsum(st)]
        s = np.arange(0, len(xy) - H + 1, 25)
        arcs.append(cum[s + H - 1] - cum[s])
    steps, arcs = np.concatenate(steps), np.concatenate(arcs)
    v = float(np.median(steps))
    q = {f'p{p}': float(np.percentile(arcs, p)) for p in (10, 50, 90, 99)}
    return dict(env=env_name, horizon=int(H), n_diffusion_steps=int(planner.n_diffusion_steps),
                n_episodes=int(len(lengths)), n_windows=int(len(arcs)), step_median=v, budget_vH=v * H,
                arc=dict(q, max=float(arcs.max()), mean=float(arcs.mean())))


def pairs_by_distance(maze, k):
    from experiments.common import maze_utils as mu
    free = [tuple(int(x) for x in c) for c in mu.free_cells(maze)]
    by = {}
    for a in free:
        for g in free:
            if a != g:
                by.setdefault(len(mu.bfs_path(maze, a, g)) - 1, []).append((a, g))
    rng = random.Random(PICK_SEED)
    return {d: rng.sample(v, min(k, len(v))) for d, v in sorted(by.items())}


def sample(env_name, loadpath, device, n, k, dmin=0, dmax=10 ** 6, seed_base=SAMPLE_SEED):
    from experiments.common import maze_utils as mu
    from experiments.common.planner import FrozenDiffuserPlanner, load_env, set_all_seeds
    planner = FrozenDiffuserPlanner(env_name, loadpath, 'latest', device)
    maze = load_env(env_name).maze_arr
    rows = []
    for d, prs in pairs_by_distance(maze, k).items():
        if not dmin <= d <= dmax:
            continue
        for i, (a, g) in enumerate(prs):
            set_all_seeds(seed_base + 1000 * d + i)
            obs, _, _ = planner.plan(np.r_[mu.cell_center(a), 0.0, 0.0], mu.cell_center(g), n=n)
            for p in obs:
                xy = p[:, :2]
                st = np.linalg.norm(np.diff(xy, axis=0), axis=1)
                rows.append(dict(d=d, A=list(a), G=list(g), in_wall=mu.count_points_in_wall(maze, xy),
                                 max_jump=float(st.max()), arc=float(st.sum())))
        last = [r for r in rows if r['d'] == d]
        print(f"[{short(env_name)}] d={d:2d} pairs {len(prs)} | intact "
              f"{np.mean([r['in_wall'] <= 5 and r['max_jump'] < 0.5 for r in last]):.2f} | arc median "
              f"{np.median([r['arc'] for r in last]):.1f}", flush=True)
    return dict(env=env_name, horizon=int(planner.horizon), n=n, pairs=k, device=device, rows=rows)


def summarize():
    W = {w['env']: w for w in json.load(open(os.path.join(OUT, 'windows.json')))}
    out, lines = {}, ['# Budget law across horizons: summary', '']
    for env, _ in MAZES:
        f = os.path.join(OUT, f'sample_{short(env)}.json')
        if not os.path.exists(f):
            continue
        s = json.load(open(f))
        w = W[env]
        per = {}
        for r in s['rows']:
            per.setdefault(r['d'], []).append(r)
        table = []
        for d in sorted(per):
            rs = per[d]
            intact = float(np.mean([r['in_wall'] <= 5 and r['max_jump'] < 0.5 for r in rs]))
            table.append(dict(d=d, n=len(rs), intact=intact, arc_median=float(np.median([r['arc'] for r in rs]))))
        d50 = next((t['d'] for t in table if t['intact'] < 0.5), None)
        within = [t for t in table if t['d'] <= 0.5 * w['budget_vH']]
        arc_within = float(np.median([r['arc'] for t in within for r in per[t['d']]])) if within else None
        out[env] = dict(horizon=w['horizon'], budget_vH=w['budget_vH'], arc_data_p50=w['arc']['p50'],
                        table=table, d50=d50, arc_within=arc_within,
                        r_len=arc_within / w['budget_vH'] if arc_within else None,
                        r_break=(d50 / w['budget_vH']) if d50 else None, max_d=max(per))
        lines += [f"## {env} (H = {w['horizon']}): data step median {w['step_median']:.4f} cells, "
                  f"v*H = {w['budget_vH']:.1f} cells, window arc p50/p99/max = {w['arc']['p50']:.1f}/{w['arc']['p99']:.1f}/"
                  f"{w['arc']['max']:.1f}", '', '| BFS distance | samples | intact | median plan arc length |', '|---|---|---|---|']
        lines += [f"| {t['d']} | {t['n']} | {t['intact']:.2f} | {t['arc_median']:.1f} |" for t in table]
        lines += ['', f"First distance with intact < 0.5: {d50} (max distance in this maze {max(per)}); median plan arc "
                      f"length for d <= v*H/2: {arc_within}", '']
    json.dump(out, open(os.path.join(OUT, 'summary.json'), 'w'), indent=1)
    open(os.path.join(OUT, 'summary.md'), 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--mode', choices=['windows', 'sample', 'summarize'], required=True)
    ap.add_argument('--device', default='cpu')
    ap.add_argument('--n', type=int, default=32)
    ap.add_argument('--pairs', type=int, default=8)
    ap.add_argument('--mazes', nargs='*', default=[m for m, _ in MAZES])
    ap.add_argument('--dmin', type=int, default=0)
    ap.add_argument('--dmax', type=int, default=10 ** 6)
    ap.add_argument('--tag', default='', help='exploratory follow-up: other seeds, output sample_<maze>_<tag>.json')
    args = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    if args.mode == 'summarize':
        return summarize()
    if args.mode == 'windows':
        res = [windows(e, lp) for e, lp in MAZES]
        json.dump(res, open(os.path.join(OUT, 'windows.json'), 'w'), indent=1)
        for w in res:
            print(f"{w['env']:18s} H {w['horizon']} | step median {w['step_median']:.4f} | v*H {w['budget_vH']:.1f} | "
                  f"window arc p10/p50/p99/max {w['arc']['p10']:.1f}/{w['arc']['p50']:.1f}/{w['arc']['p99']:.1f}/"
                  f"{w['arc']['max']:.1f} | episodes {w['n_episodes']}", flush=True)
        return
    for e, lp in MAZES:
        if e in args.mazes:
            seed_base = SAMPLE_SEED + (50000 if args.tag else 0)
            res = sample(e, lp, args.device, args.n, args.pairs, args.dmin, args.dmax, seed_base)
            suffix = f'_{args.tag}' if args.tag else ''
            json.dump(res, open(os.path.join(OUT, f'sample_{short(e)}{suffix}.json'), 'w'))


if __name__ == '__main__':
    main()
