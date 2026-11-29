"""
Paired comparisons for the local extension runs (exploratory, 2026-11-28; not part of the pre-registration).

  lag : ours (corners) + lag trigger (results/main_lag_ours, Mac CPU, pairs exactly with the VM) against
        ours (results/main/ours, VM) and astar_line + lag trigger (results/main_lag_line, VM)
  er  : b2_er (results/main_mps_er) against B2 (results/main_mps_b2), both on the Apple GPU; B2 on the VM
        (results/main/B2) for reference

Population: the pre-registered primary one (full blockage, longer detour, the 4 seeds dropped in main excluded).
Exact two-sided McNemar on the discordant pairs; Wilson 95% CIs.

    python3 experiments/blocked/analyze_ext.py lag
    python3 experiments/blocked/analyze_ext.py er
    ../artifacts/env/bin/python experiments/blocked/analyze_ext.py confirm   (needs mujoco for the maze layout)

  confirm : the pre-registered test of PREREGISTRATION_ext.md section B (results/confirm): b2_er vs B2 within
            budget (route left <= 15 cells at t_appear) and beyond (>= 16); route left from the B2 rollout.
"""
import glob
import json
import os
import sys
from math import comb, sqrt

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
RES = os.path.join(REPO, 'experiments/blocked/results')
DROPPED = {1005, 1007, 1013, 1039}          # main: the oracle's ball was in the blocked cell (main_primary.md)


def load(run, method):
    out = {}
    for f in glob.glob(os.path.join(RES, run, method, 'episodes', 'seed*.json')):
        r = json.load(open(f))
        if r['seed'] not in DROPPED and r['detour_cells'] > r['base_cells']:
            out[r['seed']] = r
    return out


def wilson(k, n, z=1.96):
    if n == 0:
        return (0.0, 0.0)
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (c - h, c + h)


def mcnemar(b, c):
    n = b + c
    if n == 0:
        return 1.0
    k = min(b, c)
    return min(1.0, 2 * sum(comb(n, i) for i in range(k + 1)) / 2 ** n)


def compare(name_a, a, name_b, b):
    seeds = sorted(set(a) & set(b))
    sa = [a[s]['success'] for s in seeds]
    sb = [b[s]['success'] for s in seeds]
    only_a = [s for s, x, y in zip(seeds, sa, sb) if x and not y]
    only_b = [s for s, x, y in zip(seeds, sa, sb) if y and not x]
    lines = [f'**{name_a} vs {name_b}** ({len(seeds)} paired scenarios)', '',
             '| | success | Wilson 95% CI | obstacle hit | median NFE | median planning time (s) |',
             '|---|---|---|---|---|---|']
    for nm, d, s_ in ((name_a, a, sa), (name_b, b, sb)):
        k = sum(s_)
        lo, hi = wilson(k, len(seeds))
        nfe = sorted(d[s].get('nfe', d[s]['n_samples'] * 256) for s in seeds)
        pt = sorted(d[s]['planning_time_s'] for s in seeds)
        hit = sum(d[s]['obstacle_collision'] for s in seeds)
        lines.append(f'| {nm} | {k}/{len(seeds)} | {lo:.0%}-{hi:.0%} | {hit} | {nfe[len(nfe) // 2]} | {pt[len(pt) // 2]:.0f} |')
    lines += ['', f'Only {name_a} succeeds: {len(only_a)} {only_a}; only {name_b} succeeds: {len(only_b)} {only_b}; '
              f'exact McNemar p = {mcnemar(len(only_a), len(only_b)):.3g}.', '']
    return lines


def confirm():
    import numpy as np
    sys.path.insert(0, REPO)
    from experiments.common import maze_utils as mu
    from experiments.common.mj3.maze_env import LARGE_MAZE, parse_maze
    maze = parse_maze(LARGE_MAZE)
    run = os.path.join(RES, 'confirm')                 # outputs go here (pooled over both batches)
    batches = ('confirm', 'confirm2')                  # PREREGISTRATION_ext.md, Amendment 1
    b2, er, src = {}, {}, {}
    for batch in batches:
        for d, m in ((b2, 'B2'), (er, 'b2_er')):
            for f in glob.glob(os.path.join(RES, batch, m, 'episodes', 'seed*.json')):
                r = json.load(open(f))
                d[r['seed']] = r
                src[r['seed']] = batch
    seeds = sorted(set(b2) & set(er))
    excluded = [s for s in seeds if b2[s]['excluded_reason'] or er[s]['excluded_reason']]
    seeds = [s for s in seeds if s not in excluded]
    left = {}
    for s in seeds:
        xy = np.load(os.path.join(RES, src[s], 'B2', 'episodes', f'seed{s:04d}.npz'))['rollout_xy']
        t = b2[s]['t_appear']
        cell = mu.xy_to_cell(xy[min(t, len(xy) - 1)])
        goal = tuple(int(v) for v in b2[s]['goal_cell'].split(','))
        blocked = tuple(int(v) for v in b2[s]['blocked_cell'].split(','))
        path = mu.bfs_path(maze, cell, goal, [blocked])
        left[s] = None if path is None else len(path) - 1
    lines = ['# Confirmatory test of early rejection (PREREGISTRATION_ext.md section B, Amendment 1)', '',
             f'Paired scenarios: {len(seeds)} ' + ', '.join(f'{b} {sum(src[s] == b for s in seeds)}' for b in batches) +
             f' (excluded: {len(excluded)} {excluded}; no route left: {[s for s in seeds if left[s] is None]}).',
             'Primary test: within budget, pooled over both batches.', '']
    res = dict(n=len(seeds), excluded=excluded, groups={})
    cases = []
    for scope in ('pooled',) + batches:
        for name, cond in (('within budget (route left <= 15)', lambda v: v is not None and v <= 15),
                           ('beyond budget (route left >= 16)', lambda v: v is not None and v >= 16)):
            cases.append((scope, name, cond))
    for scope, name, cond in cases:
        ss = [s for s in seeds if cond(left[s]) and (scope == 'pooled' or src[s] == scope)]
        name = f'{scope}, {name}'
        ke, kb = sum(er[s]['success'] for s in ss), sum(b2[s]['success'] for s in ss)
        oe = [s for s in ss if er[s]['success'] and not b2[s]['success']]
        ob = [s for s in ss if b2[s]['success'] and not er[s]['success']]
        lo_e, hi_e = wilson(ke, len(ss))
        lo_b, hi_b = wilson(kb, len(ss))
        g = dict(n=len(ss), er=ke, b2=kb, only_er=len(oe), only_b2=len(ob), p=mcnemar(len(oe), len(ob)),
                 nfe_er=float(np.mean([er[s]['nfe'] for s in ss])) if ss else None,
                 nfe_b2=float(np.mean([b2[s]['nfe'] for s in ss])) if ss else None,
                 hit_er=sum(er[s]['obstacle_collision'] for s in ss), hit_b2=sum(b2[s]['obstacle_collision'] for s in ss),
                 fail_er={k: sum(er[s]['failure_reason'] == k for s in ss) for k in ('obstacle_collision', 'stuck_on_wall', 'timeout_still_moving', 'stalled_off_goal')},
                 fail_b2={k: sum(b2[s]['failure_reason'] == k for s in ss) for k in ('obstacle_collision', 'stuck_on_wall', 'timeout_still_moving', 'stalled_off_goal')})
        res['groups'][name] = g
        lines += [f'## {name}: {len(ss)} scenarios', '',
                  f'- b2_er {ke}/{len(ss)} ({lo_e:.0%}-{hi_e:.0%}), B2 {kb}/{len(ss)} ({lo_b:.0%}-{hi_b:.0%})',
                  f'- discordant: only b2_er {len(oe)} {oe}, only B2 {len(ob)} {ob}; exact McNemar p = {g["p"]:.3g}',
                  f'- obstacle collisions: b2_er {g["hit_er"]}, B2 {g["hit_b2"]}; mean NFE per episode: '
                  f'b2_er {g["nfe_er"] or 0:.0f}, B2 {g["nfe_b2"] or 0:.0f}',
                  f'- failures b2_er {g["fail_er"]}; B2 {g["fail_b2"]}', '']
    json.dump(res, open(os.path.join(run, 'confirm.json'), 'w'), indent=1)
    open(os.path.join(run, 'confirm.md'), 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))


def main():
    what = sys.argv[1] if len(sys.argv) > 1 else 'lag'
    if what == 'confirm':
        return confirm()
    if what == 'lag':
        lag = load('main_lag_ours', 'ours')
        lines = ['# ours + lag trigger on the main scenarios (exploratory)', '',
                 f'Episodes finished: {len(lag)} of 29 in the primary population.', '']
        lines += compare('ours+lag (Mac CPU)', lag, 'ours (VM)', load('main', 'ours'))
        lines += compare('ours+lag (Mac CPU)', lag, 'astar_line+lag (VM)', load('main_lag_line', 'astar_line'))
        same = [s for s in lag if not any(e['event'] == 'lag_trigger' for e in lag[s]['events'])]
        vm = load('main', 'ours')
        ident = [s for s in same if s in vm and (lag[s]['success'], lag[s]['steps']) == (vm[s]['success'], vm[s]['steps'])]
        lines.append(f'Lag trigger never fired in {len(same)} scenarios; in {len(ident)} of them the episode equals the VM '
                     f'ours episode (success and steps), as expected from the exact CPU pairing.')
        out = os.path.join(RES, 'main_lag_ours', 'analysis.md')
    else:
        lines = ['# b2_er (early rejection) vs B2 on the main scenarios (exploratory)', '']
        mps_b2, mps_er = load('main_mps_b2', 'B2'), load('main_mps_er', 'b2_er')
        lines += [f'Episodes finished: B2 {len(mps_b2)}, b2_er {len(mps_er)} of 29.', '']
        lines += compare('b2_er (mps)', mps_er, 'B2 (mps)', mps_b2)
        lines += compare('B2 (mps)', mps_b2, 'B2 (VM)', load('main', 'B2'))
        out = os.path.join(RES, 'main_mps_er', 'analysis.md')
    open(out, 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))


if __name__ == '__main__':
    main()
