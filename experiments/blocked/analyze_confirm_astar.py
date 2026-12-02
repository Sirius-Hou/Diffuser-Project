"""
Map-based methods on the confirm scenarios (exploratory, added after the results freeze, 2026-12-02).

astar_line + lag and ours (corners) + lag (configs/confirm{,2}_lag.json, VM CPU) against the stored map-free runs
(B2, b2_er, b2_stitch, b2_stitch_nowall; Apple GPU), plus b2_stitch_cpu and b2_stitch_nowall_cpu (VM CPU; within
budget with a longer detour, and beyond budget), which give same-device comparisons and split the wall effect from
the device effect; and b2_guided_xt0 (xt0 guidance in the closed loop, Apple GPU, if present; see
HANDOFF_guided_xt0.md). Same scenarios and t=0 plans throughout. The ball path before the obstacle appears is identical
across devices; after it, the CPU runs draw their own samples, so CPU vs Apple GPU pairs by scenario, not seed by
seed.

Groups as in analyze_ext.py stitch: route left (shortest route around the blocked cell from the B2 ball at
t_appear) >= 16 is beyond budget, <= 15 within; within budget is split further into longer detour (the blocked
route is longer than the original one) and equal length. Exact two-sided McNemar, Wilson 95% CIs.

    ../.vm/vmrun bash experiments/common/setup/run.sh python experiments/blocked/analyze_confirm_astar.py
    (runs in the VM: the maze layout comes from d4rl)

Writes results/confirm/astar.{md,json}.
"""
import glob
import json
import os
import sys

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path.insert(0, REPO)
from experiments.blocked.analyze_ext import mcnemar, wilson  # noqa: E402
from experiments.common import maze_utils as mu  # noqa: E402

RES = os.path.join(REPO, 'experiments/blocked/results')
BATCHES = ('confirm', 'confirm2')
FREE = ('B2', 'b2_er', 'b2_guided_xt0', 'b2_stitch', 'b2_stitch_cpu', 'b2_stitch_nowall', 'b2_stitch_nowall_cpu')
MAP = ('astar_line_lag', 'ours_lag')
FAILS = ('obstacle_collision', 'stuck_on_wall', 'timeout_still_moving', 'stalled_off_goal')
PAIRS = [('ours_lag', 'b2_stitch'), ('astar_line_lag', 'b2_stitch'), ('ours_lag', 'b2_stitch_nowall'),
         ('astar_line_lag', 'ours_lag'), ('ours_lag', 'B2'), ('ours_lag', 'b2_er'),
         ('b2_stitch_nowall_cpu', 'b2_er'), ('b2_stitch_nowall_cpu', 'b2_stitch'), ('ours_lag', 'b2_stitch_nowall_cpu'),
         ('b2_stitch_nowall_cpu', 'b2_stitch_nowall'),  # same method, CPU vs Apple GPU (device check)
         ('ours_lag', 'b2_stitch_cpu'), ('astar_line_lag', 'b2_stitch_cpu'),  # same device (VM CPU)
         ('b2_stitch_cpu', 'b2_stitch'),  # device effect, with walls
         ('b2_stitch_cpu', 'b2_stitch_nowall_cpu'),  # wall effect, same device
         ('b2_guided_xt0', 'B2'), ('b2_guided_xt0', 'b2_er'),  # xt0 guidance, closed loop (Apple GPU, seed by seed)
         ('ours_lag', 'b2_guided_xt0')]


def load():
    runs, src = {m: {} for m in FREE + MAP}, {}
    for b in BATCHES:
        for m in runs:
            for f in glob.glob(os.path.join(RES, b, m, 'episodes', 'seed*.json')):
                r = json.load(open(f))
                runs[m][r['seed']] = r
                src[r['seed']] = b
    return runs, src


def route_left(seeds, b2, src):
    from d4rl.pointmaze.maze_model import LARGE_MAZE, parse_maze
    maze = parse_maze(LARGE_MAZE)
    left = {}
    for s in seeds:
        xy = np.load(os.path.join(RES, src[s], 'B2', 'episodes', f'seed{s:04d}.npz'))['rollout_xy']
        t = b2[s]['t_appear']
        cell = mu.xy_to_cell(xy[min(t, len(xy) - 1)])
        goal = tuple(int(v) for v in b2[s]['goal_cell'].split(','))
        blocked = tuple(int(v) for v in b2[s]['blocked_cell'].split(','))
        path = mu.bfs_path(maze, cell, goal, [blocked])
        left[s] = None if path is None else len(path) - 1
    return left


def main():
    runs, src = load()
    b2, er, st = runs['B2'], runs['b2_er'], runs['b2_stitch']
    seeds = sorted(s for s in set(b2) & set(er) & set(st)
                   if not (b2[s]['excluded_reason'] or er[s]['excluded_reason'] or st[s]['excluded_reason']))
    left = route_left(seeds, b2, src)
    longer = {s: b2[s]['detour_cells'] > b2[s]['base_cells'] for s in seeds}
    groups = [('beyond budget (route left >= 16)', lambda s: left[s] is not None and left[s] >= 16),
              ('beyond, route left 16-17', lambda s: left[s] is not None and 16 <= left[s] <= 17),
              ('beyond, route left >= 18', lambda s: left[s] is not None and left[s] >= 18),
              ('within budget (route left <= 15), all', lambda s: left[s] is not None and left[s] <= 15),
              ('within budget, longer detour', lambda s: left[s] is not None and left[s] <= 15 and longer[s]),
              ('within budget, equal length', lambda s: left[s] is not None and left[s] <= 15 and not longer[s])]
    done = {m: sum(s in runs[m] for s in seeds) for m in MAP}
    lines = ['# Map-based methods on the confirm scenarios (exploratory, after the results freeze)', '',
             f'Scenarios with B2, b2_er and b2_stitch: {len(seeds)}. Map-based episodes finished: ' +
             ', '.join(f'{m} {done[m]}' for m in MAP) + '.',
             'astar_line_lag and ours_lag: VM CPU; the others: Apple GPU (stored). Same scenarios and t=0 plans; '
             'pairing by scenario.', '',
             'Note: a row covers only the scenarios that method has finished; each pairwise test uses the scenarios '
             'both methods finished.', '']
    res = dict(n=len(seeds), done=done, groups={})
    for name, cond in groups:
        ss = [s for s in seeds if cond(s)]
        if not ss:
            continue
        g = dict(n=len(ss), rows={}, pairs={})
        lines += [f'## {name}: {len(ss)} scenarios', '',
                  '| method | finished | success | Wilson 95% CI | obstacle hit | used A* | mean NFE | '
                  'mean planning time (s) | failures |', '|---|---|---|---|---|---|---|---|---|']
        for m in MAP + FREE:
            d = runs[m]
            sm = [s for s in ss if s in d]
            if not sm:
                continue
            k = sum(d[s]['success'] for s in sm)
            lo, hi = wilson(k, len(sm))
            fr = {f: sum(d[s]['failure_reason'] == f for s in sm) for f in FAILS}
            row = dict(n=len(sm), success=k, hit=sum(d[s]['obstacle_collision'] for s in sm),
                       astar=sum(bool(d[s].get('used_astar')) for s in sm),
                       nfe=float(np.mean([d[s].get('nfe', 0) for s in sm])),
                       time=float(np.mean([d[s]['planning_time_s'] for s in sm])), fail=fr)
            g['rows'][m] = row
            astar = str(row['astar']) if m in MAP else '-'
            lines.append(f"| {m} | {len(sm)} | {k}/{len(sm)} | {lo:.0%}-{hi:.0%} | {row['hit']} | {astar} | "
                         f"{row['nfe']:.0f} | {row['time']:.0f} | "
                         f"{', '.join(f'{f} {v}' for f, v in fr.items() if v)} |")
        lines.append('')
        for a, b in PAIRS:
            sp = [s for s in ss if s in runs[a] and s in runs[b]]
            if not sp:
                continue
            oa = [s for s in sp if runs[a][s]['success'] and not runs[b][s]['success']]
            ob = [s for s in sp if runs[b][s]['success'] and not runs[a][s]['success']]
            p = mcnemar(len(oa), len(ob))
            g['pairs'][f'{a}_vs_{b}'] = dict(n=len(sp), only_a=oa, only_b=ob, p=p)
            lines.append(f'- {a} vs {b} ({len(sp)} paired): only {a} {len(oa)} {oa}, only {b} {len(ob)} {ob}; '
                         f'exact McNemar p = {p:.3g}')
        # share of the B2 -> map-based gap that b2_stitch closes, on scenarios all three finished
        for m in MAP:
            sp = [s for s in ss if s in runs[m]]
            if not sp:
                continue
            kb, ks, km = (sum(runs[x][s]['success'] for s in sp) for x in ('B2', 'b2_stitch', m))
            if km > kb:
                share = (ks - kb) / (km - kb)
                g[f'gap_closed_vs_{m}'] = share
                lines.append(f'- gap closed by b2_stitch, B2 {kb} -> {m} {km} on {len(sp)}: b2_stitch {ks} '
                             f'({share:.0%} of the gap)')
        lines.append('')
        res['groups'][name] = g
    out = os.path.join(RES, 'confirm')
    json.dump(res, open(os.path.join(out, 'astar.json'), 'w'), indent=1)
    open(os.path.join(out, 'astar.md'), 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))


if __name__ == '__main__':
    main()
