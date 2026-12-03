"""
B2 + lag_replan on the main scenarios (exploratory, added after the results freeze, 2026-12-02).

configs/main_lag_b2.json: the main scenarios and t=0 plans (copied, identical), B2 with lag_replan 1.0, VM CPU.
Compared seed by seed with the stored main runs (B0, B1, B2, ours corners, oracle; VM CPU) and astar_line + lag
(main_lag_line). The population is main's: the 46 scenarios no method excluded, split into longer detour (29) and
same length (17). Exact two-sided McNemar, Wilson 95% CIs. Plain Python (json only).

ours + lag (main_lag_ours, Alec's Mac CPU) is on branch alec/routing; pass its episodes folder with --ours_lag to
include it, e.g. after `git worktree add` or `git archive` of that folder.

    python3 experiments/blocked/analyze_main_lag_b2.py [--ours_lag DIR]

Writes results/main_lag_b2/analysis.md.
"""
import argparse
import glob
import json
import os
from math import comb, sqrt

HERE = os.path.dirname(os.path.abspath(__file__))
RES = os.path.join(HERE, 'results')
FAILS = ('obstacle_collision', 'stuck_on_wall', 'timeout_still_moving', 'stalled_off_goal')


def mcnemar(a, b):
    n, k = a + b, min(a, b)
    return 1.0 if n == 0 else min(1.0, 2 * sum(comb(n, i) for i in range(k + 1)) / 2 ** n)


def wilson(k, n, z=1.96):
    if n == 0:
        return 0.0, 0.0
    p = k / n
    c = (p + z * z / (2 * n)) / (1 + z * z / n)
    h = z * sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return c - h, c + h


def load(folder):
    d = {}
    for f in glob.glob(os.path.join(folder, 'seed*.json')):
        r = json.load(open(f))
        d[r['seed']] = r
    return d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ours_lag', help='episodes folder of main_lag_ours/ours (alec/routing)')
    args = ap.parse_args()
    runs = {m: load(os.path.join(RES, 'main', m, 'episodes')) for m in ('B0', 'B1', 'B2', 'ours', 'oracle')}
    runs['B2_lag'] = load(os.path.join(RES, 'main_lag_b2', 'B2', 'episodes'))
    runs['astar_line_lag'] = load(os.path.join(RES, 'main_lag_line', 'astar_line', 'episodes'))
    if args.ours_lag:
        runs['ours_lag'] = load(args.ours_lag)
    main_runs = ('B0', 'B1', 'B2', 'ours', 'oracle')
    b2 = runs['B2']
    seeds = sorted(s for s in b2 if all(s in runs[m] and not runs[m][s]['excluded_reason'] for m in main_runs))
    order = ['B0', 'B1', 'B2', 'B2_lag', 'ours', 'ours_lag', 'astar_line_lag', 'oracle']
    order = [m for m in order if m in runs]
    groups = [('longer detour', lambda s: b2[s]['detour_cells'] > b2[s]['base_cells']),
              ('same length', lambda s: b2[s]['detour_cells'] <= b2[s]['base_cells']),
              ('all', lambda s: True)]
    pairs = [('B2_lag', 'B2'), ('B2_lag', 'B1'), ('B1', 'B2'), ('ours', 'B2_lag'), ('ours_lag', 'B2_lag'),
             ('ours', 'B1'), ('ours', 'B2')]
    lines = ['# B2 + lag trigger on the main scenarios (exploratory, after the results freeze)', '',
             f'Population: the {len(seeds)} main scenarios no method excluded. B2_lag finished '
             f"{sum(s in runs['B2_lag'] for s in seeds)} of them. All VM CPU except ours_lag (Mac CPU, matches the VM "
             'seed by seed while no lag trigger fires).', '',
             'Each row covers the scenarios that method finished; each pairwise test uses the scenarios both finished.',
             '']
    for name, cond in groups:
        ss = [s for s in seeds if cond(s)]
        lines += [f'## {name}: {len(ss)} scenarios', '',
                  '| method | finished | success | Wilson 95% CI | obstacle hit | lag replans (mean) | failures |',
                  '|---|---|---|---|---|---|---|']
        for m in order:
            d = runs[m]
            sm = [s for s in ss if s in d]
            if not sm:
                continue
            k = sum(d[s]['success'] for s in sm)
            lo, hi = wilson(k, len(sm))
            fr = {f: sum(d[s]['failure_reason'] == f for s in sm) for f in FAILS}
            lag = sum(d[s].get('n_lag_replans', 0) for s in sm) / len(sm)
            lines.append(f"| {m} | {len(sm)} | {k}/{len(sm)} = {k / len(sm):.0%} | {lo:.0%}-{hi:.0%} | "
                         f"{sum(d[s]['obstacle_collision'] for s in sm)} | {lag:.1f} | "
                         f"{', '.join(f'{f} {v}' for f, v in fr.items() if v)} |")
        lines.append('')
        for a, b in pairs:
            if a not in runs or b not in runs:
                continue
            sp = [s for s in ss if s in runs[a] and s in runs[b]]
            if not sp:
                continue
            oa = [s for s in sp if runs[a][s]['success'] and not runs[b][s]['success']]
            ob = [s for s in sp if runs[b][s]['success'] and not runs[a][s]['success']]
            lines.append(f'- {a} vs {b} ({len(sp)} paired): only {a} {len(oa)} {oa}, only {b} {len(ob)} {ob}; '
                         f'exact McNemar p = {mcnemar(len(oa), len(ob)):.3g}')
        lines.append('')
    # episodes where the lag trigger never fired should repeat B2 (same scenario, plan and replan seeds)
    same = [s for s in seeds if s in runs['B2_lag'] and runs['B2_lag'][s].get('n_lag_replans', 0) == 0]
    eq = [s for s in same if runs['B2_lag'][s]['success'] == b2[s]['success'] and runs['B2_lag'][s]['steps'] == b2[s]['steps']]
    lines += [f'Check: lag trigger never fired in {len(same)} episodes; {len(eq)} of them repeat the stored B2 '
              '(success and steps).', '']
    out = os.path.join(RES, 'main_lag_b2', 'analysis.md')
    open(out, 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))


if __name__ == '__main__':
    main()
