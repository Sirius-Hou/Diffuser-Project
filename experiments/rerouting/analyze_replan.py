"""
Aggregate rerouting episodes into episodes.csv, summary tables and a figure.

Reports the six proposal metrics per method (and per scenario x method): success rate (Wilson 95% CI),
obstacle collisions, wall contacts (reported separately; original Diffuser already touches walls),
path length, number of replans, planning time. Also the R2 indicator: of the N samples drawn at the
first replan, how many avoided the obstacle without a map.

    bash experiments/common/setup/run.sh python experiments/rerouting/analyze_replan.py experiments/rerouting/results/main
"""
import glob
import json
import os
import sys

import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path.insert(0, REPO)
from experiments.b0_baseline.analyze_b0 import stats, wilson  # noqa: E402

METHOD_ORDER = ['B0', 'B1', 'B2', 'ours_chain', 'ours_inpaint', 'oracle']


def load(rdir):
    rows = []
    # one run dir, or a parent of several (e.g. results/main/S1, results/main/S2 run in parallel)
    for f in sorted(glob.glob(os.path.join(rdir, '**', 'episodes', '*.json'), recursive=True)):
        if os.path.basename(f).split('.')[0].endswith('_rep'):
            continue
        d = json.load(open(f))
        # first replan once the obstacle is visible (B1 also replans before it appears)
        t_app = min((o['t_appear'] for o in d.get('obstacles', [])), default=0)
        replans = [p for p in d.get('plan_log', []) if p['kind'] == 'replan' and p['t'] >= t_app]
        d['first_replan_n_free'] = replans[0]['n_free'] if replans else None
        d['first_replan_N'] = replans[0]['N'] if replans else None
        for k in ('events', 'plan_log', 'obstacles'):
            d.pop(k, None)
        rows.append(d)
    df = pd.DataFrame(rows)
    order = {m: i for i, m in enumerate(METHOD_ORDER)}
    df['_o'] = df.method.map(order)
    return df.sort_values(['scenario', '_o', 'seed']).drop(columns='_o').reset_index(drop=True)


def summarize(g):
    n, k = len(g), int(g.success.sum())
    lo, hi = wilson(k, n)
    succ = g[g.success]
    fr = g.first_replan_n_free.dropna()
    fN = g.first_replan_N.dropna()
    return dict(
        n=n, successes=k, success_rate=k / n if n else float('nan'), success_ci95=[lo, hi],
        obstacle_collision_rate=float(g.obstacle_collisions.mean()),
        reached_goal_ignoring_collision=float(g.reached_goal_ignoring_collision.mean()),
        wall_contact_events=stats(g.wall_contact_events),
        path_length_to_success=stats(succ.path_length_to_success),
        steps_to_success=stats(succ.first_success_step),
        n_replans=stats(g.n_replans), n_astar=stats(g.n_astar), n_legs=stats(g.n_legs),
        planning_time_s=stats(g.planning_time_s), n_samples=stats(g.n_samples),
        first_replan_free_fraction=float((fr / fN).mean()) if len(fr) else None,
        failure_reasons=g[~g.success].failure_reason.value_counts().to_dict(),
    )


def flat(name, s):
    return dict(group=name, n=s['n'], success_rate=s['success_rate'], ci_lo=s['success_ci95'][0],
                ci_hi=s['success_ci95'][1], obstacle_collision_rate=s['obstacle_collision_rate'],
                wall_contact_events=(s['wall_contact_events'] or {}).get('mean'),
                path_length_to_success=(s['path_length_to_success'] or {}).get('mean'),
                n_replans=(s['n_replans'] or {}).get('mean'),
                planning_time_s=(s['planning_time_s'] or {}).get('mean'),
                first_replan_free_fraction=s['first_replan_free_fraction'])


def main(rdir):
    df = load(rdir)
    df.to_csv(os.path.join(rdir, 'episodes.csv'), index=False)
    methods = [m for m in METHOD_ORDER if m in set(df.method)]
    by_method = {m: summarize(df[df.method == m]) for m in methods}
    by_scn = {f'{s}/{m}': summarize(g) for (s, m), g in df.groupby(['scenario', 'method'], sort=False)}
    pd.DataFrame([flat(k, v) for k, v in by_method.items()]).to_csv(os.path.join(rdir, 'summary_by_method.csv'),
                                                                    index=False)
    pd.DataFrame([flat(k, v) for k, v in by_scn.items()]).to_csv(os.path.join(rdir, 'summary_by_scenario.csv'),
                                                                 index=False)
    metas = sorted(glob.glob(os.path.join(rdir, '**', 'run_meta.json'), recursive=True))
    meta = json.load(open(metas[0])) if metas else {}
    summary = dict(n_episodes=len(df), methods=methods, scenarios=sorted(df.scenario.unique()),
                   seeds=sorted(map(int, df.seed.unique())), k=meta.get('config', {}).get('check_every'),
                   N=meta.get('config', {}).get('n_samples'), git_commit=meta.get('git_commit'),
                   by_method=by_method, by_scenario_method=by_scn)
    with open(os.path.join(rdir, 'summary.json'), 'w') as f:
        json.dump(summary, f, indent=2, default=float)

    # ---- figure: success rate per scenario x method + planning time per method
    scns = sorted(df.scenario.unique())
    fig, axes = plt.subplots(1, 2, figsize=(11, 3.8))
    w = 0.8 / max(len(methods), 1)
    for i, m in enumerate(methods):
        rates = [df[(df.scenario == s) & (df.method == m)].success.mean() for s in scns]
        axes[0].bar(np.arange(len(scns)) + i * w, rates, w, label=m)
    axes[0].set_xticks(np.arange(len(scns)) + 0.4 - w / 2)
    axes[0].set_xticklabels(scns)
    axes[0].set_ylim(0, 1.05)
    axes[0].set_ylabel('success rate')
    axes[0].legend(fontsize=7, ncol=3)
    t = [df[df.method == m].planning_time_s.mean() for m in methods]
    axes[1].bar(methods, t, color='0.5')
    axes[1].set_ylabel('planning time per episode [s]')
    axes[1].tick_params(axis='x', rotation=30)
    fig.tight_layout()
    fig.savefig(os.path.join(rdir, 'rerouting_overview.png'), dpi=120)
    plt.close(fig)

    print(f'{len(df)} episodes | methods {methods} | scenarios {scns}')
    print(f"{'method':14s} {'n':>3s} {'success':>8s} {'95% CI':>13s} {'obs.coll':>8s} {'walls':>6s} "
          f"{'replans':>7s} {'plan s':>7s} {'free@1st':>8s}")
    for m, s in by_method.items():
        ff = s['first_replan_free_fraction']
        print(f"{m:14s} {s['n']:3d} {s['success_rate']:8.2f} [{s['success_ci95'][0]:.2f}, {s['success_ci95'][1]:.2f}] "
              f"{s['obstacle_collision_rate']:8.2f} {s['wall_contact_events']['mean']:6.2f} "
              f"{s['n_replans']['mean']:7.2f} {s['planning_time_s']['mean']:7.1f} "
              f"{'' if ff is None else f'{ff:8.2f}'}")


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else os.path.join(REPO, 'experiments/rerouting/results/main'))
