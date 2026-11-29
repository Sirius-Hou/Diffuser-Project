"""
Numbers for the report tables, computed from the saved episode records (no model runs).

Population (pre-registered, PREREGISTRATION_main.md): the 50 main scenarios minus the 4 dropped seeds
(1005, 1007, 1013, 1039: the oracle's ball was inside the blocked cell when it appeared) = 46 paired scenarios;
29 with a longer detour, 17 with an equally short alternative.

    python3 report/scripts/make_tables.py            # prints and writes report/figures/tables.json
"""
import glob
import json
import os
from math import comb, sqrt

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
RES = os.path.join(REPO, 'experiments/blocked/results')
DROPPED = {1005, 1007, 1013, 1039}
RUNS = [  # (label, run dir, method dir)
    ('B0', 'main', 'B0'),
    ('B1', 'main', 'B1'),
    ('B2', 'main', 'B2'),
    ('ours (junctions)', 'main_junctions', 'ours'),
    ('ours (corners)', 'main', 'ours'),
    ('ours (corners) + lag', 'main_lag_ours', 'ours'),
    ('A*-line + lag', 'main_lag_line', 'astar_line'),
    ('oracle', 'main', 'oracle'),
]


def load(run, method):
    out = {}
    for f in glob.glob(os.path.join(RES, run, method, 'episodes', 'seed*.json')):
        r = json.load(open(f))
        if r['seed'] not in DROPPED:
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
    return 1.0 if n == 0 else min(1.0, 2 * sum(comb(n, i) for i in range(min(b, c) + 1)) / 2 ** n)


def median(v):
    v = sorted(v)
    return None if not v else (v[len(v) // 2] if len(v) % 2 else 0.5 * (v[len(v) // 2 - 1] + v[len(v) // 2]))


def row(d, seeds):
    s = [x for x in seeds if x in d]
    k = sum(d[x]['success'] for x in s)
    lo, hi = wilson(k, len(s))
    return dict(n=len(s), k=k, lo=lo, hi=hi,
                hit=sum(d[x]['obstacle_collision'] for x in s),
                steps=median([d[x]['steps'] for x in s if d[x]['success']]),
                plan_s=sum(d[x]['planning_time_s'] for x in s) / max(1, len(s)),
                wall=sum(d[x]['wall_contact_events'] for x in s) / max(1, len(s)))


def main():
    base = load('main', 'B2')
    longer = sorted(s for s, r in base.items() if r['detour_cells'] > r['base_cells'])
    same = sorted(s for s, r in base.items() if r['detour_cells'] == r['base_cells'])
    out = dict(longer=longer, same=same, rows={}, pairs={})
    data = {}
    for label, run, method in RUNS:
        d = load(run, method)
        data[label] = d
        out['rows'][label] = dict(longer=row(d, longer), same=row(d, same), all=row(d, longer + same))
    for a, b in [('ours (junctions)', 'B2'), ('ours (corners)', 'B2'), ('B1', 'B2'),
                 ('ours (corners) + lag', 'ours (corners)'), ('A*-line + lag', 'ours (corners) + lag'),
                 ('A*-line + lag', 'ours (corners)')]:
        s = [x for x in longer if x in data[a] and x in data[b]]
        oa = sum(data[a][x]['success'] and not data[b][x]['success'] for x in s)
        ob = sum(data[b][x]['success'] and not data[a][x]['success'] for x in s)
        out['pairs'][f'{a} vs {b}'] = dict(n=len(s), only_a=oa, only_b=ob, p=mcnemar(oa, ob))
    # ladder: each row against the row above, on the longer-detour scenarios
    order = [label for label, _, _ in RUNS]
    out['ladder'] = {}
    for prev, cur in zip(order, order[1:]):
        s_ = [x for x in longer if x in data[prev] and x in data[cur]]
        a = sum(data[cur][x]['success'] and not data[prev][x]['success'] for x in s_)
        b = sum(data[prev][x]['success'] and not data[cur][x]['success'] for x in s_)
        out['ladder'][cur] = dict(n=len(s_), gain=a, loss=b, p=mcnemar(a, b))
    # early rejection, closed loop (Apple GPU; B2 re-run there as its paired baseline)
    er, b2m = load('main_mps_er', 'b2_er'), load('main_mps_b2', 'B2')
    s = [x for x in longer if x in er and x in b2m]
    out['er_closed'] = dict(
        n=len(s), er=row(er, s), b2=row(b2m, s),
        only_er=sum(er[x]['success'] and not b2m[x]['success'] for x in s),
        only_b2=sum(b2m[x]['success'] and not er[x]['success'] for x in s),
        nfe_er=median([er[x]['nfe'] for x in s]), nfe_b2=median([b2m[x]['nfe'] for x in s]),
        nfe_er_mean=sum(er[x]['nfe'] for x in s) / max(1, len(s)), nfe_b2_mean=sum(b2m[x]['nfe'] for x in s) / max(1, len(s)))
    out['er_closed']['p'] = mcnemar(out['er_closed']['only_er'], out['er_closed']['only_b2'])
    # split by the route left when the obstacle appears (closed_loop.json, post hoc as in the time-budget analysis)
    left = {r['seed']: r['total'] for r in json.load(open(os.path.join(RES, 'diag/budget/closed_loop.json')))['remaining']['main']['rows']}
    for name, cond in (('in', lambda t: t <= 15), ('out', lambda t: t >= 16)):
        ss = [x for x in s if cond(left[x])]
        out['er_closed'][name] = dict(n=len(ss), er=sum(er[x]['success'] for x in ss), b2=sum(b2m[x]['success'] for x in ss))
    fails = [x for x in s if not er[x]['success']]
    out['er_closed']['fails'] = len(fails)
    out['er_closed']['stuck'] = sum(er[x]['failure_reason'] == 'stuck_on_wall' for x in fails)
    out['er_closed']['time_er_mean'] = sum(er[x]['planning_time_s'] for x in s) / max(1, len(s))
    out['er_closed']['time_b2_mean'] = sum(b2m[x]['planning_time_s'] for x in s) / max(1, len(s))
    os.makedirs(os.path.join(REPO, 'report/figures'), exist_ok=True)
    json.dump(out, open(os.path.join(REPO, 'report/figures/tables.json'), 'w'), indent=1)
    print(f'longer {len(longer)}, same {len(same)}')
    for label in out['rows']:
        r = out['rows'][label]
        f = lambda x: f"{x['k']}/{x['n']}"
        print(f"{label:22s} longer {f(r['longer']):6s} ({r['longer']['lo']:.0%}-{r['longer']['hi']:.0%}) hit {r['longer']['hit']:2d} "
              f"| same {f(r['same']):6s} | all {f(r['all']):6s} | steps {r['longer']['steps']} | plan {r['longer']['plan_s']:.0f}s "
              f"| wall {r['longer']['wall']:.1f}")
    for k, v in out['pairs'].items():
        print(f"{k:40s} n {v['n']} only-a {v['only_a']} only-b {v['only_b']} p {v['p']:.3g}")
    print('ER closed loop', out['er_closed'])


if __name__ == '__main__':
    main()
