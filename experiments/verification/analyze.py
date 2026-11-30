"""Part B of PROTOCOL.md. Plain Python: python experiments/verification/analyze.py [--collect]
--collect first writes results/episodes.csv from runs/ (runs/ itself is not committed)."""
import csv, glob, json, os, statistics as st, sys
from math import comb, sqrt
H = os.path.dirname(os.path.abspath(__file__)); RES = os.path.join(H, '../blocked/results')
PUB = {'B0': 'main/B0', 'B1': 'main/B1', 'B2': 'main/B2', 'ours_junctions': 'main_junctions/ours',
       'ours_corners': 'main/ours', 'astar_line_lag': 'main_lag_line/astar_line', 'oracle': 'main/oracle'}
COLS = ['seed', 'success', 'obstacle_collision', 'failure_reason', 'excluded_reason', 'steps', 'n_samples', 'n_replans',
        'planning_time_s', 'wall_contact_events', 'path_length', 'final_dist_to_goal']
scen = {s['seed']: s for s in json.load(open(f'{RES}/main/scenarios.json'))['scenarios']}
load = lambda d: {r['seed']: r for r in (json.load(open(f)) for f in glob.glob(d + '/seed*.json'))}
data = {('published', m): load(f'{RES}/{p}/episodes') for m, p in PUB.items()}
os.makedirs(f'{H}/results', exist_ok=True); C = f'{H}/results/episodes.csv'
if '--collect' in sys.argv:
    with open(C, 'w', newline='') as f:
        w = csv.writer(f); w.writerow(['rep', 'method'] + COLS)
        for d in sorted(glob.glob(f'{H}/runs/*/*/')):
            rep, m = os.path.normpath(d).replace(os.sep, '/').split('/')[-2:]
            e = load(d)
            assert len(e) == 50, (rep, m, len(e))
            for s in sorted(e): w.writerow([rep, m] + [e[s][c] for c in COLS])
if os.path.exists(C):
    for r in csv.DictReader(open(C)):
        r['seed'] = int(r['seed'])
        for k in ('success', 'obstacle_collision'): r[k] = r[k] == 'True'
        for k in ('steps', 'n_samples', 'planning_time_s'): r[k] = float(r[k])
        data.setdefault((r['rep'], r['method']), {})[r['seed']] = r
drop = {s for m in PUB for s, r in data['published', m].items() if r['excluded_reason']}
keep = sorted(set(scen) - drop); ex = lambda s: scen[s]['detour_cells'] - scen[s]['base_cells']
longer, same = [s for s in keep if ex(s) > 0], [s for s in keep if ex(s) == 0]
def wil(k, n):
    z = 1.96; p = k / n; d = 1 + z*z/n; c = (p + z*z/2/n)/d; h = z*sqrt(p*(1-p)/n + z*z/4/n/n)/d
    return f'{k}/{n} ({100*(c-h):.0f}-{100*(c+h):.0f}%)'
def pair(rep, a, b):
    A, B = data[rep, a], data[rep, b]
    x = sum(A[s]['success'] and not B[s]['success'] for s in longer); y = sum(B[s]['success'] and not A[s]['success'] for s in longer)
    n = x + y; return x, y, min(1, 2*sum(comb(n, i) for i in range(min(x, y)+1))/2**n)
O = [f'Population: {len(longer)} longer-detour and {len(same)} same-length scenarios (dropped {sorted(drop)}).', '',
     '| Run | Method | Longer detour (95% CI) | Same length | Obstacle hits (46) | Mean samples | Mean plan time (s) |', '|---|---|---|---|---|---|---|']
reps = [r for r in ('published', 'rep0', 'rep1', 'rep2') if any(k[0] == r for k in data)]
for m in PUB:
    for r in reps:
        d = data.get((r, m))
        if d: O.append(f"| {r} | {m} | {wil(sum(d[s]['success'] for s in longer), len(longer))} | {sum(d[s]['success'] for s in same)}/{len(same)} | "
                       f"{sum(d[s]['obstacle_collision'] for s in keep)} | {st.mean(d[s]['n_samples'] for s in keep):.1f} | {st.mean(d[s]['planning_time_s'] for s in keep):.1f} |")
O += ['', '| Run | Pair (longer detours) | only first | only second | exact McNemar p |', '|---|---|---|---|---|']
for a, b in [('ours_junctions', 'B2'), ('ours_corners', 'B2'), ('B2', 'B1'), ('ours_corners', 'ours_junctions'), ('astar_line_lag', 'ours_corners')]:
    for r in reps:
        if (r, a) in data and (r, b) in data:
            x, y, p = pair(r, a, b); O.append(f'| {r} | {a} vs {b} | {x} | {y} | {p:.2g} |')
if 'rep2' in reps:
    ok = all(pair(r, 'ours_junctions', 'B2')[0] > pair(r, 'ours_junctions', 'B2')[1] and pair(r, 'ours_junctions', 'B2')[2] < .05 for r in ('rep1', 'rep2'))
    O += ['', f'**Protocol criterion (rep1 and rep2 both p < 0.05, ours ahead): {"MET" if ok else "NOT MET"}**', '',
          'Same-seed agreement, rep0 vs published (success flag; steps identical):']
    for m in PUB:
        a, b = data['published', m], data['rep0', m]
        O.append(f"- {m}: {sum(a[s]['success'] == b[s]['success'] for s in scen)}/50; {sum(a[s]['steps'] == b[s]['steps'] for s in scen)}/50")
    O += ['', 'Per-scenario stability over rep0-rep2 (longer detours): always / sometimes / never successful']
    for m in ('B1', 'B2', 'ours_junctions', 'ours_corners', 'astar_line_lag'):
        c = [sum(data[r, m][s]['success'] for r in ('rep0', 'rep1', 'rep2')) for s in longer]
        O.append(f'- {m}: {c.count(3)} / {sum(0 < x < 3 for x in c)} / {c.count(0)}')
    O += ['', 'Failure reasons, longer detours, rep1 + rep2:']
    for m in ('B1', 'B2', 'ours_junctions', 'ours_corners', 'astar_line_lag'):
        f = [data[r, m][s]['failure_reason'] for r in ('rep1', 'rep2') for s in longer if not data[r, m][s]['success']]
        O.append(f'- {m}: ' + (', '.join(f'{k} {f.count(k)}' for k in sorted(set(f))) or 'none'))
open(f'{H}/results/summary.md', 'w', encoding='utf-8', newline='\n').write('\n'.join(O) + '\n'); print('\n'.join(O))
