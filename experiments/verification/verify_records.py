"""Part A of PROTOCOL.md: re-derive outcomes from saved trajectories. Imports none of the project's geometry.
    run.sh python experiments/verification/verify_records.py [--runs experiments/verification/runs]
"""
import argparse, glob, json, os
import numpy as np
REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
RES = os.path.join(REPO, 'experiments/blocked/results')
PUB = {'B0': 'main/B0', 'B1': 'main/B1', 'B2': 'main/B2', 'ours_junctions': 'main_junctions/ours',
       'ours_corners': 'main/ours', 'ours_corners_lag': 'main_lag_ours/ours',
       'astar_line_lag': 'main_lag_line/astar_line', 'oracle': 'main/oracle'}
ap = argparse.ArgumentParser(); ap.add_argument('--runs'); ap.add_argument('--out'); a = ap.parse_args()
sc = {s['seed']: s for s in json.load(open(f'{RES}/main/scenarios.json'))['scenarios']}
dirs = {k: f'{RES}/{v}/episodes' for k, v in PUB.items()}
if a.runs:
    dirs = {'/'.join(d.rstrip('/').split('/')[-2:]): d for d in sorted(glob.glob(f'{REPO}/{a.runs}/*/*/'))}
# maze copied from d4rl LARGE_MAZE, cell (i,j) = [i-.7,i+.3] x [j-.7,j+.3]
M = ["############", "#OOOO#OOOOO#", "#O##O#O#O#O#", "#OOOOOO#OOO#", "#O####O###O#", "#OO#O#OOOOO#",
     "##O#O#O#O###", "#OO#OOO#OGO#", "############"]
report, rolls = {}, {}
for name, d in dirs.items():
    r = dict(n=0, success_mismatch=[], collision_mismatch=[], plan0_mismatch=[], centre_in_wall=0, max_step=0.0)
    for f in sorted(glob.glob(f'{d}/seed*.json')):
        j = json.load(open(f)); z = np.load(f[:-5] + '.npz'); s = sc[j['seed']]; x = z['rollout_xy']; o = s['obstacle']
        tgt = np.array(s.get('target', (7, 9)), float); r['n'] += 1
        suc = len(x) > 1 and bool(np.linalg.norm(x[-1] - tgt) <= .5) and len(x) <= 801
        ci, cj = o['cell']
        q = x[o['t_appear'] + 1:]
        gap = np.maximum(np.abs(q - np.array([ci - .2, cj - .2])) - .5, 0) if len(q) else np.ones((1, 2))
        col = bool((np.hypot(gap[:, 0], gap[:, 1]) < .1).any())
        if j.get('excluded_reason'):
            suc = False; col = False
        suc = suc and not col
        if suc != j['success']: r['success_mismatch'].append(j['seed'])
        if col != j['obstacle_collision']: r['collision_mismatch'].append(j['seed'])
        cells = np.floor(x + .7).astype(int)
        r['centre_in_wall'] += int(any(M[u][v] == '#' for u, v in cells))
        r['max_step'] = max(r['max_step'], float(np.linalg.norm(np.diff(x, axis=0), axis=1).max()) if len(x) > 1 else 0)
        if 'plan0' in z.files:
            rolls.setdefault(j['seed'], {})[name] = (z['plan0'], x)
    report[name] = r
stored = np.load(f'{RES}/main/plans0.npz'); early = {}
for seed, m in rolls.items():
    ta = sc[seed]['obstacle']['t_appear']
    ref = None
    for name, (p, x) in m.items():
        if not np.array_equal(p, stored[f'seed{seed:03d}']): report[name]['plan0_mismatch'].append(seed)
        lim = min(ta, 100 if 'B1' in name else ta) + 1
        ref = x if ref is None else ref
        k = min(lim, len(x), len(ref)); dev = float(np.abs(x[:k] - ref[:k]).max()); early[name] = max(early.get(name, 0), dev)
out = dict(per_run=report, max_deviation_before_obstacle=early)
if a.out: json.dump(out, open(a.out, 'w'), indent=1)
print(json.dumps(out, indent=1))
