"""One (replicate, method) run of `main`, calling the unmodified run_blocked.run_episode. Resumable.
    run.sh python experiments/verification/run_rep.py --rep rep1 --method B2 [--threads 4]
"""
import argparse, json, os, sys, time
import numpy as np
REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path.insert(0, REPO)
from experiments.blocked import run_blocked as rb  # noqa: E402
OFFSETS = dict(rep0=500000, rep1=600000, rep2=700000)
METHODS = {'B0': ('main', 'B0'), 'B1': ('main', 'B1'), 'B2': ('main', 'B2'), 'ours_corners': ('main', 'ours'),
           'ours_junctions': ('main_junctions', 'ours'), 'astar_line_lag': ('main_lag_line', 'astar_line'),
           'oracle': ('main', 'oracle')}
ap = argparse.ArgumentParser()
ap.add_argument('--rep', required=True, choices=OFFSETS)
ap.add_argument('--method', required=True, choices=METHODS)
ap.add_argument('--threads', type=int, default=4)
a = ap.parse_args()
name, method = METHODS[a.method]
cfg = json.load(open(os.path.join(REPO, f'experiments/blocked/configs/{name}.json')))
assert cfg['replan_seed_offset'] == OFFSETS['rep0']
cfg.update(device='cpu', torch_threads=a.threads, replan_seed_offset=OFFSETS[a.rep])
src = os.path.join(REPO, 'experiments/blocked/results/main')
scen = json.load(open(os.path.join(src, 'scenarios.json')))['scenarios']
plans0 = np.load(os.path.join(src, 'plans0.npz'))
out = os.path.join(REPO, 'experiments/verification/runs', a.rep, a.method)
os.makedirs(out, exist_ok=True)
planner = rb.FrozenDiffuserPlanner(cfg['env'], cfg['diffusion_loadpath'], cfg['diffusion_epoch'], 'cpu', threads=a.threads)
env = rb.load_env(cfg['env'])
t0 = time.time()
for sc in scen:
    stem = os.path.join(out, f"seed{sc['seed']}")
    if os.path.exists(stem + '.json'):
        continue
    rec, traj, _ = rb.run_episode(sc, plans0[f"seed{sc['seed']:03d}"], method, env, planner, cfg)
    np.savez_compressed(stem + '.npz', **traj)
    json.dump(rec, open(stem + '.tmp', 'w'))
    os.replace(stem + '.tmp', stem + '.json')
    print(a.rep, a.method, sc['seed'], rec['success'], rec['failure_reason'], f'{time.time() - t0:.0f}s', flush=True)
