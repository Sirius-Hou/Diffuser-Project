"""Compare a B0 run made with the mj3 shim against the team's WSL B0 run, seed by seed.

    python experiments/common/mj3/compare_b0.py experiments/b0_baseline/results/main RUN_DIR [OUT_JSON]
"""
import glob
import json
import os
import sys

import numpy as np

ref_dir, new_dir = sys.argv[1], sys.argv[2]
rows = []
for f in sorted(glob.glob(os.path.join(ref_dir, 'episodes', 'seed[0-9][0-9][0-9].json'))):
    stem = os.path.basename(f)[:-5]
    g = os.path.join(new_dir, 'episodes', stem + '.json')
    if not os.path.exists(g):
        continue
    a, b = json.load(open(f)), json.load(open(g))
    pa, pb = np.load(f[:-5] + '.npz')['plan'], np.load(g[:-5] + '.npz')['plan']
    ra, rb = np.load(f[:-5] + '.npz')['rollout_xy'], np.load(g[:-5] + '.npz')['rollout_xy']
    n = min(len(ra), len(rb))
    rows.append(dict(seed=a['seed'], plan_max_abs_diff=float(np.abs(pa - pb).max()),
                     rollout_max_diff=float(np.linalg.norm(ra[:n] - rb[:n], axis=1).max()),
                     success_ref=a['success'], success_new=b['success'],
                     first_success_ref=a['first_success_step'], first_success_new=b['first_success_step'],
                     contacts_ref=a['wall_contact_events'], contacts_new=b['wall_contact_events']))
pd_ = [r['plan_max_abs_diff'] for r in rows]
out = dict(n=len(rows), success_ref=sum(r['success_ref'] for r in rows), success_new=sum(r['success_new'] for r in rows),
           success_agree=sum(r['success_ref'] == r['success_new'] for r in rows),
           plan_max_abs_diff_median=float(np.median(pd_)), plan_max_abs_diff_max=float(max(pd_)),
           rollout_max_diff_median=float(np.median([r['rollout_max_diff'] for r in rows])),
           rollout_max_diff_max=float(max(r['rollout_max_diff'] for r in rows)),
           first_success_step_abs_diff_max=max(abs((r['first_success_ref'] or 0) - (r['first_success_new'] or 0)) for r in rows),
           rows=rows)
print(json.dumps({k: v for k, v in out.items() if k != 'rows'}, indent=2))
if len(sys.argv) > 3:
    json.dump(out, open(sys.argv[3], 'w'), indent=2)
