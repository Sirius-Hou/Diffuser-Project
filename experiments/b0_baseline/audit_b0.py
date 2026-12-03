"""Re-derive the corrected B0 claims (README "Corrections") from the committed trajectories.
    run.sh python experiments/b0_baseline/audit_b0.py
"""
import glob, json, os
import numpy as np
D = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results/main/episodes')
G = np.array([7, 9.])
R = [(json.load(open(f)), np.load(f[:-5] + '.npz')) for f in sorted(glob.glob(D + '/seed[0-9][0-9][0-9].json'))]
print('successes that touched a wall:', sum(j['success'] and j['wall_contact_events'] > 0 for j, _ in R),
      'of', sum(j['success'] for j, _ in R))
t = [j['planning_time_s'] for j, _ in R]
print(f'planning time {np.mean(t):.2f} +- {np.std(t, ddof=1):.2f} s ({min(t):.2f}-{max(t):.2f})')
al = [np.linalg.norm(np.diff(z["plan"][:, :2], axis=0), axis=1) for _, z in R]
print(f'plan arc length {np.mean([a.sum() for a in al]):.1f} (range {min(a.sum() for a in al):.1f}-{max(a.sum() for a in al):.1f})'
      f' vs BFS distance {min(j["shortest_path_cells"] for j, _ in R)}-{max(j["shortest_path_cells"] for j, _ in R)} cells')
print('late episodes (> 0.5 from goal at t=383): seed, success, first wall contact, first lag > 0.5, max distance to any plan point')
for j, z in R:
    p, r, c = z['plan'][:, :2], z['rollout_xy'], z['contact']
    if np.linalg.norm(r[383] - G) > .5:
        lag = np.linalg.norm(r[:384] - p, axis=1)
        off = max(np.linalg.norm(p - x, axis=1).min() for x in r[:384])
        print(f"  {j['seed']:2d} {j['success']!s:5} contact {np.argmax(c) + 1:3d}  lag {np.argmax(lag > .5):3d}  off-plan {off:.2f}")
