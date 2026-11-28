"""
Validate the MuJoCo-3 maze2d port against the team's WSL run (mujoco-py 2.0 + MuJoCo 2.0).

Uses only the committed B0 results (experiments/b0_baseline/results/main/episodes/seedNNN.npz):
  1. reset:   env.seed(s); env.reset() must give the same start observation (gym 0.18 seeding);
  2. physics: replaying the saved plan with the original controller must reproduce the saved rollout.
No torch needed.

    bash experiments/common/setup/run_mac.sh python experiments/common/mj3/validate_sim.py
"""
import glob
import json
import os
import sys

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
sys.path.insert(0, REPO)
from experiments.common import maze_utils as mu  # noqa: E402
from experiments.common.control import waypoint_action  # noqa: E402
from experiments.common.mj3.maze_env import MazeEnv  # noqa: E402


def main(out=None):
    env = MazeEnv('maze2d-large-v1')
    rows = []
    for f in sorted(glob.glob(os.path.join(REPO, 'experiments/b0_baseline/results/main/episodes/seed[0-9][0-9][0-9].npz'))):
        seed = int(os.path.basename(f)[4:7])
        ref = np.load(f)
        rec = json.load(open(f[:-4] + '.json'))
        plan, ref_xy = ref['plan'], ref['rollout_xy']
        env.seed(seed)
        obs = env.reset()
        start_err = float(np.abs(obs - plan[0]).max())          # plan[0] is the original start observation
        # replay the original plan from the original start state
        env.set_state(plan[0][:2], plan[0][2:])
        xy, contact = [plan[0][:2].copy()], []
        for t in range(len(ref_xy) - 1):
            o, _, _, _ = env.step(waypoint_action(plan, t, env.state_vector()))
            xy.append(o[:2].copy())
            contact.append(mu.wall_contact(env))
        xy = np.array(xy)
        err = np.linalg.norm(xy - ref_xy, axis=1)
        target = np.array(env._target, dtype=float)
        d = np.linalg.norm(xy - target, axis=1)
        succ = bool((d <= 0.5).any())
        rows.append(dict(seed=seed, start_max_abs_err=start_err, rollout_err_max=float(err.max()),
                         rollout_err_at_100=float(err[min(100, len(err) - 1)]),
                         rollout_err_final=float(err[-1]), ref_success=bool(rec['success']), success=succ,
                         ref_contact_events=rec['wall_contact_events'],
                         contact_events=mu.contact_events(contact),
                         ref_final_d=rec['final_dist_to_goal'], final_d=float(d[-1])))
        r = rows[-1]
        print(f"seed {seed:3d} start_err {start_err:.1e} | rollout err @100 {r['rollout_err_at_100']:.2e} "
              f"max {r['rollout_err_max']:.3f} final {r['rollout_err_final']:.3f} | success ref {r['ref_success']} "
              f"mj3 {succ} | contacts ref {r['ref_contact_events']} mj3 {r['contact_events']}")
    n = len(rows)
    summary = dict(
        n=n, simulator='mujoco ' + __import__('mujoco').__version__,
        starts_identical=int(sum(r['start_max_abs_err'] < 1e-6 for r in rows)),
        success_agree=int(sum(r['ref_success'] == r['success'] for r in rows)),
        ref_successes=int(sum(r['ref_success'] for r in rows)), mj3_successes=int(sum(r['success'] for r in rows)),
        rollout_err_max_median=float(np.median([r['rollout_err_max'] for r in rows])),
        rollout_err_max_max=float(max(r['rollout_err_max'] for r in rows)),
        rollout_err_final_median=float(np.median([r['rollout_err_final'] for r in rows])),
        rows=rows)
    print(json.dumps({k: v for k, v in summary.items() if k != 'rows'}, indent=2))
    if out:
        os.makedirs(os.path.dirname(out), exist_ok=True)
        json.dump(summary, open(out, 'w'), indent=2)
    return summary


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else None)
