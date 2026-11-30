"""
Closed-loop examples for the stitched fallback (illustration only, PREREGISTRATION_ext.md section E): the same
beyond-budget confirm scenario run by b2_er and by b2_stitch, drawn from the stored episodes (no model run).
Saves results/diag/stitch/fig_closed_loop.png.

    ../artifacts/env/bin/python experiments/blocked/diag/stitch_closed_loop_figure.py [seed ...]
"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, REPO)
RES = os.path.join(REPO, 'experiments/blocked/results')
OUT = os.path.join(RES, 'diag/stitch')
SEEDS = (6011, 7038, 6102)            # rescued after 1, 1 and 9 stitched draws
BLUE, ORANGE, GREY, INK, PLAN = '#2a78d6', '#eb6834', '#8a8984', '#2b2b2b', '#9cbfe9'


def outcome(r):
    if r['success']:
        return f"reached the goal at step {r['first_success_step']}"
    if r['failure_reason'] == 'obstacle_collision':
        return f"hit the obstacle at step {r['obstacle_collision_step']}"
    return r['failure_reason'].replace('_', ' ')


def main():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from experiments.common import maze_utils as mu
    from experiments.common import obstacles as ob
    from experiments.common.mj3.maze_env import LARGE_MAZE, parse_maze
    maze = parse_maze(LARGE_MAZE)
    wide = '--wide' in sys.argv[1:]                 # rows = methods, columns = seeds (for slides)
    seeds = [int(s) for s in sys.argv[1:] if s != '--wide'] or SEEDS
    if wide:
        fig, axes = plt.subplots(2, len(seeds), figsize=(3.6 * len(seeds), 6.9), squeeze=False)
    else:
        fig, axes = plt.subplots(len(seeds), 2, figsize=(7.2, 3.0 * len(seeds)), squeeze=False)
    for row, s in enumerate(seeds):
        batch = 'confirm' if s < 7000 else 'confirm2'
        sc = next(x for x in json.load(open(os.path.join(RES, batch, 'scenarios.json')))['scenarios'] if x['seed'] == s)
        obstacle = ob.Obstacle.from_dict(sc['obstacle'])
        target = np.array(sc['target'])
        for col, (method, name, color) in enumerate((('b2_er', 'B2-ER', INK), ('b2_stitch', 'B2-stitch', BLUE))):
            stem = os.path.join(RES, batch, method, 'episodes', f'seed{s}')
            rec, d = json.load(open(stem + '.json')), np.load(stem + '.npz')
            ax = axes[col, row] if wide else axes[row, col]
            mu.draw_maze(ax, maze, color='#d9d8d4')
            ob.draw_obstacle(ax, obstacle, color=ORANGE)
            starts = d['plan_starts']
            for i, t0 in enumerate(starts):
                p = d[f'plan{i}']
                if t0 >= sc['t_appear'] and len(p) > 384:          # an adopted stitched plan
                    ax.plot(p[:, 1], p[:, 0], '--', c=PLAN, lw=1.2, zorder=3)
            r = d['rollout_xy']
            ax.plot(r[:, 1], r[:, 0], '-', c=color, lw=2.0, zorder=4)
            k = min(sc['t_appear'], len(r) - 1)
            ax.scatter([r[0, 1]], [r[0, 0]], s=26, c=INK, zorder=6, marker='o')
            ax.scatter([r[k, 1]], [r[k, 0]], s=34, c=ORANGE, zorder=6, marker='v')
            ax.scatter([target[1]], [target[0]], s=70, c=INK, zorder=6, marker='*')
            if rec['failure_reason'] == 'obstacle_collision':
                ax.scatter([r[-1, 1]], [r[-1, 0]], s=60, c=ORANGE, zorder=7, marker='x', linewidths=2)
            ax.set_xticks([])
            ax.set_yticks([])
            ax.set_title(f"seed {s}: {name}\n{outcome(rec)}", fontsize=8.5, color=INK)
            print(s, name, outcome(rec), 'stitched draws', rec.get('stitch_draws', 0), flush=True)
    fig.tight_layout()
    name = 'fig_closed_loop_wide.png' if wide else 'fig_closed_loop.png'
    fig.savefig(os.path.join(OUT, name), dpi=200 if wide else 150, bbox_inches='tight')


if __name__ == '__main__':
    main()
