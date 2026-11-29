"""
Example plans for the stitching test (illustration only, not part of the pre-registered checks): two beyond-budget
scenarios, 16 samples of plain 384 and 64 of stitched 768 (end mode x0), drawn on CPU with their own seed.
Saves results/diag/stitch/fig_examples.{png,npz}.

    bash experiments/common/setup/run_mac.sh python experiments/blocked/diag/stitch_figure.py
"""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, REPO)
sys.path.insert(0, HERE)
OUT = os.path.join(REPO, 'experiments/blocked/results/diag/stitch')
IDS = ('e1_22', 'e1_19')          # route left 20 and 27 cells
N = {384: 16, 768: 64}
BLUE, ORANGE, GREY, INK = '#2a78d6', '#eb6834', '#8a8984', '#2b2b2b'


def main():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from early_reject import scenarios
    from budget_sampling import score
    from experiments.common import maze_utils as mu
    from experiments.common import obstacles as ob
    from experiments.common.planner import FrozenDiffuserPlanner, load_env, set_all_seeds
    from experiments.common.stitch import stitch_sample
    planner = FrozenDiffuserPlanner('maze2d-large-v1', 'diffusion/H384_T256', 'latest', 'cpu')
    maze = load_env('maze2d-large-v1').maze_arr
    scen = {s['id']: s for s in scenarios()}
    fig, axes = plt.subplots(len(IDS), 2, figsize=(7.0, 3.1 * len(IDS)))
    keep = {}
    for row, sid in enumerate(IDS):
        s = scen[sid]
        state, goal, cell = np.r_[mu.cell_center(tuple(s['A'])), 0.0, 0.0], mu.cell_center(tuple(s['G'])), tuple(s['b'])
        obstacle = ob.Obstacle.full(cell)
        for col, (name, L) in enumerate((('plain 384', 384), ('stitched 768', 768))):
            set_all_seeds(990000 + 1000 * row)
            plans, _, _ = stitch_sample(planner, state, goal, N[L], L, 192, 'x0')
            sc = [score(maze, p, obstacle, cell, 0.05) for p in plans]
            keep[f'{sid}_{L}'] = plans.astype(np.float32)
            ax = axes[row, col]
            mu.draw_maze(ax, maze, color='#d9d8d4')
            ob.draw_obstacle(ax, obstacle, color=ORANGE)
            for p, x in zip(plans, sc):
                if not x['valid']:
                    ax.plot(p[:, 1], p[:, 0], '-', c=GREY, lw=0.6, alpha=0.35)
            for p, x in zip(plans, sc):
                if x['valid']:
                    ax.plot(p[:, 1], p[:, 0], '-', c=BLUE, lw=1.4, alpha=0.9)
            ax.scatter([state[1]], [state[0]], s=28, c=INK, zorder=6, marker='o')
            ax.scatter([goal[1]], [goal[0]], s=48, c=INK, zorder=6, marker='*')
            ax.set_xticks([])
            ax.set_yticks([])
            nv = sum(x['valid'] for x in sc)
            ax.set_title(f"{sid}: route left {s['total']} cells, {name}\nvalid {nv}/{N[L]} (blue); others grey",
                         fontsize=8, color=INK)
            print(f'{sid} {name}: valid {nv}/{N[L]}, intact {sum(x["intact"] for x in sc)}, via b '
                  f'{sum(x["via_b"] for x in sc)}', flush=True)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, 'fig_examples.png'), dpi=150, bbox_inches='tight')
    np.savez_compressed(os.path.join(OUT, 'fig_examples.npz'), **keep)


if __name__ == '__main__':
    main()
