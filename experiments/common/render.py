"""
Episode plots with obstacles, the A* route and replan points.

Extends what diffuser.utils.rendering.Maze2dRenderer draws (walls only, `maze_arr == 10`). We draw with
matplotlib on top of maze_utils.draw_maze instead of subclassing Maze2dRenderer, because that renderer
assumes cells span +-0.5 around the integer coordinate, which is 0.2 off from the real MuJoCo geometry
(see maze_utils / check_geometry.py). Obstacle and collision drawings must use the verified geometry.
Orientation matches the Diffuser renderer and the B0 plots: x-axis = qpos[1], y-axis = qpos[0].

For the "noise slowly becomes a path" animation in the slides, diffuser.utils.colab.run_diffusion
already returns every one of the 256 intermediate samples.
"""
import numpy as np

from experiments.common import maze_utils as mu


def draw_obstacles(ax, obstacles, t=None, color='crimson'):
    """obstacles: list of Obstacle or dicts with lo/hi. Drawn hatched if not yet active at step t."""
    from matplotlib.patches import Rectangle
    for o in obstacles:
        lo, hi = (np.asarray(o['lo']), np.asarray(o['hi'])) if isinstance(o, dict) else (o.lo, o.hi)
        t_app = o['t_appear'] if isinstance(o, dict) else o.t_appear
        active = t is None or t >= t_app
        ax.add_patch(Rectangle((lo[1], lo[0]), hi[1] - lo[1], hi[0] - lo[0], color=color,
                               alpha=0.75 if active else 0.25, hatch=None if active else '///', zorder=4))
        ax.text(0.5 * (lo[1] + hi[1]), 0.5 * (lo[0] + hi[0]), f't={t_app}', fontsize=6, ha='center',
                va='center', color='white', zorder=5)


def draw_route(ax, cells, waypoints=(), color='limegreen'):
    """A* route through cell centres, with waypoint cells marked."""
    if cells is None or len(cells) == 0:
        return
    pts = np.array([mu.cell_center(tuple(c)) for c in cells])
    ax.plot(pts[:, 1], pts[:, 0], '--', c=color, lw=2.0, alpha=0.8, zorder=3, label='A* route')
    if len(waypoints):
        w = np.array([mu.cell_center(tuple(c)) for c in waypoints])
        ax.scatter(w[:, 1], w[:, 0], marker='D', s=36, facecolors='none', edgecolors=color, lw=1.5, zorder=6,
                   label='waypoints')


def draw_replans(ax, xys, color='black'):
    if len(xys):
        xys = np.asarray(xys)
        ax.scatter(xys[:, 1], xys[:, 0], marker='x', s=40, c=color, zorder=7, label='replan')


def render_episode(path, maze, rec, traj, details, target, success_radius):
    import matplotlib.pyplot as plt
    from matplotlib import cm
    fig, ax = plt.subplots(figsize=(6.0, 4.8))
    mu.draw_maze(ax, maze)
    draw_obstacles(ax, details['obstacles'])

    plans, offs, starts = traj['plans'], traj['plan_offsets'], traj['plan_start_steps']
    r = traj['rollout_xy']
    n = len(starts)
    for i in range(n):
        p = plans[offs[i]:offs[i + 1], :2]
        # only the part of each plan that was actually followed (until the next plan took over)
        used = (starts[i + 1] - starts[i] + 1) if i + 1 < n else len(p)
        col = cm.viridis(i / max(n - 1, 1))
        ax.plot(p[:, 1], p[:, 0], ':', c=col, lw=0.8, alpha=0.5)
        ax.plot(p[:used, 1], p[:used, 0], '-', c=col, lw=1.2, alpha=0.9, label='plans' if i == 0 else None)

    astar = [e for e in details['events'] if e['type'] in ('astar', 'oracle_route')]
    if astar:
        e = astar[-1]
        draw_route(ax, e['path'], e.get('waypoints', ()))
    ax.plot(r[:, 1], r[:, 0], '-', c='tab:orange', lw=1.4, label='executed')
    c = traj['contact']
    if c.any():
        cr = r[1:][c]
        ax.scatter(cr[:, 1], cr[:, 0], s=5, c='red', zorder=5, label='wall contact')
    draw_replans(ax, [r[min(s, len(r) - 1)] for s in starts[1:]])
    coll = [e for e in details['events'] if e['type'] == 'obstacle_collision']
    if coll:
        xy = coll[0]['xy']
        ax.scatter([xy[1]], [xy[0]], marker='*', s=140, c='yellow', edgecolors='k', zorder=8, label='collision')
    ax.scatter([r[0, 1]], [r[0, 0]], marker='o', c='green', s=40, zorder=6, label='start')
    ax.add_patch(plt.Circle((target[1], target[0]), success_radius, fill=False, ec='magenta', lw=1.5))
    status = 'SUCCESS' if rec['success'] else f"FAIL ({rec['failure_reason']})"
    ax.set_title(f"{rec['scenario']} {rec['method']} seed {rec['seed']}: {status}\n"
                 f"steps={rec['steps']} replans={rec['n_replans']} A*={rec['n_astar']} legs={rec['n_legs']} "
                 f"plan {rec['planning_time_s']:.1f}s", fontsize=8)
    ax.legend(fontsize=5, loc='lower left', ncol=2)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)
