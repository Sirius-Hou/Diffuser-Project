"""
Report figure "two limits" (fig_limits.pdf): drawn from saved results, no model runs.

  (a) hard limit  : time-budget sampling (E1 + E1r), share of valid samples per 2x2 group
  (b) soft limit  : corridor trace (corridor F3), share of samples whose corridor is already final at each step
  (c) early reject: early_reject summary (mps_n256), chance of >= 1 valid plan with the compute of best-of-16

    ../artifacts/env/bin/python report/scripts/make_report_figures.py
"""
import glob
import json
import os

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
DIAG = os.path.join(REPO, 'experiments/blocked/results/diag')
OUT = os.path.join(REPO, 'report/figures')
BLUE, ORANGE, GREY, AQUA = '#2a78d6', '#eb6834', '#8a8984', '#1baf7a'
INK, INK2, GRID = '#0b0b0b', '#52514e', '#e4e3df'
GROUPS = ('S-small', 'S-large', 'L-small', 'L-large')
GROUP_LABEL = {'S-small': '≤13 left\n+2–4', 'S-large': '≤13 left\n+8–10',
               'L-small': '≥17 left\n+2–4', 'L-large': '≥17 left\n+≥8'}
CHECK = 32

plt.rcParams.update({'font.size': 7.5, 'axes.titlesize': 8, 'axes.labelsize': 7.5, 'xtick.labelsize': 7,
                     'ytick.labelsize': 7, 'legend.fontsize': 6.8, 'axes.edgecolor': INK2, 'axes.labelcolor': INK,
                     'xtick.color': INK2, 'ytick.color': INK2, 'text.color': INK, 'pdf.fonttype': 42})


def style(ax):
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    ax.grid(axis='y', color=GRID, lw=0.6)
    ax.set_axisbelow(True)


def bars(ax, x, h, color, width):
    """Bars with rounded look kept simple for print: thin edge in the surface colour as the 2px gap."""
    return ax.bar(x, h, width, color=color, edgecolor='white', linewidth=1.0)


def main():
    fig, axes = plt.subplots(1, 3, figsize=(7.16, 2.15), gridspec_kw=dict(width_ratios=[1, 1.05, 1.15]))

    # (a) hard limit
    ax = axes[0]
    rows = [json.load(open(f)) for f in glob.glob(os.path.join(DIAG, 'budget', 'e1*', 'rows', '*.json'))]
    k = [sum(r['n_valid'] for r in rows if r['group'] == g) for g in GROUPS]
    n = [sum(r['n'] for r in rows if r['group'] == g) for g in GROUPS]
    share = [a / b for a, b in zip(k, n)]
    x = np.arange(4)
    bars(ax, x, share, BLUE, 0.62)
    for xi, s, a, b in zip(x, share, k, n):
        ax.text(xi, s + 0.012, f'{a}/{b}', ha='center', va='bottom', fontsize=6.5, color=INK2)
    ax.axvline(1.5, color=INK2, lw=0.6, ls=':')
    ax.text(0.5, 0.385, 'within budget', ha='center', fontsize=6.5, color=INK2)
    ax.text(2.5, 0.385, 'over budget', ha='center', fontsize=6.5, color=INK2)
    ax.set_xticks(x, [GROUP_LABEL[g] for g in GROUPS])
    ax.set_ylim(0, 0.42)
    ax.set_ylabel('valid detour plans (share)')
    ax.set_xlabel('cells left after blocking, + extra cells')
    ax.set_title('(a) Hard limit', loc='left')
    style(ax)

    # (b) soft limit
    ax = axes[1]
    rows = [json.load(open(f)) for f in glob.glob(os.path.join(DIAG, 'corridor', 'trace', '*.json'))]
    lock = np.concatenate([r['lock'] for r in rows])
    steps = np.arange(257)
    cdf = [(lock <= j).mean() for j in steps]
    ax.plot(steps, cdf, color=BLUE, lw=1.6)
    ax.axvline(CHECK, color=ORANGE, lw=1.0, ls='--')
    at = (lock <= CHECK).mean()
    ax.text(CHECK + 6, 0.32, f'rejection check\n(step {CHECK}): {at:.0%}\nof corridors final', fontsize=6.5, color=INK2,
            va='center')
    ax.set_xlim(0, 256)
    ax.set_ylim(0, 1.02)
    ax.set_xticks([0, 64, 128, 192, 256])
    ax.set_xlabel('denoising step (0 = noisiest, of 256)')
    ax.set_ylabel('corridor already final (share)')
    ax.set_title('(b) Soft limit', loc='left')
    style(ax)

    # (c) early rejection: chance of >= 1 valid plan against compute, within the budget (pooled S groups)
    ax = axes[2]
    summ = json.load(open(os.path.join(DIAG, 'early_reject', 'summary_mps_n256.json')))
    tr = {r['id']: r for r in (json.load(open(f)) for f in glob.glob(os.path.join(DIAG, 'early_reject', 'mps_n256', '*.json')))}
    sc = [(summ['scenarios'][i][str(CHECK)], float(np.mean(tr[i]['final_valid']))) for i in tr if tr[i]['group'].startswith('S-')]
    B = np.linspace(1, 48, 300)
    base = np.array([np.mean([1 - (1 - p) ** b for _, p in sc]) for b in B])
    er = np.array([np.mean([1 - (1 - x['q']) ** (b / x['cost']) for x, _ in sc]) for b in B])
    ax.plot(B, base, color=GREY, lw=1.6)
    ax.plot(B, er, color=ORANGE, lw=1.6)
    p16 = float(np.mean([1 - (1 - p) ** 16 for _, p in sc]))
    b_eq = float(B[np.argmax(er >= p16)])
    ax.axhline(p16, color=GRID, lw=0.8, zorder=0)
    ax.plot([16], [p16], 'o', color=GREY, ms=4)
    ax.plot([b_eq], [p16], 'o', color=ORANGE, ms=4)
    ax.annotate('', xy=(b_eq, p16 - 0.20), xytext=(16, p16 - 0.20),
                arrowprops=dict(arrowstyle='->', color=INK2, lw=0.8))
    for xv in (b_eq, 16):
        ax.plot([xv, xv], [p16 - 0.20, p16], color=INK2, lw=0.5, ls=':')
    ax.text(17, p16 - 0.215, f'same success,\n{b_eq / 16:.0%} of the compute', ha='left', va='center', fontsize=6.5,
            color=INK2)
    ax.text(30, base[np.argmin(abs(B - 30))] - 0.09, 'best-of-N', color=GREY, fontsize=6.8)
    ax.text(30, er[np.argmin(abs(B - 30))] + 0.035, 'early rejection', color=ORANGE, fontsize=6.8)
    ax.set_xlim(0, 48)
    ax.set_ylim(0, 1.0)
    ax.set_xticks([0, 8, 16, 24, 32, 48])
    ax.set_xlabel('compute (full samples of 256 steps)')
    ax.set_ylabel('P(≥1 valid plan)')
    ax.set_title('(c) Early rejection, within budget', loc='left')
    style(ax)
    json.dump(dict(p16=p16, b_eq=b_eq, frac=b_eq / 16, n=len(sc)), open(os.path.join(OUT, 'er_curve.json'), 'w'))

    fig.tight_layout(w_pad=1.2)
    os.makedirs(OUT, exist_ok=True)
    fig.savefig(os.path.join(OUT, 'fig_limits.pdf'))
    fig.savefig(os.path.join(OUT, 'fig_limits.png'), dpi=200)
    print('wrote', os.path.join(OUT, 'fig_limits.pdf'))


if __name__ == '__main__':
    main()


def budget_law_figure():
    """fig_budget_law.pdf: the three pretrained models on one axis, distance in units of v*H (budget_law.py)."""
    s = json.load(open(os.path.join(DIAG, 'budget_law', 'summary.json')))
    mazes = (('maze2d-umaze-v1', 'U-Maze, H=128', ORANGE), ('maze2d-medium-v1', 'Medium, H=256', AQUA),
             ('maze2d-large-v1', 'Large, H=384', BLUE))
    fig, axes = plt.subplots(1, 2, figsize=(3.45, 1.75))
    for env, label, col in mazes:
        m = s[env]
        vh = m['budget_vH']
        x = [t['d'] / vh for t in m['table']]
        axes[0].plot(x, [t['arc_median'] / vh for t in m['table']], '-o', color=col, lw=1.2, ms=2.5, label=label)
        axes[1].plot(x, [t['intact'] for t in m['table']], '-o', color=col, lw=1.2, ms=2.5, label=label)
    ax = axes[0]
    ax.axhline(1, color=GRID, lw=0.8, zorder=0)
    ax.set_xlim(0, 1.5)
    ax.set_ylim(0, 1.6)
    ax.set_xlabel('route length / $vH$', fontsize=6.5)
    ax.set_ylabel('plan length / $vH$', fontsize=6.5)
    ax.set_title('(a) plans fill the budget', loc='left', fontsize=7)
    ax.legend(loc='lower right', frameon=False, fontsize=5.5, handlelength=1.2)
    style(ax)
    ax = axes[1]
    ax.axhline(0.5, color=GRID, lw=0.8, zorder=0)
    ax.axvline(1, color=INK2, lw=0.6, ls=':')
    ax.set_xlim(0, 1.5)
    ax.set_ylim(0, 1.05)
    ax.set_xlabel('route length / $vH$', fontsize=6.5)
    ax.set_ylabel('intact plans (share)', fontsize=6.5)
    ax.set_title('(b) and break beyond it', loc='left', fontsize=7)
    style(ax)
    for a in axes:
        a.tick_params(labelsize=6)
    fig.tight_layout(w_pad=0.6, pad=0.3)
    fig.savefig(os.path.join(OUT, 'fig_budget_law.pdf'), bbox_inches='tight', pad_inches=0.02)
    fig.savefig(os.path.join(OUT, 'fig_budget_law.png'), dpi=250, bbox_inches='tight', pad_inches=0.02)
    print('wrote', os.path.join(OUT, 'fig_budget_law.pdf'))


if __name__ == '__main__' and os.path.exists(os.path.join(DIAG, 'budget_law', 'summary.json')):
    budget_law_figure()
