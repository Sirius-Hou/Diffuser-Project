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
BLUE, ORANGE, GREY = '#2a78d6', '#eb6834', '#8a8984'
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

    # (c) early rejection
    ax = axes[2]
    summ = json.load(open(os.path.join(DIAG, 'early_reject', 'summary_mps_n256.json')))
    g = summ['groups']
    base = [g[k_][str(CHECK)]['p16_base'] for k_ in GROUPS]
    er = [g[k_][str(CHECK)]['p16_er'] for k_ in GROUPS]
    w = 0.36
    bars(ax, x - w / 2, base, GREY, w)
    bars(ax, x + w / 2, er, ORANGE, w)
    for xi, a, b in zip(x, base, er):
        if max(a, b) < 0.005:
            ax.text(xi, 0.02, 'both 0', ha='center', fontsize=6, color=INK2)
            continue
        ax.text(xi - w / 2, a + 0.02, f'{a:.2f}', ha='center', fontsize=6, color=INK2)
        ax.text(xi + w / 2, b + 0.02, f'{b:.2f}', ha='center', fontsize=6, color=INK2)
    ax.set_xticks(x, [GROUP_LABEL[k_] for k_ in GROUPS])
    ax.set_ylim(0, 1.12)
    ax.set_ylabel('P(≥1 valid plan)')
    ax.set_xlabel('cells left after blocking, + extra cells')
    ax.set_title('(c) Early rejection, equal compute', loc='left')
    ax.legend(handles=[plt.Rectangle((0, 0), 1, 1, color=GREY), plt.Rectangle((0, 0), 1, 1, color=ORANGE)],
              labels=['best-of-16', 'early rejection'], loc='upper right', frameon=False)
    style(ax)

    fig.tight_layout(w_pad=1.2)
    os.makedirs(OUT, exist_ok=True)
    fig.savefig(os.path.join(OUT, 'fig_limits.pdf'))
    fig.savefig(os.path.join(OUT, 'fig_limits.png'), dpi=200)
    print('wrote', os.path.join(OUT, 'fig_limits.pdf'))


if __name__ == '__main__':
    main()
