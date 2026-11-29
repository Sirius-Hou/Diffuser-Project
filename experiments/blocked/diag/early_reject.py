"""
Early rejection in best-of-N (exploratory, added 2026-11-28 on the local branch alec/ext/early-reject; not pre-registered).

Motivation (corridor F3, experiment_progress/實驗進度_2026-11-28.md 0.0e): the frozen Diffuser fixes which corridor a
plan takes within the first ~30 of its 256 denoising steps. If the model's clean-trajectory estimate x0-hat already
runs into the obstacle at an early step j, the finished plan almost surely does too. Best-of-N could then stop
denoising that sample at step j, and spend the saved network evaluations (NFE) on more samples. No map, no A*, no
training: the check is the same predicted-collision test B2 already runs on finished plans.

  --mode trace     : replay the time-budget E1 / E1r sampling (42 scenarios: S-small, S-large, L-small, L-large;
                     ball at rest at the centre of A, goal G, one full obstacle b; H = 384; same seeds as
                     budget_sampling.py) through the unchanged planner.plan, with a forward hook on the U-Net. For
                     every sample and every step j it records whether x0-hat hits the obstacle (ball radius + margin,
                     points and midpoints, as ob.first_collision; x0-hat's first and last points are left out, they are
                     overwritten by the conditioning). Rejection only removes particles, so the survivors of any rule
                     are a subset of these samples, and every rule can be scored offline exactly.
  --mode summarize : score "reject at step j if x0-hat hits the obstacle" for several j, per group, and write
                     summary_<tag>.json / summary_<tag>.md.

Cost model: a sample run to the end costs 256 NFE; a sample rejected at step j (0-based) costs j + 1 NFE.
"Matched compute" compares best-of-16 (16 x 256 NFE) with early rejection given the same NFE budget, using the
per-scenario rates measured here: P(>= 1 valid) = 1 - (1 - q)^(budget / mean cost per particle), q = share of
particles that are valid and not rejected. Samples are independent by construction; it is an expectation, not a
closed-loop result.

Devices: on CPU with --n 64 --batch 16 the samples are the stored E1 / E1r samples (checked: `reproduced`). On mps
(Apple GPU, ~17x faster than the VM CPU) the random numbers differ, so the run is a new draw from the same model and
makes its own baseline; `stored_valid` keeps the E1 / E1r counts as a sanity check of the sampling rates.

    bash experiments/common/setup/run_mac.sh python experiments/blocked/diag/early_reject.py --mode trace --device mps --n 256 --batch 64 --tag mps_n256
    python3 experiments/blocked/diag/early_reject.py --mode summarize --tag mps_n256
One JSON per scenario in results/diag/early_reject/<tag>/, so several processes can share the output directory.
"""
import argparse
import glob
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, REPO)

H = 384
N = 64
BATCH = 16
MARGIN = 0.05
SEED_BASE = {'e1': 810000, 'e1r': 830000}          # = budget_sampling.SEED_BASE
BUDGET = os.path.join(REPO, 'experiments/blocked/results/diag/budget')
OUT = os.path.join(REPO, 'experiments/blocked/results/diag/early_reject')
CHECK_STEPS = (8, 16, 24, 32, 48, 64, 96, 128)
GROUPS = ('S-small', 'S-large', 'L-small', 'L-large')
BUDGET_N = 16                                       # best-of-N of B2 / ours


def scenarios():
    out = []
    for exp in ('e1', 'e1r'):
        for i, s in enumerate(json.load(open(os.path.join(BUDGET, exp, 'scenarios.json')))['scenarios']):
            out.append(dict(s, exp=exp, index=i))
    return out


def hits_obstacle(xy, rect, r):
    """xy [..., P, 2] -> [...] whether any point or midpoint is within r of the rectangle (ob.Obstacle.distance)."""
    x_lo, x_hi, y_lo, y_hi = rect

    def near(p):
        dx = np.maximum(np.maximum(x_lo - p[..., 0], 0.0), p[..., 0] - x_hi)
        dy = np.maximum(np.maximum(y_lo - p[..., 1], 0.0), p[..., 1] - y_hi)
        return (np.hypot(dx, dy) < r).any(-1)

    return near(xy) | near(0.5 * (xy[..., 1:, :] + xy[..., :-1, :]))


def run_trace(planner, maze, s, n, batch, check_repro):
    from experiments.common import maze_utils as mu
    from experiments.common import obstacles as ob
    from experiments.common.planner import set_all_seeds
    from budget_sampling import score

    dif, norm = planner.diffusion, planner.policy.normalizer
    A = dif.action_dim
    assert not dif.predict_epsilon, 'the hook reads x0-hat directly from the U-Net output (true for the maze2d models)'
    outs = []
    hook = dif.model.register_forward_hook(lambda mod, inp, out: outs.append(out.detach().cpu()))
    state, target, b = np.r_[mu.cell_center(tuple(s['A'])), 0.0, 0.0], mu.cell_center(tuple(s['G'])), tuple(s['b'])
    obstacle = ob.Obstacle.full(b)
    r = mu.BALL_RADIUS + MARGIN
    set_all_seeds(SEED_BASE[s['exp']] + 1000 * s['index'] + H)          # as budget_sampling.py
    hit, finals = [], []
    for _ in range(0, n, batch):
        outs.clear()
        plans, _, _ = planner.plan(state, target, n=batch, horizon=H)
        assert len(outs) == dif.n_timesteps
        steps = []
        for o in outs:                                                    # outs[0] is the first (noisiest) step
            x = o.clamp(-1., 1.) if dif.clip_denoised else o
            xy = norm.unnormalize(x[..., A:].numpy(), 'observations')[..., 1:H - 1, :2]
            steps.append(hits_obstacle(xy.astype(np.float64), obstacle.rect, r))
        hit.append(np.stack(steps, 1))                                    # [batch, 256]
        finals += [score(maze, p, obstacle, b, MARGIN) for p in plans]
    hook.remove()
    hit = np.concatenate(hit)
    stored = json.load(open(os.path.join(BUDGET, s['exp'], 'rows', f"{s['id']}.json")))['samples']
    keys = ('intact', 'clear', 'valid', 'via_b')
    same = len(stored) == len(finals) and all(f[k] == r_[k] for f, r_ in zip(finals, stored) for k in keys)
    return dict(reproduced=bool(same) if check_repro else None, n=len(finals),
                stored_valid=sum(r_['valid'] for r_ in stored), stored_n=len(stored),
                **{f'final_{k}': [bool(f[k]) for f in finals] for k in keys},
                hit=[''.join('1' if v else '0' for v in row) for row in hit])


def score_rule(row, j):
    """Reject at step j (0-based) if x0-hat hits the obstacle there."""
    hit = np.array([h[j] == '1' for h in row['hit']])
    valid = np.array(row['final_valid'])
    clear = np.array(row['final_clear'])
    cost = np.where(hit, j + 1, 256) / 256.0                              # in full-sample units
    q = float((valid & ~hit).mean())
    c = float(cost.mean())
    n_eff = BUDGET_N / c
    p_valid = float(valid.mean())
    return dict(
        rejected=float(hit.mean()),
        valid_lost=int((valid & hit).sum()), valid_base=int(valid.sum()),
        clear_lost=int((clear & hit).sum()), clear_base=int(clear.sum()),
        hit_final_kept=int((~clear & ~hit).sum()),                         # survivors that still hit at the end
        cost=c, q=q, yield_gain=(q / c) / p_valid if p_valid > 0 else None,
        p16_base=1 - (1 - p_valid) ** BUDGET_N, p16_er=1 - (1 - q) ** n_eff, particles=n_eff)


def summarize(tag):
    rows = [json.load(open(f)) for f in sorted(glob.glob(os.path.join(OUT, tag, '*.json')))]
    assert rows, 'run --mode trace first'
    res = dict(tag=tag, n_scenarios=len(rows), reproduced=sum(bool(r['reproduced']) for r in rows),
               check_steps=list(CHECK_STEPS), groups={}, scenarios={})
    lines = ['# Early rejection in best-of-N: summary (exploratory, 2026-11-28)', '',
             f"Run `{tag}`. Scenarios: {len(rows)} (time-budget E1 + E1r), {rows[0]['n']} samples each. Reproduced the "
             f"stored E1 / E1r samples: {res['reproduced']}/{len(rows)} (checked only for CPU runs, 64 samples in batches "
             f"of 16). Valid samples over all scenarios: {sum(sum(r['final_valid']) for r in rows)}/"
             f"{sum(r['n'] for r in rows)} here, {sum(r['stored_valid'] for r in rows)}/{sum(r['stored_n'] for r in rows)} "
             f"in the stored E1 / E1r rows.", '',
             'Rule: stop denoising a sample at step j (of 256) if its x0-hat hits the obstacle. '
             'NFE per sample: j + 1 if rejected, else 256. "valid" = intact and clear (budget_sampling.score). '
             'P(>=1 valid) is the expected chance with 16 x 256 NFE, from the per-scenario rates.', '']
    for g in GROUPS:
        rs = [r for r in rows if r['group'] == g]
        if not rs:
            continue
        lines += [f'## {g} ({len(rs)} scenarios)', '',
                  '| j | rejected | valid kept / base | clear kept / base | NFE per sample (share of 256) | '
                  'P(>=1 valid): best-of-16 -> same NFE with rejection (mean over scenarios) | scenarios better / worse |',
                  '|---|---|---|---|---|---|---|']
        res['groups'][g] = {}
        for j in CHECK_STEPS:
            sc = [score_rule(r, j) for r in rs]
            vb, vl = sum(x['valid_base'] for x in sc), sum(x['valid_lost'] for x in sc)
            cb, cl = sum(x['clear_base'] for x in sc), sum(x['clear_lost'] for x in sc)
            b16 = float(np.mean([x['p16_base'] for x in sc]))
            e16 = float(np.mean([x['p16_er'] for x in sc]))
            better = sum(x['p16_er'] > x['p16_base'] + 1e-9 for x in sc)
            worse = sum(x['p16_er'] < x['p16_base'] - 1e-9 for x in sc)
            rej = float(np.mean([x['rejected'] for x in sc]))
            cost = float(np.mean([x['cost'] for x in sc]))
            res['groups'][g][j] = dict(rejected=rej, valid_kept=vb - vl, valid_base=vb, clear_kept=cb - cl,
                                       clear_base=cb, cost=cost, p16_base=b16, p16_er=e16, better=better, worse=worse)
            lines.append(f'| {j} | {rej:.0%} | {vb - vl}/{vb} | {cb - cl}/{cb} | {cost:.2f} | {b16:.2f} -> {e16:.2f} | '
                         f'{better} / {worse} |')
        lines.append('')
    j = 32
    lines += [f'## Per scenario at j = {j}', '',
              '| id | group | total | extra | valid | stored E1 valid | rejected | valid lost | '
              'P(>=1 valid): best-of-16 -> same NFE |',
              '|---|---|---|---|---|---|---|---|---|']
    for r in rows:
        x = score_rule(r, j)
        res['scenarios'][r['id']] = {str(k): score_rule(r, k) for k in CHECK_STEPS}
        lines.append(f"| {r['id']} | {r['group']} | {r['total']} | {r['extra']} | {x['valid_base']}/{r['n']} | "
                     f"{r['stored_valid']}/{r['stored_n']} | {x['rejected']:.0%} | {x['valid_lost']} | "
                     f"{x['p16_base']:.2f} -> {x['p16_er']:.2f} |")
    json.dump(res, open(os.path.join(OUT, f'summary_{tag}.json'), 'w'), indent=1)
    open(os.path.join(OUT, f'summary_{tag}.md'), 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--mode', choices=['trace', 'summarize'], required=True)
    ap.add_argument('--ids', nargs='*', default=None)
    ap.add_argument('--threads', type=int, default=0)
    ap.add_argument('--device', default='cpu')
    ap.add_argument('--n', type=int, default=N)
    ap.add_argument('--batch', type=int, default=BATCH)
    ap.add_argument('--tag', default='trace', help='output subdirectory of results/diag/early_reject')
    args = ap.parse_args()
    if args.mode == 'summarize':
        return summarize(args.tag)
    sys.path.insert(0, HERE)
    from experiments.common.planner import FrozenDiffuserPlanner, load_env
    out = os.path.join(OUT, args.tag)
    os.makedirs(out, exist_ok=True)
    env = load_env('maze2d-large-v1')
    planner = FrozenDiffuserPlanner('maze2d-large-v1', 'diffusion/H384_T256', 'latest', args.device, threads=args.threads)
    check_repro = args.device == 'cpu' and args.n == N and args.batch == BATCH
    for s in scenarios():
        dst = os.path.join(out, f"{s['id']}.json")
        if (args.ids is not None and s['id'] not in args.ids) or os.path.exists(dst):
            continue
        res = run_trace(planner, env.maze_arr, s, args.n, args.batch, check_repro)
        with open(dst, 'w') as f:
            json.dump(dict(id=s['id'], exp=s['exp'], index=s['index'], group=s['group'], A=s['A'], G=s['G'], b=s['b'],
                           base=s['base'], total=s['total'], extra=s['extra'], **res), f)
        x = score_rule(res, 32)
        print(f"[ER] {s['id']:7s} {s['group']:7s} reproduced {res['reproduced']} | valid {sum(res['final_valid'])}/"
              f"{res['n']} (stored {res['stored_valid']}/64) | j=32 rejected {x['rejected']:.0%}, valid lost "
              f"{x['valid_lost']} | P16 {x['p16_base']:.2f} -> {x['p16_er']:.2f}", flush=True)


if __name__ == '__main__':
    main()
