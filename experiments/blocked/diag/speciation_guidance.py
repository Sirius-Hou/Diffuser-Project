"""
Speciation-window guidance (item A, local branch alec/ext/map-free, 2026-11-29; rules in PREREGISTRATION_ext.md section C).

Ken's guidance diagnostic (guided_sampling.py, window 'all') found that an obstacle cost pushed on x0-hat at every
reverse step never moves a plan to another corridor: plans either still hit the obstacle or jump over it. The
corridor is fixed in the first ~32 of 256 denoising steps (corridor F3). Prediction from that: guidance applied only
in the first K steps (window 'first:K') can still change the corridor, and the 224 unguided steps after it repair the
plan; full-window guidance keeps pushing after commitment and tears the plan instead.

Scenarios: the 42 time-budget E1 + E1r scenarios (as diag/early_reject.py), H = 384, 64 samples each, Apple GPU.
Common random numbers: every arm of a scenario starts from the same seed and guided_sample draws its random numbers
in the same order as planner.plan, so arms differ only by the guidance.
Cost: guidance.Cost (squared hinge on the distance to the obstacle, guide margin 0.15), variant 'x0'.
Per sample: budget_sampling.score (intact / clear / valid / via_b) and whether the U-Net's x0-hat at step 32 (before
the push) hits the obstacle, so the early-rejection rule can be applied on top offline.

    bash experiments/common/setup/run_mac.sh python experiments/blocked/diag/speciation_guidance.py --mode run --device mps
    python3 experiments/blocked/diag/speciation_guidance.py --mode summarize
"""
import argparse
import glob
import json
import os
import sys
import time
from math import comb

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, REPO)
sys.path.insert(0, HERE)
OUT = os.path.join(REPO, 'experiments/blocked/results/diag/speciation_guidance')
H = 384
MARGIN = 0.05
GUIDE_MARGIN = 0.15
CHECK_J = 32
SEED = 960000
GROUPS = ('S-small', 'S-large', 'L-small', 'L-large')
BUDGET_N = 16
# name -> (window, scale, variant, xt_gain)
PILOT_ARMS = {'none': ('all', 0.0, 'x0', 1.0), 'x0_first32': ('first:32', 3.0, 'x0', 1.0),
              'xt0_first32_g1': ('first:32', 3.0, 'xt0', 1.0), 'xt0_first32_g3': ('first:32', 3.0, 'xt0', 3.0),
              'xt0_first32_g10': ('first:32', 3.0, 'xt0', 10.0), 'xt0_first64_g3': ('first:64', 3.0, 'xt0', 3.0),
              'xt0_all_g1': ('all', 3.0, 'xt0', 1.0),
              # pilot extension (gain still rising at 10): added after the first pilot rows, same scenarios and seeds
              'xt0_first32_g30': ('first:32', 3.0, 'xt0', 30.0), 'xt0_first32_g100': ('first:32', 3.0, 'xt0', 100.0),
              'xt0_first64_g30': ('first:64', 3.0, 'xt0', 30.0)}
# Test arms (PREREGISTRATION_ext.md section C): the primary arm is the pilot's best speciation-window arm by pooled
# valid plans; 'mid' guides as long, with the same gain, but after the corridor is fixed (steps 64-127); 'all' guides
# every step with the same gain.
ARMS = {'none': ('all', 0.0, 'x0', 1.0), 'xt0_first64_g30': ('first:64', 3.0, 'xt0', 30.0),
        'xt0_first32_g30': ('first:32', 3.0, 'xt0', 30.0), 'xt0_mid_g30': ('range:64:128', 3.0, 'xt0', 30.0),
        'xt0_all_g30': ('all', 3.0, 'xt0', 30.0)}
PRIMARY = 'xt0_first64_g30'
PILOT_SEED = 20261129
SEED_PILOT = 970000


def pilot_scenarios():
    """Fresh S-small / S-large scenarios (the E1 generator, another seed, no (A, G) pair of the 42), 3 per group."""
    from budget_sampling import e1_scenarios
    from early_reject import scenarios
    from experiments.common.planner import load_env
    used = {(tuple(s['A']), tuple(s['G'])) for s in scenarios()}
    picked, _ = e1_scenarios(load_env('maze2d-large-v1').maze_arr, PILOT_SEED, ('S-small', 'S-large'), used, 'pa')
    return [s for g in ('S-small', 'S-large') for s in [x for x in picked if x['group'] == g][:3]]


def run(device, n, batch, only=None, pilot=False):
    from early_reject import scenarios, hits_obstacle
    from budget_sampling import score
    from experiments.common import guidance as gd
    from experiments.common import maze_utils as mu
    from experiments.common import obstacles as ob
    from experiments.common.planner import FrozenDiffuserPlanner, load_env, set_all_seeds
    planner = FrozenDiffuserPlanner('maze2d-large-v1', 'diffusion/H384_T256', 'latest', device)
    maze = load_env('maze2d-large-v1').maze_arr
    dif, norm = planner.diffusion, planner.policy.normalizer
    A = dif.action_dim
    outs = []
    hook = dif.model.register_forward_hook(lambda mod, inp, out: outs.append(out.detach()) if len(outs) == CHECK_J else
                                           outs.append(None))
    r = mu.BALL_RADIUS + MARGIN
    arms, seed0, root = (PILOT_ARMS, SEED_PILOT, os.path.join(OUT, 'pilot')) if pilot else (ARMS, SEED, OUT)
    for k, s in enumerate(pilot_scenarios() if pilot else scenarios()):
        state, goal, cell = np.r_[mu.cell_center(tuple(s['A'])), 0.0, 0.0], mu.cell_center(tuple(s['G'])), tuple(s['b'])
        obstacle = ob.Obstacle.full(cell)
        cost = gd.Cost(obstacle, GUIDE_MARGIN, device=planner.device)
        for name, (window, scale, variant, gain) in arms.items():
            if only and name not in only:
                continue
            out = os.path.join(root, name)
            os.makedirs(out, exist_ok=True)
            dst = os.path.join(out, f"{s['id']}.json")
            if os.path.exists(dst):
                continue
            set_all_seeds(seed0 + 1000 * k)
            rows, push, t0 = [], [], time.perf_counter()
            for _ in range(0, n, batch):
                outs.clear()
                p, _, info = gd.guided_sample(planner, state, goal, batch, cost if scale else None, scale, window, variant,
                                              xt_gain=gain)
                assert len(outs) == dif.n_timesteps
                x = outs[CHECK_J].clamp(-1., 1.) if dif.clip_denoised else outs[CHECK_J]
                xy = norm.unnormalize(x[..., A:].cpu().numpy(), 'observations')[:, 1:H - 1, :2]
                hit = hits_obstacle(xy.astype(np.float64), obstacle.rect, r)
                push.append(info['push_mean'])
                for q, h_ in zip(p, hit):
                    rows.append(dict(score(maze, q, obstacle, cell, MARGIN), hit32=bool(h_)))
            json.dump(dict(arm=name, window=window, scale=scale, variant=variant, xt_gain=gain, id=s['id'], group=s['group'], A=s['A'], G=s['G'],
                           b=s['b'], base=s['base'], total=s['total'], extra=s['extra'], n=n, device=device,
                           push_mean=float(np.mean(push)), time_s=time.perf_counter() - t0, samples=rows), open(dst, 'w'))
            print(f"[A] {s['id']} {s['group']:7s} {name:12s} | intact {sum(x['intact'] for x in rows):2d} clear "
                  f"{sum(x['clear'] for x in rows):2d} valid {sum(x['valid'] for x in rows):2d} via_b "
                  f"{sum(x['via_b'] for x in rows):2d} /{len(rows)} | hit32 {np.mean([x['hit32'] for x in rows]):.0%} | "
                  f"push {np.mean(push):.3f} | {time.perf_counter() - t0:.0f}s", flush=True)
    hook.remove()


def sign_p(b, c):
    n = b + c
    return 1.0 if n == 0 else min(1.0, 2 * sum(comb(n, i) for i in range(min(b, c) + 1)) / 2 ** n)


def p16(samples, er=False):
    v = np.array([x['valid'] for x in samples])
    if not er:
        return 1 - (1 - v.mean()) ** BUDGET_N
    hit = np.array([x['hit32'] for x in samples])
    q = (v & ~hit).mean()
    c = np.where(hit, (CHECK_J + 1) / 256, 1.0).mean()
    return 1 - (1 - q) ** (BUDGET_N / c)


def summarize(pilot=False):
    root = os.path.join(OUT, 'pilot') if pilot else OUT
    arms = PILOT_ARMS if pilot else ARMS
    data = {}
    for f in [f for nm in arms for f in glob.glob(os.path.join(root, nm, '*.json'))]:
        r = json.load(open(f))
        data.setdefault(r['arm'], {})[r['id']] = r
    names = [nm for nm in arms if nm in data]
    res = dict(groups={}, checks={})
    lines = ['# Speciation-window guidance: summary (PREREGISTRATION_ext.md section C)' + (' -- pilot' if pilot else ''), '',
             'Guidance: obstacle cost on x0-hat (guide margin 0.15); x0 = push x0-hat only, xt0 = also shift x_t by '
             'gain * sqrt(alpha_bar_t) * the push. Window first:K = only the first K of '
             '256 denoising steps. 64 samples per scenario, common random numbers across arms. "valid" = intact and '
             'clear (budget_sampling.score). P(>=1 valid) = 1 - (1 - q)^16 per scenario (guidance adds no network '
             'evaluations); "+ ER" applies early rejection at step 32 at the same NFE.', '',
             '| group | arm | intact | clear | valid | split (clear, not intact) | via b | P(>=1 valid) | + ER | '
             'scenarios better / worse than none (valid count) |', '|---|---|---|---|---|---|---|---|---|---|']
    for g in GROUPS:
        for nm in names:
            rs = [r for r in data[nm].values() if r['group'] == g]
            if not rs:
                continue
            sm = [x for r in rs for x in r['samples']]
            base = {r['id']: sum(x['valid'] for x in r['samples']) for r in data.get('none', {}).values()}
            mine = {r['id']: sum(x['valid'] for x in r['samples']) for r in rs}
            bt = sum(mine[i] > base[i] for i in mine if i in base)
            wr = sum(mine[i] < base[i] for i in mine if i in base)
            k = dict(n=len(sm), scen=len(rs), intact=sum(x['intact'] for x in sm), clear=sum(x['clear'] for x in sm),
                     valid=sum(x['valid'] for x in sm), split=sum(x['clear'] and not x['intact'] for x in sm),
                     via_b=sum(x['via_b'] for x in sm), p16=float(np.mean([p16(r['samples']) for r in rs])),
                     p16_er=float(np.mean([p16(r['samples'], True) for r in rs])), better=bt, worse=wr)
            res['groups'].setdefault(g, {})[nm] = k
            lines.append(f"| {g} | {nm} | {k['intact']}/{k['n']} | {k['clear']}/{k['n']} | {k['valid']}/{k['n']} "
                         f"({k['valid'] / k['n']:.1%}) | {k['split']} | {k['via_b']} | {k['p16']:.2f} | {k['p16_er']:.2f} | "
                         f"{bt} / {wr} |")
    lines.append('')

    def pooled(nm, pred):
        return sum(x['valid'] for r in data.get(nm, {}).values() if pred(r['group']) for x in r['samples'])

    def per(nm, pred):
        return {r['id']: sum(x['valid'] for x in r['samples']) for r in data.get(nm, {}).values() if pred(r['group'])}

    S, Lg = (lambda g: g.startswith('S')), (lambda g: g.startswith('L'))
    if not pilot and all(nm in data for nm in ARMS):
        prim = pooled(PRIMARY, S)
        ctrl = {nm: pooled(nm, S) for nm in ('xt0_mid_g30', 'xt0_all_g30')}
        pr, nb = per(PRIMARY, S), per('none', S)
        bt, wr = sum(pr[i] > nb[i] for i in pr), sum(pr[i] < nb[i] for i in pr)
        c2 = (prim, pooled('none', S))
        n_L = sum(len(r['samples']) for r in data['none'].values() if Lg(r['group']))
        c3 = {nm: pooled(nm, Lg) / n_L for nm in names} if n_L else {}
        ok1 = all(prim >= 1.25 * v and prim > v for v in ctrl.values())
        ok2 = c2[0] >= 1.25 * c2[1] and bt > wr
        ok3 = all(v <= 0.02 for v in c3.values())
        lines += ['## Pre-registered checks (S = within budget, 24 scenarios; L = beyond, 18)', '',
                  f"- C1 timing: {PRIMARY} vs the same gain after commitment / at every step, S pooled valid: {prim} vs "
                  + ', '.join(f'{nm} {v}' for nm, v in ctrl.items()) +
                  f" (pass if >= 1.25x both) -> {'PASS' if ok1 else 'FAIL'}",
                  f"- C2 guidance helps: {PRIMARY} vs none, S pooled {c2[0]} vs {c2[1]}; scenarios better {bt}, worse {wr}, "
                  f"exact sign p = {sign_p(bt, wr):.3g} (pass if >= 1.25x and better > worse) -> {'PASS' if ok2 else 'FAIL'}",
                  f"- C3 hard limit: L pooled valid share per arm " + ', '.join(f'{nm} {v:.1%}' for nm, v in c3.items()) +
                  f" (pass if every arm <= 2%) -> {'PASS' if ok3 else 'FAIL'}", '']
        res['checks'] = dict(c1=dict(primary=prim, **ctrl), c2=dict(primary=c2[0], none=c2[1], better=bt, worse=wr,
                             p=sign_p(bt, wr)), c3=c3, pass_=dict(c1=ok1, c2=ok2, c3=ok3))
    json.dump(res, open(os.path.join(root, 'summary.json'), 'w'), indent=1)
    open(os.path.join(root, 'summary.md'), 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--mode', choices=['run', 'summarize'], required=True)
    ap.add_argument('--device', default='cpu')
    ap.add_argument('--n', type=int, default=64)
    ap.add_argument('--batch', type=int, default=64)
    ap.add_argument('--arms', nargs='*', default=None)
    ap.add_argument('--pilot', action='store_true', help='6 fresh S scenarios, pilot arms (picks the test arms)')
    args = ap.parse_args()
    if args.mode == 'summarize':
        return summarize(args.pilot)
    run(args.device, args.n, args.batch, args.arms, args.pilot)


if __name__ == '__main__':
    main()
