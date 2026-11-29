"""
Window-stitched long plans past the budget (item B, local branch alec/ext/map-free, 2026-11-29; rules in
PREREGISTRATION_ext.md section D). Sampler: experiments/common/stitch.py.

  --mode check    : stitch_sample with L = H (one window) must equal planner.plan for the same random state; then
                    time one batch per arm.
  --mode pilot    : no obstacle, Large maze, ball at rest at the centre of A, goal G at rest. BFS distances
                    12, 16, 18, 20, 22, 24 (4 pairs each, picked with PILOT_SEED, 32 samples each). Arms: plain 384,
                    stitched 576 / 768 with boundary 'x0' and 'none'. Only picks the boundary mode for the test
                    (pre-registered rule); not a test itself.
  --mode test     : the 42 time-budget scenarios (E1 + E1r: S-small, S-large, L-small, L-large; one full obstacle),
                    64 samples each. Arms: plain 384 (the trained horizon), plain 768 (one piece, as Ken's longer
                    horizons), stitched 576 and 768. Each sample is scored as budget_sampling.score; x0-hat at step
                    32 is kept for the early-rejection rule.
  --mode summarize: tables and the pre-registered checks.

    bash experiments/common/setup/run_mac.sh python experiments/blocked/diag/stitch_long.py --mode check --device mps
    bash experiments/common/setup/run_mac.sh python experiments/blocked/diag/stitch_long.py --mode pilot --device mps
    bash experiments/common/setup/run_mac.sh python experiments/blocked/diag/stitch_long.py --mode test --device mps --boundary x0
    ../artifacts/env/bin/python experiments/blocked/diag/stitch_long.py --mode summarize
One JSON per (arm, scenario), so a run can be resumed and several processes can share the output directory.
"""
import argparse
import glob
import json
import os
import random
import sys
import time
from math import comb

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, REPO)
sys.path.insert(0, HERE)
OUT = os.path.join(REPO, 'experiments/blocked/results/diag/stitch')
H = 384
STRIDE = 192
MARGIN = 0.05
CHECK_J = 32
PILOT_SEED = 20261129
PILOT_D = (12, 16, 18, 20, 22, 24)
SEED_PILOT = 940000
SEED_TEST = 950000
GROUPS = ('S-small', 'S-large', 'L-small', 'L-large')
BUDGET_N = 16


def arms(mode, boundary):
    """name -> (length, window, boundary). Cost in units of one 384-step U-Net call per denoising step."""
    if mode == 'pilot':
        out = {'plain384': (384, 384, 'x0')}
        for L in (576, 768):
            for b in ('x0', 'none'):
                out[f'stitch{L}_{b}'] = (L, H, b)
        return out
    return {'plain384': (384, 384, boundary), 'plain768': (768, 768, boundary),
            'stitch576': (576, H, boundary), 'stitch768': (768, H, boundary)}


def cost_units(length, window):
    if window == length:
        return length / H                       # one piece: the convolutions cost in proportion to the length
    return len(range(0, length - window + 1, STRIDE))


def load_planner(device):
    from experiments.common.planner import FrozenDiffuserPlanner, load_env
    planner = FrozenDiffuserPlanner('maze2d-large-v1', 'diffusion/H384_T256', 'latest', device)
    return planner, load_env('maze2d-large-v1').maze_arr


def check(device, batch):
    from experiments.common import maze_utils as mu
    from experiments.common.planner import set_all_seeds
    from experiments.common.stitch import stitch_sample
    planner, maze = load_planner(device)
    state, goal = np.r_[mu.cell_center((1, 1)), 0.0, 0.0], mu.cell_center((7, 10))
    set_all_seeds(1)
    ref, _, t_ref = planner.plan(state, goal, n=batch)
    set_all_seeds(1)
    new, _, info = stitch_sample(planner, state, goal, batch, H)
    print(f'[check] L = H, one window vs planner.plan: max |diff| {np.abs(ref - new).max():.2e} '
          f'(allclose {np.allclose(ref, new, atol=1e-4)}), plan {t_ref:.1f}s for {batch}', flush=True)
    for name, (L, win, b) in arms('test', 'x0').items():
        set_all_seeds(2)
        t0 = time.perf_counter()
        p, _, info = stitch_sample(planner, state, goal, batch, L, STRIDE, b, window=win)
        print(f'[check] {name}: {time.perf_counter() - t0:.1f}s for {batch}, windows {info["windows"]}, nan '
              f'{np.isnan(p).any()}, shape {p.shape}', flush=True)


def pilot_pairs(maze):
    from experiments.common import maze_utils as mu
    free = [tuple(int(x) for x in c) for c in mu.free_cells(maze)]
    by = {}
    for a in free:
        for g in free:
            if a != g:
                by.setdefault(len(mu.bfs_path(maze, a, g)) - 1, []).append((a, g))
    rng = random.Random(PILOT_SEED)
    return {d: rng.sample(by[d], min(4, len(by[d]))) for d in PILOT_D if d in by}


def score_plain(maze, plan):
    from experiments.common import maze_utils as mu
    xy = plan[:, :2]
    st = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    in_wall = mu.count_points_in_wall(maze, xy)
    return dict(intact=bool(in_wall <= 5 and st.max() < 0.5), in_wall=int(in_wall), max_jump=float(st.max()),
                length=float(st.sum()))


def run_pilot(device, n):
    from experiments.common import maze_utils as mu
    from experiments.common.planner import set_all_seeds
    from experiments.common.stitch import stitch_sample
    planner, maze = load_planner(device)
    out = os.path.join(OUT, 'pilot')
    os.makedirs(out, exist_ok=True)
    for d, prs in pilot_pairs(maze).items():
        for i, (a, g) in enumerate(prs):
            for name, (L, win, b) in arms('pilot', None).items():
                dst = os.path.join(out, f'{name}_d{d:02d}_{i}.json')
                if os.path.exists(dst):
                    continue
                set_all_seeds(SEED_PILOT + 1000 * d + i)
                t0 = time.perf_counter()
                p, _, _ = stitch_sample(planner, np.r_[mu.cell_center(a), 0.0, 0.0], mu.cell_center(g), n, L, STRIDE, b,
                                        window=win)
                rows = [score_plain(maze, q) for q in p]
                json.dump(dict(arm=name, d=d, i=i, A=list(a), G=list(g), L=L, boundary=b, n=n,
                               time_s=time.perf_counter() - t0, samples=rows), open(dst, 'w'))
                print(f'[pilot] d={d:2d} pair {i} {name:16s} intact {np.mean([r["intact"] for r in rows]):.2f} | arc '
                      f'median {np.median([r["length"] for r in rows]):.1f} | {time.perf_counter() - t0:.0f}s', flush=True)


def run_test(device, n, batch, boundary, only=None):
    from early_reject import scenarios, hits_obstacle
    from budget_sampling import score
    from experiments.common import maze_utils as mu
    from experiments.common import obstacles as ob
    from experiments.common.planner import set_all_seeds
    from experiments.common.stitch import stitch_sample
    planner, maze = load_planner(device)
    r = mu.BALL_RADIUS + MARGIN
    for k, s in enumerate(scenarios()):
        for name, (L, win, b) in arms('test', boundary).items():
            if only and name not in only:
                continue
            out = os.path.join(OUT, f'test_{boundary}', name)
            os.makedirs(out, exist_ok=True)
            dst = os.path.join(out, f"{s['id']}.json")
            if os.path.exists(dst):
                continue
            state, goal, cell = np.r_[mu.cell_center(tuple(s['A'])), 0.0, 0.0], mu.cell_center(tuple(s['G'])), tuple(s['b'])
            obstacle = ob.Obstacle.full(cell)
            set_all_seeds(SEED_TEST + 1000 * k)
            rows, t0 = [], time.perf_counter()
            for _ in range(0, n, batch):
                p, _, info = stitch_sample(planner, state, goal, batch, L, STRIDE, b, trace_steps=(CHECK_J,), window=win)
                x0 = info['x0'][CHECK_J][:, 1:L - 1, :2].astype(np.float64)
                hit = hits_obstacle(x0, obstacle.rect, r)
                for q, h_ in zip(p, hit):
                    rows.append(dict(score(maze, q, obstacle, cell, MARGIN), hit32=bool(h_)))
            json.dump(dict(arm=name, id=s['id'], group=s['group'], A=s['A'], G=s['G'], b=s['b'], base=s['base'],
                           total=s['total'], extra=s['extra'], L=L, window=win, boundary=b, units=cost_units(L, win), n=n,
                           device=device, time_s=time.perf_counter() - t0, samples=rows), open(dst, 'w'))
            print(f"[test] {s['id']} {s['group']:7s} total {s['total']:2d} {name:10s} | intact "
                  f"{sum(x['intact'] for x in rows):2d} clear {sum(x['clear'] for x in rows):2d} valid "
                  f"{sum(x['valid'] for x in rows):2d} /{len(rows)} | hit32 {np.mean([x['hit32'] for x in rows]):.0%} | "
                  f"arc {np.median([x['length'] for x in rows]):.1f} | {time.perf_counter() - t0:.0f}s", flush=True)


def sign_p(b, c):
    n = b + c
    return 1.0 if n == 0 else min(1.0, 2 * sum(comb(n, i) for i in range(min(b, c) + 1)) / 2 ** n)


def p_match(samples, units, er=False):
    """Expected P(>= 1 valid) with the NFE of best-of-16 plain 384 plans, from this scenario's rates."""
    v = np.array([x['valid'] for x in samples])
    if not er:
        return 1 - (1 - v.mean()) ** (BUDGET_N / units)
    hit = np.array([x['hit32'] for x in samples])
    q = (v & ~hit).mean()
    c = units * np.where(hit, (CHECK_J + 1) / 256, 1.0).mean()
    return 1 - (1 - q) ** (BUDGET_N / c)


def summarize():
    lines = ['# Window-stitched long plans: summary (PREREGISTRATION_ext.md section D)', '']
    res = {}
    pil = [json.load(open(f)) for f in sorted(glob.glob(os.path.join(OUT, 'pilot', '*.json')))]
    if pil:
        names = list(arms('pilot', None))
        lines += ['## Pilot: no obstacle (intact share; median plan arc length)', '',
                  '| BFS distance | ' + ' | '.join(names) + ' |', '|---|' + '---|' * len(names)]
        res['pilot'] = {}
        for d in PILOT_D:
            cells = []
            for nm in names:
                rs = [x for p in pil if p['arm'] == nm and p['d'] == d for x in p['samples']]
                res['pilot'].setdefault(nm, {})[d] = float(np.mean([x['intact'] for x in rs])) if rs else None
                cells.append(f"{np.mean([x['intact'] for x in rs]):.2f} ({np.median([x['length'] for x in rs]):.1f})"
                             if rs else '-')
            lines.append(f'| {d} | ' + ' | '.join(cells) + ' |')
        far = {b: [x['intact'] for p in pil if p['arm'] == f'stitch768_{b}' and p['d'] >= 18 for x in p['samples']]
               for b in ('x0', 'none')}
        if all(far.values()):
            pick = max(('x0', 'none'), key=lambda b: np.mean(far[b]))
            res['pilot_pick'] = pick
            lines += ['', f"Rule (pre-registered): boundary with the higher intact share for stitched 768 at d >= 18: "
                          f"x0 {np.mean(far['x0']):.3f}, none {np.mean(far['none']):.3f} -> **{pick}**", '']
    for tdir in sorted(glob.glob(os.path.join(OUT, 'test_*'))):
        tag = os.path.basename(tdir)
        data = {}
        for f in glob.glob(os.path.join(tdir, '*', '*.json')):
            r = json.load(open(f))
            data.setdefault(r['arm'], {})[r['id']] = r
        names = [nm for nm in arms('test', 'x0') if nm in data]
        res[tag] = {}
        lines += [f'## Test `{tag}`', '',
                  '| group | arm | scenarios | intact | clear | valid | scenarios with >= 1 valid | median arc | '
                  'P(>=1 valid), same NFE as best-of-16 | + early rejection |', '|---|---|---|---|---|---|---|---|---|---|']
        for g in GROUPS:
            for nm in names:
                rs = [r for r in data[nm].values() if r['group'] == g]
                if not rs:
                    continue
                sm = [x for r in rs for x in r['samples']]
                k = dict(intact=sum(x['intact'] for x in sm), clear=sum(x['clear'] for x in sm),
                         valid=sum(x['valid'] for x in sm), n=len(sm), scen=len(rs),
                         with_valid=sum(any(x['valid'] for x in r['samples']) for r in rs),
                         p=float(np.mean([p_match(r['samples'], r['units']) for r in rs])),
                         p_er=float(np.mean([p_match(r['samples'], r['units'], True) for r in rs])),
                         arc=float(np.median([x['length'] for x in sm])))
                res[tag].setdefault(g, {})[nm] = k
                lines.append(f"| {g} | {nm} | {k['scen']} | {k['intact']}/{k['n']} | {k['clear']}/{k['n']} | "
                             f"{k['valid']}/{k['n']} ({k['valid'] / k['n']:.1%}) | {k['with_valid']}/{k['scen']} | "
                             f"{k['arc']:.1f} | {k['p']:.2f} | {k['p_er']:.2f} |")
        L = [r for nm in names for r in data[nm].values() if r['group'].startswith('L')]
        if {'plain384', 'plain768', 'stitch768'} <= set(names):
            def lv(nm):
                return {r['id']: sum(x['valid'] for x in r['samples']) for r in data[nm].values() if r['group'].startswith('L')}
            st, pl, p7 = lv('stitch768'), lv('plain384'), lv('plain768')
            ids = sorted(set(st) & set(pl) & set(p7))
            n_st = sum(st[i] > 0 for i in ids)
            share = sum(st[i] for i in ids) / (64 * len(ids)) if ids else 0
            better = sum(st[i] > p7[i] for i in ids)
            worse = sum(st[i] < p7[i] for i in ids)
            lines += ['', f'Checks (L groups, {len(ids)} scenarios):',
                      f'- D1: stitched 768 has >= 1 valid plan in {n_st}/{len(ids)} scenarios (pass if >= {(len(ids) + 1) // 2}); '
                      f'pooled valid {share:.1%} (pass if >= 5%) -> {"PASS" if n_st >= (len(ids) + 1) // 2 and share >= 0.05 else "FAIL"}',
                      f'- D2: stitched 768 vs one-piece 768, valid per scenario: better {better}, worse {worse}, exact sign '
                      f'p = {sign_p(better, worse):.3g}; pooled {sum(st[i] for i in ids)} vs {sum(p7[i] for i in ids)} '
                      f'(pass if >= 2x and better > worse) -> '
                      f'{"PASS" if sum(st[i] for i in ids) >= 2 * sum(p7[i] for i in ids) and better > worse else "FAIL"}',
                      f'- plain 384: >= 1 valid in {sum(pl[i] > 0 for i in ids)}/{len(ids)}, pooled {sum(pl[i] for i in ids)}', '']
            res[tag]['checks'] = dict(n=len(ids), d1_scen=n_st, d1_share=share, d2_better=better, d2_worse=worse)
        lines.append('')
    json.dump(res, open(os.path.join(OUT, 'summary.json'), 'w'), indent=1)
    open(os.path.join(OUT, 'summary.md'), 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--mode', choices=['check', 'pilot', 'test', 'summarize'], required=True)
    ap.add_argument('--device', default='cpu')
    ap.add_argument('--n', type=int, default=None)
    ap.add_argument('--batch', type=int, default=64)
    ap.add_argument('--boundary', choices=['x0', 'none'], default='x0')
    ap.add_argument('--arms', nargs='*', default=None)
    args = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    if args.mode == 'summarize':
        return summarize()
    if args.mode == 'check':
        return check(args.device, args.batch)
    if args.mode == 'pilot':
        return run_pilot(args.device, args.n or 32)
    return run_test(args.device, args.n or 64, args.batch, args.boundary, args.arms)


if __name__ == '__main__':
    main()
