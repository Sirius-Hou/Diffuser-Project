"""
GPU check for offline plan sampling, on Windows python with a CUDA 12.8 torch (the WSL env's torch 1.9.1 cannot drive an
RTX 50 card). The frozen U-Net runs on the GPU; the noise is drawn on the CPU in the original order, so a seed gives the
same plans as the CPU code up to floating-point error. No gym / mujoco / d4rl needed, nothing in diffuser/ is modified.

    python experiments/ken_diagnostics/gpu_offline.py --weights frozen.pt --exp e1 --n 24      (compares with Ken's rows)

frozen.pt holds the diffusion state dict (EMA weights), the maze and the normalizer limits; see dump_frozen.py.
"""
import argparse
import json
import os
import random
import sys
import time
import types

import numpy as np
import torch

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path.insert(0, REPO)
for name in ('diffuser', 'diffuser.models'):        # import the original U-Net without diffuser's package imports (gym, d4rl)
    m = types.ModuleType(name)
    m.__path__ = [os.path.join(REPO, *name.split('.'))]
    sys.modules[name] = m
sys.modules['diffuser.utils'] = types.ModuleType('diffuser.utils')
from diffuser.models.temporal import TemporalUnet  # noqa: E402
from experiments.common import maze_utils as mu  # noqa: E402
from experiments.common import obstacles as ob  # noqa: E402

torch.backends.cudnn.allow_tf32 = False      # default True: 10-bit mantissa convolutions
torch.backends.cudnn.deterministic = True
H, A, D = 384, 2, 6
SEED_BASE = {'e0': 810000, 'e1': 810000, 'e1r': 830000}


class Sampler:
    def __init__(self, path, device='cuda'):
        d = torch.load(path, map_location='cpu', weights_only=True)
        self.sd, self.dev, self.maze = d['model'], device, d['maze'].numpy()
        self.lo, self.hi = (x.numpy() for x in d['obs'])
        net = TemporalUnet(H, D, 4, dim=32, dim_mults=(1, 4, 8))
        net.load_state_dict({k[6:]: v for k, v in self.sd.items() if k.startswith('model.')})
        self.net = net.to(device).eval()

    def norm(self, o):
        return 2 * (o - self.lo) / (self.hi - self.lo) - 1

    def plan(self, obs, goal, n):
        c0 = torch.tensor(self.norm(np.asarray(obs)), dtype=torch.float32, device=self.dev)
        c1 = torch.tensor(self.norm(np.r_[goal, 0., 0.]), dtype=torch.float32, device=self.dev)

        def pin(x):
            x[:, 0, A:], x[:, -1, A:] = c0, c1
            return x
        with torch.no_grad():
            x = pin(torch.randn((n, H, D)).to(self.dev))
            for i in reversed(range(256)):
                t = torch.full((n,), i, device=self.dev, dtype=torch.long)
                x0 = self.net(x, None, t).clamp(-1., 1.)
                mean = float(self.sd['posterior_mean_coef1'][i]) * x0 + float(self.sd['posterior_mean_coef2'][i]) * x
                # randn_like fills in memory order and the U-Net output is transposed: keep x's layout, or seeds stop matching
                noise = torch.randn_like(torch.empty_like(x, device='cpu')).to(self.dev)
                x = pin(mean + float(i > 0) * float(torch.exp(0.5 * self.sd['posterior_log_variance_clipped'][i])) * noise)
        y = np.clip(x[..., A:].cpu().numpy(), -1, 1)
        return (y + 1) / 2 * (self.hi - self.lo) + self.lo


def score(maze, plan, obstacle, b):
    """Same rules as diag/budget_sampling.score (margin 0.05)."""
    xy = plan[:, :2]
    in_wall = mu.count_points_in_wall(maze, xy)
    jump = np.linalg.norm(np.diff(xy, axis=0), axis=1).max()
    intact = bool(in_wall <= 5 and jump < 0.5)
    clear = obstacle is None or ob.first_collision(xy, obstacle, 0.05) is None
    return dict(intact=intact, clear=bool(clear), valid=bool(intact and clear),
                via_b=bool(b is not None and any(mu.xy_to_cell(p) == b for p in xy)))


def seed_all(s):
    random.seed(s)
    np.random.seed(s)
    torch.manual_seed(s)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--weights', required=True)
    ap.add_argument('--exp', default='e1')
    ap.add_argument('--n', type=int, default=1, help='number of scenarios')
    ap.add_argument('--device', default='cuda')
    args = ap.parse_args()
    s = Sampler(args.weights, args.device)
    base = os.path.join(REPO, 'experiments/blocked/results/diag/budget', args.exp)
    scen, tot, same, t_all = json.load(open(os.path.join(base, 'scenarios.json')))['scenarios'], 0, 0, 0.0
    for i, sc in enumerate(scen[:args.n]):
        row = json.load(open(os.path.join(base, 'rows', sc['id'] + '.json')))
        b = None if sc['b'] is None else tuple(sc['b'])
        obst = None if b is None else ob.Obstacle.full(b)
        seed_all(SEED_BASE[args.exp] + 1000 * i + H)
        t0, rec = time.perf_counter(), []
        for _ in range(4):
            rec += [score(s.maze, p, obst, b) for p in
                    s.plan(np.r_[mu.cell_center(tuple(sc['A'])), 0., 0.], mu.cell_center(tuple(sc['G'])), 16)]
        dt = time.perf_counter() - t0
        eq = sum(r[k] == q[k] for r, q in zip(rec, row['samples']) for k in ('intact', 'valid', 'via_b'))
        tot, same, t_all = tot + 192, same + eq, t_all + dt
        print(f"{sc['id']} {dt:.1f}s valid {row['n_valid']} -> {sum(r['valid'] for r in rec)} | flags equal {eq}/192", flush=True)
    print(f'TOTAL flags equal {same}/{tot}, {t_all / max(1, min(args.n, len(scen))):.1f}s per 64 plans on {args.device}')
