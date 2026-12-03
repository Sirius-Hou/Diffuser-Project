"""
Run an offline-sampling script UNMODIFIED with the frozen U-Net on the GPU (Windows python, torch + CUDA 12.8 for RTX 50).

    python experiments/ken_diagnostics/gpu_run.py experiments/blocked/diag/budget_sampling.py --exp e1
    GPU_REPO=<worktree>   take the scripts and write the results in another checkout
    FROZEN_PT=<file>      weights exported by dump_frozen.py (default logs/frozen.pt)

Only the U-Net forward pass goes to the GPU. The sampler and its random numbers stay on the CPU, so seeds keep their
meaning (checked: 4608/4608 flags of E1 equal to the CPU results). experiments.common.planner is replaced by a stand-in
without gym / d4rl / mujoco; scripts that step the simulator or read the dataset cannot run here.
"""
import os
import random
import runpy
import sys
import time
import types

import numpy as np
import torch

REPO = os.path.abspath(os.environ.get('GPU_REPO') or os.path.join(os.path.dirname(__file__), '..', '..'))
WEIGHTS = os.environ.get('FROZEN_PT') or os.path.join(REPO, 'logs', 'frozen.pt')
sys.path.insert(0, REPO)
torch.backends.cudnn.allow_tf32 = False            # full float32 convolutions
torch.backends.cudnn.deterministic = True
for name in ('diffuser', 'diffuser.models'):       # skip the package imports that need gym / d4rl
    m = types.ModuleType(name)
    m.__path__ = [os.path.join(REPO, *name.split('.'))]
    sys.modules[name] = m
utils = types.ModuleType('diffuser.utils')
utils.Silent = type('Silent', (), {'__init__': lambda s, *a: None, 'update': lambda s, *a: None, 'close': lambda s: None})
utils.Progress = utils.Silent
sys.modules['diffuser.utils'] = utils
sys.modules['diffuser'].utils = utils
from diffuser.models.diffusion import GaussianDiffusion  # noqa: E402
from diffuser.models.temporal import TemporalUnet  # noqa: E402

DATA = torch.load(WEIGHTS, map_location='cpu', weights_only=True)


class GpuUnet(torch.nn.Module):
    def __init__(self, net):
        super().__init__()
        self.net = [net.cuda().eval()]             # in a list: stays out of .to() / state_dict
        self.downs = net.downs

    def forward(self, x, cond, t):
        return self.net[0](x.cuda(), None, t.cuda()).cpu()


class Normalizer:
    lim = {k: tuple(x.numpy() for x in DATA[v]) for k, v in (('observations', 'obs'), ('actions', 'act'))}

    def normalize(self, x, key):
        lo, hi = self.lim[key]
        return 2 * ((x - lo) / (hi - lo)) - 1

    def unnormalize(self, x, key, eps=1e-4):
        lo, hi = self.lim[key]
        if x.max() > 1 + eps or x.min() < -1 - eps:
            x = np.clip(x, -1, 1)
        return (x + 1) / 2. * (hi - lo) + lo


class Planner:
    def __init__(self, *a, **k):
        torch.set_num_threads(4)                   # the CPU part is light; leave cores to other work
        net = TemporalUnet(384, 6, 4, dim=32, dim_mults=(1, 4, 8))
        self.diffusion = GaussianDiffusion(net, 384, 4, 2, n_timesteps=256, clip_denoised=True, predict_epsilon=False)
        self.diffusion.load_state_dict({k: v for k, v in DATA['model'].items() if not k.startswith('loss_fn')}, strict=False)
        self.diffusion.model = GpuUnet(net)
        self.policy = types.SimpleNamespace(normalizer=Normalizer(), action_dim=2, _format_conditions=self._cond)
        self.horizon, self.n_diffusion_steps, self.device = 384, 256, 'cuda'

    def _cond(self, cond, n):
        return {t: torch.tensor(self.policy.normalizer.normalize(v, 'observations'), dtype=torch.float32).repeat(n, 1)
                for t, v in cond.items()}

    def plan(self, obs, goal_xy, n=1, horizon=None, allow_longer=False):
        h, t0 = int(horizon or 384), time.perf_counter()
        c = self._cond({0: np.asarray(obs, dtype=np.float64), h - 1: np.array([goal_xy[0], goal_xy[1], 0., 0.])}, n)
        x = self.diffusion.conditional_sample(c, horizon=h, verbose=False).numpy()
        nz = self.policy.normalizer
        return nz.unnormalize(x[..., 2:], 'observations'), nz.unnormalize(x[..., :2], 'actions'), time.perf_counter() - t0


def seed_all(s):
    random.seed(s)
    np.random.seed(s)
    torch.manual_seed(s)


def no_sim(*a, **k):
    raise RuntimeError('gpu_run.py has no simulator')


fake = types.ModuleType('experiments.common.planner')
fake.FrozenDiffuserPlanner, fake.set_all_seeds, fake.waypoint_action = Planner, seed_all, no_sim
fake.load_env = lambda name: types.SimpleNamespace(
    maze_arr=DATA['maze'].numpy(), dt=0.01, _target=np.array([7., 9.]), seed=lambda *a: None, reset=lambda: None, step=no_sim)
import experiments.common  # noqa: E402
sys.modules['experiments.common.planner'] = experiments.common.planner = fake

if __name__ == '__main__':
    script = os.path.join(REPO, sys.argv[1]) if not os.path.isabs(sys.argv[1]) else sys.argv[1]
    sys.argv = [script] + sys.argv[2:]
    sys.path.insert(0, os.path.dirname(script))
    runpy.run_path(script, run_name='__main__')
