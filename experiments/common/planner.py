"""
Thin wrapper around the frozen pretrained Diffuser (shared by all experiments).

Implements the team interface  plan(state, goal, H, N) -> N trajectories  without touching
the model: by default it calls the original diffuser.guides.policies.Policy with the same goal
inpainting as scripts/plan_maze2d.py:  cond = {0: current_obs, H-1: [goal_x, goal_y, 0, 0]}.
A shorter horizon, a position-only goal, or intermediate x-y waypoints go through
experiments/common/inpaint.py, which reuses the frozen model's own p_sample.
"""
import contextlib
import io
import os
import time

import numpy as np
import torch

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))

with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
    import diffuser.utils as utils
    import diffuser.datasets as datasets
    from diffuser.guides.policies import Policy

from experiments.common.control import set_all_seeds, waypoint_action  # noqa: E402,F401  (re-exported)


def load_env(env_name):
    """Unwrapped d4rl env with .max_episode_steps (same as diffuser.datasets.load_environment)."""
    return datasets.load_environment(env_name)


class FrozenDiffuserPlanner:
    def __init__(self, env_name='maze2d-large-v1', loadpath='diffusion/H384_T256', epoch='latest',
                 device='cpu', logbase=None, threads=0):
        if threads and threads > 0:
            torch.set_num_threads(threads)
        logbase = logbase or os.path.join(REPO, 'logs')
        t0 = time.perf_counter()
        with contextlib.redirect_stdout(io.StringIO()):
            self.experiment = utils.load_diffusion(logbase, env_name, loadpath, epoch=epoch, device=device)
        self.load_time_s = time.perf_counter() - t0
        self.diffusion = self.experiment.ema
        self.policy = Policy(self.diffusion, self.experiment.dataset.normalizer)
        self.horizon = self.diffusion.horizon
        self.n_diffusion_steps = self.diffusion.n_timesteps
        self.epoch = self.experiment.epoch
        self.device = device

    def plan(self, obs, goal_xy, n=1, horizon=None, goal_mode='full', xy_waypoints=None):
        """Team interface  plan(狀態, 終點, 長度, N) -> N trajectories.

        Sample n plans from `obs` (4-d [x, y, vx, vy]) to goal_xy, rebuilding the conditions every call:
        cond = {0: obs, H-1: [goal_x, goal_y, 0, 0]} (the original goal inpainting).
          horizon      : plan length H (rounded up to a multiple of 4); None = the trained 384.
          goal_mode    : 'full' pins (x, y, 0, 0) at H-1 like the original (the ball stops there);
                         'xy' pins only the end position and leaves the end velocity free.
          xy_waypoints : optional {t: (x, y)} intermediate points pinned on position only (inpainting).
        With horizon=None, goal_mode='full' and no waypoints this is exactly the original Policy call
        (B0 path, bit-identical to scripts/plan_maze2d.py); otherwise experiments.common.inpaint.sample is
        used, which runs the same frozen p_sample with a different conditioning step.

        Returns (observations [n, H, 4], actions [n, H, 2], wall-clock seconds)."""
        from experiments.common import inpaint
        assert goal_mode in ('full', 'xy'), goal_mode
        H = self.horizon if horizon is None else inpaint.round_horizon(horizon)
        goal_xy = np.asarray(goal_xy, dtype=np.float64)[:2]
        cond = {0: np.asarray(obs, dtype=np.float64)}
        xy = {int(t): np.asarray(p, dtype=np.float64)[:2] for t, p in (xy_waypoints or {}).items()
              if 0 < int(t) < H - 1}
        if goal_mode == 'full':
            cond[H - 1] = np.array([goal_xy[0], goal_xy[1], 0.0, 0.0])
        else:
            xy[H - 1] = goal_xy
        t0 = time.perf_counter()
        if H == self.horizon and goal_mode == 'full' and not xy:
            with contextlib.redirect_stdout(io.StringIO()):     # silence the sampling progress bar
                _, samples = self.policy(cond, batch_size=n)
            observations, actions = samples.observations, samples.actions
        else:
            observations, actions = inpaint.sample(self.diffusion, self.experiment.dataset.normalizer,
                                                   cond, xy, batch_size=n, horizon=H)
        return observations, actions, time.perf_counter() - t0

    def meta(self):
        return dict(diffusion_epoch=self.epoch, horizon=self.horizon,
                    n_diffusion_steps=self.n_diffusion_steps, device=self.device,
                    torch_threads=torch.get_num_threads(), torch_version=torch.__version__,
                    load_time_s=self.load_time_s)
