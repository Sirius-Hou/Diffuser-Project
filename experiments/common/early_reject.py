"""
Early rejection for best-of-N with the frozen Diffuser (exploratory, local branch alec/ext/early-reject, 2026-11-28).

The corridor a plan takes is fixed early in denoising (corridor F3). er_sample draws particles in chunks, runs each
chunk to denoising step `check_step` (0-based, of T = 256), drops the particles whose clean-trajectory estimate x0-hat
already hits the obstacle, and denoises only the survivors to the end. It stops when a chunk yields a finished plan
clear of the obstacle, or when the next chunk would exceed the NFE budget (default: best-of-16 = 16 x T).

The reverse step is the library's (GaussianDiffusion.p_sample): at the check step the U-Net output is reused for the
step itself, so each particle costs check_step + 1 network evaluations if rejected and T if kept. With check_step >= T
nothing is rejected and a chunk is plain sampling (same numbers as planner.plan for the same random state).
Only for the maze2d models, whose U-Net predicts x0 directly (predict_epsilon False).
"""
import time

import numpy as np
import torch

from diffuser.models.helpers import apply_conditioning

from . import obstacles as ob


def _first_hits(xy, obstacle, margin):
    """xy [n, P, 2] -> index of the first point (or midpoint) within ball radius + margin of the obstacle, or P."""
    out = []
    for p in xy:
        k = ob.first_collision(p, obstacle, margin)
        out.append(len(p) if k is None else k)
    return np.array(out)


def er_sample(planner, obs, goal_xy, obstacle, margin, horizon=None, check_step=32, chunk=16,
              nfe_budget=None, stop_on_clear=True):
    """Returns (observations [m, H, 4], actions [m, H, 2], info). The returned plans are the finished survivors, or
    if every particle was rejected, the one whose x0-hat hit the obstacle latest, finished as a fallback."""
    dif, policy = planner.diffusion, planner.policy
    assert not dif.predict_epsilon
    norm, A, T = policy.normalizer, dif.action_dim, dif.n_timesteps
    h = planner.horizon if horizon is None else int(horizon)
    nfe_budget = nfe_budget or 16 * T
    goal = np.array([goal_xy[0], goal_xy[1], 0.0, 0.0])
    j_check = min(check_step, T)
    t0 = time.perf_counter()

    def denoise(x, cond, steps):
        """Run the reverse steps `steps` (descending i) on x; returns x."""
        for i in steps:
            t = torch.full((len(x),), i, device=x.device, dtype=torch.long)
            x = apply_conditioning(dif.p_sample(x, cond, t), cond, A)
        return x

    plans_obs, plans_act = [], []
    info = dict(particles=0, rejected=0, nfe=0, chunks=0, fallback=False)
    best_fallback = None                                   # (first-hit index, x, cond, i_next)
    while info['nfe'] + chunk * min(j_check + 1, T) <= nfe_budget or info['chunks'] == 0:
        info['chunks'] += 1
        n = chunk
        cond = policy._format_conditions({0: np.asarray(obs, dtype=np.float64), h - 1: goal}, n)
        x = apply_conditioning(torch.randn((n, h, dif.transition_dim), device=planner.device), cond, A)
        i_check = T - 1 - j_check                          # reverse index of the check step
        with torch.no_grad():
            x = denoise(x, cond, range(T - 1, max(i_check, -1), -1))      # steps 0 .. j_check - 1
            info['particles'] += n
            if i_check < 0:                                  # no check: plain sampling
                info['nfe'] += n * T
                keep = np.ones(n, dtype=bool)
            else:
                t = torch.full((n,), i_check, device=x.device, dtype=torch.long)
                x_recon = dif.model(x, cond, t)
                if dif.clip_denoised:
                    x_recon = x_recon.clamp(-1., 1.)
                xy = norm.unnormalize(x_recon[..., A:].detach().cpu().numpy(), 'observations')[:, 1:h - 1, :2]
                first = _first_hits(xy.astype(np.float64), obstacle, margin)
                keep = first == xy.shape[1]
                # the library's reverse step, reusing this U-Net output
                mean, _, logvar = dif.q_posterior(x_start=x_recon, x_t=x, t=t)
                noise = torch.randn_like(x)
                nonzero = (1 - (t == 0).float()).reshape(n, 1, 1)
                x = apply_conditioning(mean + nonzero * (0.5 * logvar).exp() * noise, cond, A)
                info['nfe'] += n * (j_check + 1)
                info['rejected'] += int((~keep).sum())
                if not keep.any():
                    k = int(np.argmax(first))
                    if best_fallback is None or first[k] > best_fallback[0]:
                        best_fallback = (int(first[k]), x[k:k + 1].clone(), {key: v[k:k + 1] for key, v in cond.items()})
                    continue
                idx = torch.tensor(np.flatnonzero(keep), device=x.device)
                x, cond = x[idx], {key: v[idx] for key, v in cond.items()}
                x = denoise(x, cond, range(i_check - 1, -1, -1))
                info['nfe'] += len(idx) * (T - j_check - 1)
        sample = x.detach().cpu().numpy()
        o = norm.unnormalize(sample[:, :, A:], 'observations')
        plans_obs.append(o)
        plans_act.append(norm.unnormalize(sample[:, :, :A], 'actions'))
        if stop_on_clear and any(ob.first_collision(p[:, :2], obstacle, margin) is None for p in o):
            break
    if not plans_obs:                                      # every particle rejected: finish the latest-hitting one
        _, x, cond = best_fallback
        with torch.no_grad():
            x = denoise(x, cond, range(T - 2 - j_check, -1, -1))
        info['nfe'] += T - j_check - 1
        info['fallback'] = True
        sample = x.detach().cpu().numpy()
        plans_obs.append(norm.unnormalize(sample[:, :, A:], 'observations'))
        plans_act.append(norm.unnormalize(sample[:, :, :A], 'actions'))
    info['time_s'] = time.perf_counter() - t0
    return np.concatenate(plans_obs), np.concatenate(plans_act), info
