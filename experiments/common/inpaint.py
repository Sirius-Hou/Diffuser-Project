"""
Reverse-diffusion sampling with a custom horizon and position-only (x, y) inpainting.

Why this file exists instead of editing the library:
  * Policy.__call__ does not accept a horizon (GaussianDiffusion.conditional_sample does).
  * diffuser.models.helpers.apply_conditioning (L90) overwrites ALL observation columns
    x[:, t, action_dim:] = val  ->  x, y, vx, vy. Pinning an intermediate waypoint that way also fixes its
    velocity (0 = "stop here"). For the intermediate-inpainting variant we want to pin only x, y.

This is a copy of GaussianDiffusion.p_sample_loop (diffuser/models/diffusion.py L136-159) with the
conditioning step swapped. It calls the frozen model's own p_sample, so the network, the weights,
the 256-step schedule and q_posterior are untouched. With no xy conditions the RNG call sequence is
the same as p_sample_loop, so results match the library sampler for the same seed and horizon.
"""
import numpy as np


def round_horizon(h, multiple=4):
    """TemporalUnet downsamples twice (dim_mults (1, 4, 8)), so the horizon must be a multiple of 4."""
    return max(multiple, int(np.ceil(h / multiple)) * multiple)


def _normalize_obs(normalizer, obs):
    return normalizer.normalize(np.asarray(obs, dtype=np.float64), 'observations')


def _normalize_xy(normalizer, xy, obs_dim):
    full = np.zeros(obs_dim, dtype=np.float64)
    full[:2] = xy
    return _normalize_obs(normalizer, full)[:2]       # LimitsNormalizer is per-dimension


def sample(diffusion, normalizer, cond_full, cond_xy=None, batch_size=1, horizon=None):
    """Sample `batch_size` trajectories.

    cond_full : {t: obs (obs_dim,)}  all observation columns pinned (start / segment end, like the original)
    cond_xy   : {t: xy (2,)}         only x, y pinned (intermediate waypoints)
    Returns (observations [B, H, obs_dim], actions [B, H, action_dim]) in real (unnormalized) units.
    """
    import torch                                   # lazy: round_horizon() must work without torch
    with torch.no_grad():
        return _sample(torch, diffusion, normalizer, cond_full, cond_xy, batch_size, horizon)


def _sample(torch, diffusion, normalizer, cond_full, cond_xy, batch_size, horizon):
    horizon = int(horizon or diffusion.horizon)
    assert horizon % 4 == 0, f'horizon {horizon} must be a multiple of 4'
    cond_xy = cond_xy or {}
    a_dim, o_dim = diffusion.action_dim, diffusion.observation_dim
    device = diffusion.betas.device
    for t in list(cond_full) + list(cond_xy):
        assert 0 <= t < horizon, f'condition index {t} outside horizon {horizon}'

    def to_t(v):
        return torch.tensor(np.asarray(v), dtype=torch.float32, device=device)[None].repeat(batch_size, 1)

    full = {int(t): to_t(_normalize_obs(normalizer, v)) for t, v in cond_full.items()}
    xy = {int(t): to_t(_normalize_xy(normalizer, v, o_dim)) for t, v in cond_xy.items()}

    def condition(x):
        for t, val in xy.items():
            x[:, t, a_dim:a_dim + 2] = val.clone()
        for t, val in full.items():               # same as helpers.apply_conditioning
            x[:, t, a_dim:] = val.clone()
        return x

    x = torch.randn((batch_size, horizon, a_dim + o_dim), device=device)
    x = condition(x)
    for i in reversed(range(diffusion.n_timesteps)):
        ts = torch.full((batch_size,), i, device=device, dtype=torch.long)
        x = diffusion.p_sample(x, full, ts)       # the model ignores `cond`; kept for signature parity
        x = condition(x)

    x = x.detach().cpu().numpy()
    actions = normalizer.unnormalize(x[:, :, :a_dim], 'actions')
    observations = normalizer.unnormalize(x[:, :, a_dim:], 'observations')
    return observations, actions
