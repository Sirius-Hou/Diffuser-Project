"""
Window-stitched long-horizon sampling with the frozen Diffuser (exploratory, local branch alec/ext/map-free, 2026-11-29).

Budget law (report Sec. VI-C): one plan of the trained horizon H covers about v*H cells, the arc length of an
H-step training window. Sampling one longer sequence in a single piece leaves the training distribution
(diag/trigger_sampling.py: H = 384 / 512 / 640 gave 85 / 40 / 14 valid plans of 1408). Here a sequence of length
L > H is denoised by the unchanged U-Net on overlapping windows of the trained length H, starting at 0, S, 2S, ...,
L - H. At every reverse step each window predicts x0-hat for its own span; the predictions are averaged where
windows overlap (MultiDiffusion, Bar-Tal et al., ICML 2023) and the library's posterior step is taken on the whole
sequence. Start (index 0) and goal (index L - 1) are inpainted on the whole sequence, as in the original sampler.
Every window the U-Net sees has the trained length, and each U-Net call is the trained one (the U-Net is fully
convolutional and ignores `cond`).

boundary
  'x0'  : in training the window's first and last states are clean (inpainting is applied to the noisy input,
          GaussianDiffusion.p_losses). Window ends inside the sequence have no condition, so before the U-Net call
          they are set, in that window's copy only, to the previous step's averaged x0-hat.
  'none': inner window ends stay noisy.
In both cases the U-Net output at a window's own ends is not trained (training overwrites it with the condition),
so it gets a tiny weight in the average.

Cost: every reverse step costs one U-Net call per window, so a sample costs len(starts) * T network evaluations.
With L = H there is one window and the output equals planner.plan for the same random state (checked by
diag/stitch_long.py --mode check).
"""
import numpy as np
import torch

from diffuser.models.helpers import apply_conditioning

END_WEIGHT = 1e-3


def window_starts(length, horizon, stride):
    assert length >= horizon and (length - horizon) % stride == 0, (length, horizon, stride)
    return list(range(0, length - horizon + 1, stride))


def stitch_sample(planner, obs, goal_xy, n, length, stride=None, boundary='x0', trace_steps=(), window=None):
    """Returns (observations [n, L, 4], actions [n, L, 2], info). info['x0'][j] is the averaged x0-hat (unnormalized
    observations, numpy [n, L, 4]) at denoising step j (0-based, 0 = noisiest) for j in trace_steps."""
    dif, policy = planner.diffusion, planner.policy
    norm, A, T, D = policy.normalizer, dif.action_dim, dif.n_timesteps, dif.transition_dim
    H = int(window or planner.horizon)
    L = int(length)
    stride = int(stride or H // 2)
    starts = window_starts(L, H, stride)
    W = len(starts)
    dev = planner.device
    cond = policy._format_conditions({0: np.asarray(obs, dtype=np.float64),
                                      L - 1: np.array([goal_xy[0], goal_xy[1], 0.0, 0.0])}, n)
    w = torch.ones(H, device=dev)
    w[0] = w[-1] = END_WEIGHT
    wsum = torch.zeros(L, device=dev)
    for s in starts:
        wsum[s:s + H] += w
    inner_lo = [k for k, s in enumerate(starts) if s > 0]               # windows whose first state is inside
    inner_hi = [k for k, s in enumerate(starts) if s + H < L]           # windows whose last state is inside
    traced = {}

    x = apply_conditioning(torch.randn((n, L, D), device=dev), cond, A)
    x0_prev = None
    with torch.no_grad():
        for i in reversed(range(T)):
            j = T - 1 - i
            xw = torch.stack([x[:, s:s + H] for s in starts], 1)         # [n, W, H, D]
            if boundary == 'x0' and x0_prev is not None:
                xw = xw.clone()
                for k in inner_lo:
                    xw[:, k, 0, A:] = x0_prev[:, starts[k], A:]
                for k in inner_hi:
                    xw[:, k, H - 1, A:] = x0_prev[:, starts[k] + H - 1, A:]
            xw = xw.reshape(n * W, H, D)
            tw = torch.full((n * W,), i, device=dev, dtype=torch.long)
            out = dif.predict_start_from_noise(xw, t=tw, noise=dif.model(xw, cond, tw))
            if dif.clip_denoised:
                out = out.clamp(-1., 1.)
            out = out.reshape(n, W, H, D)
            x0 = torch.zeros((n, L, D), device=dev)
            for k, s in enumerate(starts):
                x0[:, s:s + H] += w[None, :, None] * out[:, k]
            x0 = x0 / wsum[None, :, None]
            if j in trace_steps:
                traced[j] = norm.unnormalize(x0[..., A:].cpu().numpy(), 'observations')
            t = torch.full((n,), i, device=dev, dtype=torch.long)
            mean, _, logvar = dif.q_posterior(x_start=x0, x_t=x, t=t)
            noise = torch.randn_like(x)
            nonzero = (1 - (t == 0).float()).reshape(n, 1, 1)
            x = apply_conditioning(mean + nonzero * (0.5 * logvar).exp() * noise, cond, A)
            x0_prev = x0
    sample = x.detach().cpu().numpy()
    return (norm.unnormalize(sample[:, :, A:], 'observations'), norm.unnormalize(sample[:, :, :A], 'actions'),
            dict(windows=W, starts=starts, nfe_per_sample=W * T, x0=traced))
