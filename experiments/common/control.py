"""
Torch-free pieces of the control loop (importable without the model, e.g. by offline tests).
experiments.common.planner re-exports both names, so existing imports keep working.
"""
import random

import numpy as np


def set_all_seeds(seed):
    random.seed(seed)
    np.random.seed(seed)
    try:
        import torch
    except ImportError:          # offline tests without torch
        return
    torch.manual_seed(seed)


def waypoint_action(sequence, t, state):
    """The original plan_maze2d.py controller: track plan point t+1 (position + velocity error).
    After the plan is exhausted, steer to the last plan point with zero target velocity.
    `t` is the index into THIS plan, i.e. control steps since the plan was made (t - plan_start)."""
    if t < len(sequence) - 1:
        next_waypoint = sequence[t + 1]
    else:
        next_waypoint = sequence[-1].copy()
        next_waypoint[2:] = 0
    return next_waypoint[:2] - state[:2] + (next_waypoint[2:] - state[2:])
