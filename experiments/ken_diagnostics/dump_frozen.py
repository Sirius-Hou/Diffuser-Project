import sys
sys.path.insert(0, '.')
import numpy as np, torch
from experiments.common.planner import FrozenDiffuserPlanner, load_env
env = load_env('maze2d-large-v1')
p = FrozenDiffuserPlanner('maze2d-large-v1', 'diffusion/H384_T256', 'latest', 'cpu', threads=2)
n = p.policy.normalizer
def lim(k):
    z = n.normalizers[k]
    return type(z).__name__, np.asarray(z.mins), np.asarray(z.maxs)
print(lim('observations'), lim('actions'))
m = p.diffusion.model
torch.save(dict(model=p.diffusion.state_dict(), maze=torch.tensor(np.asarray(env.maze_arr).astype(int)),
                obs=[torch.tensor(x) for x in lim('observations')[1:]], act=[torch.tensor(x) for x in lim('actions')[1:]],
                nparams=sum(x.numel() for x in m.parameters())), sys.argv[1])
d = p.diffusion
print(type(m), d.clip_denoised, d.predict_epsilon, d.n_timesteps, d.transition_dim, d.action_dim, d.horizon)
print(m)
