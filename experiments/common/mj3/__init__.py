"""
Run the frozen Diffuser + our experiments without mujoco-py / d4rl / gym 0.18 (e.g. on Apple Silicon).

install() registers small stand-in modules BEFORE diffuser is imported:
  gym       -> make(name) returns experiments.common.mj3.maze_env.MazeEnv behind a TimeLimit-like wrapper
  d4rl      -> empty (diffuser only imports it to register the envs)
  mujoco_py -> empty (only MuJoCoRenderer, unused for maze2d, touches it)
  skvideo   -> empty (video writing, unused)
It also restores the collections.Mapping alias removed in Python 3.10. Real packages win if they are
importable, except gym/d4rl, which are always replaced so that the
maze2d envs come from maze_env.py. Nothing in diffuser/ is modified.

    python -m experiments.common.mj3.run experiments/rerouting/run_replan.py --config ...
"""
import importlib.util
import sys
import types


class _TimeLimit:
    def __init__(self, env):
        self.env = env
        self._max_episode_steps = env._max_episode_steps

    @property
    def unwrapped(self):
        return self.env

    def __getattr__(self, k):
        return getattr(self.env, k)


def make(name, **kwargs):
    from experiments.common.mj3.maze_env import MazeEnv, REGISTRY
    if name not in REGISTRY:
        raise KeyError(f'mj3 shim only provides {sorted(REGISTRY)}, not {name}')
    return _TimeLimit(MazeEnv(name, **kwargs))


def _stub(name, **attrs):
    mod = types.ModuleType(name)
    mod.__dict__.update(attrs)
    mod.__mj3_stub__ = True
    sys.modules[name] = mod
    return mod


def install():
    if getattr(sys.modules.get('gym'), '__mj3_stub__', False):
        return
    # Python >= 3.10 removed the collections.Mapping alias that diffuser/utils/config.py uses
    import collections
    import collections.abc
    for name in ('Mapping', 'MutableMapping', 'Sequence', 'Iterable'):
        if not hasattr(collections, name):
            setattr(collections, name, getattr(collections.abc, name))
    # numpy >= 1.24 removed np.int / np.float / np.bool, which were plain aliases of the builtins
    import numpy as np
    for name, typ in (('int', int), ('float', float), ('bool', bool), ('object', object)):
        if name not in np.__dict__:
            setattr(np, name, typ)
    _stub('gym', make=make, __version__='mj3-shim')
    _stub('d4rl')
    for name in ('mujoco_py', 'skvideo'):
        if importlib.util.find_spec(name) is None:
            _stub(name)
    if 'skvideo' in sys.modules and getattr(sys.modules['skvideo'], '__mj3_stub__', False):
        sys.modules['skvideo'].io = _stub('skvideo.io')
