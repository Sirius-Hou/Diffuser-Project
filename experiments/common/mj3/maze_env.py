"""
D4RL maze2d point-mass env re-implemented on the official `mujoco` (3.x) Python bindings.

Why: mujoco-py 2.0 + MuJoCo 2.0 (what the team's WSL / Colab setup uses) do not run on Apple Silicon.
This is a line-by-line port of d4rl.pointmaze.maze_model.MazeEnv (Farama D4RL @ f2a05c0, Apache-2.0)
and the parts of gym 0.18 MujocoEnv it relies on (MIT):
  * the same MJCF (point_maze(): timestep 0.01, Euler, damping 1, gear 100, walls as 1x1 boxes at
    (i+1, j+1), particle at (1.2, 1.2)), minus the `coordinate="local"` compiler attribute that MuJoCo 3
    removed (local is the only behaviour left, so the model is unchanged);
  * the same step(): clip action to [-1, 1], clip qvel to [-5, 5], one physics step, sparse reward;
  * the same reset(): gym 0.18 seeding (hash_seed -> RandomState), empty+goal cells sorted,
    U(-0.1, 0.1) position jitter, N(0, 0.1) velocity, so a given env.seed(s) gives the same start
    state as the original.
Physics can still differ slightly between MuJoCo 2.0 and 3.x; validate against the WSL B0 results
(experiments/common/mj3/validate_sim.py) and report the simulator version.
"""
import os

import numpy as np

import mujoco

from experiments.common.mj3 import seeding

WALL, EMPTY, GOAL = 10, 11, 12

LARGE_MAZE = (
    "############\\" "#OOOO#OOOOO#\\" "#O##O#O#O#O#\\" "#OOOOOO#OOO#\\" "#O####O###O#\\"
    "#OO#O#OOOOO#\\" "##O#O#O#O###\\" "#OO#OOO#OGO#\\" "############"
)
MEDIUM_MAZE = (
    "########\\" "#OO##OO#\\" "#OO#OOO#\\" "##OOO###\\" "#OO#OOO#\\" "#O#OO#O#\\" "#OOO#OG#\\" "########"
)
U_MAZE = "#####\\" "#GOO#\\" "###O#\\" "#OOO#\\" "#####"

# name: (maze spec, max_episode_steps, dataset file, D4RL ref min, ref max)   (d4rl/pointmaze/__init__.py, infos.py)
REGISTRY = {
    'maze2d-large-v1': (LARGE_MAZE, 800, 'maze2d-large-sparse-v1.hdf5', 6.7, 273.99),
    'maze2d-medium-v1': (MEDIUM_MAZE, 600, 'maze2d-medium-sparse-v1.hdf5', 13.13, 277.39),
    'maze2d-umaze-v1': (U_MAZE, 300, 'maze2d-umaze-sparse-v1.hdf5', 23.85, 161.86),
}
DATASET_URL = 'http://rail.eecs.berkeley.edu/datasets/offline_rl/maze2d/'


def parse_maze(maze_str):
    lines = maze_str.strip().split('\\')
    arr = np.zeros((len(lines), len(lines[0])), dtype=np.int32)
    for w, line in enumerate(lines):
        for h, tile in enumerate(line):
            arr[w][h] = WALL if tile == '#' else GOAL if tile == 'G' else EMPTY
    return arr


def point_maze_xml(maze_str):
    """MJCF identical to d4rl.pointmaze.maze_model.point_maze (minus coordinate="local")."""
    maze = parse_maze(maze_str)
    walls = []
    for w in range(maze.shape[0]):
        for h in range(maze.shape[1]):
            if maze[w, h] == WALL:
                walls.append(f'<geom conaffinity="1" type="box" name="wall_{w}_{h}" material="wall" '
                             f'pos="{w + 1.0} {h + 1.0} 0" size="0.5 0.5 0.2"/>')
    return f"""<mujoco model="point_maze">
  <compiler inertiafromgeom="true" angle="radian"/>
  <option timestep="0.01" gravity="0 0 0" iterations="20" integrator="Euler"/>
  <default>
    <joint damping="1" limited="false"/>
    <geom friction=".5 .1 .1" density="1000" margin="0.002" condim="1" contype="2" conaffinity="1"/>
  </default>
  <asset>
    <texture type="2d" name="groundplane" builtin="checker" rgb1="0.2 0.3 0.4" rgb2="0.1 0.2 0.3" width="100" height="100"/>
    <texture name="skybox" type="skybox" builtin="gradient" rgb1=".4 .6 .8" rgb2="0 0 0" width="800" height="800" mark="random" markrgb="1 1 1"/>
    <material name="groundplane" texture="groundplane" texrepeat="20 20"/>
    <material name="wall" rgba=".7 .5 .3 1"/>
    <material name="target" rgba=".6 .3 .3 1"/>
  </asset>
  <visual>
    <headlight ambient=".4 .4 .4" diffuse=".8 .8 .8" specular="0.1 0.1 0.1"/>
    <map znear=".01"/>
    <quality shadowsize="2048"/>
  </visual>
  <worldbody>
    <geom name="ground" size="40 40 0.25" pos="0 0 -0.1" type="plane" contype="1" conaffinity="0" material="groundplane"/>
    <body name="particle" pos="1.2 1.2 0">
      <geom name="particle_geom" type="sphere" size="0.1" rgba="0.0 0.0 1.0 0.0" contype="1"/>
      <site name="particle_site" pos="0.0 0.0 0" size="0.2" rgba="0.3 0.6 0.3 1"/>
      <joint name="ball_x" type="slide" pos="0 0 0" axis="1 0 0"/>
      <joint name="ball_y" type="slide" pos="0 0 0" axis="0 1 0"/>
    </body>
    <site name="target_site" pos="0.0 0.0 0" size="0.2" material="target"/>
    {chr(10).join('    ' + w for w in walls).strip()}
  </worldbody>
  <actuator>
    <motor joint="ball_x" ctrlrange="-1.0 1.0" ctrllimited="true" gear="100"/>
    <motor joint="ball_y" ctrlrange="-1.0 1.0" ctrllimited="true" gear="100"/>
  </actuator>
</mujoco>"""


# ------------------------------------------------------------------ mujoco-py-like views
class _Contact:
    __slots__ = ('geom1', 'geom2', 'dist')

    def __init__(self, g1, g2, dist):
        self.geom1, self.geom2, self.dist = int(g1), int(g2), float(dist)


class SimModel:
    """The subset of mujoco_py.PyMjModel used by Diffuser / our experiments."""

    def __init__(self, m):
        self._m = m

    def __getattr__(self, k):
        return getattr(self._m, k)

    def geom_id2name(self, i):
        return mujoco.mj_id2name(self._m, mujoco.mjtObj.mjOBJ_GEOM, i)

    def site_name2id(self, name):
        return mujoco.mj_name2id(self._m, mujoco.mjtObj.mjOBJ_SITE, name)

    def body_name2id(self, name):
        return mujoco.mj_name2id(self._m, mujoco.mjtObj.mjOBJ_BODY, name)


class SimData:
    def __init__(self, d):
        self._d = d

    def __getattr__(self, k):
        return getattr(self._d, k)

    @property
    def contact(self):
        c = self._d.contact
        return [_Contact(c.geom[i][0], c.geom[i][1], c.dist[i]) for i in range(self._d.ncon)]


class Sim:
    def __init__(self, m, d):
        self.model, self.data = SimModel(m), SimData(d)
        self._m, self._d = m, d

    def reset(self):
        mujoco.mj_resetData(self._m, self._d)

    def forward(self):
        mujoco.mj_forward(self._m, self._d)

    def step(self):
        mujoco.mj_step(self._m, self._d)


class Box:
    def __init__(self, low, high, dtype):
        self.low, self.high = np.asarray(low, dtype), np.asarray(high, dtype)
        self.shape, self.dtype = self.low.shape, np.dtype(dtype)

    def sample(self):
        return np.random.uniform(self.low, self.high).astype(self.dtype)


# ------------------------------------------------------------------ the env
class MazeEnv:
    def __init__(self, name='maze2d-large-v1', reward_type='sparse', reset_target=False):
        spec, self._max_episode_steps, self._dataset_file, self.ref_min_score, self.ref_max_score = REGISTRY[name]
        self.name = self.spec_id = name
        self.reset_target = reset_target
        self.str_maze_spec = spec
        self.maze_arr = parse_maze(spec)
        self.reward_type = reward_type
        self.reset_locations = sorted(zip(*np.where(self.maze_arr == EMPTY)))
        self._target = np.array([0.0, 0.0])

        m = mujoco.MjModel.from_xml_string(point_maze_xml(spec))
        d = mujoco.MjData(m)
        self.sim = Sim(m, d)
        self.model, self.data = self.sim.model, self.sim.data
        self.frame_skip = 1
        self.init_qpos = d.qpos.ravel().copy()
        self.init_qvel = d.qvel.ravel().copy()
        lo, hi = m.actuator_ctrlrange.copy().astype(np.float32).T
        self.action_space = Box(lo, hi, np.float32)
        self.observation_space = Box(-np.inf * np.ones(m.nq + m.nv), np.inf * np.ones(m.nq + m.nv), np.float64)
        self.seed()

        self.goal_locations = list(zip(*np.where(self.maze_arr == GOAL)))
        if len(self.goal_locations) == 1:
            self.set_target(self.goal_locations[0])
        else:
            self.set_target(np.array(self.reset_locations[0]).astype(self.observation_space.dtype))
        self.empty_and_goal_locations = self.reset_locations + self.goal_locations

    # ---- gym 0.18 MujocoEnv
    @property
    def dt(self):
        return self.sim._m.opt.timestep * self.frame_skip

    @property
    def unwrapped(self):
        return self

    def seed(self, seed=None):
        self.np_random, seed = seeding.np_random(seed)
        return [seed]

    def reset(self):
        self.sim.reset()
        return self.reset_model()

    def set_state(self, qpos, qvel):
        qpos, qvel = np.asarray(qpos, dtype=np.float64), np.asarray(qvel, dtype=np.float64)
        assert qpos.shape == (self.sim._m.nq,) and qvel.shape == (self.sim._m.nv,)
        self.sim._d.qpos[:] = qpos
        self.sim._d.qvel[:] = qvel
        self.sim.forward()

    def do_simulation(self, ctrl, n_frames):
        self.sim._d.ctrl[:] = ctrl
        for _ in range(n_frames):
            self.sim.step()

    def state_vector(self):
        return np.concatenate([self.sim._d.qpos.flat, self.sim._d.qvel.flat])

    # ---- d4rl MazeEnv
    def step(self, action):
        action = np.clip(action, -1.0, 1.0)
        self.clip_velocity()
        self.do_simulation(action, self.frame_skip)
        self.set_marker()
        ob = self._get_obs()
        if self.reward_type == 'sparse':
            reward = 1.0 if np.linalg.norm(ob[0:2] - self._target) <= 0.5 else 0.0
        else:
            reward = np.exp(-np.linalg.norm(ob[0:2] - self._target))
        return ob, reward, False, {}

    def _get_obs(self):
        return np.concatenate([self.sim._d.qpos, self.sim._d.qvel]).ravel()

    def get_target(self):
        return self._target

    def set_target(self, target_location=None):
        if target_location is None:
            idx = self.np_random.choice(len(self.empty_and_goal_locations))
            loc = np.array(self.empty_and_goal_locations[idx]).astype(self.observation_space.dtype)
            target_location = loc + self.np_random.uniform(low=-.1, high=.1, size=self.sim._m.nq)
        self._target = target_location

    def set_marker(self):
        self.sim._d.site_xpos[self.model.site_name2id('target_site')] = \
            np.array([self._target[0] + 1, self._target[1] + 1, 0.0])

    def clip_velocity(self):
        self.set_state(self.sim._d.qpos.copy(), np.clip(self.sim._d.qvel, -5.0, 5.0))

    def reset_model(self):
        idx = self.np_random.choice(len(self.empty_and_goal_locations))
        loc = np.array(self.empty_and_goal_locations[idx]).astype(self.observation_space.dtype)
        qpos = loc + self.np_random.uniform(low=-.1, high=.1, size=self.sim._m.nq)
        qvel = self.init_qvel + self.np_random.randn(self.sim._m.nv) * .1
        self.set_state(qpos, qvel)
        if self.reset_target:
            self.set_target()
        return self._get_obs()

    # ---- d4rl OfflineEnv
    @property
    def dataset_url(self):
        return DATASET_URL + self._dataset_file

    def dataset_path(self):
        root = os.environ.get('D4RL_DATASET_DIR', os.path.expanduser('~/.d4rl/datasets'))
        path = os.path.join(root, self._dataset_file)
        if not os.path.exists(path):
            raise FileNotFoundError(f'{path} not found. Download {self.dataset_url} into $D4RL_DATASET_DIR.')
        return path

    def get_dataset(self, h5path=None):
        import h5py
        data = {}
        with h5py.File(h5path or self.dataset_path(), 'r') as f:
            def visit(name, obj):
                if isinstance(obj, h5py.Dataset):
                    data[name] = obj[()]
            f.visititems(visit)
        n = data['observations'].shape[0]
        for k in ('rewards', 'terminals'):
            if data[k].shape == (n, 1):
                data[k] = data[k][:, 0]
        return data

    def get_normalized_score(self, score):
        return (score - self.ref_min_score) / (self.ref_max_score - self.ref_min_score)
