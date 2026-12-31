#!/usr/bin/env python3
"""Multi-arm reaching cell: build a random episode, call a planner, score it in the simulator.

  python arena.py policy.py --seeds 0-3 --jobs 2 [--out results.jsonl] [--save DIR]
"""
import argparse
import concurrent.futures as cf
import json
import os
import pickle
import random
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

for _k in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS'):
  os.environ.setdefault(_k, '1')
os.environ.setdefault('MUJOCO_GL', 'disable')
os.environ.setdefault('JAX_PLATFORMS', 'cpu')
HERE = Path(__file__).resolve().parent
SIM = Path(os.environ.get('ARENA_SIM', HERE / 'sim')).resolve()  # ARENA_SIM=env: the complete environment, with display meshes
LIMIT_S = 60.0
CELLS = 6
FINE = 100  # contact checks per 0.1 s step, one every millisecond
KINDS = ('low', 'lifted', 'lifted-start', 'lifted-start-rail', 'moved-workpiece', 'random-boxes')  # by seed % 6

CHILD = r'''
import pickle, runpy, sys, time
from types import SimpleNamespace
import mujoco, numpy as np
policy, folder = sys.argv[1:]
raw = pickle.load(open(folder + '/problem.pkl', 'rb'))
raw['model'] = mujoco.MjModel.from_binary_path(folder + '/cell.mjb')
sys.path.insert(0, policy.rsplit('/', 1)[0])
sys.argv = [policy]
out = np.asarray(runpy.run_path(policy, run_name='policy')['plan'](SimpleNamespace(**raw)), np.float32)
np.save(folder + '/commands.npy', out)
'''


def cell_boxes(planning_env, world, seed, cached):
  """Workpiece decomposition; dev episodes draw one of CELLS stored ones instead of waiting a minute."""
  key = f"{'lifted' if 'lifted' in world else 'low'}_{seed // 2 % CELLS}.pkl"
  file = HERE / 'cells' / key
  if cached and file.exists():
    boxes = pickle.load(open(file, 'rb'))
    planning_env.decompose_obstacles = lambda **_: [planning_env.BoxInfo(**b) for b in boxes]


def fixed_hashes():
  """The simulator draws targets in the order of a Python set, so the hash seed is part of the problem."""
  if sys.flags.hash_randomization:
    os.environ['PYTHONHASHSEED'] = '0'
    os.execv(sys.executable, [sys.executable, *sys.argv])


def make_env(seed, targets=None, kind=None, cached=True, arms=8):
  """A PlanningEnv for one episode; seed % 6 selects the kind unless given.

  low                boxes at z 0-0.36, targets 0.6 m above them in free air (the published cell)
  lifted             boxes and targets together at z 0.6-0.96
  lifted-start       lifted, and every arm starts (and must end) in its own random pose
  lifted-start-rail  also every base is moved up to 0.35 m along its rail towards the middle
  moved-workpiece    lifted, workpiece at a random place, height and orientation, 20-60 targets, random
                     starts and rails
  random-boxes       30 random boxes filling the cell, 20-60 targets on them,
                     random starts, bases anywhere on their rails
  """
  import numpy as np
  if str(SIM) not in sys.path:
    sys.path.insert(0, str(SIM))
  if sys.flags.hash_randomization:
    raise RuntimeError('start Python with PYTHONHASHSEED=0: other values give other targets for the same seed')
  old = os.getcwd()
  os.chdir(SIM)
  try:
    from roboballet.environments import base_env, planning_env
    from roboballet.environments import target as target_lib
    kind = kind or KINDS[seed % len(KINDS)]
    rng = np.random.default_rng(seed)
    lifted = kind not in ('low', 'random-boxes')
    boxes = kind == 'random-boxes'
    count = int(rng.integers(20, 61)) if kind in KINDS[4:] else 40
    if targets is not None:
      count = len(targets)
    world = f"mujoco_world/{arms}_pandas_world{'_lifted' if lifted else ''}.xml"
    if not boxes:
      cell_boxes(planning_env, world, seed, cached)
    base = base_env.BaseEnvConfig(world_file_path=world, num_robots=arms, episode_timeout_s=count + 2.0,
                                  timestep_s=0.1, collision_margin=0.0)
    common = dict(base_config=base, targets_have_orientation=True, randomize_robot_placement=boxes,
                  collision_penalty_scaling=15.0, verify_targets_have_ik_solutions=False,
                  num_obstacles_to_generate=30 if boxes else 0,
                  obstacles_by_decomposition={} if boxes else {'workpiece': 30})
    random.seed(seed)
    np.random.seed(seed)
    if boxes:
      env = planning_env.PlanningEnv(planning_env.PlanningEnvConfig(num_targets_to_generate=count, **common))
      env.reset()
    else:
      if targets is None:
        sampler = planning_env.PlanningEnv(
            planning_env.PlanningEnvConfig(num_targets_to_generate=count, **common))
        sampler.reset()
        # Targets sit 0.6 m up in every cell; only in the low one does the workpiece stay behind.
        lift = np.array([0., 0., 0. if lifted else .6], np.float32)
        targets = [target_lib.TargetInfo(position=t.position + lift, rotation=t.rotation)
                   for t, _ in sampler._targets]
        random.seed(seed)
        np.random.seed(seed)
      env = planning_env.PlanningEnv(planning_env.PlanningEnvConfig(
          num_targets_to_generate=0, fixed_targets=targets, **common))
      env.reset()
    if kind == 'moved-workpiece':
      move_workpiece(env, rng)
    if 'start' in kind or kind in KINDS[4:]:
      randomize(env, planning_env, rng, 'rail' in kind or kind == 'moved-workpiece')
    env.kind = kind
    limit_speed(env)
    return env
  finally:
    os.chdir(old)


def limit_speed(env):
  """The release limits acceleration only, and drives arms home at up to 2.5 rad/s. Hold every joint to its limit."""
  import numpy as np
  move, vmax = env._move_robots, env._config.max_joint_velocity
  env._move_robots = lambda velocities: move(np.clip(velocities, -vmax, vmax))


def move_workpiece(env, rng):
  """Turn and shift the workpiece, its boxes and its targets together, clear of the arms."""
  import numpy as np
  from scipy.spatial.transform import Rotation
  world = env.world
  names = [name for name, _ in env._generated_obstacles]  # these boxes replaced the workpiece
  before = {name: np.asarray(world.GetWorldTransform(name)).copy() for name in names}
  center = np.array([0., 0., .78])
  while True:
    turn = Rotation.from_euler('zyx', [rng.uniform(-np.pi, np.pi), *rng.uniform(-.35, .35, 2)]).as_matrix()
    shift = rng.uniform([-.12, -.12, -.1], [.12, .12, .1])
    move = np.eye(4)
    move[:3, :3], move[:3, 3] = turn, center + shift - turn @ center
    for name in names:
      world.SetWorldTransform(name, move @ before[name])
    if not world.RobotsInCollision(0.):
      break
  env._targets = [(t.replace(position=np.float32(turn @ t.position + move[:3, 3]),
                             rotation=np.float32(turn @ t.rotation)), s) for t, s in env._targets]


def randomize(env, planning_env, rng, rail):
  """Move bases along their rails and give each arm its own collision-free start pose."""
  import numpy as np
  world, start = env.world, []
  for arm in env._robots:
    y = world.GetRobotBaseTransform(arm)[1, 3]
    while rail:
      planning_env._move_robot_along_axis(world, arm, axis='y', new_coordinate=float(y - np.sign(y) * rng.uniform(0, .35)))
      if not world.RobotsInCollision(0.):
        break
  for arm in env._robots:
    q0 = np.asarray(world.GetJointValues(arm)).copy()
    low, high = (np.asarray(f(arm)) for f in (world.GetLowerJointPositionLimits, world.GetUpperJointPositionLimits))
    while True:
      q = np.clip(q0 + rng.uniform(-.5, .5, 7), low + .05, high - .05).astype(q0.dtype)
      world.SetJointValues(arm, q)
      if not world.RobotsInCollision(0.):
        break
    start.append(q)
  env._start_joint_config = start


def between_steps(env, poses, played):
  """Contacts at FINE samples inside every step. The simulator looks at the ends of the steps it played, nobody at those of later ones."""
  import mujoco
  import numpy as np
  m, live = env.world._model, env.world._data
  d = mujoco.MjData(m)
  d.mocap_pos[:], d.mocap_quat[:] = live.mocap_pos, live.mocap_quat
  steps, deepest = 0, 0.
  for n, (a, b) in enumerate(zip(poses, poses[1:])):
    if np.abs(b - a).max() < 1e-7:
      continue
    worst = 1.
    for i in range(1, FINE + (n >= played)):
      d.qpos[:] = a + (b - a) * i / FINE
      mujoco.mj_kinematics(m, d)
      mujoco.mj_collision(m, d)
      worst = min([worst, *(c.dist for c in d.contact[:d.ncon])])
    steps += worst <= 0
    deepest = min(deepest, worst)
  return steps, round(-deepest * 1e3, 2)


def stayed(env, poses, target, arm, step):
  """True if the arm kept its tool on the target for the whole dwell after `step`; the simulator does not look."""
  import mujoco
  import numpy as np
  if step + env._dwell_steps >= len(poses):
    return False  # the episode ended first
  m, live, score = env.world._model, env.world._data, env._planning_config.target_scoring_config
  d, site = mujoco.MjData(m), m.site(f'{arm}/tool/tool_tip_site').id
  d.mocap_pos[:], d.mocap_quat[:] = live.mocap_pos, live.mocap_quat
  for a, b in zip(poses[step:step + env._dwell_steps], poses[step + 1:]):
    for i in range(1, FINE + 1):
      d.qpos[:] = a + (b - a) * i / FINE
      mujoco.mj_kinematics(m, d)
      turn = (np.trace(d.site_xmat[site].reshape(3, 3).T @ target.rotation) - 1) / 2
      if (np.linalg.norm(d.site_xpos[site] - target.position) > score.distance_threshold + 1e-6
          or turn < np.cos(score.angular_distance_threshold + 1e-5)):
        return False
  return True


def problem(env):
  """Everything a planner may know, as plain data (the model travels as cell.mjb)."""
  import numpy as np
  m, d, c = env.world._model, env.world._data, env._config
  arms = list(env._robots)
  joints = [[m.joint(f'{a}/joint{j}').id for j in range(1, 8)] for a in arms]
  score = env._planning_config.target_scoring_config
  return dict(
      arms=arms, home=np.asarray(env.joint_configurations(), float),
      qadr=np.array([[m.jnt_qposadr[j] for j in row] for row in joints]),
      lower=np.array([m.jnt_range[row, 0] for row in joints]),
      upper=np.array([m.jnt_range[row, 1] for row in joints]),
      tip=np.array([m.site(f'{a}/tool/tool_tip_site').id for a in arms]),
      qpos=d.qpos.copy(), mocap_pos=d.mocap_pos.copy(), mocap_quat=d.mocap_quat.copy(),
      target_pos=np.array([t.position for t, _ in env._targets], float),
      target_rot=np.array([t.rotation for t, _ in env._targets], float),
      pos_tol=score.distance_threshold, ang_tol=score.angular_distance_threshold,
      dt=c.timestep_s, vmax=c.max_joint_velocity, amax=c.max_joint_acceleration,
      dwell_steps=env._dwell_steps, max_steps=env._max_steps)


def call_planner(policy, env, folder, limit=LIMIT_S):
  """Run plan() in its own process group. Returns (commands or None, seconds, error)."""
  import mujoco
  import numpy as np
  folder = Path(folder)
  mujoco.mj_saveModel(env.world._model, str(folder / 'cell.mjb'), None)
  with open(folder / 'problem.pkl', 'wb') as f:
    pickle.dump(problem(env), f)
  start = time.monotonic()
  p = subprocess.Popen([sys.executable, '-c', CHILD, str(Path(policy).resolve()), str(folder)],
                       cwd=folder, stdout=subprocess.DEVNULL, stderr=open(folder / 'stderr.txt', 'w'),
                       start_new_session=True)
  error = None
  try:
    if p.wait(limit):
      error = f"ended with {p.returncode} {(folder / 'stderr.txt').read_text()[-1500:]}"
  except subprocess.TimeoutExpired:
    error = f'over {limit:.0f} s'
  seconds = time.monotonic() - start
  try:
    os.killpg(p.pid, signal.SIGKILL)
  except ProcessLookupError:
    pass
  p.wait()
  if error:
    return None, seconds, error
  commands = np.load(folder / 'commands.npy')
  if commands.ndim != 3 or commands.shape[1:] != (len(env._robots), 7) or not np.isfinite(commands).all():
    return None, seconds, f'bad commands: shape {commands.shape}'
  return commands, seconds, None


def settle(q, v, home, vmax, amax, dt):
  """The simulator ends an episode as soon as every arm is at home, even one that is only passing at speed. The further
  poses, one per step under its limits, until all are there and slow enough to stop in the next step; none if they never came home."""
  import numpy as np
  q, v, way = np.asarray(q, float), np.asarray(v, float), []
  if np.abs(q - home).max() > 1e-3:
    return way
  while np.abs(q - home).max() > 1e-3 or np.abs(v).max() > amax * dt * 1.001:
    v = np.clip(np.clip((home - q) / dt, -vmax, vmax), v - amax * dt, v + amax * dt)
    q = q + v * dt
    way.append(q)
  return way


def referee(env, commands):
  """Play velocity commands through the simulator's own step(). Zero commands follow the tape."""
  import numpy as np
  home = np.asarray(env.joint_configurations()).copy()
  last_motion = k = 0
  solved = {i: 0 for i, s in enumerate(env.target_states()) if s.done}  # target: step
  poses = [env.world._data.qpos.copy()]
  while not env.terminal():
    action = commands[k].copy() if k < len(commands) else np.zeros((len(env._robots), 7), np.float32)
    env.step(np.asarray(action, np.float32))
    poses.append(env.world._data.qpos.copy())
    k += 1
    if np.abs(env._current_joint_velocities).max() > 1e-6:
      last_motion = k
    for i, s in enumerate(env.target_states()):
      if s.done:
        solved.setdefault(i, k)
  dt = env._config.timestep_s
  c = env._config
  way = settle(env.joint_configurations(), env._current_joint_velocities, home, c.max_joint_velocity, c.max_joint_acceleration, dt)
  states = env.target_states()
  solved = {i: k for i, k in solved.items() if stayed(env, poses, env._targets[i][0], states[i].robot, k)}
  last_solve = max(solved.values(), default=0)
  err = float(np.abs(np.asarray(env.joint_configurations()) - home).max())
  joints = problem(env)['qadr']
  for q in way:
    poses.append(poses[-1].copy())
    poses[-1][joints] = q
  fine, depth = between_steps(env, poses, k)
  return dict(solved=len(solved), targets=len(states), collisions=int(env.total_collision_robot_steps()), fine_steps=fine, deepest_mm=depth,
              home=err < 1e-3, home_error=err,
              makespan_s=round((max(last_motion, last_solve + env._dwell_steps if solved else 0) + len(way)) * dt, 3),
              last_solve_s=round(last_solve * dt, 3), episode_s=round(k * dt, 3),
              missed=[i for i, s in enumerate(states) if i not in solved])


def evaluate(policy, seed, save=None, targets=None, kind=None, cached=True, arms=8):
  import numpy as np
  env = make_env(seed, targets, kind, cached, arms)
  with tempfile.TemporaryDirectory(prefix='arena_') as folder:
    commands, seconds, error = call_planner(policy, env, folder)
    stderr = (Path(folder) / 'stderr.txt').read_text()[-1500:]
  row = dict(seed=seed, cell=env.kind, plan_s=round(seconds, 2), error=error)
  if commands is None:
    commands = np.zeros((0, len(env._robots), 7), np.float32)
  row.update(referee(env, commands))
  if error is None and stderr:
    row['stderr'] = stderr
  if save:
    Path(save).mkdir(parents=True, exist_ok=True)
    np.save(Path(save) / f'commands_{seed}.npy', commands)
  return row


def seeds(text):
  out = []
  for part in text.split(','):
    a, _, b = part.partition('-')
    out += range(int(a), int(b or a) + 1)
  return out


def main():
  fixed_hashes()
  p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  p.add_argument('policy')
  p.add_argument('--seeds', type=seeds, default=[0])
  p.add_argument('--jobs', type=int, default=1)
  p.add_argument('--out')
  p.add_argument('--save')
  a = p.parse_args()
  rows = []
  with cf.ProcessPoolExecutor(a.jobs) as pool:
    for f in cf.as_completed([pool.submit(evaluate, a.policy, s, a.save) for s in a.seeds]):
      rows.append(f.result())
      print(json.dumps(rows[-1]), flush=True)
      if a.out:
        with open(a.out, 'a') as out:
          out.write(json.dumps(dict(policy=a.policy, **rows[-1])) + '\n')
  for cell in sorted({r['cell'] for r in rows}):
    summarize(cell, [r for r in rows if r['cell'] == cell])


def summarize(cell, rows):
  n = len(rows)
  print(f"{cell}: {n} episodes: solved {sum(r['solved'] for r in rows)}/{sum(r['targets'] for r in rows)}, "
        f"collisions {sum(r['collisions'] for r in rows)}, between-step contacts {sum(r['fine_steps'] for r in rows)}, "
        f"home {sum(r['home'] for r in rows)}/{n}, "
        f"mean makespan {sum(r['makespan_s'] for r in rows) / n:.2f} s, "
        f"max planning {max(r['plan_s'] for r in rows):.1f} s")


if __name__ == '__main__':
  main()
