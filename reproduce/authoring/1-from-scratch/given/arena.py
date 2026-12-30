#!/usr/bin/env python3
"""8-arm reaching cell: build a random episode, call a planner, score it in the unmodified simulator.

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
SIM = HERE / 'sim'
LIMIT_S = 60.0
CELLS = 6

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


def make_env(seed, targets=None, lifted=None, cached=True):
  """A PlanningEnv with the evaluation configuration. targets=None samples 40 new ones.

  Even seeds: "low" cell, boxes at z 0-0.36 and targets 0.6 m above them, in free air.
  Odd seeds: "lifted" cell, boxes and targets together at z 0.6-0.96.
  """
  import numpy as np
  if str(SIM) not in sys.path:
    sys.path.insert(0, str(SIM))
  old = os.getcwd()
  os.chdir(SIM)
  try:
    from roboballet.environments import base_env, planning_env
    from roboballet.environments import target as target_lib
    lifted = bool(seed % 2) if lifted is None else lifted
    world = f"mujoco_world/8_pandas_world{'_lifted' if lifted else ''}.xml"
    cell_boxes(planning_env, world, seed, cached)
    base = base_env.BaseEnvConfig(world_file_path=world, num_robots=8,
                                  episode_timeout_s=42.0, timestep_s=0.1, collision_margin=0.0)
    common = dict(base_config=base, num_obstacles_to_generate=0, targets_have_orientation=True,
                  randomize_robot_placement=False, collision_penalty_scaling=15.0,
                  obstacles_by_decomposition={'workpiece': 30})
    random.seed(seed)
    np.random.seed(seed)
    if targets is None:
      sampler = planning_env.PlanningEnv(planning_env.PlanningEnvConfig(
          num_targets_to_generate=40, verify_targets_have_ik_solutions=False, **common))
      sampler.reset()
      # Targets sit 0.6 m up in both cells; only in the lifted one does the workpiece follow.
      lift = np.array([0., 0., 0. if lifted else .6], np.float32)
      targets = [target_lib.TargetInfo(position=t.position + lift, rotation=t.rotation)
                 for t, _ in sampler._targets]
      random.seed(seed)
      np.random.seed(seed)
    env = planning_env.PlanningEnv(planning_env.PlanningEnvConfig(
        num_targets_to_generate=0, fixed_targets=targets, **common))
    env.reset()
    return env
  finally:
    os.chdir(old)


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
      error = (folder / 'stderr.txt').read_text()[-1500:]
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
  if commands.ndim != 3 or commands.shape[1:] != (8, 7) or not np.isfinite(commands).all():
    return None, seconds, f'bad commands: shape {commands.shape}'
  return commands, seconds, None


def referee(env, commands):
  """Play velocity commands through the simulator's own step(). Zero commands follow the tape."""
  import numpy as np
  home = np.asarray(env.joint_configurations()).copy()
  last_motion = last_solve = 0
  count = env.num_targets_done()
  k = 0
  while not env.terminal():
    action = commands[k].copy() if k < len(commands) else np.zeros((8, 7), np.float32)
    env.step(np.asarray(action, np.float32))
    k += 1
    if np.abs(env._current_joint_velocities).max() > 1e-6:
      last_motion = k
    if env.num_targets_done() > count:
      count, last_solve = env.num_targets_done(), k
  dt = env._config.timestep_s
  states = env.target_states()
  err = float(np.abs(np.asarray(env.joint_configurations()) - home).max())
  return dict(solved=int(count), collisions=int(env.total_collision_robot_steps()),
              home=err < 1e-3, home_error=err,
              makespan_s=round(max(last_motion, last_solve + env._dwell_steps) * dt, 3),
              last_solve_s=round(last_solve * dt, 3), episode_s=round(k * dt, 3),
              missed=[i for i, s in enumerate(states) if not s.done])


def evaluate(policy, seed, save=None, targets=None, lifted=None, cached=True):
  import numpy as np
  env = make_env(seed, targets, lifted, cached)
  with tempfile.TemporaryDirectory(prefix='arena_') as folder:
    commands, seconds, error = call_planner(policy, env, folder)
    stderr = (Path(folder) / 'stderr.txt').read_text()[-1500:]
  row = dict(seed=seed, cell='lifted' if 'lifted' in env._config.world_file_path else 'low', plan_s=round(seconds, 2), error=error)
  if commands is None:
    commands = np.zeros((0, 8, 7), np.float32)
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
  print(f"{cell}: {n} episodes: solved {sum(r['solved'] for r in rows)}/{40 * n}, "
        f"collisions {sum(r['collisions'] for r in rows)}, home {sum(r['home'] for r in rows)}/{n}, "
        f"mean makespan {sum(r['makespan_s'] for r in rows) / n:.2f} s, "
        f"max planning {max(r['plan_s'] for r in rows):.1f} s")


if __name__ == '__main__':
  main()
