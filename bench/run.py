#!/usr/bin/env python3
"""Plan, replay and compare.

  python bench/run.py plan cuarms --planner planner --name mine   plan every episode of a set from scratch
  python bench/run.py verify results/planner                      replay saved commands, compare with the saved rows
  python bench/run.py baseline                                    replay cuArms' own plans under the same checks

Sets: cuarms (the ten 8-arm, 40-target episodes of NVlabs/cuarms), cells (twelve generated cells of six kinds),
four (the same problem with four arms).
"""
import argparse
import concurrent.futures as cf
import json
import sys
import tempfile
from pathlib import Path

import arena
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
SETS = {'cuarms': range(10), 'cells': range(9000, 9012), 'four': range(9100, 9103)}
SAME = ('solved', 'targets', 'collisions', 'fine_steps', 'home', 'makespan_s', 'missed')


def matrix(quat):
  from scipy.spatial.transform import Rotation
  return Rotation.from_quat(np.asarray(quat)[[1, 2, 3, 0]]).as_matrix()


def cuarms_env(episode):
  """cuArms' boxes, targets and start posture in the RoboBallet simulator."""
  cell = json.loads((HERE / 'cuarms/cell.json').read_text())
  poses = np.load(HERE / 'cuarms/targets.npz')['targets'][episode]
  sys.path.insert(0, str(arena.SIM))
  from roboballet.environments import planning_env, target
  boxes = [planning_env.BoxInfo(spans=np.float32(b['size']), centroid=np.float32(b['pose'][:3]),
                                rotation=np.float32(matrix(b['pose'][3:]))) for b in cell['workpiece']]
  boxes_of = planning_env.decompose_obstacles
  original, arena.cell_boxes = arena.cell_boxes, lambda *_: setattr(
      planning_env, 'decompose_obstacles', lambda **_: list(boxes))
  try:
    env = arena.make_env(20000 + episode, kind='lifted', targets=[
        target.TargetInfo(position=np.float32(p[:3]), rotation=np.float32(matrix(p[3:]))) for p in poses])
  finally:
    arena.cell_boxes, planning_env.decompose_obstacles = original, boxes_of
  start = np.float32(cell['start'])
  for arm in env._robots:
    env.world.SetJointValues(arm, start)
  env._start_joint_config = [start.copy() for _ in env._robots]
  env.world.RobotsInCollision(0.)
  return env


def build(which, episode):
  if which == 'cuarms':
    return cuarms_env(episode)
  return arena.make_env(episode, kind='low', arms=4) if which == 'four' else arena.make_env(episode)


def tape_file(folder, which, episode):
  return Path(folder) / 'commands' / f'{which}_{episode}.npz'


def plan_one(planner, which, episode, folder):
  env = build(which, episode)
  with tempfile.TemporaryDirectory(prefix='arena_') as tmp:
    commands, seconds, error = arena.call_planner(Path(planner) / 'policy.py', env, tmp)
  if commands is None:
    commands = np.zeros((0, len(env._robots), 7), np.float32)
  row = dict(set=which, episode=episode, kind=env.kind, plan_s=round(seconds, 2), error=error)
  row.update(arena.referee(env, commands))
  used = np.flatnonzero(commands.any(axis=(1, 2)))
  file = tape_file(folder, which, episode)
  file.parent.mkdir(parents=True, exist_ok=True)
  np.savez_compressed(file, commands=commands[:used[-1] + 1 if len(used) else 0])
  return row


def verify_one(row, folder):
  env = build(row['set'], row['episode'])
  now = arena.referee(env, np.load(tape_file(folder, row['set'], row['episode']))['commands'])
  return row, now, [k for k in SAME if now[k] != row[k]]


def baseline_one(episode, plans=HERE / 'cuarms/plans'):
  """Replay a cuArms plan on its own time stamps, looking for contact every millisecond with the MuJoCo meshes."""
  import mujoco as mj
  env = cuarms_env(episode)
  p, m = arena.problem(env), env.world._model
  plan = np.load(Path(plans) / f'{episode}.npz')
  times, paths, d = plan['times'], plan['paths'], mj.MjData(m)
  bases = np.array([env.world.GetRobotBaseTransform(a)[:3, 3] for a in env._robots])
  cell = json.loads((HERE / 'cuarms/cell.json').read_text())
  theirs, start = [b[:3] for b in cell['bases']], cell['start']
  d.mocap_pos[:], d.mocap_quat[:], d.qpos[:] = p['mocap_pos'], p['mocap_quat'], p['qpos']
  touching, depth = set(), 0.
  hold, reached = np.full((8, 40), -.001), np.zeros(40, bool)  # seconds since the first sample on the target
  for t in np.arange(0, times[-1] + 1e-9, .001):
    k = min(np.searchsorted(times, t, side='right'), len(times) - 1)
    f = np.clip((t - times[k - 1]) / max(times[k] - times[k - 1], 1e-9), 0, 1)
    for i, base in enumerate(theirs):
      arm = np.linalg.norm(bases - base, axis=1).argmin()
      d.qpos[p['qadr'][arm]] = paths[k - 1, i] * (1 - f) + paths[k, i] * f
    mj.mj_kinematics(m, d)
    mj.mj_collision(m, d)
    worst = min((c.dist for c in d.contact[:d.ncon]), default=1.)
    if worst <= 0:
      touching.add(int(t / .1))
      depth = min(depth, worst)
    near = np.linalg.norm(d.site_xpos[p['tip'], None] - p['target_pos'], axis=2) < p['pos_tol']
    turn = np.einsum('aij,tij->at', d.site_xmat[p['tip']].reshape(8, 3, 3), p['target_rot'])
    hold = np.where(near & (turn > 1 + 2 * np.cos(p['ang_tol'])), hold + .001, -.001)
    reached |= (hold >= .4995).any(0)
  return dict(episode=episode, solved=int(reached.sum()), home=bool(np.abs(paths[[0, -1]] - start).max() < 1e-3), makespan_s=round(float(times[-1]), 2),
              steps_with_contact=len(touching), deepest_mm=round(-depth * 1e3, 2))


def each(jobs, call, items):
  with cf.ProcessPoolExecutor(jobs) as pool:
    for f in cf.as_completed([pool.submit(call, *i) for i in items]):
      yield f.result()


def total(rows):
  n = len(rows)
  print(f"{rows[0]['set']}: {n} episodes, solved {sum(r['solved'] for r in rows)}/{sum(r['targets'] for r in rows)}, "
        f"steps with contact {sum(r['collisions'] + r['fine_steps'] for r in rows)}, "
        f"home {sum(r['home'] for r in rows)}/{n}, mean makespan {sum(r['makespan_s'] for r in rows) / n:.2f} s, "
        f"longest planning {max(r['plan_s'] for r in rows):.1f} s")


def main():
  arena.fixed_hashes()
  p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  p.add_argument('action', choices=['plan', 'verify', 'baseline'])
  p.add_argument('what', nargs='?', default='cuarms', help='a set for plan, a results folder for verify')
  p.add_argument('--planner', default=str(ROOT / 'planner'))
  p.add_argument('--name', default='mine', help='plan writes results/NAME')
  p.add_argument('--episodes', type=arena.seeds, help='only these, e.g. 0-2')
  p.add_argument('--jobs', type=int, default=1, help='episodes at once; one planner uses six threads')
  p.add_argument('--plans', default=str(HERE / 'cuarms/plans'), help='baseline: folder with packed cuArms plans')
  a = p.parse_args()
  if a.action == 'baseline':
    rows = sorted(each(a.jobs, baseline_one, [(e, a.plans) for e in a.episodes or range(10)]), key=lambda r: r['episode'])
    for r in rows:
      print(json.dumps(r))
    print(f"cuArms: solved {sum(r['solved'] for r in rows)}/{40 * len(rows)}, "
          f"home {sum(r['home'] for r in rows)}/{len(rows)}, mean makespan {sum(r['makespan_s'] for r in rows) / len(rows):.2f} s")
    if a.plans != p.get_default('plans'):
      return 0
    saved = {r['episode']: r for r in map(json.loads, open(ROOT / 'results/cuarms_baseline.jsonl'))}
    wrong = [r['episode'] for r in rows if r != saved[r['episode']]]
    print('every replay gives the saved result' if not wrong else f'episodes {wrong} differ from results/cuarms_baseline.jsonl')
    return int(bool(wrong))
  if a.action == 'plan':
    folder, rows = ROOT / 'results' / a.name, []
    for r in each(a.jobs, plan_one, [(a.planner, a.what, e, folder) for e in a.episodes or SETS[a.what]]):
      print(json.dumps(r), flush=True)
      rows.append(r)
    with open(folder / f'{a.what}.jsonl', 'w') as f:
      f.writelines(json.dumps(r) + '\n' for r in sorted(rows, key=lambda r: r['episode']))
    total(rows)
    return int(any(r['error'] or r['collisions'] or r['fine_steps'] or not r['home'] for r in rows))
  files = sorted(Path(a.what).glob('*.jsonl'))
  if not files:
    sys.exit(f'no results in {a.what}')
  wrong = 0
  for file in files:
    rows = [json.loads(line) for line in open(file)]
    rows = [r for r in rows if a.episodes is None or r['episode'] in a.episodes]
    for row, now, differs in each(a.jobs, verify_one, [(r, a.what) for r in rows]):
      wrong += bool(differs)
      if differs:
        print('DIFFERENT', row['set'], row['episode'], {k: (row[k], now[k]) for k in differs})
    if rows:
      total(rows)
  print('every replay gives the saved result' if not wrong else f'{wrong} episodes differ')
  return int(wrong > 0)


if __name__ == '__main__':
  sys.exit(main())
