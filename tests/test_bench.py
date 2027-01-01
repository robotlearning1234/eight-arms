"""The checks must be able to fail, and the saved plans must give the saved numbers."""
import json
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'bench'))
import arena  # noqa: E402
import run  # noqa: E402


@pytest.fixture(scope='module')
def saved():
  rows = [json.loads(line) for line in open(ROOT / 'results/planner/cuarms.jsonl')]
  commands = np.load(run.tape_file(ROOT / 'results/planner', 'cuarms', rows[0]['episode']))['commands']
  return rows[0], commands


def test_saved_plan_replays_to_the_saved_row(saved):
  _, now, differs = run.verify_one(saved[0], ROOT / 'results/planner')
  assert not differs
  assert now['solved'] == 40 and now['fine_steps'] == 0


def test_late_arm_causes_a_contact_that_is_reported(saved):
  """Shift arms against each other: a checker that never fires would pass this too."""
  row, commands = saved
  hits = 0
  for arm in range(3):
    late = np.concatenate([commands, np.zeros((12, 8, 7), np.float32)])
    late[:, arm] = np.roll(late[:, arm], 12, axis=0)
    result = arena.referee(run.build('cuarms', row['episode']), late)
    hits += result['collisions'] + result['fine_steps'] > 0
  assert hits > 0


@pytest.mark.parametrize('speed, steps', [(0., 0), (.8, 0), (.85, 2), (2.1, 5)])  # 1.3, .5, -.3, -1.1, -.4 rad/s
def test_passing_home_at_speed_is_not_the_end(speed, steps):
  """An arm at home that can stop in the next step is done. A faster one runs past, turns round and comes back."""
  home = np.zeros((2, 7))
  v = home.copy()
  v[1, 3] = speed
  way = arena.settle(home, v, home, 2.175, 8., .1)
  assert len(way) == steps
  assert not steps or np.abs(way[-1] - home).max() < 1e-3


def test_doing_nothing_solves_nothing():
  result = arena.referee(run.build('cuarms', 0), np.zeros((0, 8, 7), np.float32))
  assert result['solved'] == 0 and result['collisions'] == 0


def top_speed(env, commands):
  """Referee the commands; return its row and the highest joint speed the simulator reached."""
  speeds, step = [0.], env.step

  def watch(action):
    result = step(action)
    speeds.append(float(np.abs(env._current_joint_velocities).max()))
    return result

  env.step = watch
  return arena.referee(env, commands), max(speeds)


def test_no_joint_moves_faster_than_the_limit(saved):
  row, commands = saved
  for tape in (commands, commands * 3):
    env = run.build('cuarms', row['episode'])
    assert top_speed(env, tape)[1] <= env._config.max_joint_velocity + 1e-5


@pytest.mark.parametrize('stop, wait, solved', [(True, 0, 1), (False, 0, 0), (True, 21, 0), (False, 26, 0)])
def test_a_target_counts_only_when_the_tool_stays(stop, wait, solved):
  """One target on the way of a turning arm: braking there counts, flying past or running out of time does not."""
  import mujoco
  env = arena.make_env(1, kind='lifted')
  from roboballet.environments import target
  p, model, data = arena.problem(env), env.world._model, env.world._data
  tape = np.zeros((20, 8, 7), np.float32)
  tape[:6, 0, 0] = [.8, 1.6, 2., 2., 1.6, .8] if stop else [.8, 1.6, 2., 2., 2., 2.]
  here = 6 if stop else 4
  data.qpos[p['qadr'][0][0]] += tape[:here, 0, 0].sum() * p['dt']
  mujoco.mj_kinematics(model, data)
  tip = p['tip'][0]
  goal = target.TargetInfo(position=np.float32(data.site_xpos[tip]),
                           rotation=np.float32(data.site_xmat[tip].reshape(3, 3)))
  env = arena.make_env(1, kind='lifted', targets=[goal])
  assert env._max_steps == 30
  result = arena.referee(env, np.concatenate([np.zeros((wait, 8, 7), np.float32), tape]))
  assert result['solved'] == solved and len(result['missed']) == 1 - solved


def test_a_planner_that_dies_silently_is_an_error(tmp_path):
  (tmp_path / 'policy.py').write_text('import os\n\n\ndef plan(p):\n  os.kill(os.getpid(), 9)\n')
  commands, _, error = arena.call_planner(tmp_path / 'policy.py', run.build('cuarms', 0), tmp_path)
  assert commands is None and 'ended with' in error


def test_baseline_accepts_a_repeated_last_time_stamp(tmp_path):
  start = json.loads((ROOT / 'bench/cuarms/cell.json').read_text())['start']
  times = np.array([0., .005, .01, .01])
  np.savez(tmp_path / '0.npz', times=times, paths=np.tile(start, (4, 8, 1)))
  with np.errstate(invalid='raise'):
    assert run.baseline_one(0, tmp_path)['solved'] == 0


@pytest.mark.parametrize('seconds, solved', [(.498, 0), (.499, 0), (.5, 40)])
def test_baseline_wants_the_whole_hold(tmp_path, monkeypatch, seconds, solved):
  """All targets at one resting tool: they count after 0.5 s, not one sample earlier."""
  import mujoco
  start = json.loads((ROOT / 'bench/cuarms/cell.json').read_text())['start']
  np.savez(tmp_path / '0.npz', times=np.array([0., seconds]), paths=np.tile(start, (2, 8, 1)))
  problem = arena.problem

  def at_the_tool(env):
    p, m = problem(env), env.world._model
    d = mujoco.MjData(m)
    d.qpos[:] = p['qpos']
    for joints in p['qadr']:
      d.qpos[joints] = start
    mujoco.mj_kinematics(m, d)
    p['target_pos'] = np.tile(d.site_xpos[p['tip'][0]], (40, 1))
    p['target_rot'] = np.tile(d.site_xmat[p['tip'][0]].reshape(3, 3), (40, 1, 1))
    return p

  monkeypatch.setattr(arena, 'problem', at_the_tool)
  assert run.baseline_one(0, tmp_path)['solved'] == solved


def test_baseline_reports_arms_that_do_not_come_home(tmp_path):
  start = np.array(json.loads((ROOT / 'bench/cuarms/cell.json').read_text())['start'])
  for first, end, home in ((start, start, True), (start, start + .01, False), (start + .01, start + .01, False)):
    np.savez(tmp_path / '0.npz', times=np.array([0., .01]), paths=np.stack([np.tile(first, (8, 1)), np.tile(end, (8, 1))]))
    assert run.baseline_one(0, tmp_path)['home'] is home


def test_baseline_replay_matches_the_published_run():
  row = run.baseline_one(0)
  assert (row['solved'], row['home'], row['makespan_s'], row['steps_with_contact']) == (40, True, 12.57, 4)


@pytest.mark.parametrize('name', ['planner', 'planner_short'])
def test_no_saved_row_has_a_contact(name):
  rows = [json.loads(line) for f in (ROOT / 'results' / name).glob('*.jsonl') for line in open(f)]
  assert len(rows) == 25
  assert all(r['collisions'] == r['fine_steps'] == 0 and r['home'] and not r['error'] for r in rows)


def hurried(folder, change=lambda search: search):
  """A copy of the planner that searches for 12 s instead of 36."""
  policy = (ROOT / 'planner/policy.py').read_text()
  limit = 'max(1., 36 - time.monotonic() + start)'
  assert policy.count(limit) == 1
  (folder / 'policy.py').write_text(policy.replace(limit, '12.'))
  (folder / 'search.cpp').write_text(change((ROOT / 'planner/search.cpp').read_text()))
  return folder / 'policy.py'


@pytest.mark.parametrize('fault', ['abort();', 'while(true);'])
def test_a_search_that_dies_or_hangs_still_leaves_a_plan(tmp_path, fault):
  """Break every search 6 s in: the plans handed over until then must be used, and in time."""
  here = '  explore();\n'

  def broken(search):
    assert search.count(here) == 1
    return search.replace(here, here + f'  if(now()>beginTime+6){fault}\n')

  env = run.build('cuarms', 0)
  commands, seconds, error = arena.call_planner(hurried(tmp_path, broken), env, tmp_path, limit=50)
  assert not error and seconds < 45
  row = arena.referee(env, commands)
  assert row['solved'] == 40 and row['home'] and row['collisions'] == row['fine_steps'] == 0


@pytest.mark.parametrize('name, turn', [('planner', 0.), ('planner', .16), ('planner_short', 0.), ('planner_short', .16)])
def test_a_target_next_to_home_is_reached(tmp_path, name, turn):
  """The simulator drives arms home from 0.25 rad away once all targets are done: that must not cut the last dwell short."""
  import mujoco
  env = arena.make_env(0, kind='lifted')
  from roboballet.environments import target
  p, m = arena.problem(env), env.world._model
  d = mujoco.MjData(m)
  d.mocap_pos[:], d.mocap_quat[:], d.qpos[:] = p['mocap_pos'], p['mocap_quat'], p['qpos']
  d.qpos[p['qadr'][0][0]] += turn
  mujoco.mj_kinematics(m, d)
  env = arena.make_env(0, kind='lifted', targets=[target.TargetInfo(
      position=np.float32(d.site_xpos[p['tip'][0]]), rotation=np.float32(d.site_xmat[p['tip'][0]].reshape(3, 3)))])
  policy = hurried(tmp_path) if name == 'planner' else ROOT / name / 'policy.py'
  commands, _, error = arena.call_planner(policy, env, tmp_path)
  assert not error
  row = arena.referee(env, commands)
  assert row['solved'] == 1 and row['home'] and row['collisions'] == row['fine_steps'] == 0


def last_check(folder, name, env, tapes, change=lambda policy: policy):
  """Give a planner's last check these finished plans, the best first, in place of its own search."""
  policy = change((ROOT / name / 'policy.py').read_text())
  if name == 'planner':
    store = np.zeros((len(tapes), env._max_steps, len(env._robots), 7))
    for slot, commands in zip(store, reversed(tapes)):  # the newest is tried first
      slot[:len(commands)] = commands
    store.tofile(folder / 'tapes')
    (folder / 'search.cpp').write_text(f'''#include <cstdio>
extern "C" __attribute__((visibility("default"))) void search(void*, void*, void*, void*, double* tapes, int* count) {{
  FILE* f = fopen("{folder / 'tapes'}", "rb");
  for (int i = 1; i <= {len(tapes)}; i++) count[i] = 40;
  count[0] = fread(tapes, 8, {store.size}, f) == {store.size} ? {len(tapes)} : 0;
}}''')
  else:
    paths = [np.concatenate([np.zeros((1,) + c.shape[1:]), np.cumsum(np.pad(c, ((0, env._max_steps - len(c)), (0, 0), (0, 0))).astype(float) * .1, 0)])
             for c in tapes]
    np.savez(folder / 'tapes.npz', *paths)
    here = '    # Of the plans found'
    assert policy.count(here) == 1 and policy.count('monotonic()-start < 24') == 1 and policy.count('monotonic()-start>12') == 1
    policy = policy.replace('monotonic()-start < 24', 'False').replace('monotonic()-start>12', 'True').replace(here, f'''    given = []
    d.qpos[:] = p.qpos
    for i, path in enumerate(np.load("{folder / 'tapes.npz'}").values()):
        best, rank = (np.zeros_like(blank[1:], 'f'),blank[:2]), (-1,-p.max_steps)
        test(home+path, np.flatnonzero(np.diff(path,axis=0).any((1,2))).max()+1)
        given.append(((rank[0],-i),best))
    parallel = lambda search: given
    best, rank = given[-1][1], given[-1][0]
''' + here)
  (folder / 'policy.py').write_text(policy)
  return arena.call_planner(folder / 'policy.py', env, folder)


@pytest.mark.parametrize('name', ['planner', 'planner_short'])
def test_a_contact_between_coarse_looks_is_rejected(tmp_path, name):
  """An old plan for episode 2 that is clean every 5 ms and touches when looked at every 1 ms, offered before a clean one."""
  env = run.build('cuarms', 2)
  bad = np.load(ROOT / 'tests/data/touches_between_looks.npz')['commands']
  good = np.load(run.tape_file(ROOT / 'results/planner', 'cuarms', 2))['commands']
  assert arena.referee(run.build('cuarms', 2), bad)['fine_steps'] > 0
  commands, _, error = last_check(tmp_path, name, env, [bad, good])
  assert not error
  row = arena.referee(env, commands)
  assert row['solved'] == 40 and row['fine_steps'] == 0
  _, _, error = last_check(tmp_path, name, env, [bad])
  assert error and 'no plan passed' in error


def test_the_last_look_of_the_short_planner_is_what_rejects(tmp_path):
  """Its 2 mm margin already stops the plan above. Without the margin only the look at every 1 ms is left, and without that nothing."""
  env = run.build('cuarms', 2)
  bad = np.load(ROOT / 'tests/data/touches_between_looks.npz')['commands']
  margin, look = 'm.geom_margin[moving] = .002', 'if clear(p.qadr,plans[key][1],100,.0001):'

  def no_margin(policy):
    assert policy.count(margin) == policy.count(look) == 1
    return policy.replace(margin, 'm.geom_margin[moving] = 0')

  _, _, error = last_check(tmp_path, 'planner_short', env, [bad], no_margin)
  assert error and 'no plan passed' in error
  commands, _, error = last_check(tmp_path, 'planner_short', env, [bad], lambda policy: no_margin(policy).replace(look, 'if True:'))
  assert not error
  assert arena.referee(env, commands)['fine_steps'] > 0


@pytest.mark.parametrize('name', ['planner', 'planner_short'])
@pytest.mark.parametrize('case', ['touch', 'speed', 'idle'])
def test_the_last_check_parks_exactly_when_the_simulator_does(tmp_path, name, case):
  """One arm stops a hair more than 0.25 rad from home, so the simulator does not take it home; rounded to 32 bits it is a hair less."""
  tape = np.load(ROOT / 'tests/data/at_the_parking_limit.npz')[case]
  row = arena.referee(run.build('cells', 9010), tape)
  assert row['solved'] == 27 and row['collisions'] == 0
  assert (row['fine_steps'], row['home'], row['makespan_s'] > 29) == {
      'touch': (1, True, False), 'speed': (0, True, True), 'idle': (0, False, False)}[case]
  commands, _, error = last_check(tmp_path, name, run.build('cells', 9010), [tape])
  assert commands is None and 'no plan passed' in error


@pytest.mark.parametrize('name', ['planner', 'planner_short'])
@pytest.mark.parametrize('back, solved', [(25, 1), (26, 0)])
def test_a_hold_cut_off_by_the_end_of_the_episode_is_no_target(tmp_path, name, back, solved):
  """One target at home, 30 steps: the arm leaves and returns in step `back`, with the whole dwell left or one step less."""
  import mujoco
  env = arena.make_env(0, kind='lifted')
  from roboballet.environments import target
  p, d = arena.problem(env), env.world._data
  mujoco.mj_kinematics(env.world._model, d)
  env = arena.make_env(0, kind='lifted', targets=[target.TargetInfo(
      position=np.float32(d.site_xpos[p['tip'][0]]), rotation=np.float32(d.site_xmat[p['tip'][0]].reshape(3, 3)))])
  tape = np.zeros((30, 8, 7), np.float32)
  tape[0, 0, 3], tape[back - 1, 0, 3] = .8, -.8
  commands, _, error = last_check(tmp_path, name, env, [tape])
  assert arena.referee(env, tape)['solved'] == solved
  assert (commands is not None and not error) if solved else (commands is None and 'no plan passed' in error)


def test_a_contact_while_settling_is_reported():
  """The arms pass home at speed in the very last step and turn round; two of them touch at one of the turning poses only."""
  row = arena.referee(run.build('cells', 9002), np.load(ROOT / 'tests/data/touches_while_settling.npz')['commands'])
  assert row['home'] and row['collisions'] == 0
  assert row['fine_steps'] == 1 and row['deepest_mm'] == .09


@pytest.mark.parametrize('name', ['planner', 'planner_short'])
def test_a_plan_that_ends_at_speed_is_rejected(tmp_path, name):
  env = run.build('cells', 9002)
  commands, _, error = last_check(tmp_path, name, env, [np.load(ROOT / 'tests/data/touches_while_settling.npz')['commands']])
  assert commands is None and 'no plan passed' in error


@pytest.mark.parametrize('name', ['planner', 'planner_short'])
def test_rounding_at_home_is_rest(tmp_path, name):
  """Cell 9010 starts where 32-bit joint angles cannot be: the simulator keeps correcting by a millionth of a radian."""
  env = run.build('cells', 9010)
  good = np.load(run.tape_file(ROOT / 'results' / name, 'cells', 9010))['commands']
  commands, _, error = last_check(tmp_path, name, env, [good])
  assert not error
  assert arena.referee(env, commands)['solved'] == 27


@pytest.mark.parametrize('name, late', [('planner', 'start + 52'), ('planner_short', 'start += 15')])
def test_a_last_check_without_time_is_an_error(tmp_path, name, late):
  """It must neither return an unchecked plan nor an empty one."""
  def expired(policy):
    assert policy.count(late) == 1
    return policy.replace(late, 'start - 1' if name == 'planner' else 'start -= 60')

  env = run.build('cuarms', 2)
  commands, _, error = last_check(tmp_path, name, env, [np.load(run.tape_file(ROOT / 'results/planner', 'cuarms', 2))['commands']], expired)
  assert commands is None and error


def test_a_better_plan_is_not_dropped_for_an_older_one(tmp_path, saved):
  """The newest plan reaches 40 targets but promised 41; the one before it does nothing and promised nothing."""
  row, commands = saved
  env = run.build('cuarms', row['episode'])
  tape = np.zeros((env._max_steps, 8, 7))
  tape[:len(commands)] = commands
  tape.tofile(tmp_path / 'tape')
  (tmp_path / 'search.cpp').write_text(f'''#include <cstdio>
extern "C" __attribute__((visibility("default"))) void search(void*, void*, void*, void*, double* tapes, int* count) {{
  FILE* f = fopen("{tmp_path / 'tape'}", "rb");
  count[2] = 41; count[0] = fread(tapes + {tape.size}, 8, {tape.size}, f) == {tape.size} ? 2 : 0;
}}''')
  (tmp_path / 'policy.py').write_text((ROOT / 'planner/policy.py').read_text())
  commands, _, error = arena.call_planner(tmp_path / 'policy.py', env, tmp_path)
  assert not error
  assert arena.referee(env, commands)['solved'] == 40
