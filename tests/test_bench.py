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


def test_doing_nothing_solves_nothing():
  result = arena.referee(run.build('cuarms', 0), np.zeros((0, 8, 7), np.float32))
  assert result['solved'] == 0 and result['collisions'] == 0


def test_too_fast_commands_are_slowed_by_the_simulator(saved):
  row, commands = saved
  result = arena.referee(run.build('cuarms', row['episode']), commands * 3)
  assert result['solved'] < row['solved']


def test_baseline_replay_matches_the_published_run():
  row = run.baseline_one(0)
  assert (row['solved'], row['makespan_s'], row['steps_with_contact']) == (40, 12.57, 3)


@pytest.mark.parametrize('name', ['planner', 'planner_short'])
def test_no_saved_row_has_a_contact(name):
  rows = [json.loads(line) for f in (ROOT / 'results' / name).glob('*.jsonl') for line in open(f)]
  assert len(rows) == 25
  assert all(r['collisions'] == r['fine_steps'] == 0 and r['home'] and not r['error'] for r in rows)
