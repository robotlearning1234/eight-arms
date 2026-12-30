"""The light simulator and the complete environment must describe the same physical cell."""
import json
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PROBE = """
import json, sys
sys.path.insert(0, 'bench')
import arena, run, mujoco as mj, numpy as np
env = run.build(sys.argv[1], int(sys.argv[2])); p = arena.problem(env); m = env.world._model; d = mj.MjData(m)
d.mocap_pos[:], d.mocap_quat[:], d.qpos[:] = p['mocap_pos'], p['mocap_quat'], p['qpos']
rng, out = np.random.default_rng(0), []
for _ in range(150):
  d.qpos[p['qadr']] = np.clip(p['home'] + rng.uniform(-1, 1, p['home'].shape), p['lower'], p['upper'])
  mj.mj_kinematics(m, d); mj.mj_collision(m, d)
  touching = sorted((sorted(m.body(m.geom_bodyid[g]).name for g in c.geom), round(float(c.dist), 7)) for c in d.contact[:d.ncon])
  out.append([touching, d.site_xpos[p['tip']].round(9).tolist()])
print(json.dumps([m.ngeom, sum(len(c) for c, _ in out), out, p['target_pos'].tolist()]))
"""


def probe(sim, which, episode):
  env = dict(os.environ, ARENA_SIM=str(ROOT / sim), MUJOCO_GL='disable')
  run = subprocess.run([sys.executable, '-c', PROBE, which, str(episode)], cwd=ROOT, env=env, capture_output=True, text=True)
  assert run.returncode == 0, run.stderr[-2000:]
  return json.loads(run.stdout.splitlines()[-1])


def test_light_and_complete_environment_agree():
  for which, episode in (('cuarms', 0), ('cells', 9001), ('cells', 9005)):
    light, full = probe('bench/sim', which, episode), probe('env', which, episode)
    assert full[0] > light[0], 'the complete environment should have more geometry'
    assert light[1] > 100, 'random postures should touch often, or this test proves nothing'
    assert light[2:] == full[2:]


def test_random_hashes_are_refused():
  """They would silently change the targets of the generated cells."""
  env = dict(os.environ, PYTHONHASHSEED='random', MUJOCO_GL='disable')
  run = subprocess.run([sys.executable, '-c', PROBE, 'cells', '9001'], cwd=ROOT, env=env, capture_output=True, text=True)
  assert run.returncode != 0 and 'PYTHONHASHSEED=0' in run.stderr
