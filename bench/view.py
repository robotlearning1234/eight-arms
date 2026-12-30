#!/usr/bin/env python3
"""Look at a saved plan in the complete MuJoCo environment.

  python bench/view.py cuarms 0                      interactive window, plays in a loop
  python bench/view.py cells 9005 --video out.mp4    write a video instead (needs ffmpeg)
  python bench/view.py cuarms 0 --export cell.mjb    save the compiled model for plain MuJoCo

Red targets are waiting, green ones are done.
"""
import argparse
import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
os.environ.setdefault('ARENA_SIM', str(ROOT / 'env'))
if '--video' in sys.argv:
  os.environ['MUJOCO_GL'] = os.environ.get('RENDER_GL', 'egl')
import arena  # noqa: E402
import mujoco as mj  # noqa: E402
import numpy as np  # noqa: E402
import run  # noqa: E402


def record(env, commands):
  """Joint positions and solved targets after every 0.1 s step of the real simulator."""
  poses, done = [env.world._data.qpos.copy()], [[s.done for s in env.target_states()]]
  step = env.step

  def watch(action):
    result = step(action)
    poses.append(env.world._data.qpos.copy())
    done.append([s.done for s in env.target_states()])
    return result

  env.step = watch
  return arena.referee(env, commands), np.array(poses), np.array(done)


def draw_targets(scene, positions, done):
  for p, ok in zip(positions, done):
    mj.mjv_initGeom(scene.geoms[scene.ngeom], mj.mjtGeom.mjGEOM_SPHERE, np.full(3, .016), p.astype(float),
                    np.eye(3).ravel(), np.float32([.15, .8, .25, 1] if ok else [.9, .15, .1, 1]))
    scene.ngeom += 1


def main():
  arena.fixed_hashes()
  p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  p.add_argument('set', choices=list(run.SETS))
  p.add_argument('episode', type=int)
  p.add_argument('--results', default=str(ROOT / 'results/planner'))
  p.add_argument('--video')
  p.add_argument('--export')
  a = p.parse_args()
  env = run.build(a.set, a.episode)
  model, data = env.world._model, env.world._data
  if a.export:
    mj.mj_saveModel(model, a.export, None)
    print('wrote', a.export)
    return
  row, poses, done = record(env, np.load(run.tape_file(a.results, a.set, a.episode))['commands'])
  print(f"solved {row['solved']}/{row['targets']}, contacts {row['collisions'] + row['fine_steps']}, "
        f"finished after {row['makespan_s']} s")
  targets = np.array([t.position for t, _ in env._targets])
  last = min(len(poses) - 1, round(row['makespan_s'] / .1) + 10)

  def show(t):
    k = min(int(t / .1), last - 1)
    f = min(t / .1 - k, 1.)
    data.qpos[:] = poses[k] * (1 - f) + poses[k + 1] * f
    mj.mj_forward(model, data)
    return done[k]

  if a.video:
    width, height = 1280, 720
    model.vis.global_.offwidth, model.vis.global_.offheight = width, height
    renderer, camera = mj.Renderer(model, height, width, max_geom=5000), mj.MjvCamera()
    out = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s',
                            f'{width}x{height}', '-r', '30', '-i', '-', '-pix_fmt', 'yuv420p', a.video],
                           stdin=subprocess.PIPE)
    for i in range(int(last * 3)):
      now = show(i / 30)
      camera.lookat[:], camera.distance, camera.azimuth, camera.elevation = [0, 0, .8], 3.6, 30 + i / 5, -14
      renderer.update_scene(data, camera)
      draw_targets(renderer.scene, targets, now)
      out.stdin.write(renderer.render().tobytes())
    out.stdin.close()
    sys.exit(out.wait())
  import mujoco.viewer
  with mujoco.viewer.launch_passive(model, data) as window:
    start = time.monotonic()
    while window.is_running():
      now = show((time.monotonic() - start) % (last * .1))
      window.user_scn.ngeom = 0
      draw_targets(window.user_scn, targets, now)
      window.sync()
      time.sleep(.01)


if __name__ == '__main__':
  main()
