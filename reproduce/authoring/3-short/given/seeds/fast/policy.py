import ctypes as ct
import multiprocessing as mp
import subprocess
import sys
import time
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation


def plan(p):
    start = time.monotonic()
    root = Path(mj.__file__).parent
    lib = Path('search.so').resolve()
    source = str(Path(__file__).with_name('search.cpp'))
    subprocess.run(['g++', '-std=c++17', '-O2', '-fvisibility=hidden', '-fPIC', '-shared',
                    source, '-I'+str(root/'include'), str(next(root.glob('libmujoco.so*'))),
                    '-o', str(lib)], check=True)
    m = p.model
    d = mj.MjData(m)
    d.qpos[:] = p.qpos
    d.mocap_pos[:] = p.mocap_pos
    d.mocap_quat[:] = p.mocap_quat
    mj.mj_kinematics(m, d)
    mj.mj_collision(m, d)
    arms, goals = len(p.arms), len(p.target_pos)
    shape = (2, 2, p.max_steps, arms, 7)
    plans = np.frombuffer(mp.RawArray('d', int(np.prod(shape)))).reshape(shape)
    scores = mp.RawArray('i', 2)
    positions = p.target_pos.reshape(goals, 3)
    data = np.ascontiguousarray(np.c_[positions, p.target_rot.reshape(goals, 9)])
    joints = m.jnt_qposadr.searchsorted(p.qadr)
    ids = np.ascontiguousarray(np.c_[joints, p.tip], dtype=np.int32)
    search = ct.CDLL(str(lib)).search

    # Independent seeds, one compilation. Share only finished tapes and their ranks.
    def run(i):
        out, backup = plans[i]
        ptrs = [m._address, d._address, data.ctypes.data, ids.ctypes.data,
                out.ctypes.data, backup.ctypes.data]
        budget = max(1., 37 - time.monotonic() + start)
        scores[i] = search(*map(ct.c_void_p, ptrs), arms, goals, p.max_steps, p.dwell_steps,
                           *map(ct.c_double, [p.dt, p.vmax, p.amax]), 17+97*i, ct.c_double(budget))

    other = mp.get_context('fork').Process(target=run, args=(1,))
    other.start()
    run(0)
    other.join(max(0., start + 39 - time.monotonic()))
    if other.is_alive():
        other.terminate()
        other.join()
    if other.exitcode:
        plans[1] = 0
    print('ranks', *scores, file=sys.stderr)

    # Match the simulator's float32 acceleration, dwell and automatic parking.
    home = p.qpos[p.qadr]
    lower, upper = p.lower.astype('f'), p.upper.astype('f')
    owners = np.full(m.nbody, -1)
    owners[m.jnt_bodyid[joints]] = np.arange(arms)[:, None]
    owners = owners[m.body_weldid[m.geom_bodyid]]
    rotation = Rotation.from_matrix
    pos = positions.astype('f')
    dv = p.dt * p.amax

    def replay(tape):
        q = home
        v = np.zeros_like(p.home, dtype='f')
        remaining = np.ones(goals, bool)
        dwell = np.zeros(arms, int)
        d.qpos[:] = p.qpos
        last = np.flatnonzero(tape.any(axis=(1, 2)))[-1]
        for k, c in enumerate(tape.copy()):
            c[dwell > 0] = 0
            dwell -= 1
            if not remaining.any():
                close = np.max(abs(home - q), 1) < .25
                c[close] = (home[close] - q[close]) / p.dt
            v = np.clip(c, v-dv, v+dv)
            new = np.clip(q.astype('f') + p.dt*v, lower, upper)
            # Resample the actual motion, including the very first step.
            delta = new.astype(float) - q
            for i in range(20 if not delta.any() else 1, 21):
                d.qpos[p.qadr] = q + delta*i/20 if i < 20 else new
                mj.mj_kinematics(m, d)
                mj.mj_collision(m, d)
                for contact in d.contact[:d.ncon]:
                    if contact.dist <= 0:
                        return owners[contact.geom]
            q = new
            tip = d.site_xpos[p.tip].astype('f')
            distances = np.linalg.norm(tip[:, None] - pos, axis=2)
            for t, a in zip(*np.where(distances.T < p.pos_tol)):
                if remaining[t] and dwell[a] <= 0:
                    r = rotation(d.site_xmat[p.tip[a]].astype('f').reshape(3, 3))
                    if (r.inv() * rotation(p.target_rot[t])).magnitude() < p.ang_tol:
                        dwell[a] = p.dwell_steps
                        remaining[t] = False
            if not remaining.any() and not (dwell > 0).any() and abs(q-home).max() < .001:
                return []
            if k >= last and not v.any() and not (dwell > 0).any():
                break
        return np.flatnonzero(abs(q-home).max(1) >= .0009)

    # Try a reversed tour before taking an offending arm out of the plan.
    first, second = sorted(range(2), key=lambda i: -scores[i])
    for option in (plans[first, 0], plans[second, 0], plans[first, 1], plans[second, 1]):
        tape = option.astype('f')
        tried = set()
        while tape.any():
            bad = replay(tape)
            if not len(bad):
                return tape
            print('replay', bad, file=sys.stderr)
            active = [a for a in bad if a >= 0 and tape[:, a].any()]
            if not active or time.monotonic() - start > 44:
                break
            a = min(active, key=lambda j: np.count_nonzero(tape[:, j]))
            if a in tried:
                tape[:, a] = 0
            else:
                tried.add(a)
                end = np.flatnonzero(tape[:, a].any(axis=1))[-1]+1
                tape[:end, a] = -tape[:end, a][::-1]

    # If there is no reachable target, make a small checked excursion and park.
    tape = np.zeros_like(plans[0, 0], dtype='f')
    speed = .002
    while speed > 0:
        for a in range(arms):
            tape.fill(0)
            tape[:2, a, 0] = [speed, -speed][:p.max_steps]
            if not len(replay(tape)):
                return tape
        speed *= .1
