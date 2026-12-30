import ctypes as ct
import multiprocessing as mp
import os
import subprocess
import sys
import time
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation


def plan(p):
    # The caller's limit counts from the start of this process; on a busy machine loading alone can take 20 s.
    born = int(Path('/proc/self/stat').read_text().rsplit(')')[-1].split()[19])/os.sysconf('SC_CLK_TCK')
    start = time.monotonic() - max(0., time.clock_gettime(time.CLOCK_BOOTTIME) - born - 5)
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
    workers = 6
    shape = (workers, 2, p.max_steps, arms, 7)
    plans = np.frombuffer(mp.RawArray('d', int(np.prod(shape)))).reshape(shape)
    scores = mp.RawArray('i', workers)
    common = np.frombuffer(mp.RawArray('d', workers*900000))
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
        budget = max(1., 36 - time.monotonic() + start)
        scores[i] = search(*map(ct.c_void_p, ptrs), arms, goals, p.max_steps, p.dwell_steps,
                           *map(ct.c_double, [p.dt, p.vmax, p.amax]), 17+97*i, ct.c_double(budget),
                           ct.c_void_p(common.ctypes.data), i, workers)

    # A search that dies must not take the plan with it.
    fork = mp.get_context('fork')
    jobs = [fork.Process(target=run, args=(i,)) for i in range(workers)]
    for job in jobs:
        job.start()
    for i, job in enumerate(jobs):
        # On an overloaded machine wait longer for the first result.
        job.join(max(0., start + (38 if any(scores) else 50) - time.monotonic()))
        if job.is_alive():
            job.kill()
            job.join()
        if job.exitcode:
            print('search', i, 'ended with', job.exitcode, file=sys.stderr)
            plans[i] = 0
            scores[i] = 0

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
            v = np.clip(np.clip(c, -p.vmax, p.vmax), v-dv, v+dv)
            new = np.clip(q.astype('f') + p.dt*v, lower, upper)
            # Resample the actual motion, including the very first step.
            delta = new.astype(float) - q
            for i in range(20 if not delta.any() else 1, 21):
                d.qpos[p.qadr] = q + delta*i/20 if i < 20 else new
                mj.mj_kinematics(m, d)
                mj.mj_collision(m, d)
                for contact in d.contact[:d.ncon]:
                    if contact.dist <= 0:
                        return owners[contact.geom], not remaining.any()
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
                return [], False
            if k >= last and not v.any() and not (dwell > 0).any():
                break
        return np.flatnonzero(abs(q-home).max(1) >= .0009), False

    # Try all complete tours before dropping an arm. Keep the round trips in reserve.
    order = sorted(range(workers), key=lambda i: -scores[i])
    queue = [plans[i, 0].astype('f') for i in order]
    limit = max(start + 41, time.monotonic() + 4)
    while queue and time.monotonic() < limit:
        tape = queue.pop(0)
        tried = set()
        while tape.any() and time.monotonic() < limit:
            bad, parking = replay(tape)
            if not len(bad):
                return tape
            active = [a for a in bad if a >= 0 and tape[:, a].any()]
            if not active:
                break
            a = min(active, key=lambda j: np.count_nonzero(tape[:, j]))
            if a in tried:
                tape[:, a] = 0
                queue.append(tape)
                break
            # Defer automatic parking by saving one short tour for last.
            if parking and not tried:
                moves = [np.flatnonzero(c.any(1)) for c in tape.swapaxes(0, 1)]
                last = max(t[-1] for t in moves if len(t)) + 1
                choices = [(t[-1]-t[0]+1, j) for j, t in enumerate(moves)
                           if len(t) and j not in bad]
                if choices and last + min(choices)[0] <= p.max_steps:
                    _, j = min(choices)
                    late = tape.copy()
                    late[:, j] = np.roll(tape[:, j], last-moves[j][0], axis=0)
                    if not len(replay(late)[0]):
                        return late
            # Try the same visits in the opposite direction, without a start wait.
            tried.add(a)
            end = np.flatnonzero(tape[:, a].any(axis=1))[-1]+1
            tape[:end, a] = -tape[:end, a][::-1]

    for i in order:
        tape = plans[i, 1].astype('f')
        if tape.any() and not len(replay(tape)[0]):
            return tape

    # If there is no reachable target, make a small checked excursion and park.
    tape = np.zeros_like(plans[0, 0], dtype='f')
    speed = .002
    while speed > 1e-6:
        for a in range(arms):
            tape.fill(0)
            tape[:2, a, 0] = [speed, -speed][:p.max_steps]
            if not len(replay(tape)[0]):
                return tape
        speed *= .1
    return np.zeros_like(tape)
