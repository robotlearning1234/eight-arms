import ctypes as ct
import mmap
import os
import signal
import subprocess
import time
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

WORKERS, PLANS = 6, 32


def plan(p):
    # The caller's limit counts from the start of this process; on a busy machine loading alone can take 20 s.
    born = int(Path('/proc/self/stat').read_text().rsplit(')')[-1].split()[19])/os.sysconf('SC_CLK_TCK')
    start = time.monotonic() - max(0., time.clock_gettime(time.CLOCK_BOOTTIME) - born - 5)
    root = Path(mj.__file__).parent
    lib = Path('search.so').resolve()
    subprocess.run(['g++', '-std=c++17', '-O3', '-march=native', '-pthread', '-fPIC', '-shared', '-fvisibility=hidden',
                    str(Path(__file__).with_name('search.cpp')), f'-I{root}/include',
                    str(next(root.glob('libmujoco.so*'))), '-o', str(lib)], check=True)
    m, d = p.model, mj.MjData(p.model)
    d.qpos[:], d.mocap_pos[:], d.mocap_quat[:] = p.qpos, p.mocap_pos, p.mocap_quat
    mj.mj_kinematics(m, d)
    mj.mj_collision(m, d)
    arms, goals = len(p.arms), len(p.target_pos)
    data = np.ascontiguousarray(np.c_[p.target_pos, p.target_rot.reshape(goals, 9)], float)
    ids = np.ascontiguousarray(np.c_[m.jnt_qposadr.searchsorted(p.qadr), p.tip], np.int32)
    # The search is a child process that writes every better plan to shared memory at once. If it crashes or is late, the
    # plans it found until then still count.
    tapes = np.frombuffer(mmap.mmap(-1, 8*PLANS*p.max_steps*arms*7)).reshape(PLANS, p.max_steps, arms, 7)
    count = np.frombuffer(mmap.mmap(-1, 4 + 4*PLANS), np.int32)  # number of plans, then the targets each one reaches
    budget = max(1., 36 - time.monotonic() + start)
    end = time.monotonic() + budget + 1
    child = os.fork()
    if not child:
        try:
            ct.CDLL(str(lib)).search(
                *(ct.c_void_p(a) for a in (m._address, d._address, *(x.ctypes.data for x in (data, ids, tapes, count)))),
                arms, goals, p.max_steps, p.dwell_steps, *map(ct.c_double, (p.dt, p.vmax, p.amax, budget)), WORKERS, PLANS)
        finally:
            os._exit(0)
    while not os.waitpid(child, os.WNOHANG)[0]:
        if time.monotonic() > end:
            os.kill(child, signal.SIGKILL)
            os.waitpid(child, 0)
            break
        time.sleep(.02)
    best = [(tapes[k % PLANS].astype('f'), count[1 + k % PLANS]) for k in range(count[0] - 1, max(-1, count[0] - PLANS), -1)]

    # Play a tape as the simulator does: float32, limits, dwell, automatic parking. Returns how many targets were reached
    # and held for the whole dwell, or -1 if anything touches at 100 poses in every step, an arm does not end at rest at home
    # or the time is up.
    home = p.qpos[p.qadr]
    lower, upper, pos = p.lower.astype('f'), p.upper.astype('f'), p.target_pos.astype('f')

    def safe(tape):
        q, v = home, np.zeros((arms, 7), 'f')
        left, dwell, at, lost = np.ones(goals, bool), np.zeros(arms, int), np.zeros(arms, int), set()
        last = np.flatnonzero(tape.any((1, 2))).max(initial=0)
        for k, c in enumerate(tape.copy()):
            if time.monotonic() > start + 52:
                return -1
            c[dwell > 0] = 0
            dwell -= 1
            if not left.any():
                near = abs(home - q).max(1) < .25
                c[near] = (home[near] - q[near])/p.dt
            v = np.clip(np.clip(c, -p.vmax, p.vmax), v - p.dt*p.amax, v + p.dt*p.amax)
            new = np.clip(q.astype('f') + p.dt*v, lower, upper)
            for i in range(1, 101):
                d.qpos[p.qadr] = q + (new.astype(float) - q)*i/100 if i < 100 else new
                mj.mj_kinematics(m, d)
                mj.mj_collision(m, d)
                if (d.contact.dist <= 0).any():
                    return -1
            lost.update(at[(dwell >= 0) & (abs(new - q).max(1) > 1e-6)])  # moved during its dwell
            q = new
            tip = d.site_xpos[p.tip].astype('f')
            for t, a in zip(*np.where(np.linalg.norm(tip - pos[:, None], axis=2) < p.pos_tol)):
                if left[t] and dwell[a] <= 0:
                    turn = Rotation.from_matrix(d.site_xmat[p.tip[a]].astype('f').reshape(3, 3))
                    if (turn.inv()*Rotation.from_matrix(p.target_rot[t])).magnitude() < p.ang_tol:
                        left[t], dwell[a], at[a] = False, p.dwell_steps, t
            if k >= last and abs(v).max() < 1e-3 and dwell.max() <= 0:
                break
        lost.update(at[dwell > 0])
        return (~left).sum() - len(lost) if abs(q - home).max() < .0009 and abs(v).max() < 1e-3 else -1

    # Once all targets are done the simulator drives every arm within 0.25 rad of home itself, too fast to stop there.
    # Enter that box with exactly two steps to go, and it lands.
    def land(tape):
        tape = tape.copy()
        for c in tape.swapaxes(0, 1):
            end = np.flatnonzero(c.any(1)).max(initial=0) + 1
            last = c[end-2:end].sum(0)
            grow = .2504/p.dt/max(abs(last).max(), 1e-9)
            if end > 5 and 1 < grow < 1.25 and c[end-5:end].any(1).all():
                c[end-5:end-2] -= (grow - 1)*last/3
                c[end-2:end] = .66*grow*last, .34*grow*last
        return tape

    most, answer = 0, np.zeros(tapes.shape[1:], 'f')
    for tape, wanted in best:
        for t in (land(tape), tape):
            reached = safe(t)
            if reached > most:
                most, answer = reached, t
            if most >= wanted:
                return answer
    if not most:
        raise RuntimeError('no plan passed the last check')
    return answer
