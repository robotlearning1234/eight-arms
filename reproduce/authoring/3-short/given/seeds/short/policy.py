from time import monotonic
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation


def plan(p):
    deadline = monotonic() + 42
    rng = np.random.default_rng(17)
    m, home, dt, tips = p.model, p.home, p.dt, p.tip
    d = mj.MjData(m)
    d.qpos[:], d.mocap_pos[:], d.mocap_quat[:] = p.qpos, p.mocap_pos, p.mocap_quat
    start = p.qpos[p.qadr]
    jac = np.empty((6, m.nv))
    goals = Rotation.from_matrix(p.target_rot)
    left = list(range(len(p.target_pos)))

    # The final link puts the wrist at a fixed offset in the tool frame.
    mj.mj_kinematics(m, d)
    joints = np.searchsorted(m.jnt_qposadr, p.qadr)
    wrist = d.xanchor[joints[:, -1]] - d.site_xpos[tips]
    local = np.einsum('ij,ijk->ik', wrist, d.site_xmat[tips].reshape(-1, 3, 3))
    offset = p.target_pos[:, None] + local @ p.target_rot.transpose(0, 2, 1)
    distance = np.linalg.norm(offset - d.xanchor[joints[:, 0]], axis=2)

    # Damped Jacobian steps into the tolerance balls. Push apart the deepest contact.
    def solve(a, t, q):
        tip, cols = tips[a], m.jnt_dofadr[joints[a]]
        d.qpos[:] = p.qpos
        for _ in range(30):
            d.qpos[p.qadr[a]] = q
            mj.mj_kinematics(m, d)
            mj.mj_comPos(m, d)
            gap = p.target_pos[t] - d.site_xpos[tip]
            turn = Rotation.from_matrix(p.target_rot[t] @ d.site_xmat[tip].reshape(3, 3).T)
            size = np.linalg.norm(gap) / p.pos_tol, turn.magnitude() / p.ang_tol
            mj.mj_jacSite(m, d, jac[:3], jac[3:], tip)
            J = jac[:, cols]
            J[3:] *= .105
            x, y = np.maximum(.01, 1 - .9 / (np.array(size) + 1e-9))
            error = np.concatenate((gap * x, turn.as_rotvec() * (.105 * y)))
            if max(size) < 1.6:
                mj.mj_collision(m, d)
                if d.ncon:
                    c = min(d.contact, key=lambda c: c.dist)
                    for g, rows in zip(c.geom, (jac[:3], jac[3:])):
                        mj.mj_jac(m, d, rows, None, c.pos, m.geom_bodyid[g])
                    J = np.vstack((J, c.frame[:3] @ (jac[3:] - jac[:3])[:, cols]))
                    error = np.append(error, .006 - c.dist)
                elif max(size) < .998:
                    return q
            step = np.linalg.solve(J.T @ J + .001 * np.eye(7), J.T @ error)
            q = np.clip(q + step / max(1, abs(step).max()), p.lower[a], p.upper[a])

    # Bend a straight move within its spare speed. Smooth over three commands.
    speed = p.vmax * dt
    def leg(x, y):
        n = int(abs(y - x).max() / speed) + 1 + extra
        step = (y - x) / n
        i = np.arange(1, n + 1)[:, None]
        bump = bend * np.minimum(speed - abs(step), 1.49 * p.amax * dt**2)
        return np.clip(x + i * step + np.minimum(i, n-i) * bump, p.lower[a], p.upper[a])

    def tape(path):
        return ((path[3:] - path[:-3]) / (3 * dt)).astype('f')

    def hit(q):
        d.qpos[p.qadr] = q
        mj.mj_kinematics(m, d)
        mj.mj_collision(m, d)
        return d.ncon or monotonic() > deadline

    # Check float32 dynamics, dwell, automatic parking and all fine samples.
    def valid(path):
        dwell = np.zeros(len(home), int)
        todo = np.ones(len(goals), bool)
        v = np.zeros_like(home, 'f')
        track = [start]
        for k, cmd in enumerate(tape(path)):
            q = track[-1]
            cmd[dwell > 0] = 0
            dwell -= 1
            if not todo.any():
                close = abs(start - q).max(1) < .25
                cmd[close] = (start - q)[close] / dt
            v = np.clip(cmd, v - p.amax * dt, v + p.amax * dt)
            q = np.clip(q.astype('f') + dt * v, p.lower.astype('f'), p.upper.astype('f'))
            track.append(q)
            d.qpos[p.qadr] = q
            mj.mj_kinematics(m, d)
            near = np.linalg.norm(d.site_xpos[tips].astype('f') - p.target_pos[:, None], axis=2)
            for t, arm in zip(*np.where((near < p.pos_tol) & todo[:, None])):
                R = Rotation.from_matrix(d.site_xmat[tips[arm]].reshape(3, 3).astype('f'))
                if dwell[arm] <= 0 and todo[t] and (R.inv() * goals[t]).magnitude() < p.ang_tol:
                    dwell[arm] = p.dwell_steps
                    todo[t] = False
            if k >= max(stop, max(finish)) and not v.any() and dwell.max() <= 0:
                break
        if abs(q - home).max() > .0009 or todo[target] or todo[done].any():
            return False
        suffix = np.array(track, float)[begin:]
        delta = np.diff(suffix, axis=0)
        if any(hit(y) for y in suffix[1:]):
            return False
        return not any(hit(y) for j in range(1, 20) for y in suffix[:-1] + delta * j / 20)

    # Splice into a return path at the last target or partway home.
    path = np.tile(home, (p.max_steps + 3, 1, 1))
    finish = np.zeros(len(home), int)
    free = finish.copy()
    done = []
    while left and monotonic() < deadline:
        target = rng.choice(left)
        rank = distance[target] + rng.random(len(home)) * .36 + free * rng.uniform(0, .004)
        a = np.argmin(rank + 10 * (distance[target] > .90))
        if distance[target, a] > .90:
            continue
        seed = path[free[a] + 2, a] + rng.normal(0, rng.exponential(.58), 7)
        q = solve(a, target, seed.clip(p.lower[a], p.upper[a]))
        if q is None:
            continue
        for attempt in range(28):
            room = finish[a] + 4 - free[a]
            begin = free[a] + (0 if attempt < 7 else int(room * rng.random()**2))
            if begin >= p.max_steps:
                continue
            x = path[begin+2, a]
            extra = rng.integers(1 + attempt // 5)
            bend = rng.uniform(-1, 1, 7) if attempt else 0
            go = [x] * (3 if begin > free[a] else 0) + list(leg(x, q))
            go += [q] * (p.dwell_steps + 2)
            trip = go + list(leg(q, home[a])) + [home[a]] * 2
            stop = begin + len(trip)
            if stop >= p.max_steps:
                continue
            test = path.copy()
            test[begin+3:, a] = home[a]
            test[begin+3:stop+3, a] = trip
            if not any(hit(y) for y in test[begin+3:stop+3:2]) and valid(test):
                finish[a], free[a] = stop, begin + len(go)
                left.remove(target)
                done.append(target)
                path = test
                break
    return tape(path)
