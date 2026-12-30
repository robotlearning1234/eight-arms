import time
from scipy.optimize import minimize
import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation


def dot(x, y):
    return (x * y).sum(-1)


def unit(x):
    return x / np.maximum(np.linalg.norm(x, axis=-1, keepdims=True), 1e-12)


# Fix the last joint. Solve the shoulder-elbow-wrist triangle, then both wrist sides.
def samples(p, d, rng, n):
    m = p.model
    bodies = m.jnt_bodyid[np.searchsorted(m.jnt_qposadr, p.qadr)]
    base = d.xmat[bodies[:, 0]].reshape(-1, 3, 3)
    offset = p.target_pos[:, None] - d.xpos[bodies[:, 0]]
    last = bodies[0, -1]
    wrist = d.xmat[last].reshape(3, 3)
    tool = wrist.T @ d.site_xmat[p.tip[0]].reshape(3, 3)
    tip = wrist.T @ (d.site_xpos[p.tip[0]] - d.xpos[last])
    t, a = np.where(np.linalg.norm(offset, axis=2) < 1.06)
    t, a = np.repeat([t, a], n, axis=1)
    delta = offset[t, a]
    q7 = rng.uniform(p.lower[a, 6], p.upper[a, 6])
    frame = p.target_rot[t] @ tool.T
    spin = Rotation.from_rotvec(np.eye(3)[2] * -q7[:, None]).as_matrix()
    shift = frame @ tip + .088 * (frame @ spin)[:, :, 0]
    # Spend some of the pose tolerance bringing the wrist closer to the shoulder.
    noise = rng.normal(size=delta.shape)
    far = rng.random((len(t), 1)) < .25
    axis = np.where(far, np.cross(shift, delta) + .018 * noise, noise)
    rot = Rotation.from_rotvec(unit(axis) * (p.ang_tol - .0004)).as_matrix()
    pos = np.where(far, shift - delta, rng.normal(size=delta.shape))
    pos = np.where(rng.random((len(t), 1)) < .35, -(rot @ p.target_rot[t])[:, :, 2], pos)
    delta += unit(pos) * (p.pos_tol - .00004)
    local = base[a].transpose(0, 2, 1)
    D = (local @ (delta[..., None] - rot @ shift[..., None]))[..., 0]
    X, Y, Z = (local @ rot @ frame @ spin).transpose(2, 0, 1)
    A, L, M = .0825, .316, .384
    h = (dot(D, D) - 2*A*A - L*L - M*M) / (2 * np.hypot(A, L) * np.hypot(A, M))
    q4 = -np.arccos(h.clip(-1, 1)) - np.arctan(A/L) - np.arctan(A/M)
    c, s = np.cos(q4), np.sin(q4)
    u, v = A*c + L*s - A, M - A*s + L*c
    E = D - Y * dot(Y, D)[:, None]
    length = dot(E, E)
    i = np.flatnonzero((abs(h) < 1) & (length > v*v))
    side = np.where(rng.random(len(i)) < .5, 1, -1)
    scale = side * np.sqrt(length[i] - v[i]**2)
    y = (E[i]*v[i, None] + np.cross(Y[i], E[i])*scale[:, None]) / length[i, None]
    x = (D[i] - y*v[i, None]) / u[i, None]
    z3 = x*s[i, None] + y*c[i, None]
    x3 = x*c[i, None] - y*s[i, None]
    x5 = np.cross(y, Y[i])
    q5 = np.arctan2(-dot(x5, np.cross(x, y)), dot(x5, x))
    q6 = np.arctan2(dot(X[i], y), dot(X[i], x5))
    q6 += 2*np.pi * (q6 < p.lower[a[i], 5])
    sign = np.where(rng.random(len(i)) < .5, 1, -1)
    q1 = np.arctan2(sign*z3[:, 1], sign*z3[:, 0])
    q2 = sign * np.arccos(z3[:, 2].clip(-1, 1))
    y2 = np.stack([-np.sin(q1), np.cos(q1), np.zeros(len(i))], 1)
    q3 = np.arctan2(dot(x3, y2), dot(x3, np.cross(y2, z3)))
    q = np.stack([q1, q2, q3, q4[i], q5, q6, q7[i]], 1)
    t, a = t[i], a[i]
    keep = ((q >= p.lower[a]) & (q <= p.upper[a])).all(1)
    return t[keep], a[keep], q[keep]



# Maximize clearance until both pose inequalities and contact constraints hold.
def repair(p, d, a, t, q):
    m = p.model
    site = p.tip[a]
    adr = p.qadr[a]
    J, R = np.empty((2, 3, m.nv))

    def loss(x):
        d.qpos[adr] = x
        mj.mj_kinematics(m, d)
        mj.mj_collision(m, d)
        mj.mj_comPos(m, d)
        mj.mj_jacSite(m, d, J, R, site)
        dx = d.site_xpos[site] - p.target_pos[t]
        rot = d.site_xmat[site].reshape(3, 3) @ p.target_rot[t].T
        dr = Rotation.from_matrix(rot).as_rotvec()
        cost = 0
        grad = np.zeros(m.nv)
        for v, tol, jac in [(dx, p.pos_tol, J), (dr, p.ang_tol, R)]:
            size = np.linalg.norm(v)
            gap = max(0., size - tol*.997)
            cost += gap**2
            grad += (gap / max(size, 1e-9)) * (v @ jac)
        for c in d.contact:
            b1, b2 = m.geom_bodyid[c.geom]
            mj.mj_jac(m, d, J, None, c.pos, b1)
            mj.mj_jac(m, d, R, None, c.pos, b2)
            gap = c.dist - .0001
            cost += gap**2
            grad += gap * (c.frame[:3] @ (R - J))
        return cost, 2*grad[adr]

    sol = minimize(loss, q, jac=True, bounds=list(zip(p.lower[a],p.upper[a])),
                   options=dict(maxiter=40,gtol=1e-9,ftol=1e-15))
    if sol.fun < 1e-9:
        return sol.x


def plan(p):
    start = time.monotonic()
    rng = np.random.default_rng(71)
    m = p.model
    d = mj.MjData(m)
    d.mocap_pos[:], d.mocap_quat[:] = p.mocap_pos, p.mocap_quat
    d.qpos[:] = p.qpos
    d.qpos[p.qadr] = 0
    mj.mj_kinematics(m, d)
    targets, arms, poses = samples(p, d, rng, 1280)
    tape = np.tile(p.home, (p.max_steps + 1, 1, 1))
    end = np.zeros(len(p.arms), int)
    steps = np.arange(1, 60)
    # Cumulative fastest rest-to-rest profiles, scaled to each joint.
    ramp = np.minimum(steps, steps[:, None] + 1 - steps)
    speed = np.clip(ramp * p.amax * p.dt, 0, p.vmax) * p.dt * .9998
    reach = speed.sum(1)
    profile = speed.cumsum(1) / reach[:, None]

    # Grow a tour only if the extension, including getting back, is safe.
    def clear(a, k, leg, t, approach):
        if k + len(leg) > p.max_steps:
            return False
        path = tape[k:k+len(leg)+1].copy()
        path[1:, a] = leg
        if not approach:
            path[0, a] = goal
        if approach:
            path = path[::-1]
        for j in (20, 10, *range(1, 10), *range(11, 20)):
            for r, q in enumerate(path[:-1] + (path[1:] - path[:-1]) * (j / 20)):
                d.qpos[p.qadr] = q
                mj.mj_kinematics(m, d)
                mj.mj_collision(m, d)
                if d.ncon:
                    return False
                if j == 20:
                    site = p.tip[a]
                    delta = p.target_pos - d.site_xpos[site]
                    step = k + (len(leg)-r-1 if approach else r+1)
                    near = (dot(delta, delta) < (p.pos_tol+.00001)**2) & (when >= step)
                    if not approach or r < p.dwell_steps:
                        near[t] = False
                    if (p.target_rot[near].reshape(-1, 9) @ d.site_xmat[site] > 2.9318).any():
                        return False
        return True

    # Extreme early and late joint motions allow a bend without an extra stop.
    banks = []
    for n, cap in enumerate(speed, 1):
        ramp = np.arange(-4, n+5)[:, None] - np.arange(n)
        vel = np.clip(ramp * speed[0, 0], -cap[:n], cap[:n])
        banks.append((vel.sum(1), vel))

    def route(a, k, x, y, t, approach, tries):
        delta = y - x
        for i in range(tries):
            if time.monotonic() > start + 41:
                break
            size = reach.searchsorted(max(abs(delta))) + rng.integers(1 + min(9, i//2))
            path = profile[size, :size+1, None] * delta
            if i:
                dist, vel = banks[size]
                sign = rng.choice([-1, 1], 7)
                j = dist.searchsorted(sign * delta)
                mix = (sign * delta - dist[j-1]) / (dist[j] - dist[j-1])
                v = vel[j-1].T * (1-mix) + vel[j].T * mix
                path += (v.cumsum(0)*sign - path) * rng.random(7)
            leg = x + path
            if (leg < p.lower[a] - 1e-8).any() or (leg > p.upper[a] + 1e-8).any():
                continue
            if approach:
                leg = np.vstack((leg, np.tile(y, (p.dwell_steps, 1))))
            if clear(a, k, leg, t, approach):
                return leg

    # Replay float32 integration, dwell and automatic return before committing.
    count = np.bincount(targets, minlength=len(p.target_pos))
    def verify(commands):
        q = p.home.astype('f')
        v = np.zeros_like(q)
        dwell = np.zeros(len(q), int)
        left = np.ones(len(count), bool)
        prev = p.qpos[p.qadr]
        for c in commands.copy():
            if time.monotonic() - start > 50:
                return False
            c[dwell > 0] = 0
            dwell -= 1
            if not left.any():
                close = np.max(abs(q - p.home), 1) < .25
                c[close] = (p.home[close] - q[close]) / p.dt
            accel = p.dt * p.amax
            v = np.clip(c, v - accel, v + accel)
            q = np.clip(q + p.dt*v, p.lower.astype('f'), p.upper.astype('f'))
            if np.any(prev != q):
                for j in range(1, 21):
                    d.qpos[p.qadr] = prev + (q - prev) * j / 20
                    mj.mj_kinematics(m, d)
                    mj.mj_collision(m, d)
                    if d.ncon:
                        return False
            else:
                d.qpos[p.qadr] = q
                mj.mj_kinematics(m, d)
            prev = q.astype(float)
            delta = d.site_xpos[p.tip].astype('f') - p.target_pos[:, None].astype('f')
            dist = np.linalg.norm(delta, axis=2)
            for t, a in zip(*np.where((dist < p.pos_tol) & left[:, None])):
                if dwell[a] <= 0 and left[t]:
                    tcp = d.site_xmat[p.tip[a]].reshape(3, 3).astype('f')
                    diff = Rotation.from_matrix(tcp).inv() * Rotation.from_matrix(p.target_rot[t])
                    if diff.magnitude() < p.ang_tol:
                        dwell[a] = p.dwell_steps
                        left[t] = False
        return abs(q - p.home).max() < .0009

    # Gather alternative grips, starting near home but allowing other IK branches.
    choices = [[] for _ in count]
    d.qpos[:] = p.qpos
    cost = abs(poses - p.home[arms]).max(1) + rng.random(len(poses))*1.8
    for t in count.argsort():
        idx = np.flatnonzero(targets == t)
        bad = []
        for i in idx[cost[idx].argsort()[:260]]:
            if time.monotonic() > start + 13:
                break
            a = arms[i]
            d.qpos[p.qadr[a]] = poses[i]
            mj.mj_kinematics(m, d)
            mj.mj_collision(m, d)
            d.qpos[p.qadr[a]] = p.home[a]
            if not d.ncon:
                choices[t].append(i)
                if len(choices[t]) >= 16:
                    break

            else:
                bad.append((-d.contact.dist.min(), i))
        if len(choices[t]) < 2:
            for loss, i in sorted(bad)[:14]:
                if time.monotonic() > start + 13:
                    break
                a = arms[i]
                new = repair(p, d, a, t, poses[i])
                d.qpos[p.qadr[a]] = p.home[a]
                if new is not None:
                    poses[i] = new
                    choices[t].append(i)
                    if len(choices[t]) >= 3:
                        break

    # Prefer targets with few arms. As a fallback start a new trip from home.
    when = np.full(len(count), p.max_steps)
    home = end.copy()
    best = None
    available = np.concatenate(choices).astype(int)
    options = np.array([len(set(arms[c])) for c in choices])
    for tries in (5, 14, 25, 60, 120):
        direct = tries < 16
        left = available[when[targets[available]] == p.max_steps]
        while len(left) and time.monotonic() < start + 41:
            begin = end if direct else home + rng.integers(1, tries//3 + 2, len(end))
            a = arms[left]
            starts = tape[np.minimum(begin[a], p.max_steps), a]
            price = begin[a] + abs(poses[left]-starts).max(1)*11
            price += abs(poses[left]-p.home[a]).max(1)*3 + options[targets[left]]*20
            t = targets[left[price.argmin()]]
            order = left[price.argsort()]
            left = left[targets[left] != t]
            for i in order[targets[order] == t][:6]:
                a, goal = arms[i], poses[i]
                k = begin[a]
                if k >= p.max_steps:
                    continue
                first = route(a, k, tape[k, a], goal, t, True, tries)
                if first is None:
                    continue
                stop = k + len(first)
                back = None
                if not direct or k == 0:
                    rev = np.vstack((first[:-p.dwell_steps-1][::-1], p.home[a]))
                    if clear(a, stop, rev, t, False):
                        back = rev
                if back is None:
                    back = route(a, stop, goal, p.home[a], t, False, tries*2)
                if back is None:
                    continue
                tape[k+1:stop+1, a] = first
                tape[stop+1:stop+len(back)+1, a] = back
                tape[stop+len(back)+1:, a] = p.home[a]
                end[a] = stop
                home[a] = stop + len(back)
                when[t] = stop - p.dwell_steps
                break
            if best is None and home.max():
                trial = (np.diff(tape, axis=0) / p.dt).astype('f')
                if verify(trial):
                    best = trial
        import sys
        print(tries,sum(when<p.max_steps), round(time.monotonic()-start,2), file=sys.stderr)

    fail = [(t, count[t], len(c)) for t, c in enumerate(choices) if when[t]==p.max_steps]
    print('miss', fail, 'home',home, file=sys.stderr)
    commands = (np.diff(tape, axis=0) / p.dt).astype('f')
    for a in home.argsort()[::-1]:
        if verify(commands):
            return commands
        print('replay failure',a,file=sys.stderr)
        commands[:, a] = 0
    return best if best is not None else commands
