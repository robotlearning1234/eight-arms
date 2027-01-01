from multiprocessing import Process, SimpleQueue
from time import monotonic, sleep
import math, random
import mujoco as mj
import numpy as np
from scipy.spatial.distance import cdist
from scipy.spatial.transform import Rotation

def plan(p):
    start = monotonic()
    m, home, dt, dwell = p.model, p.qpos[p.qadr], p.dt, p.dwell_steps
    n, goals = len(home), len(p.target_pos)
    rng, draw = np.random.default_rng(17), random.Random(17)
    d = mj.MjData(m)
    d.qpos[:], d.mocap_pos[:], d.mocap_quat[:] = p.qpos, p.mocap_pos, p.mocap_quat
    # Filter by approximate wrist distance.
    joints = m.jnt_qposadr.searchsorted(p.qadr)
    # Links 2 to 7 keep 2 mm distance, less if one is closer at the start: between two samples arms can come 1 mm closer.
    moving = np.isin(m.body_weldid[m.geom_bodyid],m.jnt_bodyid[joints[:,1:]])
    m.geom_margin[moving] = .002
    mj.mj_forward(m,d)
    while d.ncon and m.geom_margin.max() > 1e-5:
        m.geom_margin[moving] /= 2
        mj.mj_forward(m,d)
    mj.mj_kinematics(m,d)
    wrist = d.xanchor[joints[:,-1]] - d.site_xpos[p.tip]
    local = np.einsum('ij,ijk->ik',wrist,d.site_xmat[p.tip].reshape(-1,3,3))
    offset = p.target_pos[:,None] + local @ p.target_rot.transpose(0,2,1)
    distance = np.linalg.norm(offset-d.xanchor[joints[:,0]],axis=2)
    jac = np.zeros((6,m.nv))
    def normal(a,c):
        for g, rows in zip(c.geom,(jac[:3],jac[3:])):
            mj.mj_jac(m,d,rows,None,c.pos,m.geom_bodyid[g])
        return c.frame[:3] @ (jac[3:]-jac[:3])[:,m.jnt_dofadr[joints[a]]]
    # Damped IK with joint limits. Move easily along each tolerance sphere.
    def solve(a,t,q):
        site, cols = p.tip[a], m.jnt_dofadr[joints[a]]
        for k in range(32):
            d.qpos[p.qadr[a]] = q
            mj.mj_kinematics(m,d)
            gap = p.target_pos[t]-d.site_xpos[site]
            matrix = d.site_xmat[site].reshape(3,3)
            turn = Rotation.from_matrix(p.target_rot[t] @ matrix.T).as_rotvec()
            x, y = np.linalg.norm(gap)/p.pos_tol, np.linalg.norm(turn)/p.ang_tol
            mj.mj_comPos(m,d)
            mj.mj_jacSite(m,d,jac[:3],jac[3:],site)
            J = jac[:,cols]
            J[3:] *= .15
            error = np.concatenate((gap*max(.001,1-.992/(x+1e-8)),
                                    turn*max(.001,1-.992/(y+1e-8))*.15))
            if max(x,y) < 2:
                for vec, rows in ((gap,J[:3]), (turn,J[3:])):
                    proj = np.outer(vec,vec@rows)/(vec@vec+1e-12)
                    rows[:] = proj + (rows-proj)*.19
                mj.mj_collision(m,d)
                if not d.ncon and max(x,y)<.999: return q
                for c in d.contact:
                    J = np.vstack((J,normal(a,c)))
                    error = np.append(error,.0012+m.geom_margin.max()-c.dist)
            H, step = J.T@J+.0005*np.eye(7), np.zeros(7)
            mj.mju_boxQP(step,np.empty((7,14)),None,H,-J.T@error,p.lower[a]-q,p.upper[a]-q)
            q = q+step/max(1,abs(step).max())
    blank = np.tile(home, (p.max_steps+1, 1, 1))
    best, rank = (np.zeros_like(blank[1:], 'f'),blank[:2]), (-1,-p.max_steps)
    def hit(index, q, site=None, gap=1):
        if monotonic()-start > 38: raise TimeoutError
        d.qpos[index] = q
        mj.mj_kinematics(m, d)
        mj.mj_collision(m, d)
        if d.ncon or site is None: return d.ncon and d.contact.dist.min()<gap
        # Exclude unintended dwell, in either direction.
        gap = d.site_xpos[site]-p.target_pos
        near = (gap*gap).sum(1)<(p.pos_tol+.00002)**2
        return (p.target_rot[near].reshape(-1,9) @ d.site_xmat[site] > 2.9317).any()
    # Sample between steps.
    def clear(index, path, looks=20, gap=1):
        return not any(hit(index,q,None,gap) for j in range(1,looks)
                       for q in path[:-1]+np.diff(path,axis=0)*j/looks)
    # Replay the actual float32 commands. Check the resulting lines at 5 ms.
    def test(tape, end):
        nonlocal best, rank
        commands = (np.diff(tape, axis=0)/dt).astype('f')
        left = np.ones(goals, bool)
        hold, at, lost, v = np.zeros(n, int), np.zeros(n, int), set(), np.zeros_like(home, 'f')
        track = [home]
        for k, cmd in enumerate(commands.copy(), 1):
            q = track[-1]
            cmd[hold > 0] = 0
            hold -= 1
            if not left.any():
                cmd[:] = np.where(abs(q-home).max(1,keepdims=True)<.25,(home-q)/dt,cmd)
            v = np.clip(np.clip(cmd,-p.vmax,p.vmax), v-p.amax*dt, v+p.amax*dt)
            q = np.clip(q.astype('f') + dt*v, p.lower.astype('f'), p.upper.astype('f'))
            if hit(p.qadr,q): return
            lost.update(at[(hold>=0) & (abs(q-track[-1]).max(1)>1e-6)]) # Moved during its dwell.
            track.append(q.astype(float))
            delta = d.site_xpos[p.tip].astype('f') - p.target_pos[:, None].astype('f')
            for t, a in zip(*np.where((np.linalg.norm(delta, axis=2) < p.pos_tol) & left[:,None])):
                tip = Rotation.from_matrix(d.site_xmat[p.tip[a]].reshape(3,3).astype('f'))
                if hold[a] <= 0 and left[t] and (tip.inv()*Rotation.from_matrix(
                        p.target_rot[t])).magnitude() < p.ang_tol:
                    left[t], hold[a], at[a] = False, dwell, t
            if k >= end and abs(v).max()<1e-3 and hold.max() <= 0: break
        lost.update(at[hold>0]) # Its dwell did not end in time.
        score = goals-left.sum()-len(lost), -k
        if score>rank and abs(q-home).max()<.0009>abs(v).max() and clear(p.qadr,np.array(track)):
            best, rank = (commands,np.array(track)), score
    # Bend within a rest-to-rest velocity envelope.
    step = np.arange(1, 55)
    cap = np.clip(np.minimum(step,step[:,None]+1-step)*p.amax*dt,0,p.vmax)*dt*.9999
    reach = cap.sum(1)
    def route(a,x,y,tries):
        bend = np.zeros(7)
        for i in range(tries):
            size = reach.searchsorted(abs(y-x).max()) + min(15,i//3)
            speed, ratio = cap[size,:size+1,None], (y-x)/reach[size]
            offset = (size/2-np.arange(size+1))[:,None]
            bow = np.clip(.07999*offset,-speed,speed).cumsum(0)*(1-abs(ratio))
            line = x+speed.cumsum(0)*ratio
            scale = np.maximum(bow,1e-10)
            low = np.maximum(-1,((p.lower[a]-line)/scale).max(0))
            high = np.minimum(1,((p.upper[a]-line)/scale).min(0))
            path = np.vstack((x,line+bow*np.clip(bend,low,high)))
            path[-1] = y
            if not any(hit(p.qadr[a],q,p.tip[a]) for q in path[-2:0:-1]):
                if clear(p.qadr[a],path): return path
            if d.ncon and i%6!=5:
                mj.mj_comPos(m,d)
                push = normal(a,min(d.contact,key=lambda c:c.dist))
                bend = np.clip(bend+push*draw.uniform(.2,1.2)/(abs(push).max()+1e-8),-1,1)
            else:
                bend = rng.uniform(-1,1,7)
    trip = blank.copy()
    trip[1,0,0] += .00001
    test(trip,2)
    nodes, owner = list(home), list(range(n))
    choices, edges, group = [[] for _ in range(goals)], {}, {}
    tours = [[a] for a in owner]
    # Fork independent simulations.
    count = 6
    def parallel(search):
        queue = SimpleQueue()
        def run(i):
            try:
                for item in search(i): queue.put(item)
            except TimeoutError: pass
        jobs = [Process(target=run,args=(i,)) for i in range(count)]
        for job in jobs: job.start()
        while monotonic()-start<40 and (any(j.is_alive() for j in jobs) or not queue.empty()):
            if queue.empty(): sleep(.001)
            else: yield queue.get()
        for job in jobs: job.kill()
    # Reserve later starts for missing targets.
    def gather(worker):
        pairs = [(t,a) for t,a in zip(*np.where(distance<.902)) if t%count==worker]
        found = set()
        for i in range(65):
            for t,a in pairs:
                if monotonic()-start>12: return
                if t in found and i>=5: continue
                seed = home[a]+rng.normal(0,1,7) if i%3!=2 else rng.uniform(p.lower[a],p.upper[a])
                q = solve(a,t,np.clip(seed,p.lower[a],p.upper[a]) if i else home[a])
                path = None if q is None else route(a,home[a],q,12 if t in found else 65)
                d.qpos[p.qadr[a]] = home[a]
                if path is not None:
                    found.add(t)
                    yield a,t,path
    for node,(a,t,path) in enumerate(parallel(gather),n):
        nodes.append(path[-1])
        owner.append(a)
        edges[a,node], edges[node,a] = path,path[::-1]
        if not choices[t]: tours[a].append(node)
        group[node] = choices[t]
        choices[t].append(node)
        if rank[0]<=0 and monotonic()-start<30 and 2*len(path)+dwell-2 <= p.max_steps:
            tape = blank.copy()
            trip = np.vstack((path,[path[-1]]*dwell,path[-2::-1]))
            tape[:len(trip),a] = trip
            test(tape,len(trip)-1)
    def optimize(worker,tours=tours):
        draw.seed(worker)
        cost = (reach.searchsorted(cdist(nodes,nodes,'chebyshev'))+5).tolist()
        for (x,y), path in edges.items(): cost[x][y] = len(path)-1
        # Anneal changes of arm, posture and insertion point.
        def score(routes):
            spans = [sum(cost[x][y]+dwell for x,y in zip(r,r[1:]))+cost[r[-1]][r[0]]
                     for r in routes]
            return max(spans) + .0004*sum(x*x for x in spans)
        while monotonic()-start < 24:
            current, value = tours, score(tours)
            best_cost = value
            for temp in np.geomspace(3,.04,8000):
                a = draw.randrange(n)
                if len(current[a])==1: continue
                trial = [r.copy() for r in current]
                x = trial[a].pop(draw.randrange(1,len(trial[a])))
                y = draw.choice(group[x]) if draw.random()<.8 else x
                route_to = trial[owner[y]]
                route_to.insert(draw.randint(1,len(route_to)),y)
                price = score(trial)
                if price <= value or draw.random() < math.exp((value-price)/temp):
                    current, value = trial, price
                    if price < best_cost: tours, best_cost = trial, price
            # Price links lazily. Home connects any two.
            paths = {}
            d.qpos[:] = p.qpos
            for a,*order in tours:
                path = [home[a]]
                for x,y in zip([a]+order,order+[a]) if order else []:
                    if (x,y) not in edges:
                        leg = route(a,nodes[x],nodes[y],24)
                        if leg is None: leg = np.vstack((edges[x,a],edges[a,y]))
                        edges[x,y], edges[y,x] = leg, leg[::-1]
                        cost[x][y] = cost[y][x] = len(leg)-1
                    path.extend(edges[x,y][1:])
                    if y!=a: path.extend([nodes[y]]*dwell)
                d.qpos[p.qadr[a]] = home[a]
                paths[a] = path
            # Delay shorter tours first. Try both directions.
            limit = -rank[1] if rank[0]==sum(map(bool,choices)) else len(blank)
            if max(map(len,paths.values()))>limit: continue
            tape, end = blank.copy(), 0
            for a in sorted(paths,key=lambda a:draw.random()*11-len(paths[a])):
                path = paths[a][::draw.choice([-1,1])]
                for attempt in range(2*(limit-len(path)+1)):
                    delay = attempt//2
                    part = tape[delay:delay+len(path)]
                    part[:,a] = path if attempt%2==0 else path[::-1]
                    if not any(hit(p.qadr,z) for z in part) and clear(p.qadr,part,4):
                        end = max(end,delay+len(path)-1)
                        break
                    part[:,a] = home[a]
                else:
                    if limit<len(tape): break
            else:
                test(tape,end)
                yield rank,best
    # Of the plans found, return the best one without contact at 1 ms. Out of time is an error.
    plans = {(r,b[0].tobytes()): b for r,b in [(rank,best),*parallel(optimize)] if r[0]>0}
    start += 15
    for key in sorted(plans,reverse=True):
        if clear(p.qadr,plans[key][1],100,.0001): return plans[key][0]
    raise RuntimeError('no plan passed the last check')
