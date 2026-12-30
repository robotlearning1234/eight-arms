import ctypes as ct
import time, subprocess
from pathlib import Path
import mujoco as mj
import numpy as np


def plan(p):
    start = time.monotonic()
    root = Path(mj.__file__).parent
    lib = Path('search.so').resolve()
    subprocess.run(['g++','-std=c++17','-O2','-fvisibility=hidden','-fPIC','-shared',str(Path(__file__).with_name('search.cpp')),
                    '-I'+str(root/'include'),str(next(root.glob('libmujoco.so*'))),'-o',str(lib)],check=True)
    m = p.model
    d = mj.MjData(m)
    d.qpos[:] = p.qpos
    d.mocap_pos[:] = p.mocap_pos
    d.mocap_quat[:] = p.mocap_quat
    mj.mj_kinematics(m,d)
    mj.mj_collision(m,d)
    out = np.zeros((p.max_steps,8,7))
    data = np.ascontiguousarray(np.c_[p.target_pos,p.target_rot.reshape(40,9)])
    ids = np.ascontiguousarray(np.c_[p.qadr[:,0],p.tip],dtype=np.int32)
    ct.CDLL(str(lib)).search(*map(ct.c_void_p,[m._address,d._address,data.ctypes.data,
                            ids.ctypes.data,out.ctypes.data]),ct.c_double(43-time.monotonic()+start))
    # Replay the actual float32 acceleration clamps, dwell and automatic parking.
    out = out.astype('f')
    q = p.home.astype('f')
    v = np.zeros_like(q)
    remaining = np.ones(40,bool)
    dwell = np.zeros(8,int)
    lower,upper = p.lower.astype('f'),p.upper.astype('f')
    for k,c in enumerate(out.copy()):
        c[dwell>0]=0
        dwell-=1
        if not remaining.any():
            close = np.max(abs(p.home-q),1)<.25
            c[close] = (p.home[close]-q[close])*10
        v = np.clip(c,v-.8,v+.8)
        q = np.clip(q+.1*v,lower,upper)
        d.qpos[p.qadr]=q
        mj.mj_kinematics(m,d)
        mj.mj_collision(m,d)
        if d.ncon: return out*0
        dist=np.linalg.norm(d.site_xpos[p.tip,None]-p.target_pos,axis=2)
        for t,a in zip(*np.where(dist.T<p.pos_tol)):
            if remaining[t] and dwell[a]<=0 and d.site_xmat[p.tip[a]]@p.target_rot[t].ravel()>1+2*np.cos(p.ang_tol):
                dwell[a]=5
                remaining[t]=False
        if not v.any() and not out[k+1:].any(): break
    return out if abs(q-p.home).max()<.0009 else out*0
