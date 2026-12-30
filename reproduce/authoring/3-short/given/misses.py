"""Why was a target missed? misses.py ROWS.jsonl SEED
   out-of-reach : no arm meets the tolerance even without obstacles (smallest excess given)
   blocked      : reachable, but every sampled pose touches a box, the table or the arm itself
   free-pose    : a contact-free pose exists (other arms ignored), so the planner did not find it or a way to it
Sampling evidence, not a proof. Control: solved targets must come out as free-pose."""
import sys,json; sys.path.insert(0,__file__.rsplit('/',1)[0] or '.')
import arena, numpy as np, mujoco as mj
from scipy.spatial.transform import Rotation as R
row=[r for r in map(json.loads,open(sys.argv[1])) if r['seed']==int(sys.argv[2])][-1]
env=arena.make_env(row['seed']); P=arena.problem(env); m=env.world._model; n=len(P['arms'])
d=mj.MjData(m); d.mocap_pos[:]=P['mocap_pos']; d.mocap_quat[:]=P['mocap_quat']; d.qpos[:]=P['qpos']; d.qpos[P['qadr']]=0; mj.mj_kinematics(m,d)
jid=np.array([[m.joint(f'{a}/joint{j}').id for j in range(1,8)] for a in P['arms']])
A=d.xaxis[jid].copy(); O=d.xanchor[jid].copy(); T0=d.site_xpos[P['tip']].copy(); R0=d.site_xmat[P['tip']].reshape(n,3,3).copy()
lo,hi=P['lower'][0],P['upper'][0]; pt,at=P['pos_tol'],P['ang_tol']; owner=np.array([next((i for i,a in enumerate(P['arms']) if m.body(b).name.startswith(a+'/')),-1) for b in range(m.nbody)])[m.geom_bodyid]
def fk(a,q):
  k=len(q); M=np.tile(np.eye(3),(k,1,1)); t=np.zeros((k,3)); ax=[];an=[]
  for j in range(7):
    w=np.einsum('nij,j->ni',M,A[a,j]); o=np.einsum('nij,j->ni',M,O[a,j])+t; ax.append(w); an.append(o)
    r=R.from_rotvec(w*q[:,j:j+1]).as_matrix(); t=np.einsum('nij,nj->ni',r,t-o)+o; M=r@M
  return np.einsum('nij,j->ni',M,T0[a])+t, M@R0[a], np.stack(ax,1), np.stack(an,1)
def solve(a,p,Rt,rng,N,its):
  q=rng.uniform(lo,hi,(N,7)); f=rng.uniform(.3,.999,(N,1)) # each start aims inside its own share of the tolerance
  for it in range(its+1):
    x,M,ax,an=fk(a,q); ep=p-x; er=R.from_matrix(Rt@M.transpose(0,2,1)).as_rotvec(); lp=np.linalg.norm(ep,axis=1,keepdims=True); lr=np.linalg.norm(er,axis=1,keepdims=True)
    if it==its: break
    e=np.concatenate((ep*np.maximum(1-pt*f/np.maximum(lp,1e-9),0),.3*er*np.maximum(1-at*f/np.maximum(lr,1e-9),0)),1)
    J=np.concatenate((np.cross(ax,x[:,None]-an),.3*ax),2).transpose(0,2,1)
    q=np.clip(q+np.clip(np.einsum('nji,nj->ni',J,np.linalg.solve(J@J.transpose(0,2,1)+1e-4*np.eye(6),e[...,None])[...,0]),-.3,.3),lo,hi)
  xp=np.maximum(lp[:,0]-pt,0); xr=np.maximum(lr[:,0]-at,0); return q,xp,xr
def free(a,q):
  d.qpos[:]=P['qpos']; d.qpos[P['qadr'][a]]=q; mj.mj_kinematics(m,d); mj.mj_collision(m,d)
  return not any(c.dist<=0 and a in owner[c.geom] and (owner[c.geom]==-1).any()|(owner[c.geom]==a).all() for c in d.contact[:d.ncon])
rng=np.random.default_rng(1); solved=[t for t in range(row['targets']) if t not in row['missed']]
for t in row['missed']+list(rng.choice(solved,3,replace=False)):
  p,Rt=P['target_pos'][t],P['target_rot'][t]; best=(9.,0.); poses=0; ok=0; arms=set()
  for a in range(n):
    q,xp,xr=solve(a,p,Rt,rng,400,70); i=(xp+.3*xr).argmin(); best=min(best,(xp[i]+.3*xr[i],xp[i])); good=q[(xp==0)&(xr==0)]; poses+=len(good)
    g=sum(free(a,x) for x in good); ok+=g
    if g: arms.add(a)
  why='free-pose' if ok else 'blocked' if poses else 'out-of-reach'
  print(json.dumps(dict(seed=row['seed'],cell=row['cell'],target=int(t),status='missed' if t in row['missed'] else 'solved',why=why,excess_mm=round(best[1]*1e3,1),poses=poses,free=ok,arms=len(arms))),flush=True)
