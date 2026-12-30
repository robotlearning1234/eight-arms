#include <mujoco/mujoco.h>
#include <algorithm>
#include <array>
#include <vector>
#include <random>
#include <cmath>
#include <map>
#include <ctime>
#include <numeric>
#include <atomic>
using namespace std;
using Q=array<double,7>;
using Path=vector<Q>;
mt19937 gen(17);
double rnd(){return gen()/4294967296.;}
double unit(){return 2*rnd()-1;}
double now(){
 timespec ts;
 clock_gettime(CLOCK_MONOTONIC,&ts);
 return ts.tv_sec+ts.tv_nsec*1e-9;
}
double deadline;
mjModel *m;
mjData *d;
int arms,targets,horizon,dwell;
const int fine=20;
double dt,accel,speed,beginTime,buildUntil;
vector<Q> home;
Q lo,hi;
struct V {
 double x,y,z;
 V operator+(V b)const{return {x+b.x,y+b.y,z+b.z};}
 V operator-(V b)const{return {x-b.x,y-b.y,z-b.z};}
 V operator*(double k)const{return {x*k,y*k,z*k};}
 double dot(V b)const{return x*b.x+y*b.y+z*b.z;}
 V cross(V b)const{return {y*b.z-z*b.y,z*b.x-x*b.z,x*b.y-y*b.x};}
 double sq()const{return dot(*this);}
 V abs()const{return {fabs(x),fabs(y),fabs(z)};}
};
V vec(double*p){return {p[0],p[1],p[2]};}
V ball(double len){
 V a;
 do a={unit(),unit(),unit()};while(a.sq()>1 || a.sq()<1e-10);
 return a*(len/sqrt(a.sq()));
}
struct R{
 V x,y,z;
 R tr()const{return {{x.x,y.x,z.x},{x.y,y.y,z.y},{x.z,y.z,z.z}};}
 V operator*(V a)const{return x*a.x+y*a.y+z*a.z;}
 R operator*(R b)const{return {*this*b.x,*this*b.y,*this*b.z};}
 R turn(double a)const{
  double c=cos(a),s=sin(a);
  return {x*c+y*s,y*c-x*s,z};
 }
};
V rotate(V b,V axis,double a){
 return b*cos(a)+axis.cross(b)*sin(a)+axis*((1-cos(a))*axis.dot(b));
}
R turn(R r,V axis,double a){
 return {rotate(r.x,axis,a),rotate(r.y,axis,a),rotate(r.z,axis,a)};
}
struct Pose{
 V p;
 R r;
 Pose operator*(Pose b)const{return {p+r*b.p,r*b.r};}
 Pose inv()const{return {r.tr()*(p*(-1)),r.tr()};}
};
Pose pose(double*p,double*r){return {vec(p),R{vec(r),vec(r+3),vec(r+6)}.tr()};}
vector<Pose> target,base;
Pose tool,link[7];
double *loss;
// Reject separated bounds before asking MuJoCo for mesh contacts.
struct Box{
 int id;
 Pose f;
 V center,e;
 void set(int i,Pose g){
  id=i;
  f=g;
  auto bounds=m->geom_aabb+6*i;
  center=f.p+f.r*vec(bounds);
  V s=vec(bounds+3);
  e=g.r.x.abs()*s.x+g.r.y.abs()*s.y+g.r.z.abs()*s.z;
 }
 void load()const{
  auto r=f.r.tr();
  mju_copy3(d->geom_xpos+3*id,&f.p.x);
  mju_copy(d->geom_xmat+9*id,&r.x.x,9);
 }
 bool hits(const Box& b)const{
  V u=(center-b.center).abs()-e-b.e;
  if(max({u.x,u.y,u.z})>.00004)return false;
  load();
  b.load();
  mjContact contacts[mjMAXCONPAIR];
  int i=id,j=b.id;
  if(m->geom_type[i]>m->geom_type[j])swap(i,j);
  auto test=mjCOLLISIONFUNC[m->geom_type[i]][m->geom_type[j]];
  if(!test||!test(m,d,contacts,i,j,.00004))return false;
  if(!loss)return true;
  *loss+=max(.00001,.00005-contacts[0].dist);
  return *loss>.07;
 }
};
struct Part{int id,j;Pose rel;};
vector<vector<Part>> parts;
vector<Box> fixeds;
struct Arm:array<Box,14>{
 V center[3],extent[3];
 void bounds(){
  for(int k=0;k<3;k++){
    V l={3,3,3},h={-3,-3,-3};
    for(int i=k*4;i<(k==2?14:4*k+4);i++){
      auto &b=at(i);
      V x=b.center-b.e,y=b.center+b.e;
      l={min(x.x,l.x),min(x.y,l.y),min(x.z,l.z)};
      h={max(y.x,h.x),max(y.y,h.y),max(y.z,h.z)};
    }
    center[k]=(l+h)*.5;
    extent[k]=(h-l)*.5;
  }
 }
};
vector<Arm> parked;
Pose fk(int a,const Q&q,Arm &arm){
 Pose f[7],b=base[a];
 for(int i=0;i<7;i++){
  if(i)b=b*link[i];
  b.r=b.r.turn(q[i]);
  f[i]=b;
 }
 int k=0;
 for(auto &g:parts[a])arm[k++].set(g.id,f[g.j]*g.rel);
 arm.bounds();
 return b*tool;
}
// Undo the actual starting joint angles, including the first one.
void setup(double*data,int*ids){
 target.resize(targets);
 for(int t=0;t<targets;t++,data+=12)target[t]=pose(data,data+3);
 home.resize(arms);
 base.resize(arms);
 parts.resize(arms);
 parked.resize(arms);
 auto body=[](int i){return pose(d->xpos+3*i,d->xmat+9*i);};
 for(int a=0;a<arms;a++){
  int *joint=ids+8*a,s=joint[7];
  for(int j=0;j<7;j++){
   int id=joint[j];
   home[a][j]=d->qpos[m->jnt_qposadr[id]];
   lo[j]=m->jnt_range[2*id];
   hi[j]=m->jnt_range[2*id+1];
   Pose f=body(m->jnt_bodyid[id]);
   if(j)f=body(m->jnt_bodyid[joint[j-1]]).inv()*f;
   f.r=f.r.turn(-home[a][j]);
   if(j)link[j]=f;
   else base[a]=f;
  }
  tool=body(m->jnt_bodyid[joint[6]]).inv()*pose(d->site_xpos+3*s,d->site_xmat+9*s);
  for(int g=0;g<m->ngeom;g++)if(m->geom_contype[g]||m->geom_conaffinity[g]){
   Pose f=pose(d->geom_xpos+3*g,d->geom_xmat+9*g);
   int b=m->body_weldid[m->geom_bodyid[g]];
   int j=find(joint,joint+7,m->body_jntadr[b])-joint;
   if(j<7)parts[a].push_back({g,j,body(b).inv()*f});
   if(!a&&!b){
    Box x;
    x.set(g,f);
    fixeds.push_back(x);
   }
  }
  fk(a,home[a],parked[a]);
 }
}
bool clash(const Arm& x,const Arm& y){
 for(int i=0;i<3;i++)for(int j=0;j<3;j++){
  V u=(x.center[i]-y.center[j]).abs()-x.extent[i]-y.extent[j];
  if(max({u.x,u.y,u.z})>.00004)continue;
  for(int k=i*4;k<(i==2?14:4*i+4);k++)for(int l=j*4;l<(j==2?14:4*j+4);l++)
    if(x[k].hits(y[l]))return true;
 }
 return false;
}
bool valid(int a,const Q&q,int t=-1){
 Arm arm;
 Pose p=fk(a,q,arm);
 if(t!=-2)for(int i=0;i<targets;i++)if(i!=t && (p.p-target[i].p).sq()<.02505*.02505){
  R r=target[i].r;
  if(p.r.x.dot(r.x)+p.r.y.dot(r.y)+p.r.z.dot(r.z)>2.9317)return false;
 }
 for(int i=13;i>=0;i--){
  for(auto &b:fixeds)if(arm[i].hits(b))return false;
  for(int j=0;parts[a][j].j+1<parts[a][i].j;j++)if(arm[i].hits(arm[j]))return false;
 }
 for(int b=0;b<arms;b++)if(a!=b&&clash(arm,parked[b]))return false;
 return true;
}
double dist(const Q&x,const Q&y){
 double r=0;
 for(int i=0;i<7;i++)r=max(r,fabs(x[i]-y[i]));
 return r;
}
double wrap(double a){return remainder(a,2*M_PI);}
struct Trial{double error=1; Pose g;double q7;};
using Trials=array<Trial,4>;
vector<vector<Trials>> pool;
int slot=-1;
bool polish,alternate,fast;
V limit(V v,double len){return v.sq()<=len*len?v:v*(len/sqrt(v.sq()));}

vector<vector<Path>> opts;
// Fix q7, solve triangle from shoulder to joint 6.
void ik(int t,int a,Pose goal,double q7){
 Pose w=base[a].inv()*goal*tool.inv();
 R r=w.r.turn(-q7);
 V D=w.p-r.x*.088;
 constexpr double A=.0825,L=.316,M=.384;
 double h=(D.sq()-2*A*A-L*L-M*M)/(2*hypot(A,L)*hypot(A,M));
 if(fabs(h)>=1)return;
 double elbow=acos(h);
 double q4=-elbow-atan(A/L)-atan(A/M);
 if(alternate&&polish&&q4+2*elbow<hi[3]&&rnd()<.35)q4+=2*elbow;
 if(q4<lo[3])return;
 double c=cos(q4),s=sin(q4),u=A*c+L*s-A,v=M-A*s+L*c;
 V E=D-r.y*r.y.dot(D);
 double l=E.sq();
 if(l<=v*v)return;
 for(int side:{1,-1}){
  V y=E*(v/l)+r.y.cross(E)*(side*sqrt(l-v*v)/l);
  V x=(D-y*v)*(1/u),z3=x*s+y*c,x3=x*c-y*s;
  if(z3.z<cos(hi[1]))continue;
  V x5=y.cross(r.y);
  double q5=atan2(-x5.dot(x.cross(y)),x5.dot(x));
  double q6=atan2(r.x.dot(y),r.x.dot(x5));
  if(q6<lo[5])q6+=2*M_PI;
  if(q6>hi[5]||abs(q5)>hi[4])continue;
  double q1=atan2(z3.y,z3.x),q2=acos(min(1.,z3.z));
  V y2={-sin(q1),cos(q1),0};
  double q3=atan2(x3.dot(y2),x3.dot(y2.cross(z3)));
  for(int flip:{0,1}){
    Q q={wrap(q1+flip*M_PI),flip?-q2:q2,wrap(q3+flip*M_PI),q4,q5,q6,q7};
    if(abs(q[0])>hi[0]||abs(q[2])>hi[2])continue;
    double penalty=0;
    if(polish)loss=&penalty;
    bool ok=valid(a,q,t);
    loss=nullptr;
    if(!ok)continue;
    if(!penalty)opts[t][a].push_back(q);
    if(polish){
      auto &v=pool[t][a][slot<0?gen()%4:slot];
      if(penalty<v.error)v={penalty,goal,q7};
    }
  }
 }
}
// Perturb near misses inside the target tolerance ball.
void refine(int t,int a){
 auto &v=pool[t][a];
 R r=target[t].r;
 // Separate basins prevent one local minimum from filling the pool.
 for(int k=0;k<4800&&opts[t][a].size()<10&&now()<buildUntil;k++){
  slot=k%4;
  Trial u=v[slot];
  if(u.error==1)continue;
  double scale=exp(-5*rnd()-k*.00082);
  R w=u.g.r*r.tr();
  V tilt={w.y.z-w.z.y,w.z.x-w.x.z,w.x.y-w.y.x};
  tilt=limit(tilt*(.5+tilt.sq()*.022)+ball(.22*scale),.26176);
  double angle=sqrt(tilt.sq());
  V axis=tilt*(1/angle);
  V p=target[t].p;
  ik(t,a,{p+limit(u.g.p-p+ball(.022*scale),.02498),turn(r,axis,angle)},
     clamp(u.q7+scale*unit(),lo[6],hi[6]));
 }
 slot=-1;
}
void sample(int t,int n){
 V axis=ball(1);
 double angle=.261*(n%3?1:rnd());
 R r=target[t].r;
 Pose goal={target[t].p+ball(.0249*(n%4?1:rnd())),turn(r,axis,angle)};
 if(n%4==0)goal.p=target[t].p-goal.r.z*.024;
 if(n<32)goal=target[t];
 double q7=n<32?(n-15.5)*.186:hi[6]*unit();
 for(int a=0;a<arms;a++)if(opts[t][a].size()<24){
  if(n>=32&&n%5==2&&n<7000){
    V P=target[t].p-base[a].p;
    R wrist=r*tool.r.tr();
    V U=wrist*tool.p+wrist.turn(-q7).x*.088;
    if((P-U).sq()>.82*.82)continue;
    axis=U.cross(P)+ball(.025*rnd());
    axis=axis*(1/sqrt(axis.sq()));
    angle=.2613;
    V offset=rotate(U,axis,angle)-P+ball(.22*rnd());
    ik(t,a,{target[t].p+offset*(.02495/sqrt(offset.sq())),turn(r,axis,angle)},q7);
  }else ik(t,a,goal,q7);
 }
}
double reach[40],weight[40][40];
int steps(double l){return int(lower_bound(reach+1,reach+40,l)-reach);}
// Interpolate between a straight move and accelerated early/late joint profiles.
Path motion(const Q&x,const Q&y,int extra,bool bend){
 int n=steps(dist(x,y))+extra;
 Path path(n);
 auto w=weight[n];
 for(int j=0;j<7;j++){
  double delta=y[j]-x[j],mix=bend?unit():0;
  double v[40],cur=0,amt=0;
  if(bend){
    double sign=mix>0?1:-1,l=-4,h=4;
    for(int k=0;k<29;k++){
      double b=(l+h)*.5,s=0;
      for(int i=0;i<n;i++)s+=v[i]=clamp(b-accel*i,-w[i],w[i])*sign;
      if((s-delta)*sign>0)h=b;
      else l=b;
    }
    for(int i=0;i<n;i++)amt+=max(0.,sign*v[i]);
    mix=min(abs(mix),(sign>0?hi[j]-max(x[j],y[j]):min(x[j],y[j])-lo[j])/max(amt,1e-8));
  }
  for(int i=0;i<n;i++){
    cur+=w[i]*delta/reach[n]*(1-mix)+(bend?mix*v[i]:0);
    path[i][j]=x[j]+cur;
  }
 }
 path.back()=y;
 return path;
}
Q between(const Q& x,const Q& y,int k){
 Q q;
 for(int j=0;j<7;j++)q[j]=x[j]+(y[j]-x[j])*k/fine;
 return q;
}
// Reject bad endpoints first. Only step ends can trigger a dwell.
bool clearPath(int a,Q x,const Path &p){
 for(int i=int(p.size())-2;i>=0;i--)if(!valid(a,p[i]))return false;
 for(int i=int(p.size())-1;i>=0;i--)
  for(int k=fine-1;k>0;k--)if(!valid(a,between(i?p[i-1]:x,p[i],k),-2))return false;
 return true;
}
Path route(int a,Q x,Q y,int tries){
 for(int k=0;k<tries&&now()<deadline;k++){
  Path p=motion(x,y,k?int(rnd()*min(9,1+k/4)):0,k);
  if(clearPath(a,x,p))return p;
 }
 return {};
}
using Tape=vector<Path>;
Tape tape;
int countOpt(int t){
 int sum=0;
 for(auto &qs:opts[t])sum+=qs.size();
 return sum;
}
Path join(Path p,Q stop,const Path &next){
 p.push_back(stop);
 p.insert(p.end(),next.begin(),next.end());
 return p;
}
// Join nonadjacent stops directly, keeping the old path if the shortcut fails.
Path shorten(int a,Q x,Path p){
 for(int i=0;i<p.size();i++){
  if(i&& (i==1||p[i-1]!=p[i-2]))continue;
  for(int j=p.size();j>i+2;j--){
   if(j<p.size()&&p[j-1]!=p[j])continue;
   Q u=i?p[i-1]:x;
   if(steps(dist(u,p[j-1]))>=j-i)continue;
   Path link=route(a,u,p[j-1],6);
   if(link.empty()||link.size()>=j-i)continue;
   p.erase(p.begin()+i,p.begin()+j);
   p.insert(p.begin()+i,link.begin(),link.end());
   break;
  }
 }
 return p;
}
// Walk out of tight approaches, carrying some of the last successful direction.
Path bridge(int a,Q x,Q y){
 Path tail;
 for(int i=0;i<900&&now()<buildUntil;i++){
  double rad=.004*exp(5.3*rnd()),push=tail.empty()?0:2.5*rnd();
  Q z;
  for(int j=0;j<7;j++){
   double delta=push?push*(y[j]-tail.front()[j]):0;
   z[j]=clamp(y[j]+rad*unit()+delta,lo[j],hi[j]);
  }
  if(!valid(a,z))continue;
  auto last=route(a,z,y,2);
  if(last.empty())continue;
  if(!tail.empty())last=join(last,y,tail);
  auto first=route(a,x,z,6);
  if(!first.empty())return join(first,z,last);
  y=z;
  tail=move(last);
 }
 return {};
}
struct Node{int a,t;Q q;Path path;int id;};
vector<Node> nodes(1);
vector<vector<int>> choices;
vector<vector<int>> cost;
map<pair<int,int>,Path> edges;
using Tours=vector<vector<int>>;
Path reversePath(const Path&p,Q end);
// The searches run side by side and tell each other what they found: postures, links and finished tours.
// Each writes its own log and reads the others'. A posture's id is its writer and its number there.
int best,served;
double *shared;
int worker,workers,born;
const int room=900000;
vector<int> seen;
map<int,int> local;
Tours elite;
int eliteRank=-1;
atomic<long>& mark(int k,int i){return reinterpret_cast<atomic<long>*>(shared+size_t(k)*room)[i];}
void tell(vector<double> head,const Path &p){
 long at=mark(worker,0);
 if(at+4+head.size()+7*p.size()>room-8)return;
 double *w=shared+size_t(worker)*room+4+at;
 *w++=head.size();
 *w++=p.size();
 w=copy(head.begin(),head.end(),w);
 for(auto &q:p)w=copy(q.begin(),q.end(),w);
 mark(worker,0).store(at+2+head.size()+7*p.size(),memory_order_release);
}
int addNode(int a,int t,const Path &path,int id){
 int n=nodes.size();
 nodes.push_back({a,t,path.back(),path,id});
 choices[t].push_back(n);
 local[id]=n;
 if(cost.empty())return n;
 for(auto &c:cost)c.push_back(0);
 cost.push_back(vector<int>(n+1));
 for(int b=0;b<n;b++)cost[n][b]=cost[b][n]=b?steps(dist(nodes[b].q,path.back()))+2:int(path.size());
 return n;
}
void setLink(int i,int j,Path p){
 if(i>j){p=reversePath(p,nodes[i].q);swap(i,j);}
 auto &old=edges[{i,j}];
 if(old.empty()||p.size()<old.size()){
  cost[i][j]=cost[j][i]=p.size();
  old=move(p);
 }
}
void listen(){
 seen.resize(workers);
 for(int k=0;k<workers;k++){
  // Before the meeting point only postures count: links of a faster search come later.
  long end=mark(k,cost.empty()?2:0).load(memory_order_acquire);
  while(seen[k]<end){
   double *u=shared+size_t(k)*room+4+seen[k];
   int h=u[0],l=u[1];
   vector<int> f(u+2,u+2+h);
   Path p(l);
   u+=2+h;
   seen[k]+=2+h+7*l;
   if(k==worker&&!cost.empty())continue;
   for(auto &q:p){copy(u,u+7,q.begin());u+=7;}
   if(f[0]==0){
    int same=0;
    bool close=false;
    if(cost.empty())for(int i:choices[f[2]])if(nodes[i].a==f[1]){
     same++;
     close|=dist(nodes[i].q,p.back())<.2;
    }
    if(!close&&same<8&&nodes.size()<1600)addNode(f[1],f[2],p,f[3]);
   }else if(f[0]==1){
    auto i=local.find(f[1]),j=local.find(f[2]);
    if(i!=local.end()&&j!=local.end())setLink(i->second,j->second,p);
   }else if(f[1]>eliteRank){
    Tours v(arms);
    bool ok=true;
    for(int i=2,a=0;i<h;i++){
     if(f[i]<0){a++;continue;}
     auto y=local.find(f[i]);
     if(y==local.end()){ok=false;break;}
     v[a].push_back(y->second);
    }
    if(ok){elite=v;eliteRank=f[1];}
   }
  }
 }
}
void meet(){
 for(int i=1;i<nodes.size();i++){
  auto &x=nodes[i];
  tell({0,double(x.a),double(x.t),double(worker*100000+born++)},x.path);
 }
 mark(worker,2)=mark(worker,0).load();
 mark(worker,1).store(1,memory_order_release);
 for(int k=0;k<workers;k++)while(!mark(k,1)&&now()<buildUntil+.3){
  timespec nap={0,3000000};
  nanosleep(&nap,nullptr);
 }
 nodes.resize(1);
 for(auto &c:choices)c.clear();
 listen();
}
Path reversePath(const Path&p,Q end){
 Path b(p.rbegin()+1,p.rend());
 b.push_back(end);
 return b;
}
void nodesFor(int t,int deep){
 for(int a=0;a<arms;a++){
  auto &qs=opts[t][a];
  auto start=home[a];
  sort(qs.begin(),qs.end(),[&](Q x,Q y){return dist(x,start)<dist(y,start);});
  Path taken;
  for(auto &q:qs){
    if(now()>buildUntil&&nodes.size()>1)return;
    if(any_of(taken.begin(),taken.end(),[&](Q x){return dist(q,x)<.38;}))continue;
    auto path=route(a,start,q,deep?48:16);
    if(deep&&path.empty())path=shorten(a,start,bridge(a,start,q));
    if(path.empty()||2*path.size()+dwell>horizon)continue;
    choices[t].push_back(nodes.size());
    nodes.push_back({a,t,q,path,0});
    taken.push_back(q);
    if(deep)return;
    if(taken.size()==(fast?3:6))break;
  }
 }
}
// Cache routes in both directions. A detour through home always works.
Path edge(int a,int x,int y){
 if(!x)return nodes[y].path;
 if(!y)return reversePath(nodes[x].path,home[a]);
 int i=min(x,y),j=max(x,y);
 Path &p=edges[{i,j}];
 if(p.empty()){
  p=route(a,nodes[i].q,nodes[j].q,22);
  if(p.empty()){
    for(int k=0;k<10&&now()<deadline;k++){
      double f=.2+rnd()*.8;
      auto &u=nodes[i].path,&v=nodes[j].path;
      int h=u.size()*f,l=v.size()*f;
      Q z;
      double w=k%3?rnd():k%2;
      for(int b=0;b<7;b++)z[b]=u[h][b]*w+v[l][b]*(1-w);
      if(!valid(a,z))continue;
      Path b=route(a,z,nodes[i].q,3);
      if(b.empty())continue;
      Path c=route(a,z,nodes[j].q,3);
      if(c.empty())continue;
      if(p.empty()||p.size()>b.size()+c.size()+1){
        p=join(reversePath(b,z),z,c);
      }
    }
  }
  if(p.empty()){
   p=join(reversePath(nodes[i].path,home[a]),home[a],nodes[j].path);
   p=shorten(a,nodes[i].q,p);
  }
  cost[i][j]=cost[j][i]=p.size();
  tell({1,double(nodes[i].id),double(nodes[j].id)},p);
 }
 return x==i?p:reversePath(p,nodes[i].q);
}
double score(const Tours &v){
 int worst=0,sum=0;
 for(auto &tour:v){
  int x=0,n=0;
  for(int y:tour){
    n+=cost[x][y]+dwell;
    x=y;
  }
  n+=cost[x][0];
  sum+=n*n;
  worst=max(worst,n);
 }
 return worst+sum*.00032;
}
int pick(int n){return gen()%n;}
// Anneal reversals and changes of arm, pose and insertion point.
Tours improve(Tours v,int loops){
 Tours best=v;
 double value=score(v),low=value;
 for(int i=0;i<loops;i++){
  if(i%512==0&&now()>deadline)break;
  int a=pick(arms);
  if(v[a].empty())continue;
  auto &r=v[a];
  auto old=r;
  int j=pick(r.size()),x=r[j],b=a;
  vector<int> back;
  if(pick(4)==0){
    int k=pick(r.size());
    reverse(r.begin()+min(j,k),r.begin()+max(j,k)+1);
  }else{
    auto &opts=choices[nodes[x].t];
    int y=pick(5)?opts[pick(opts.size())]:x;
    b=nodes[y].a;
    r.erase(r.begin()+j);
    if(a!=b)back=v[b];
    int pos=a==b&&pick(3)==0?j:pick(v[b].size()+1);
    v[b].insert(v[b].begin()+pos,y);
  }
  double s=score(v);
  double temp=2.8*exp(-4.*i/loops);
  if(s<=value||rnd()<exp((value-s)/temp)){
    value=s;
    if(s<low){
      low=s;
      best=v;
    }
  }else{
    v[a]=old;
    if(a!=b)v[b]=back;
  }
 }
 return best;
}
void schedule(const Tours &v){
 Tape paths(arms);
 vector<int> order(arms),offset(arms),len(arms);
 int visits=0;
 for(int a=0;a<arms;a++){
  order[a]=a;
  int x=0;
  Path &p=paths[a];
  p.push_back(home[a]);
  for(int y:v[a]){
   if(now()>deadline)return;
   Path h=edge(a,x,y);
   // Keep enough of a short episode for the guaranteed way back.
   if(p.size()+h.size()+dwell+nodes[y].path.size()>horizon+1)continue;
   p.insert(p.end(),h.begin(),h.end());
   p.insert(p.end(),dwell,nodes[y].q);
   x=y;
   visits++;
  }
  if(x){
   Path h=edge(a,x,0);
   p.insert(p.end(),h.begin(),h.end());
  }
  len[a]=p.size()-1;
 }
 int cutoff=visits==served?best:horizon+1;
 if(visits<served||*max_element(len.begin(),len.end())>=cutoff)return;
 sort(order.begin(),order.end(),[&](int a,int b){return len[a]>len[b];});
 // Cache fine poses and pair conflicts as a function of relative start time.
 vector<vector<Arm>> poses(arms);
 for(int a=0;a<arms;a++){
  if(now()>deadline)return;
  auto &p=paths[a];
  poses[a].resize(len[a]*fine+1);
  for(int i=0;i<len[a];i++)for(int j=0;j<fine;j++)
   fk(a,between(p[i],p[i+1],j),poses[a][i*fine+j]);
  poses[a].back()=parked[a];
 }
 map<array<int,3>,int> cache;
 auto can=[&](int a,int b,int delta,int stride=5){
  if(a%arms>b%arms){
   swap(a,b);
   delta=-delta;
  }
  auto &hit=cache[{a,b,delta}];
  if(hit<0)return false;
  if(hit&&hit<=stride)return true;
  int x=a%arms,y=b%arms;
  int start=max(0,-delta),stop=min(len[x],len[y]-delta);
  for(int i=start*fine+stride;i<stop*fine;i+=stride){
   int j=i+delta*fine;
   if(clash(poses[x][a>=arms?len[x]*fine-i:i],poses[y][b>=arms?len[y]*fine-j:j])){
    hit=-1;
    return false;
   }
  }
  hit=stride;
  return true;
 };
 for(int pass=0;pass<48&&now()<deadline;pass++){
  int end=0;
  if(pass)swap(order[pick(arms)],order[pick(arms)]);
  for(int k=0;k<arms;k++){
   if(now()>deadline)return;
   int a=order[k]%arms,w=0;
   bool ok=false;
   int flip=pick(2);
   for(;w+len[a]<cutoff&&!ok;w++)for(int rev:{flip,1-flip}){
    if(now()>deadline)return;
    int id=a+arms*rev;
    ok=true;
    for(int j=0;j<k;j++)if(!can(id,order[j],w-offset[order[j]%arms])){
     ok=false;
     break;
    }
    if(ok){
     offset[a]=w;
     order[k]=id;
     end=max(end,w+len[a]);
     break;
    }
   }
   if(!ok){
    end=cutoff;
    break;
   }
  }
  // Fill in the remaining samples for promising schedules.
  if(end<cutoff){
   for(int a:order)for(int b:order)if(a%arms<b%arms)
    if(!can(a,b,offset[a%arms]-offset[b%arms],1))end=cutoff;
  }
  if(end<cutoff){
   best=cutoff=end;
   served=visits;
   if(served*(horizon+1)-best>eliteRank){
    eliteRank=served*(horizon+1)-best;
    elite=v;
    vector<double> f={2,double(eliteRank)};
    for(auto &tour:v){for(int y:tour)f.push_back(nodes[y].id);f.push_back(-1);}
    tell(f,{});
   }
   for(int id:order){
    int a=id%arms;
    tape[a]=paths[a];
    if(id>=arms)reverse(tape[a].begin(),tape[a].end());
    tape[a].insert(tape[a].begin(),offset[a],home[a]);
   }
  }
 }
}
// Slide a stop inside its tolerance towards the stops before and after it. Shorter ones join the choices.
void slide(Tours &v){
 polish=false;
 vector<pair<int,int>> len;
 for(int a=0;a<arms;a++){
  int x=0,n=0;
  for(int y:v[a])n+=cost[x][y]+dwell,x=y;
  len.push_back({-n-cost[x][0],a});
 }
 sort(len.begin(),len.end());
 for(int k=0;k<3&&k<arms;k++){
  int a=k<2?len[k].second:len[pick(arms)].second;
  for(int j=0;j<v[a].size()&&nodes.size()<1500;j++){
   if(now()>deadline)return;
   int i=v[a][j],t=nodes[i].t;
   Q x=j?nodes[v[a][j-1]].q:home[a],z=j+1<v[a].size()?nodes[v[a][j+1]].q:home[a],q=nodes[i].q;
   auto value=[&](const Q&u){double b=dist(x,u),c=dist(u,z);return steps(b)+steps(c)+.3*(b+c);};
   int f=j?v[a][j-1]:0,g=j+1<v[a].size()?v[a][j+1]:0,used=cost[f][i]+cost[i][g];
   if(steps(dist(x,z))+1>=used)continue;
   double low=1e9;
   vector<pair<double,Q>> found;
   Path keep;
   swap(keep,opts[t][a]);
   R w=target[t].r;
   for(int n=0;n<90;n++){
    V axis=ball(1);
    Pose goal={target[t].p+ball(.0249*(n%4?1:rnd())),turn(w,axis,.261*(n%3?1:rnd()))};
    ik(t,a,goal,clamp(q[6]+(n%2?.25:1.2)*unit(),lo[6],hi[6]));
    for(auto &u:opts[t][a]){
     double c=value(u);
     if(steps(dist(x,u))+steps(dist(u,z))<used){found.push_back({c,u});if(c<low)low=c,q=u;}
    }
    opts[t][a].clear();
   }
   swap(keep,opts[t][a]);
   sort(found.begin(),found.end());
   // Both links must really exist and be shorter together than the ones in use.
   for(int c=0;c<found.size()&&c<6;c++){
    Q u=found[c].second;
    Path in=route(a,x,u,5);
    if(in.empty()||in.size()+steps(dist(u,z))>=used)continue;
    Path out=route(a,u,z,5);
    if(out.empty()||in.size()+out.size()>=used)continue;
    Path back=reversePath(out,u);
    Path path=!f?in:!g?back:join(nodes[f].path,x,in);
    if(2*path.size()+dwell>horizon)continue;
    int id=worker*100000+born++;
    tell({0,double(a),double(t),double(id)},path);
    int n=addNode(a,t,path,id);
    if(f){setLink(f,n,in);tell({1,double(nodes[f].id),double(id)},in);}
    if(g){setLink(n,g,out);tell({1,double(id),double(nodes[g].id)},out);}
    v[a][j]=n;
    break;
   }
  }
 }
}
// Find feasible poses, connect to home, then refine tour costs lazily.
void solve(double budget){
 opts.resize(targets,vector<Path>(arms));
 pool.resize(targets,vector<Trials>(arms));
 choices.resize(targets);
 tape.resize(arms);
 best=horizon+1;
 for(int n=0;n<(alternate?14000:9500);n++){
  polish=n>=1500;
  if(n%20==0&&now()>beginTime+budget*.23)break;
  for(int t=0;t<targets;t++)if(n<1500||countOpt(t)<24)sample(t,n);
 }
 vector<int> order(targets);
 iota(order.begin(),order.end(),0);
 for(int t:order)if(countOpt(t)<10)
  for(int a=0;a<arms&&now()<beginTime+budget*.34;a++)refine(t,a);
 sort(order.begin(),order.end(),[](int t,int u){return countOpt(t)<countOpt(u);});
 Tours v(arms);
 for(int deep:{0,1})for(int t:order)if(choices[t].empty()&&countOpt(t)&&now()<deadline){
  // One arm can fill the quota but have no safe way in. Look for another.
  if(deep&&countOpt(t)>=24&&now()<buildUntil){
   for(int n=1500;n<4400&&now()<buildUntil;n++)sample(t,n);
   for(int a=0;a<arms;a++)refine(t,a);
   nodesFor(t,0);
  }
  if(choices[t].empty())nodesFor(t,deep);
  if(!choices[t].empty()){
   int i=choices[t][0];
   v[nodes[i].a].push_back(i);
  }
 }
 meet();
 for(auto &tour:v)tour.clear();
 for(auto &c:choices)if(!c.empty()){
  int i=*min_element(c.begin(),c.end(),[](int x,int y){return nodes[x].path.size()<nodes[y].path.size();});
  v[nodes[i].a].push_back(i);
 }
 int n=nodes.size();
 // A hard approach from home often predicts a hard approach from other targets.
 vector<int> extra(n);
 cost.assign(n,vector<int>(n));
 for(int i=1;i<n;i++){
  cost[i][0]=cost[0][i]=nodes[i].path.size();
  extra[i]=cost[i][0]-steps(dist(home[nodes[i].a],nodes[i].q));
  for(int j=1;j<i;j++){
   int guess=1+(extra[i]+extra[j])/2;
   cost[i][j]=cost[j][i]=steps(dist(nodes[i].q,nodes[j].q))+guess;
  }
 }
 for(int k=0;now()<deadline;k++){
  listen();
  if(k%5==4)for(auto &r:v)shuffle(r.begin(),r.end(),gen);
  if(k%5==2&&!elite.empty())v=elite;
  auto old=v;
  v=improve(v,22000);
  if(!k||v!=old)schedule(v);
  slide(v);
 }
}
void send(int a,const Path &p,double *out){
 for(int i=1;i<p.size();i++)for(int j=0;j<7;j++)
  out[((i-1)*arms+a)*7+j]=(p[i][j]-p[i-1][j])/dt;
}
extern "C" __attribute__((visibility("default")))
int search(mjModel*M,mjData*D,double*data,int*ids,double*out,double*backup,
            int count,int goals,int limit,int hold,double step,double vmax,double amax,
            int seed,double budget,double *common,int index,int total){
 shared=common;
 worker=index;
 workers=total;
 gen.seed(seed);
 alternate=seed!=17;
 fast=seed==211;
 beginTime=now();
 deadline=beginTime+budget;
 buildUntil=beginTime+.5*budget;
 m=M;
 d=D;
 arms=count;
 targets=goals;
 horizon=limit;
 dwell=hold;
 dt=step;
 accel=amax*dt*dt-.00001;
 speed=vmax*dt-.00001;
 setup(data,ids);
 for(int n=1;n<40;n++)for(int i=1;i<=n;i++)
  reach[n]+=weight[n][i-1]=min(speed,accel*min(i,n+1-i));
 solve(budget);
 for(int a=0;a<arms;a++)send(a,tape[a],out);
 // A separate checked round trip survives interruption of scheduling.
 if(nodes.size()>1){
  auto &x=nodes[1];
  Path p={home[x.a]};
  p.insert(p.end(),x.path.begin(),x.path.end());
  p.insert(p.end(),dwell,x.q);
  Path r=reversePath(x.path,home[x.a]);
  p.insert(p.end(),r.begin(),r.end());
  send(x.a,p,backup);
 }
 return served*(horizon+1)-best;
}
