#include <mujoco/mujoco.h>
#include <algorithm>
#include <array>
#include <vector>
#include <random>
#include <cmath>
#include <atomic>
#include <map>
#include <cstring>
#include <memory>
#include <unordered_map>
#include <numeric>
#include <mutex>
#include <thread>
using namespace std;
using Q=array<double,7>;
using Path=vector<Q>;
// Every search is one thread. What it changes is thread_local, what all of them found is in `common`.
struct Random{
 using result_type=uint32_t;
 uint64_t state;
 static constexpr uint32_t min(){return 0;}
 static constexpr uint32_t max(){return ~0u;}
 uint32_t operator()(){return (state=state*6364136223846793005u+1442695040888963407u)>>32;}
};
thread_local Random gen;
double rnd(){return gen()/4294967296.;}
double unit(){return 2*rnd()-1;}
double now(){
 timespec ts;
 clock_gettime(CLOCK_MONOTONIC,&ts);
 return ts.tv_sec+ts.tv_nsec*1e-9;
}
double deadline;
mjModel *m;
thread_local mjData *d;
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
thread_local double *loss;
// Reject separated bounds before asking MuJoCo for mesh contacts.
struct Box{
 int id;
 Pose f;
 V center,e,half;
 void set(int i,Pose g){
  id=i;
  f=g;
  auto bounds=m->geom_aabb+6*i;
  center=f.p+f.r*vec(bounds);
  half=vec(bounds+3);
  e=g.r.x.abs()*half.x+g.r.y.abs()*half.y+g.r.z.abs()*half.z;
 }
 void load()const{
  auto r=f.r.tr();
  mju_copy3(d->geom_xpos+3*id,&f.p.x);
  mju_copy(d->geom_xmat+9*id,&r.x.x,9);
 }
 // Do the faces of this box separate it from b?
 bool apart(const Box& b)const{
  R r=f.r.tr();
  V u=(r*(center-b.center)).abs()-half;
  r=r*b.f.r;
  u=u-r.x.abs()*b.half.x-r.y.abs()*b.half.y-r.z.abs()*b.half.z;
  return max({u.x,u.y,u.z})>.00004;
 }
 bool hits(const Box& b)const{
  V u=(center-b.center).abs()-e-b.e;
  if(max({u.x,u.y,u.z})>.00004||apart(b)||b.apart(*this))return false;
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
 float mid[3][16],size[3][16];
 // Calls f(part) for the parts whose bounds meet those of b, until one returns true.
 template<class F>bool any(const Box&b,F f)const{
  unsigned char near[16];
  float x=b.center.x,y=b.center.y,z=b.center.z,u=b.e.x+5e-5,v=b.e.y+5e-5,w=b.e.z+5e-5;
  for(int i=0;i<16;i++)near[i]=(fabsf(mid[0][i]-x)<=size[0][i]+u)&(fabsf(mid[1][i]-y)<=size[1][i]+v)&(fabsf(mid[2][i]-z)<=size[2][i]+w);
  uint64_t bits[2];
  memcpy(bits,near,16);
  for(int k=1;k>=0;k--)for(;bits[k];bits[k]&=bits[k]-1)if(f(k*8+__builtin_ctzll(bits[k])/8))return true;
  return false;
 }
 void bounds(){
  for(int i=0;i<16;i++){
   auto &b=at(min(i,13));
   mid[0][i]=b.center.x;mid[1][i]=b.center.y;mid[2][i]=b.center.z;
   size[0][i]=i<14?b.e.x:-9;size[1][i]=b.e.y;size[2][i]=b.e.z;
  }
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
 for(int g=0;g<3;g++){
  bool near=false;
  for(int h=0;h<3;h++){
   V u=(x.center[g]-y.center[h]).abs()-x.extent[g]-y.extent[h];
   near|=max({u.x,u.y,u.z})<=.00004;
  }
  if(near)for(int k=g*4;k<(g==2?14:4*g+4);k++)if(y.any(x[k],[&](int i){return x[k].hits(y[i]);}))return true;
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
 // Joints between them: a link never reaches its base, and only links 1, 2 and 5 can touch later ones of the same arm.
 int foot=m->body_parentid[m->geom_bodyid[arm[0].id]];
 for(int i=13;i>=0;i--){
  int k=parts[a][i].j;
  for(int j=0;j<i;j++){
   int l=parts[a][j].j;
   if((l<2&&k>3||l==4&&k==6)&&arm[i].hits(arm[j]))return false;
  }
 }
 for(auto &b:fixeds)for(int g=2;g>=0;g--){
  V u=(arm.center[g]-b.center).abs()-arm.extent[g]-b.e;
  if(max({u.x,u.y,u.z})>.00004)continue;
  for(int i=g*4;i<(g==2?14:4*g+4);i++)if((parts[a][i].j||m->geom_bodyid[b.id]!=foot)&&arm[i].hits(b))return false;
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
thread_local vector<vector<Trials>> pool;
thread_local int slot=-1;
thread_local bool polish;
V limit(V v,double len){return v.sq()<=len*len?v:v*(len/sqrt(v.sq()));}
thread_local vector<vector<Path>> opts;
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
    // This close to home the simulator would pull the arm off its last target.
    if(!penalty&&dist(q,home[a])>.26)opts[t][a].push_back(q);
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
 for(int k=0;k<4800&&opts[t][a].size()<10&&now()<deadline;k++){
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
void sample(int t,int n,int only=-1){
 V axis=ball(1);
 double angle=.261*(n%3?1:rnd());
 R r=target[t].r;
 Pose goal={target[t].p+ball(.0249*(n%4?1:rnd())),turn(r,axis,angle)};
 double q7=hi[6]*unit();
 for(int a=0;a<arms;a++)if(only<0?opts[t][a].size()<24:a==only){
  if(n%5==2&&n<7000){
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
int pick(int n){return gen()%n;}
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
  Path p=motion(x,y,min(8,k/4),k);
  if(clearPath(a,x,p))return p;
 }
 return {};
}
// From x to y in p.size() steps, with the speeds of the step before and the step after. Every joint mixes its slowest
// and its fastest profile. False if the limits do not allow it.
bool steer(const Q&x,const Q&before,const Q&y,const Q&after,Path&p){
 int n=p.size();
 for(int j=0;j<7;j++){
  double l[80],h[80],a=0,b=0,at=x[j];
  for(int i=0;i<n;i++){
   l[i]=max({-speed,before[j]-accel*(i+1),after[j]-accel*(n-i)});
   h[i]=min({speed,before[j]+accel*(i+1),after[j]+accel*(n-i)});
   if(l[i]>h[i]+1e-9)return false;
   a+=l[i];b+=h[i];
  }
  double mix=(y[j]-x[j]-a)/max(b-a,1e-12);
  if(mix<-1e-9||mix>1+1e-9)return false;
  for(int i=0;i<n;i++)p[i][j]=at+=l[i]+(h[i]-l[i])*mix;
 }
 if(n)p.back()=y;
 return true;
}
bool inside(const Path&p){
 for(auto&q:p)for(int j=0;j<7;j++)if(q[j]<lo[j]||q[j]>hi[j])return false;
 return true;
}
// Cut time out of a safe path: join two of its points directly at the speeds it has there, in as few steps as the limits
// allow.
Path hurry(int a,Q x,Path p,int tries){
 for(int k=0;k<tries&&!p.empty()&&now()<deadline;k++){
  int n=p.size(),i=pick(n),j=pick(n)+1;
  if(j-i<3||j-i>79)continue;
  // Points are numbered from x=0 to n.
  auto at=[&](int c){return c?p[c-1]:x;};
  auto pace=[&](int c){
   Q v={};
   if(c>0&&c<=n)for(int j=0;j<7;j++)v[j]=at(c)[j]-at(c-1)[j];
   return v;
  };
  Q u=at(i),w=at(j),before=pace(i),after=pace(j+1);
  Path cut;
  bool ok=false;
  for(int m=max(1,steps(dist(u,w))-5);m<j-i&&!ok;m++){
   cut.assign(m,{});
   ok=steer(u,before,w,after,cut);
  }
  if(!ok||!inside(cut)||!clearPath(a,u,cut))continue;
  p.erase(p.begin()+i,p.begin()+j);
  p.insert(p.begin()+i,cut.begin(),cut.end());
 }
 return p;
}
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
// Walk out of tight approaches, carrying some of the last successful direction.
Path bridge(int a,Q x,Q y){
 Path tail;
 for(int i=0;i<900&&now()<deadline;i++){
  double rad=.004*exp(5.3*rnd()),push=tail.empty()?0:2.5*rnd(),toward=i%3?0:rnd()*rnd();
  Q z;
  for(int j=0;j<7;j++){
   double delta=push?push*(y[j]-tail.front()[j]):0;
   z[j]=clamp(y[j]+rad*unit()+delta+toward*(x[j]-y[j]),lo[j],hi[j]);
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
// Node 0 is home for every arm.
struct Node{int a,t;Q q;};
struct Link{int i,j;Path path;};
using Tours=vector<vector<int>>;
// One arm's part of a plan: its path, the step after each pose (negative if done backwards), the step of standing
// there, and which pose it has at each time.
struct Lane{
 int a;
 Path p;
 vector<int> step,still,at;
 int end()const{return int(at.size())-1;}
 int when(int t)const{return at[min(t,end())];}
 // The step from pose i on (d=1), back (-1) or staying (0).
 int go(int i,int d)const{return d>0?step[i]:d?-step[i-1]:still[i];}
};
struct Plan{int rank;Tours tours;vector<Lane> lanes;};
// What the searches tell each other. A posture has the same number in all of them.
struct{
 mutex lock;
 vector<Node> nodes;
 vector<Link> links;
 Plan best={}; // of all searches
 int plans=0;
 atomic<int> ready{0};
 atomic<bool> any{false}; // a posture with a way home is known
}common;
thread_local vector<Node> nodes;
// Postures for a target, and those of one arm.
thread_local vector<vector<int>> choices,poses;
thread_local vector<vector<uint16_t>> cost;
thread_local map<pair<int,int>,Path> edges;
thread_local size_t heard;
Path reversePath(const Path&p,Q end);
Q spot(int a,int i){return i?nodes[i].q:home[a];}
void setLink(int i,int j,Path p){
 if(i>j){p=reversePath(p,nodes[i].q);swap(i,j);}
 auto &old=edges[{i,j}];
 if(old.empty()||p.size()<old.size()){
  cost[i][j]=cost[j][i]=p.size();
  old=move(p);
 }
}
void listen(){
 lock_guard<mutex> hold(common.lock);
 while(nodes.size()<common.nodes.size()){
  Node x=common.nodes[nodes.size()];
  int n=nodes.size();
  cost.push_back(vector<uint16_t>(n+1));
  for(int b=0;b<n;b++)cost[b].push_back(cost[n][b]=steps(dist(nodes[b].q,x.q))+1);
  if(n)choices[x.t].push_back(n);
  nodes.push_back(x);
 }
 for(;heard<common.links.size();heard++){
  auto &l=common.links[heard];
  setLink(l.i,l.j,l.path);
 }
}
void share(int a,int t,const Path &path){
 common.links.push_back({0,int(common.nodes.size()),path});
 common.nodes.push_back({a,t,path.back()});
 common.any=true;
}
int addNode(int a,int t,const Path &path){
 int n;
 {
  lock_guard<mutex> hold(common.lock);
  n=common.nodes.size();
  share(a,t,path);
 }
 listen();
 return n;
}
Path reversePath(const Path&p,Q end){
 Path b(p.rbegin()+1,p.rend());
 b.push_back(end);
 return b;
}
// Before the searches meet, keep up to eight different postures per arm and target from all of them.
thread_local vector<char> found;
void offer(int a,int t,const Path &path){
 found[t]=1;
 lock_guard<mutex> hold(common.lock);
 int same=0;
 for(auto &x:common.nodes)if(x.a==a&&x.t==t){
  if(dist(x.q,path.back())<.2)return;
  same++;
 }
 if(same<8&&common.nodes.size()<1600)
  share(a,t,path);
}
void nodesFor(int t,int deep){
 for(int a=0;a<arms;a++){
  auto &qs=opts[t][a];
  auto start=home[a];
  sort(qs.begin(),qs.end(),[&](Q x,Q y){return dist(x,start)<dist(y,start);});
  Path taken;
  for(auto &q:qs){
    if(now()>buildUntil&&common.any)return;
    if(any_of(taken.begin(),taken.end(),[&](Q x){return dist(q,x)<.38;}))continue;
    auto path=route(a,start,q,deep?48:16);
    if(deep&&path.empty())path=hurry(a,start,bridge(a,start,q),1000);
    if(path.empty()||2*path.size()+dwell>horizon)continue;
    offer(a,t,path);
    taken.push_back(q);
    if(deep)return;
    if(taken.size()==6)break;
  }
 }
}
// Cache routes in both directions. A detour through home always works.
Path edge(int a,int x,int y){
 int i=min(x,y),j=max(x,y);
 Path &p=edges[{i,j}];
 if(p.empty()){
  p=route(a,nodes[i].q,nodes[j].q,22);
  if(p.empty())p=hurry(a,nodes[i].q,join(edge(a,i,0),home[a],edge(a,0,j)),400);
  cost[i][j]=cost[j][i]=p.size();
  lock_guard<mutex> hold(common.lock);
  common.links.push_back({i,j,p});
 }
 return x==i?p:reversePath(p,spot(a,i));
}
int length(const vector<int> &tour){
 int x=0,n=0;
 for(int y:tour){
  n+=cost[x][y]+dwell;
  x=y;
 }
 return n+cost[x][0];
}
double score(const vector<int>&len){
 double sum=0;
 for(int n:len)sum+=n*n;
 return *max_element(len.begin(),len.end())+sum*.00032;
}
// Deal every arm at most 32 postures per target for the next search, among them those in use.
void deal(const Tours&v){
 poses.assign(targets*arms,{});
 for(auto&r:v)for(int y:r)poses[nodes[y].t*arms+nodes[y].a].push_back(y);
 for(auto&c:choices){
  shuffle(c.begin(),c.end(),gen);
  for(int y:c){
   auto &p=poses[nodes[y].t*arms+nodes[y].a];
   if(p.size()<32&&find(p.begin(),p.end(),y)==p.end())p.push_back(y);
  }
 }
}
// The shortest tour of an arm through targets in this order, over all its postures. With `out`, also the postures.
int shortest(int a,const vector<int>&ts,vector<int>*out=nullptr){
 static thread_local vector<array<int,2>> sum;
 sum.assign(1,{0,0});
 int from=0;
 vector<int> nodeOf={0};
 for(int k=0;k<=int(ts.size());k++){
  static const vector<int> last={0};
  auto &layer=k<int(ts.size())?poses[ts[k]*arms+a]:last;
  int start=sum.size();
  for(int y:layer){
   auto &row=cost[y];
   int low=1<<20,arg=0;
   for(int i=from;i<start;i++){
    int c=sum[i][0]+row[nodeOf[i]];
    if(c<low){low=c;arg=i;}
   }
   sum.push_back({low+(y?dwell:0),arg});
   nodeOf.push_back(y);
  }
  if(start==int(sum.size()))return 1<<20;
  from=start;
 }
 if(out){
  out->clear();
  for(int i=sum.back()[1];i;i=sum[i][1])out->push_back(nodeOf[i]);
  reverse(out->begin(),out->end());
 }
 return ts.empty()?0:sum.back()[0];
}
// Anneal the order of the targets and which arm does them.
Tours improve(const Tours&start,int loops){
 Tours v=start,best;
 vector<int> len;
 for(int a=0;a<arms;a++){
  for(int&x:v[a])x=nodes[x].t;
  len.push_back(shortest(a,v[a]));
 }
 best=v;
 double value=score(len),low=value;
 for(int i=0;i<loops;i++){
  if(i%64==0&&now()>deadline)break;
  int a=pick(3)?pick(arms):max_element(len.begin(),len.end())-len.begin(),b=a;
  if(v[a].empty())continue;
  auto r=v[a],back=r,other=r;
  int j=pick(r.size()),t=r[j];
  if(pick(4)==0){
   int k=pick(r.size());
   reverse(r.begin()+min(j,k),r.begin()+max(j,k)+1);
  }else{
   if(pick(5))b=pick(arms);
   if(poses[t*arms+b].empty())continue;
   r.erase(r.begin()+j);
   other=v[b];
   auto &to=a==b?r:v[b];
   to.insert(to.begin()+pick(to.size()+1),t);
  }
  v[a]=r;
  auto old=len;
  len[a]=shortest(a,v[a]);
  if(a!=b)len[b]=shortest(b,v[b]);
  double s=score(len),temp=2.8*exp(-4.*i/loops);
  if(s<=value||rnd()<exp((value-s)/temp)){
   value=s;
   if(s<low){low=s;best=v;}
  }else{
   if(a!=b)v[b]=other;
   v[a]=back;
   len=old;
  }
 }
 for(int a=0;a<arms;a++){
  auto ts=best[a];
  shortest(a,ts,&best[a]);
 }
 return best;
}
// One step of a link, or standing still. Tours that share links share these, and what is known about them.
struct Step{
 int a;
 Q from,to;
 unique_ptr<Arm> poses[fine+1];
 // Bounds of three groups of parts, and of all.
 V low[4]={{9,9,9},{9,9,9},{9,9,9},{9,9,9}},high[4]={{-9,-9,-9},{-9,-9,-9},{-9,-9,-9},{-9,-9,-9}};
 const Arm&pose(int f){
  auto &x=poses[f];
  if(!x){
   x=make_unique<Arm>();
   fk(a,between(from,to,f),*x);
  }
  return *x;
 }
};
thread_local vector<Step> stepList;
thread_local map<array<int,3>,int> firstStep;
thread_local unordered_map<uint64_t,int> met;
// Numbers of the steps of a path from x that is known by a key.
int track(int a,array<int,3> key,Q x,const Path&p){
 auto [it,fresh]=firstStep.insert({key,int(stepList.size())});
 if(fresh)for(auto&y:p){
  Step s;
  s.a=a;
  s.from=x;
  s.to=x=y;
  // What it covers: a few samples and 5 mm for what is between them.
  for(int f=0;f<=fine;f+=5)for(int g=0;g<3;g++){
   auto &b=s.pose(f);
   V gap={.005,.005,.005},u=b.center[g]-b.extent[g]-gap,v=b.center[g]+b.extent[g]+gap;
   for(int k:{g,3}){
    s.low[k]={min(s.low[k].x,u.x),min(s.low[k].y,u.y),min(s.low[k].z,u.z)};
    s.high[k]={max(s.high[k].x,v.x),max(s.high[k].y,v.y),max(s.high[k].z,v.z)};
   }
  }
  stepList.push_back(move(s));
 }
 return it->second;
}
// Do two arms touch while both make one step?
bool meet(int i,int j,int stride){
 if(abs(i)>abs(j))swap(i,j);
 if(i<0)i=-i,j=-j;
 Step &x=stepList[i],&y=stepList[abs(j)];
 // Most arms are far apart during the whole step.
 auto over=[&](int g,int h){
  V &a=x.low[g],&b=x.high[g],&c=y.low[h],&d=y.high[h];
  return a.x<d.x&&c.x<b.x&&a.y<d.y&&c.y<b.y&&a.z<d.z&&c.z<b.z;
 };
 bool near=false;
 if(over(3,3))for(int g=0;g<3;g++)for(int h=0;h<3;h++)near=near||over(g,h);
 if(!near)return false;
 int &seen=met[uint64_t(i)<<32|uint32_t(j)];
 if(seen<0||seen&&seen<=stride)return seen<0;
 seen=stride;
 for(int f=0;f<=fine;f+=stride)if(clash(x.pose(f),y.pose(j<0?fine-f:f))){seen=-1;break;}
 return seen<0;
}
Lane lay(int a,const vector<int>&tour){
 Lane l;
 l.a=a;
 l.p={home[a]};
 l.still={track(a,{-1-a,0,0},home[a],{home[a]})};
 int x=0;
 auto go=[&](int y){
  int i=min(x,y),j=max(x,y);
  Path h=edge(a,i,j),b=x==i?h:reversePath(h,spot(a,i));
  int n=h.size(),first=track(a,{i,j,n},spot(a,i),h);
  for(int k=0;k<n;k++){
   l.step.push_back(x==i?first+k:-(first+n-1-k));
   l.still.push_back(0);
  }
  l.p.insert(l.p.end(),b.begin(),b.end());
  int stay=y?track(a,{y,y,0},spot(a,y),{spot(a,y)}):l.still[0];
  l.still.back()=stay;
  if(y)for(int k=0;k<dwell;k++){
   l.p.push_back(spot(a,y));
   l.step.push_back(stay);
   l.still.push_back(stay);
  }
  x=y;
 };
 for(int y:tour)go(y);
 if(x)go(0);
 l.step.push_back(0);
 return l;
}
// The earliest way of x through the other lanes, in either direction. It can wait at home and after every dwell.
// False if it cannot end before `most`.
bool fit(Lane&x,const vector<Lane>&all,unsigned others,int most){
 int n=x.p.size()-1;
 auto &p=x.p;
 for(int retry=0;retry<4;retry++){
  int end=most;
  x.at.clear();
  for(int dir:{1,-1}){
   auto place=[&](int i){return dir>0?i:n-i;};
   auto open=[&](int t,int s,int d){
    for(auto&y:all)if(others>>y.a&1){
     int u=y.when(t);
     if(meet(x.go(s,d),y.go(u,y.when(t+1)-u),5))return false;
    }
    return true;
   };
   vector<vector<char>> from(1,vector<char>(n+2));
   from[0][0]=1;
   int t=0;
   for(;t<end&&!from[t][n];t++){
    if(now()>deadline)return false;
    from.push_back(vector<char>(n+2));
    for(int i=max(0,n+t+1-end);i<=min(t,n-1);i++)if(from[t][i]){
     int s=place(i);
     if(open(t,s,dir))from[t+1][i+1]=1;
     if((!i||x.still[s]&&p[s]==p[s-dir]&&p[s]!=p[s+dir])&&t+1+n-i<end&&!from[t+1][i]&&open(t,s,0))from[t+1][i]=2;
    }
   }
   if(t>=end)continue;
   end=t;
   x.at.assign(t+1,0);
   for(int i=n;t>=0;t--){
    x.at[t]=place(i);
    i-=from[t][i]==1;
   }
  }
  if(end==most)return false;
  // Look at the remaining samples. What touches there is remembered for the next try.
  bool ok=true;
  int last=end;
  for(auto&y:all)if(others>>y.a&1)last=max(last,y.end());
  for(int t=0;t<last;t++)for(auto&y:all)if(others>>y.a&1){
   int i=x.when(t),j=y.when(t);
   ok&=!meet(x.go(i,x.when(t+1)-i),y.go(j,y.when(t+1)-j),1);
  }
  if(ok)return true;
 }
 return false;
}
// Every plan that beats all before it is written out at once, as velocities. The last `keep` stay readable.
// written: the number of plans, then how many targets each of them reaches.
double *out;
atomic<int> *written;
int keep;
void publish(const Plan&plan){
 double *o=out+size_t(common.plans%keep)*horizon*arms*7;
 fill(o,o+horizon*arms*7,0.);
 for(int a=0;a<arms;a++){
  auto &p=plan.lanes[a].p;
  auto &at=plan.lanes[a].at;
  for(int i=1;i<at.size();i++)for(int j=0;j<7;j++)o[((i-1)*arms+a)*7+j]=(p[at[i]][j]-p[at[i-1]][j])/dt;
 }
 int visits=0;
 for(auto&r:plan.tours)visits+=r.size();
 written[1+common.plans%keep]=visits;
 common.best=plan;
 *written=++common.plans;
}
// Change one or two arms of a complete plan at a time and fit them between the others again.
// Starts from the timetable of `from` where the paths are still the same. Returns the best plan it saw.
Plan weave(Tours v,const Plan*from){
 Plan top={};
 if(stepList.size()>3000||stepList.empty()){
  met.clear();
  firstStep.clear();
  stepList.clear();
  stepList.emplace_back();
 }
 int visits=0,all=(1<<arms)-1;
 // Keep enough of a short episode for the guaranteed way back.
 for(auto&r:v){
  int x=0,n=0;
  vector<int> kept;
  for(int y:r){
   if(now()>deadline)return top;
   int c=edge(nodes[y].a,x,y).size();
   if(n+c+dwell+cost[0][y]>horizon)continue;
   n+=c+dwell;
   kept.push_back(y);
   x=y;
  }
  r=kept;
  visits+=r.size();
 }
 vector<Lane> lane(arms);
 vector<int> order(arms),len(arms);
 unsigned fixed=0;
 for(int a=0;a<arms;a++){
  lane[a]=lay(a,v[a]);
  if(from&&lane[a].p==from->lanes[a].p)lane[a].at=from->lanes[a].at;
  fixed|=unsigned(!lane[a].at.empty())<<a;
  order[a]=a;
  len[a]=lane[a].p.size();
 }
 sort(order.begin(),order.end(),[&](int a,int b){return len[a]>len[b];});
 bool ok=false;
 for(int k=0;k<20&&!ok&&now()<deadline;k++){
  if(k>1)shuffle(order.begin(),order.end(),gen);
  unsigned done=k?0:fixed;
  ok=true;
  for(int a:order)if(!(done>>a&1)){
   if(!(ok=fit(lane[a],lane,done,horizon+1)))break;
   done|=1u<<a;
  }
 }
 if(!ok)return top;
 auto ends=[&](const vector<Lane>&l){for(int a=0;a<arms;a++)len[a]=l[a].end();return score(len);};
 double value=ends(lane),lowest=value;
 auto report=[&]{
  int end=*max_element(len.begin(),len.end()),rank=visits*(horizon+1)-end;
  if(rank<=top.rank)return;
  top={rank,v,lane};
  lock_guard<mutex> hold(common.lock);
  if(rank>common.best.rank)publish(top);
 };
 report();
 // Stop when nothing gets better any more.
 for(double t0=now(),last=t0,t;(t=now())<min(deadline,last+max(.03,.5*(last-t0)));){
  double temp=.25,limit=value-temp*log(rnd()+1e-12);
  // The arm that ends last, or any other.
  int a=pick(2)?max_element(len.begin(),len.end())-len.begin():pick(arms),b=a;
  Tours w=v;
  if(w[a].empty())continue;
  auto &r=w[a];
  int j=pick(r.size()),x=r[j],kind=pick(4);
  if(kind==0){
   int q=pick(r.size());
   reverse(r.begin()+min(j,q),r.begin()+max(j,q)+1);
  }else if(kind==1)b=pick(arms);
  else{
   auto &c=choices[nodes[x].t];
   int y=c[pick(c.size())];
   for(int q=pick(2)*9;q&&nodes[y].a!=a;q--)y=c[pick(c.size())];
   b=nodes[y].a;
   r.erase(r.begin()+j);
   w[b].insert(w[b].begin()+(a==b&&pick(2)?j:pick(w[b].size()+1)),y);
  }
  // Every other time with the best postures for the new order.
  if(kind!=1&&pick(2))for(int c:{a,b}){
   vector<int> ts;
   for(int y:w[c])ts.push_back(nodes[y].t);
   shortest(c,ts,&w[c]);
  }
  // Too long even without waiting?
  auto lens=len;
  for(int c:{a,b})len[c]=length(w[c]);
  bool hopeless=score(len)>limit;
  len=lens;
  if(hopeless)continue;
  int most=min(limit+1,horizon+1.);
  vector<Lane> l={lane[a],lane[b]};
  unsigned rest=all&~(1u<<a)&~(1u<<b);
  lane[a]=lay(a,w[a]);
  if(b!=a)lane[b]=lay(b,w[b]);
  bool ok=fit(lane[a],lane,rest,most)&&(a==b||fit(lane[b],lane,rest|1u<<a,most));
  double s=ok?ends(lane):1e9;
  if(s<=limit){
   value=s;
   v=w;
   if(s<lowest){lowest=s;last=t;}
   report();
  }else{
   lane[a]=l[0];
   lane[b]=l[1];
   len=lens;
  }
 }
 return top;
}
// Postures for a random tool pose within the tolerance, mostly at its edge.
void shoot(int t,int a,double q7){
 V axis=ball(1);
 ik(t,a,{target[t].p+ball(.0249*(pick(4)?1:rnd())),turn(target[t].r,axis,.261*(pick(3)?1:rnd()))},q7);
}
// Look for a posture where an arm has none for a target yet: another arm to choose from is worth a lot.
void explore(){
 int t=0,a=0;
 for(int k=0;k<40;k++){
  t=pick(targets);
  a=pick(arms);
  if(poses[t*arms+a].empty()&&(target[t].p-base[a].p).sq()<1.3)break;
 }
 if(!poses[t*arms+a].empty())return;
 polish=true;
 for(int n=0;n<1000;n++)sample(t,n,a);
 if(opts[t][a].empty())refine(t,a);
 for(int k=0;k<3&&k<opts[t][a].size();k++){
  Q q=opts[t][a][pick(opts[t][a].size())];
  Path path=route(a,home[a],q,48);
  if(path.empty())path=hurry(a,home[a],bridge(a,home[a],q),1000);
  if(path.empty()||2*path.size()+dwell>horizon)continue;
  addNode(a,t,path);
  break;
 }
}
// Slide a stop inside its tolerance towards the stops before and after it. Shorter ones join the choices.
void slide(Tours &v){
 polish=false;
 vector<pair<int,int>> len;
 for(int a=0;a<arms;a++)len.push_back({-length(v[a]),a});
 sort(len.begin(),len.end());
 for(int k=0;k<3&&k<arms;k++){
  int a=k<2?len[k].second:len[pick(arms)].second;
  for(int j=0;j<v[a].size()&&nodes.size()<6000;j++){
   if(now()>deadline)return;
   int i=v[a][j],t=nodes[i].t;
   Q x=j?nodes[v[a][j-1]].q:home[a],z=j+1<v[a].size()?nodes[v[a][j+1]].q:home[a],q=nodes[i].q,q0=q;
   auto value=[&](const Q&u){double b=dist(x,u),c=dist(u,z);return steps(b)+steps(c)+.3*(b+c);};
   int f=j?v[a][j-1]:0,g=j+1<v[a].size()?v[a][j+1]:0,used=cost[f][i]+cost[i][g];
   if(steps(dist(x,z))+1>=used)continue;
   // As many steps but less way counts too: it makes room for the next change.
   double low=1e9,way=dist(x,q0)+dist(q0,z)-.05;
   auto better=[&](const Q&u,int n){return n<used||n==used&&dist(x,u)+dist(u,z)<way;};
   vector<pair<double,Q>> found;
   Path keep;
   swap(keep,opts[t][a]);
   for(int n=0;n<90;n++){
    shoot(t,a,clamp(q[6]+(n%2?.25:1.2)*unit(),lo[6],hi[6]));
    for(auto &u:opts[t][a]){
     double c=value(u);
     if(better(u,steps(dist(x,u))+steps(dist(u,z)))){found.push_back({c,u});if(c<low)low=c,q=u;}
    }
    opts[t][a].clear();
   }
   swap(keep,opts[t][a]);
   sort(found.begin(),found.end());
   // Both links must really exist and be shorter together than the ones in use.
   for(int c=0;c<found.size()&&c<6;c++){
    Q u=found[c].second;
    // Bent, or the old way and a hop to the new posture, shortened.
    auto link=[&](Q s,int n){
     Path p=route(a,s,u,5),hop=p.empty()?route(a,q0,u,1):p;
     if(!p.empty()||hop.empty())return p;
     p=hurry(a,s,join(edge(a,n,i),q0,hop),60);
     return clearPath(a,s,p)?p:Path();
    };
    Path in=link(x,f);
    if(in.empty()||!better(u,in.size()+steps(dist(u,z))))continue;
    Path back=link(z,g);
    if(back.empty()||!better(u,in.size()+back.size()))continue;
    Path out=reversePath(back,z);
    // The way home must not stop on another target.
    Path path=!f?in:!g?back:hurry(a,home[a],join(edge(a,0,f),x,in),100);
    if(f&&g&&!clearPath(a,home[a],path))continue;
    if(2*path.size()+dwell>horizon)continue;
    v[a][j]=addNode(a,t,path);
    lock_guard<mutex> hold(common.lock);
    if(f)common.links.push_back({f,v[a][j],in});
    if(g)common.links.push_back({v[a][j],g,out});
    break;
   }
  }
 }
}
// One search: find postures, connect them to home, share them with the others, then improve plans until the time is up.
void solve(int workers){
 double budget=deadline-beginTime;
 opts.resize(targets,vector<Path>(arms));
 pool.resize(targets,vector<Trials>(arms));
 found.resize(targets);
 choices.resize(targets);
 poses.resize(targets*arms);
 for(int n=0;n<14000;n++){
  polish=n>=1500;
  if(n%20==0&&now()>beginTime+budget*.23)break;
  for(int t=0;t<targets;t++)if(n<1500||countOpt(t)<24)sample(t,n);
 }
 vector<int> order(targets);
 iota(order.begin(),order.end(),0);
 for(int t:order)if(countOpt(t)<10)
  for(int a=0;a<arms&&now()<beginTime+budget*.34;a++)refine(t,a);
 sort(order.begin(),order.end(),[](int t,int u){return countOpt(t)<countOpt(u);});
 for(int deep:{0,1})for(int t:order)if(!found[t]&&countOpt(t)&&now()<deadline)nodesFor(t,deep);
 {
  lock_guard<mutex> hold(common.lock);
  common.ready++;
 }
 while(common.ready<workers&&now()<buildUntil+.3)this_thread::sleep_for(chrono::milliseconds(3));
 listen();
 Tours v(arms);
 // Targets that are in no tour: found late, or dropped because time was short.
 auto complete=[&]{
  vector<char> in(targets);
  for(auto &r:v)for(int y:r)in[nodes[y].t]=1;
  for(int t=0;t<targets;t++)if(!in[t]&&!choices[t].empty()){
   int i=*min_element(choices[t].begin(),choices[t].end(),[](int x,int y){return cost[0][x]<cost[0][y];});
   v[nodes[i].a].push_back(i);
  }
 };
 // Improve one plan until it is stuck. Then go on with the best of all, or start with new tours.
 Plan mine={};
 for(int idle=99,start=0;now()<deadline;){
  listen();
  if(idle++>=10){
   idle=0;
   mine={};
   if(start++%2){
    lock_guard<mutex> hold(common.lock);
    mine=common.best;
   }
   if(mine.lanes.empty()){
    complete();
    for(auto &r:v)shuffle(r.begin(),r.end(),gen);
    deal(v);
    v=improve(v,30000);
    mine=weave(v,nullptr);
    if(mine.lanes.empty()){idle=99;continue;}
   }
  }
  // The best plan of all can use postures that came after the last listen().
  listen();
  v=mine.tours;
  explore();
  slide(v);
  listen();
  deal(v);
  Plan next=weave(v,&mine);
  if(next.rank>mine.rank)idle=0;
  if(next.rank>=mine.rank)mine=next;
 }
}
extern "C" __attribute__((visibility("default"))) void search(mjModel*M,mjData*D,double*data,int*ids,double*plans,
  atomic<int>*number,int count,int goals,int limit,int hold,double step,double vmax,double amax,double budget,int workers,int slots){
 beginTime=now();
 out=plans;
 written=number;
 keep=slots;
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
 common.nodes.resize(1);
 vector<thread> all;
 for(int w=0;w<workers;w++)all.emplace_back([=]{
  gen.state=17+97*w;
  d=mj_copyData(nullptr,m,D);
  solve(workers);
  mj_deleteData(d);
 });
 for(auto &t:all)t.join();
}
