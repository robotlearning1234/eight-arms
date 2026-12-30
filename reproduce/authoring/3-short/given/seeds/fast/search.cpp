#include <mujoco/mujoco.h>
#include <algorithm>
#include <array>
#include <vector>
#include <random>
#include <cmath>
#include <map>
#include <ctime>
#include <cstdio>
#include <numeric>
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
 V e;
 void set(int i,Pose g){
  id=i;
  f=g;
  auto bounds=m->geom_aabb+6*i;
  V s=vec(bounds+3)+vec(bounds).abs();
  e=g.r.x.abs()*s.x+g.r.y.abs()*s.y+g.r.z.abs()*s.z;
 }
 void load()const{
  auto r=f.r.tr();
  mju_copy3(d->geom_xpos+3*id,&f.p.x);
  mju_copy(d->geom_xmat+9*id,&r.x.x,9);
 }
 bool hits(const Box& b)const{
  V u=(f.p-b.f.p).abs()-e-b.e;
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
      V x=b.f.p-b.e,y=b.f.p+b.e;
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
  int i=m->jnt_bodyid[*joint];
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
   if(b>=i&&b<i+7)parts[a].push_back({g,b-i,body(b).inv()*f});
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
struct Trial{double error; Pose g;double q7;};
vector<vector<vector<Trial>>> pool;
bool polish;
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
 if(polish&&q4+2*elbow<hi[3]&&rnd()<.35)q4+=2*elbow;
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
      auto &v=pool[t][a];
      auto cmp=[](Trial a,Trial b){return a.error<b.error;};
      if(v.size()<10||penalty<v.back().error){
        v.push_back({penalty,goal,q7});
        sort(v.begin(),v.end(),cmp);
        if(v.size()>10)v.pop_back();
      }
    }
  }
 }
}
// Perturb near misses inside the target tolerance ball.
void refine(int t,int a){
 auto &v=pool[t][a];
 R r=target[t].r;
 for(int k=0;k<5800&&!v.empty()&&opts[t][a].size()<10&&now()<buildUntil;k++){
  Trial u=v[gen()%v.size()];
  double scale=exp(-6*rnd()-k*.00045);
  R w=u.g.r*r.tr();
  V tilt={w.y.z-w.z.y,w.z.x-w.x.z,w.x.y-w.y.x};
  tilt=limit(tilt*(.5+tilt.sq()*.022)+ball(.22*scale),.26176);
  double angle=sqrt(tilt.sq());
  V axis=tilt*(1/angle);
  V p=target[t].p;
  ik(t,a,{p+limit(u.g.p-p+ball(.022*scale),.02498),turn(r,axis,angle)},
     clamp(u.q7+scale*unit(),lo[6],hi[6]));
 }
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
// Grow a small tree out of the target when a single bend cannot escape.
Path bridge(int a,Q x,Q y){
 struct Branch{Q q;Path tail;};
 vector<Branch> tree={{y,{}}};
 for(int i=0;i<350&&now()<buildUntil;i++){
  auto &u=tree[i%3?gen()%tree.size():tree.size()-1];
  Q z;
  double rad=.012*exp(4.3*rnd());
  for(int j=0;j<7;j++)z[j]=clamp(u.q[j]+rad*unit(),lo[j],hi[j]);
  if(!valid(a,z))continue;
  Path last=route(a,z,u.q,2);
  if(last.empty())continue;
  if(!u.tail.empty())last=join(last,u.q,u.tail);
  auto first=route(a,x,z,6);
  if(!first.empty())return join(first,z,last);
  tree.push_back({z,last});
 }
 return {};
}
struct Node{int a,t;Q q;Path path;};
vector<Node> nodes(1);
vector<vector<int>> choices;
vector<vector<int>> cost;
map<pair<int,int>,Path> edges;
using Tours=vector<vector<int>>;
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
    nodes.push_back({a,t,q,path});
    taken.push_back(q);
    if(deep)return;
    if(taken.size()==6)break;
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
    for(int k=0;k<10;k++){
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
    v[b].insert(v[b].begin()+pick(v[b].size()+1),y);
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
int best,served;
vector<int> lastLengths;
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
   int a=order[k]%arms,w=0;
   bool ok=false;
   int flip=pick(2);
   for(;w+len[a]<cutoff&&!ok;w++)for(int rev:{flip,1-flip}){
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
   lastLengths=len;
   for(int id:order){
    int a=id%arms;
    tape[a]=paths[a];
    if(id>=arms)reverse(tape[a].begin(),tape[a].end());
    tape[a].insert(tape[a].begin(),offset[a],home[a]);
   }
  }
 }
}
// Find feasible poses, connect to home, then refine tour costs lazily.
void solve(double budget){
 opts.resize(targets,vector<Path>(arms));
 pool.resize(targets,vector<vector<Trial>>(arms));
 choices.resize(targets);
 tape.resize(arms);
 best=horizon+1;
 for(int n=0;n<15000;n++){
  polish=n>=1500;
  if(n%20==0&&now()>beginTime+budget*.23)break;
  for(int t=0;t<targets;t++)if(n<1500||countOpt(t)<24)sample(t,n);
 }
 vector<int> order(targets);
 iota(order.begin(),order.end(),0);
 for(int t:order)if(countOpt(t)<10)
  for(int a=0;a<arms&&now()<beginTime+budget*.34;a++)refine(t,a);
 fprintf(stderr,"ik %.2f ",now()-beginTime);
 sort(order.begin(),order.end(),[](int t,int u){return countOpt(t)<countOpt(u);});
 Tours v(arms);
 for(int deep:{0,1})for(int t:order)if(choices[t].empty()&&countOpt(t)&&now()<deadline){
  // One arm can fill the quota but have no safe way in. Look for another.
  if(deep&&countOpt(t)>=10&&now()<buildUntil){
   for(int n=1500;n<7500;n++)sample(t,n);
   for(int a=0;a<arms;a++)refine(t,a);
   nodesFor(t,0);
  }
  if(choices[t].empty())nodesFor(t,deep);
  if(!choices[t].empty()){
   int i=choices[t][0];
   v[nodes[i].a].push_back(i);
  }
 }
 int n=nodes.size();
 fprintf(stderr,"nodes %d %.2f missing",n-1,now()-beginTime);
 for(int t:order)if(choices[t].empty())fprintf(stderr," %d/%d",t,countOpt(t));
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
 int k=0;
 for(;k<35&&now()<deadline;k++){
  auto old=v;
  v=improve(v,22000);
  if(!k||v!=old)schedule(v);
 }
 fprintf(stderr," tours %d %.2f best %d lengths",k,now()-beginTime,best);
 for(int a=0;a<arms&&served;a++)fprintf(stderr," %d",lastLengths[a]);
 fprintf(stderr,"\n");
}
void send(int a,const Path &p,double *out){
 for(int i=1;i<p.size();i++)for(int j=0;j<7;j++)
  out[((i-1)*arms+a)*7+j]=(p[i][j]-p[i-1][j])/dt;
}
extern "C" __attribute__((visibility("default")))
int search(mjModel*M,mjData*D,double*data,int*ids,double*out,double*backup,
            int count,int goals,int limit,int hold,double step,double vmax,double amax,
            int seed,double budget){
 gen.seed(seed);
 beginTime=now();
 deadline=beginTime+budget;
 buildUntil=beginTime+.66*budget;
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
 // A separate certified round trip survives interruption of scheduling.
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
