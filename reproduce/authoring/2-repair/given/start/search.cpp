#include <mujoco/mujoco.h>
#include <algorithm>
#include <array>
#include <vector>
#include <random>
#include <cmath>
#include <map>
#include <ctime>
using namespace std;
using Q=array<double,7>;
using Path=vector<Q>;
mt19937 gen(17);
double rnd(){return gen()/4294967296.;}
double unit(){return 2*rnd()-1;}
double now(){timespec ts; clock_gettime(CLOCK_MONOTONIC,&ts);return ts.tv_sec+ts.tv_nsec*1e-9;}
double deadline;
mjModel *m;
mjData *d;
Q home,lo,hi;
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
 V p; R r;
 Pose operator*(Pose b)const{return {p+r*b.p,r*b.r};}
 Pose inv()const{return {r.tr()*(p*(-1)),r.tr()};}
};
Pose pose(double*p,double*r){return {vec(p),R{vec(r),vec(r+3),vec(r+6)}.tr()};}
Pose target[40],base[8],tool,link[7];
double *loss;
struct Box{
 int id;
 Pose f;
 V e;
 void set(int i,Pose g){
  id=i; f=g;
  V s=vec(m->geom_size+3*i);
  e=g.r.x.abs()*s.x+g.r.y.abs()*s.y+g.r.z.abs()*s.z;
 }
 void load()const{
  auto r=f.r.tr();
  mju_copy3(d->geom_xpos+3*id,&f.p.x);
  mju_copy(d->geom_xmat+9*id,&r.x.x,9);
 }
 bool hits(const Box& b)const{
  V u=(f.p-b.f.p).abs()-e-b.e;
  if(max({u.x,u.y,u.z})>.00008)return false;
  load();b.load();
  mjContact contacts[mjMAXCONPAIR];
  if(!mjCOLLISIONFUNC[7][7](m,d,contacts,id,b.id,.00008))return false;
  if(!loss)return true;
  *loss+=max(.00001,.00009-contacts[0].dist);
  return *loss>.05;
 }
};
struct Part{int id,j;Pose rel;};
vector<Part> parts[8];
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
    center[k]=(l+h)*.5;extent[k]=(h-l)*.5;
  }
 }
};
Arm parked[8];
Pose fk(int a,const Q&q,Arm &arm){
 Pose f[7],b=base[a];
 for(int i=0;i<7;i++){
  if(i)b=b*link[i];
  b.r=b.r.turn(q[i]);
  f[i]=b;
 }
 int k=0;
 for(auto &g:parts[a])arm[k++].set(g.id,f[g.j]*g.rel);
 arm.bounds();return b*tool;
}
void setup(double*data,int*ids){
 for(int t=0;t<40;t++,data+=12)target[t]=pose(data,data+3);
 for(int j=0;j<7;j++){
  home[j]=d->qpos[j];lo[j]=m->jnt_range[2*j];hi[j]=m->jnt_range[2*j+1];
 }
 auto body=[](int i){return pose(d->xpos+3*i,d->xmat+9*i);};
 for(int a=0;a<8;a++){
  int k=ids[2*a],i=m->jnt_bodyid[k],s=ids[2*a+1];
  base[a]=body(i);
  for(int j=1;j<7;j++){
    link[j]=body(i+j-1).inv()*body(i+j);
    link[j].r=link[j].r.turn(-home[j]);
  }
  tool=body(i+6).inv()*pose(d->site_xpos+3*s,d->site_xmat+9*s);
  for(int g=1;g<m->ngeom;g++)if(m->geom_contype[g]){
    Pose f=pose(d->geom_xpos+3*g,d->geom_xmat+9*g);
    int b=m->body_weldid[m->geom_bodyid[g]];
    if(b>=i&&b<i+7)parts[a].push_back({g,b-i,body(b).inv()*f});
    if(!a&&!b){Box x;x.set(g,f);fixeds.push_back(x);}
  }
  fk(a,home,parked[a]);
 }
}
bool clash(const Arm& x,const Arm& y){
 for(int i=0;i<3;i++)for(int j=0;j<3;j++){
  V u=(x.center[i]-y.center[j]).abs()-x.extent[i]-y.extent[j];
  if(max({u.x,u.y,u.z})>.00008)continue;
  for(int k=i*4;k<(i==2?14:4*i+4);k++)for(int l=j*4;l<(j==2?14:4*j+4);l++)
    if(x[k].hits(y[l]))return true;
 }
 return false;
}
bool valid(int a,const Q&q,int t=-1){
 Arm arm;
 Pose p=fk(a,q,arm);
 for(int i=0;i<40;i++)if(i!=t && (p.p-target[i].p).sq()<.02505*.02505){
  R r=target[i].r;
  if(p.r.x.dot(r.x)+p.r.y.dot(r.y)+p.r.z.dot(r.z)>2.9317)return false;
 }
 for(int i=13;i>=0;i--){
  for(auto &b:fixeds)if(arm[i].hits(b))return false;
  for(int j=0;parts[a][j].j+1<parts[a][i].j;j++)if(arm[i].hits(arm[j]))return false;
 }
 for(int b=0;b<8;b++)if(a!=b&&clash(arm,parked[b]))return false;
 return true;
}
double dist(const Q&x,const Q&y){
 double r=0;
 for(int i=0;i<7;i++)r=max(r,fabs(x[i]-y[i]));
 return r;
}
double wrap(double a){return remainder(a,2*M_PI);}
struct Trial{double error; Pose g;double q7;};
vector<Trial> pool[40][8];
bool polish;
V limit(V v,double len){return v.sq()<=len*len?v:v*(len/sqrt(v.sq()));}

Path opts[40][8];
// Fix q7, solve triangle from shoulder to joint 6.
void ik(int t,int a,Pose goal,double q7){
 Pose w=base[a].inv()*goal*tool.inv();
 R r=w.r.turn(-q7);
 V D=w.p-r.x*.088;
 constexpr double A=.0825,L=.316,M=.384;
 double h=(D.sq()-2*A*A-L*L-M*M)/(2*hypot(A,L)*hypot(A,M));
 if(fabs(h)>=1)return;
 double q4=-acos(h)-atan(A/L)-atan(A/M);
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
void refine(int t,int a){
 auto &v=pool[t][a];
 R r=target[t].r;
 for(int k=0;k<2600&&!v.empty()&&opts[t][a].size()<10;k++){
  Trial u=v[gen()%v.size()];
  double scale=exp(-4*rnd());
  R w=u.g.r*r.tr();
  V tilt={w.y.z-w.z.y,w.z.x-w.x.z,w.x.y-w.y.x};
  tilt=limit(tilt*(.5+tilt.sq()*.022)+ball(.22*scale),.2615);
  double angle=sqrt(tilt.sq());
  V axis=tilt*(1/angle);
  V p=target[t].p;
  ik(t,a,{p+limit(u.g.p-p+ball(.022*scale),.02495),turn(r,axis,angle)},clamp(u.q7+scale*unit(),lo[6],hi[6]));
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
 for(int a=0;a<8;a++)if(opts[t][a].size()<24){
  if(n>=32&&n%5==2&&n<3000){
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
      for(int i=0;i<n;i++)s+=v[i]=clamp(b-.07999*i,-w[i],w[i])*sign;
      if((s-delta)*sign>0)h=b;else l=b;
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
Path route(int a,Q x,Q y,int tries){
 for(int k=0;k<tries;k++){
  Path p=motion(x,y,k?int(rnd()*min(9,1+k/4)):0,k);
  bool ok=true;
  for(int i=int(p.size())-2;i>=0;i--)if(!valid(a,p[i])){ok=false;break;}
  if(ok)return p;
 }
 return {};
}
using Tape=array<Path,8>;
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
Path bridge(int a,Q x,Q y){
 for(int i=0;i<140;i++){
  Q z;
  double rad=i%3?.38:1;
  for(int j=0;j<7;j++)z[j]=clamp(y[j]+rad*unit(),lo[j],hi[j]);
  if(!valid(a,z))continue;
  Path last=route(a,z,y,4);
  if(last.empty())continue;
  auto first=route(a,x,z,8);
  if(first.empty())continue;
  return join(first,z,last);
 }
 return {};
}
struct Node{int a,t;Q q;Path path;};
vector<Node> nodes(1);
vector<int> choices[40];
vector<vector<int>> cost;
map<pair<int,int>,Path> edges;
using Tours=array<vector<int>,8>;
Path reversePath(const Path&p,Q end){
 Path b(p.rbegin()+1,p.rend());b.push_back(end);return b;
}
void nodesFor(int t){
 for(int k=0;k<2&&choices[t].empty();k++)for(int a=0;a<8;a++){
  auto &qs=opts[t][a];
  sort(qs.begin(),qs.end(),[](Q x,Q y){return dist(x,home)<dist(y,home);});
  Path taken;
  for(auto &q:qs){
    if(now()>deadline-4)return;
    if(any_of(taken.begin(),taken.end(),[&](Q x){return dist(q,x)<.38;}))continue;
    auto path=route(a,home,q,k?100:16);
    if(k&&path.empty())path=bridge(a,home,q);
    if(path.empty())continue;
    choices[t].push_back(nodes.size());
    nodes.push_back({a,t,q,path});
    taken.push_back(q);
    if(taken.size()==6)break;
  }
 }
}
Path edge(int a,int x,int y){
 if(!x)return nodes[y].path;
 if(!y)return reversePath(nodes[x].path,home);
 int i=min(x,y),j=max(x,y);
 Path &p=edges[{i,j}];
 if(p.empty()){
  p=route(a,nodes[i].q,nodes[j].q,22);
  if(p.empty()){
    for(int k=0;k<12;k++){
      double f=rnd()*.85;
      auto &u=nodes[i].path,&v=nodes[j].path;
      int h=u.size()*f,l=v.size()*f;
      Q z;
      double w=rnd();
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
  if(p.empty())p=join(reversePath(nodes[i].path,home),home,nodes[j].path);
  cost[i][j]=cost[j][i]=p.size();
 }
 return x==i?p:reversePath(p,nodes[i].q);
}
double score(const Tours &v){
 int worst=0,sum=0;
 for(auto &tour:v){
  int x=0,n=0;
  for(int y:tour){n+=cost[x][y]+5;x=y;}
  n+=cost[x][0];
  sum+=n*n; worst=max(worst,n);
 }
 return worst+sum*.00032;
}
int pick(int n){return gen()%n;}
Tours improve(Tours v,int loops){
 Tours best=v;
 double value=score(v),low=value;
 for(int i=0;i<loops;i++){
  int a=pick(8);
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
    if(s<low){low=s;best=v;}
  }else{
    v[a]=old;
    if(a!=b)v[b]=back;
  }
 }
 return best;
}
int best=421;
void schedule(Tours &v){
 Tape paths;
 vector<Arm> arms[8];
 array<int,8> order,offset;
 int len[8];
 for(int a=0;a<8;a++){
  order[a]=a;
  int x=0;
  Path &p=paths[a];
  p.push_back(home);
  if(!v[a].empty()){
    v[a].push_back(0);
    for(int y:v[a]){
      Path h=edge(a,x,y);
      p.insert(p.end(),h.begin(),h.end());
      if(y)p.insert(p.end(),5,nodes[y].q);
      x=y;
    }
    v[a].pop_back();
  }
  len[a]=p.size()-1;
  if(len[a]>=421||now()>deadline)return;
  arms[a].resize(p.size());
  for(int i=1;i<len[a];i++)fk(a,p[i],arms[a][i]);
 }
 if(*max_element(len,len+8)>=best)return;
 sort(order.begin(),order.end(),[&](int a,int b){return len[a]>len[b];});
 // Cache pair conflicts as a function of relative start time.
 int8_t cache[16][16][841]={};
 auto can=[&](int a,int b,int delta){
  auto &hit=cache[a][b][420+delta];
  if(!hit){
    hit=1;
    int x=a%8,y=b%8;
    for(int i=max(1,1-delta);i<min(len[x],len[y]-delta);i++){
      if(clash(arms[x][a>=8?len[x]-i:i],arms[y][b>=8?len[y]-i-delta:i+delta])){
        hit=-1;break;
      }
    }
  }
  return hit>0;
 };
 for(int pass=0;pass<48&&now()<deadline;pass++){
  int end=0;
  if(pass)swap(order[pick(8)],order[pick(8)]);
  for(int k=0;k<8;k++){
    int a=order[k]%8,w=0;
    bool ok=false;
    int flip=pick(2);
    for(;w+len[a]<best&&!ok;w++)for(int rev:{flip,1-flip}){
      int id=a+8*rev;
      ok=true;
      for(int j=0;j<k;j++)if(!can(id,order[j],w-offset[order[j]%8])){ok=false;break;}
      if(ok){
        offset[a]=w;order[k]=id;end=max(end,w+len[a]);break;
      }
    }
    if(!ok){end=best;break;}
  }
  if(end<best){
    best=end;
    for(int id:order){
      int a=id%8;
      tape[a]=paths[a];
      if(id>=8)reverse(tape[a].begin(),tape[a].end());
      tape[a].insert(tape[a].begin(),offset[a],home);
    }
  }
 }
}
// First find feasible poses and connect them to home. Refine tour costs lazily.
void solve(){
 vector<int> order;
 for(int n=0;n<9500;n++){
  polish=n>=1500;
  if(n%50==0&&now()>deadline-16)break;
  for(int t=0;t<40;t++)if(n<1500||countOpt(t)<24)sample(t,n);
 }
 for(int t=0;t<40;t++){
  if(countOpt(t)<10&&now()<deadline-12)for(int a=0;a<8&&now()<deadline-10;a++)refine(t,a);
  order.push_back(t);
 }
 sort(order.begin(),order.end(),[](int t,int u){return countOpt(t)<countOpt(u);});
 Tours v;
 for(int t:order)if(countOpt(t)){
  nodesFor(t);
  if(!choices[t].empty()){
    int i=choices[t][0];v[nodes[i].a].push_back(i);
  }
 }
 int n=nodes.size();
 cost.assign(n,vector<int>(n));
 for(int i=1;i<n;i++){
  cost[i][0]=cost[0][i]=nodes[i].path.size();
  for(int j=1;j<i;j++)cost[i][j]=cost[j][i]=steps(dist(nodes[i].q,nodes[j].q));
 }
 for(int k=0;k<35&&now()<deadline-1;k++){
  v=improve(v,22000);
  schedule(v);
 }
}
extern "C" __attribute__((visibility("default"))) void search(mjModel*M,mjData*D,double*data,int*ids,double*out,double budget){
 deadline=now()+budget;m=M;d=D;
 setup(data,ids);
 for(int n=1;n<40;n++)for(int i=1;i<=n;i++)reach[n]+=weight[n][i-1]=min(.21749,.07999*min(i,n+1-i));
 solve();
 for(int a=0;a<8;a++)for(int i=1;i<tape[a].size();i++)for(int j=0;j<7;j++)
  out[(i*8-8+a)*7+j]=(tape[a][i][j]-tape[a][i-1][j])*10;
}
