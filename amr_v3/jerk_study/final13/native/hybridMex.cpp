// MATLAB MEX: continuous SE(2) search with a discrete closed set and a 2-D
// obstacle-aware reverse shortest-path heuristic. All coordinates SI, radians.
// The reverse cost is guidance; no optimality guarantee is made for Hybrid A*.
#include "mex.h"
#include <cmath>
#include <algorithm>
#include <queue>
#include <vector>
#include <limits>
#include <chrono>
#include <stdexcept>
using namespace std;
using Clock=chrono::steady_clock;
constexpr double pi=3.14159265358979323846, inf=numeric_limits<double>::infinity();
struct Pose { double x,y,t; };
struct Node {Pose p; double g; int parent,action;};
struct Item {
  double f; int index;
  bool operator<(const Item &a)const {return f==a.f?index>a.index:f>a.f;}
};
struct Search {
  int ny,nx,nb,kx,ky,expanded=0,gridExpanded=0,limit;
  double h,bin,length,da,spin,seconds;
  const mxLogical *blocked;
  vector<double> field,H;
  vector<Node> nodes;
  Pose s,g;
  Clock::time_point t0=Clock::now();
  int status=0;
  // m -> 0-based column-major linear index; outside grid => invalid.
  int cell(double x,double y)const {
    int r=floor(y/h),c=floor(x/h);
    return r<0||r>=ny||c<0||c>=nx?-1:r+ny*c;
  }
  int key(Pose p)const {
    int b=(int(round(remainder(p.t,2*pi)/da))+nb)%nb;
    return b+nb*(int(p.x/bin)+kx*int(p.y/bin));
  }
  void reversePotential(int goal) {
    H.assign(ny*nx,inf); H[goal]=0;
    priority_queue<Item> q; q.push({0,goal});
    while(!q.empty()) {
      Item top=q.top();q.pop();
      int i=top.index;
      if(top.f>H[i])continue;
      ++gridExpanded;
      for(int dc=-1;dc<=1;dc++) for(int dr=-1;dr<=1;dr++) {
        int r=i%ny+dr,c=i/ny+dc;
        if((!dr&&!dc)||r<0||c<0||r>=ny||c>=nx) continue;
        int j=r+ny*c;
        if(blocked[j]||blocked[i+dr]||blocked[i+ny*dc]) continue;
        double v=top.f+h*(dr&&dc?sqrt(2.):1.)*.5*(field[i]+field[j]);
        if(v<H[j]) { H[j]=v;q.push({v,j}); }
      }
    }
  }
  // Actions -1/0/1 exact constant curvature, -2/+2 in-place.
  bool extend(Pose a,int act,Pose &out,double &cost,vector<Pose> *log=nullptr)const {
    if(abs(act)==2) {
      out={a.x,a.y,a.t+act*.5*da}; cost=spin;
      if(log)log->push_back(out);
      return true;
    }
    int count=ceil(length/(.5*h)); cost=0;
    for(int i=1;i<=count;i++) {
      double l=length*i/count, half=.5*act*da*i/count;
      double d=act?l*sin(half)/half:l;
      out={a.x+d*cos(a.t+half),a.y+d*sin(a.t+half),a.t+2*half};
      int j=cell(out.x,out.y);
      if(j<0||blocked[j])return false;
      cost+=field[j]*length/count;
      if(log)log->push_back(out);
    }
    return true;
  }
  bool finalEdge(Pose a,vector<Pose> *log=nullptr)const {
    double dx=g.x-a.x,dy=g.y-a.y,l=hypot(dx,dy);
    if(l>length+.000001)return false;
    if(l>1e-8){
      double phi=atan2(dy,dx);
      // Avoid a near-goal reversal unless the residual is sub-cell.
      if(l>h && abs(remainder(phi-a.t,2*pi))>pi*.5)return false;
      if(log)log->push_back({a.x,a.y,phi});
      int steps=ceil(l/(.5*h));
      for(int i=1;i<=steps;i++) {
        Pose b{a.x+dx*i/steps,a.y+dy*i/steps,phi};
        int j=cell(b.x,b.y);if(j<0||blocked[j]) return false;
        if(log)log->push_back(b);
      }
    }
    if(log)log->push_back(g);
    return true;
  }
  vector<Pose> run(){
    int is=cell(s.x,s.y),ig=cell(g.x,g.y);
    if(min(is,ig)<0||blocked[is]||blocked[ig])return {};
    reversePotential(ig);
    if(!isfinite(H[is]))return {};
    vector<double> best(kx*ky*nb,inf); vector<bool> closed(best.size(),false);
    nodes.reserve(16384);nodes.push_back({s,0,-1,0});best[key(s)]=0;
    priority_queue<Item> open;open.push({H[is],0});
    while(!open.empty()){
      auto top=open.top();open.pop();
      Node a=nodes[top.index];int index=key(a.p);
      if(closed[index]||a.g>best[index])continue;
      if(finalEdge(a.p)){
        vector<int> chain;
        for(int j=top.index;j>0;j=nodes[j].parent)chain.push_back(j);
        vector<Pose> result{s};Pose b;double cost;
        for(auto it=chain.rbegin();it!=chain.rend();++it)
          extend(nodes[nodes[*it].parent].p,nodes[*it].action,b,cost,&result);
        finalEdge(a.p,&result);status=1;return result;
      }
      if(expanded>=limit){status=-1;break;}
      if(expanded%128==0 && chrono::duration<double>(Clock::now()-t0).count()>seconds){status=-2;break;}
      closed[index]=true;++expanded;
      for(int act:{0,1,-1,2,-2}){
        Pose b; double cost;
        if(!extend(a.p,act,b,cost))continue;
        int k=key(b); double v=a.g+cost;
        if(closed[k]||v>=best[k]-1e-10)continue;
        double lower=H[cell(b.x,b.y)];
        if(!isfinite(lower)) continue;
        best[k]=v;open.push({v+lower,int(nodes.size())});
        nodes.push_back({b,v,top.index,act});
      }
    }
    return {};
  }
};
// in: mask logical, clearance/dV m, pair [m m rad m m rad], parameters SI.
// out: samples [m m rad], [expanded, Dijkstra expansions, status].
void mexFunction(int nlhs,mxArray *lhs[],int nrhs,const mxArray *rhs[]){
  if(nrhs!=5||nlhs!=2||!mxIsLogical(rhs[0]))mexErrMsgTxt("hybridMex: use blocked,dcell,dV,pair,parameters");
  for(int i=0;i<5;i++) if(mxIsSparse(rhs[i])||mxIsComplex(rhs[i])||(i>0&&!mxIsDouble(rhs[i])))mexErrMsgTxt("Expected real dense arrays");
  Search S; S.ny=mxGetM(rhs[0]);S.nx=mxGetN(rhs[0]);
  for(int i=1;i<=2;i++) if(mxGetM(rhs[i])!=S.ny||mxGetN(rhs[i])!=S.nx)mexErrMsgTxt("Map mismatch");
  if(mxGetNumberOfElements(rhs[3])!=6||mxGetNumberOfElements(rhs[4])!=11)mexErrMsgTxt("Parameter count");
  auto p=mxGetPr(rhs[3]),a=mxGetPr(rhs[4]);
  for(int i=0;i<11;i++) if(!isfinite(a[i])||a[i]<0)mexErrMsgTxt("Bad parameter");
  for(int i=0;i<6;i++) if(!isfinite(p[i]))mexErrMsgTxt("Nonfinite endpoint");
  S.s={p[0],p[1],p[2]};S.g={p[3],p[4],p[5]};
  S.h=a[0];S.nb=a[1];S.bin=a[2];S.length=a[3];S.spin=a[4];S.limit=a[5];S.seconds=a[6];
  if(S.h<=0||S.nb<4||S.bin<=0||S.length<=0||a[9]<=0||
      (ceil(S.nx*S.h/S.bin)+1)*(ceil(S.ny*S.h/S.bin)+1)*S.nb>1e7)mexErrMsgTxt("Invalid resolution or search size");
  S.da=2*pi/S.nb;S.kx=ceil(S.nx*S.h/S.bin)+1;S.ky=ceil(S.ny*S.h/S.bin)+1;
  S.blocked=mxGetLogicals(rhs[0]);auto D=mxGetPr(rhs[1]),V=mxGetPr(rhs[2]);
  S.field.resize(S.ny*S.nx);
  for(int i=0;i<S.ny*S.nx;i++) S.field[i]=1+a[7]*exp(-max(0.,D[i]-a[10])/a[9])+a[8]*min(1.,V[i]/1.);
  auto path=S.run();
  int n=path.size();lhs[0]=mxCreateDoubleMatrix(n,3,mxREAL);auto xy=mxGetPr(lhs[0]);
  for(int i=0;i<n;i++){xy[i]=path[i].x;xy[n+i]=path[i].y;xy[2*n+i]=remainder(path[i].t,2*pi);}
  lhs[1]=mxCreateDoubleMatrix(1,3,mxREAL);
  auto res=mxGetPr(lhs[1]);res[0]=S.expanded;res[1]=S.gridExpanded;res[2]=S.status;
}
