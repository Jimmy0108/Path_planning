// Kinematic reference and geometry kernels. No physical or ROS interfaces.
// Poses [x_m,y_m,yaw_rad]. Velocities [v_m/s,omega_rad/s]. Time seconds.
#include <pybind11/pybind11.h>
#include <pybind11/numpy.h>
#include <pybind11/stl.h>
#include <algorithm>
#include <cmath>
#include <array>
#include <limits>
#include <vector>
#include <stdexcept>
using namespace std;
namespace py=pybind11;
using P=array<double,3>;
using U=array<double,2>;
using Box=array<double,4>; // [xmin ymin xmax ymax] m
using Disc=array<double,5>; // [x y radius vx vy], m, m/s
constexpr double pi=3.14159265358979323846;
inline double wrap(double a){return a-2*pi*floor((a+pi)/(2*pi));}
inline double sq(double a){return a*a;}
inline void check(P p){for(auto a:p)if(!isfinite(a))throw invalid_argument("Nonfinite pose");}
P flow(P q, U u, double t){
  double half=.5*u[1]*t, l=u[0]*t*(abs(half)<1e-12?1.:sin(half)/half);
  return {q[0]+l*cos(q[2]+half),q[1]+l*sin(q[2]+half),wrap(q[2]+2*half)};
}
inline double pointBox2(double x,double y,double a,double b){
  return sq(max(0.,abs(x)-a))+sq(max(0.,abs(y)-b));
}
struct Geometry {
  double a,b,r,step;
  vector<Box> boxes;
  Geometry(double length,double width,double resolution,const vector<Box>& rects)
    :a(length*.5),b(width*.5),r(hypot(a,b)),step(resolution){
    if(!(a>0&&b>0&&step>0&&isfinite(r)&&isfinite(step)))throw invalid_argument("Invalid footprint");
    for(auto v:rects) {
      if(!(v[2]>v[0]&&v[3]>v[1]&&isfinite(v[2]-v[0])&&isfinite(v[3]-v[1])))throw invalid_argument("Invalid rectangle");
      boxes.push_back({(v[0]+v[2])*.5,(v[1]+v[3])*.5,(v[2]-v[0])*.5,(v[3]-v[1])*.5});
    }
  }
  // Exact OBB to AABB Euclidean clearance: separating axes for crossing
  // edges, then all eight vertex-to-rectangle distances if disjoint.
  double gap(P p)const{
    check(p); double c=cos(p[2]),s=sin(p[2]),C=abs(c),S=abs(s),d=INFINITY;
    double X=C*a+S*b,Y=S*a+C*b;
    for(const auto &z:boxes){
      double x=z[0]-p[0],y=z[1]-p[1],A=z[2],B=z[3];
      double dx=abs(x)-X-A,dy=abs(y)-Y-B;
      if(sq(max(0.,dx))+sq(max(0.,dy))>=d)continue;
      double u=x*c+y*s,v=y*c-x*s;
      if(dx<=1e-12&&dy<=1e-12&&abs(u)<=a+C*A+S*B+1e-12&&abs(v)<=b+S*A+C*B+1e-12)return 0.;
      for(int i:{-1,1})for(int j:{-1,1}){
        d=min(d,pointBox2(x+i*a*c-j*b*s,y+i*a*s+j*b*c,A,B));
        d=min(d,pointBox2(u+i*A*c+j*B*s,v-i*A*s+j*B*c,a,b));
      }
    }
    return sqrt(d);
  }
  // Exact instantaneous clearance to moving discs (clipped to zero).
  double actors(P p,const vector<Disc>& obs,double t)const {
    double c=cos(p[2]),s=sin(p[2]),d=INFINITY;
    for(const auto &o:obs){
      double x=o[0]+o[3]*t-p[0],y=o[1]+o[4]*t-p[1];
      d=min(d,max(0.,sqrt(pointBox2(x*c+y*s,y*c-x*s,a,b))-o[2]));
    }
    return d;
  }
  // [lower bound, sampled gap, dynamic lower bound, dynamic sampled,
  // static lower bound, static sampled]. t measured from actor snapshot.
  array<double,6> sweep(P q,U u,double T,const vector<Disc>& obs)const {
    check(q); double vmax=0;
    for(const auto &o:obs){
      for(auto x:o)if(!isfinite(x))throw invalid_argument("Invalid actor");
      if(o[2]<0)throw invalid_argument("Negative radius");
      vmax=max(vmax,hypot(o[3],o[4]));
    }
    double D=T*(abs(u[0])+r*abs(u[1])),Drel=D+vmax*T;
    if(!(T>=0&&isfinite(Drel)&&Drel/step<1e6))throw invalid_argument("Invalid sweep");
    int n=max(1,int(ceil(Drel/step)));
    double sg=INFINITY,dg=INFINITY;
    for(int i=0;i<=n;i++) {
      double t=T*i/n;P p=flow(q,u,t);
      sg=min(sg,gap(p));dg=min(dg,actors(p,obs,t));
    }
    double sl=max(0.,sg-D/(2*n)),dl=max(0.,dg-Drel/(2*n));
    return {min(sl,dl),min(sg,dg),dl,dg,sl,sg};
  }
  // Piecewise-linear XY, shortest angular interpolation. Per-interval lower
  // bound from the footprint travel bound. Inputs [x m, y m, yaw rad].
  array<double,3> pathGap(const vector<P>& path)const{
    if(path.empty())throw invalid_argument("Empty path");
    double sampled=gap(path.front()),lower=sampled; int arg=0;
    for(size_t k=1;k<path.size();k++){
      P a0=path[k-1],b0=path[k];check(b0);
      double dx=b0[0]-a0[0],dy=b0[1]-a0[1],w=wrap(b0[2]-a0[2]);
      double d=hypot(dx,dy)+r*abs(w);
      if(d/step>1e6)throw invalid_argument("Path edge too long");
      int n=max(1,int(ceil(d/step)));double m=INFINITY;
      for(int j=0;j<=n;j++){
        double f=double(j)/n;
        m=min(m,gap({a0[0]+dx*f,a0[1]+dy*f,a0[2]+w*f}));
      }
      sampled=min(sampled,m);
      if(m-d/(2*n)<lower){lower=max(0.,m-d/(2*n));arg=int(k);}
    }
    return {lower,sampled,double(arg)};
  }
};

// Strictly increasing 2D polyline arclength after removing co-located spins.
struct Track {
  vector<U> xy;
  vector<double> s;
  Track(const vector<U>& points){
    for(auto p:points){
      if(!isfinite(p[0])||!isfinite(p[1]))throw invalid_argument("Nonfinite track");
      double d=xy.empty()?0:hypot(p[0]-xy.back()[0],p[1]-xy.back()[1]);
      if(!xy.empty()&&d<1e-8)continue;
      s.push_back(xy.empty()?0:s.back()+d);xy.push_back(p);
    }
    if(s.size()<2)throw invalid_argument("Empty track");
  }
  U point(double m)const {
    if(m<=0)return xy.front();
    if(m>=s.back())return xy.back();
    auto i=upper_bound(s.begin(),s.end(),m)-s.begin();
    double t=(m-s[i-1])/(s[i]-s[i-1]);
    return {xy[i-1][0]*(1-t)+xy[i][0]*t, xy[i-1][1]*(1-t)+xy[i][1]*t};
  }
  double heading(double m,double half)const {
    auto a=point(m-half),b=point(m+half);
    return atan2(b[1]-a[1],b[0]-a[0]);
  }
  // [s m, ref x/y m, tangent rad over symmetric chord, distance m]
  array<double,5> project(P q,double half)const {
    double dmin=INFINITY,m=0;
    for(size_t i=1;i<s.size();++i) {
      double x=q[0]-xy[i-1][0],y=q[1]-xy[i-1][1];
      double dx=xy[i][0]-xy[i-1][0],dy=xy[i][1]-xy[i-1][1],l=s[i]-s[i-1];
      double f=clamp((x*dx+y*dy)/(l*l),0.,1.);
      double d=sq(x-dx*f)+sq(y-dy*f);
      if(d<dmin){m=s[i-1]+l*f;dmin=d;}
    }
    U p=point(m);
    return {m,p[0],p[1],heading(m,half),sqrt(dmin)};
  }
};

#include "tracking.hpp"
PYBIND11_MODULE(amr_math,m){
  m.def("flow",&flow);
  py::class_<Geometry>(m,"Geometry").def(py::init<double,double,double,const vector<Box>&>())
    .def("gap",&Geometry::gap).def("sweep",&Geometry::sweep).def("path_gap",&Geometry::pathGap);
  py::class_<Track>(m,"Track").def(py::init<const vector<U>&>()).def("point",&Track::point)
    .def("project",&Track::project).def("heading",&Track::heading).def_readonly("s",&Track::s);
  bindMPC(m);
}
