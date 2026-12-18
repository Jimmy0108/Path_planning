// Separate discrete models for the two error conventions. Cost gradients
// use an analytic reverse sweep. All internal angles are in radians.
struct Horizon {
  vector<U> ref; // [m/s,rad/s] reference velocities
  double v,dt,prev,R,S,terminal,limit;
  P Q,initial;
  bool literal; double feed=0.; // rad/s, constant over horizon, updated every tick
  Horizon(P q,P target,vector<U> r,double forward,double sample,double last,P weights,
          double effort,double smooth,double finalWeight,double maxRate,bool paper)
      :ref(r),v(forward),dt(sample),prev(last),R(effort),S(smooth),terminal(finalWeight),
       limit(maxRate),Q(weights),literal(paper){
    check(q);check(target);check(Q);
    if(ref.empty()||dt<=0||R<0||S<0||limit<=0||terminal<0||*min_element(Q.begin(),Q.end())<0)
      throw invalid_argument("Invalid MPC parameters");
    double dx=target[0]-q[0],dy=target[1]-q[1],c=cos(q[2]),s=sin(q[2]);
    if(literal) initial={c*dx-s*dy,s*dx+c*dy,wrap(target[2]-q[2])};
    else initial={c*dx+s*dy,-s*dx+c*dy,wrap(target[2]-q[2])};
  }
  P predict(P e,double w,U r)const{
    if(literal) return {e[0]+dt*v*cos(e[2]),e[1]+dt*v*sin(e[2]),e[2]+dt*w};
    return {e[0]+dt*(r[0]*cos(e[2])-v+w*e[1]),e[1]+dt*(r[0]*sin(e[2])-w*e[0]),wrap(e[2]+dt*(r[1]-w))};
  }
  // Reconstructed literal objective assumes omega_N=0 explicitly, since the
  // printed omega_0..omega_(N-1) decision vector does not contain that term.
  pair<double,vector<double>> objective(const vector<double>& u)const{
    int N=ref.size();if(int(u.size())!=N)throw invalid_argument("MPC horizon mismatch");
    vector<P> x(N+1);x[0]=initial;
    vector<double> grad(N,0.);
    double J=0;
    for(int k=0;k<N;++k){
      x[k+1]=predict(x[k],u[k],ref[k]);
      P e=x[k+int(literal)];
      for(int j=0;j<3;j++)J+=Q[j]*sq(e[j]);
      if(!literal||k>0){J+=R*sq(u[k]-feed);grad[k]+=2*R*(u[k]-feed);}
      if(!literal){
        double dw=u[k]-(k?u[k-1]:prev);
        J+=S*sq(dw);grad[k]+=2*S*dw;
        if(k)grad[k-1]-=2*S*dw;
      }
    }
    P lambda;
    for(int j=0;j<3;j++){
      J+=terminal*Q[j]*sq(x[N][j]);
      lambda[j]=2*(terminal+int(literal))*Q[j]*x[N][j];
    }
    for(int k=N-1;k>=0;k--){
      P e=x[k],L=lambda;
      if(literal){
        grad[k]+=dt*L[2];
        lambda[2]+=dt*v*(cos(e[2])*L[1]-sin(e[2])*L[0]);
      }else{
        grad[k]+=dt*(e[1]*L[0]-e[0]*L[1]-L[2]);
        lambda[0]-=dt*u[k]*L[1];lambda[1]+=dt*u[k]*L[0];
        lambda[2]+=dt*ref[k][0]*(cos(e[2])*L[1]-sin(e[2])*L[0]);
      }
      if(!literal||k>0) for(int j=0;j<3;j++)lambda[j]+=2*Q[j]*e[j];
    }
    if(!isfinite(J))throw runtime_error("Nonfinite MPC objective");
    return {J,grad};
  }
  // Box-constrained projected gradient with backtracking. Return the
  // feasible iterate, cost, iteration count, projected KKT residual and status.
  py::tuple solve(vector<double> u,int cap,double tol)const{
    for(auto &v0:u)v0=clamp(v0,-limit,limit);
    auto current=objective(u);
    double step=.5,res=INFINITY;
    vector<double> test(u.size());
    for(int i=0;i<=cap;i++){
      auto &g=current.second;
      res=0;
      double num=0,den=0;
      for(size_t k=0;k<u.size();k++)
        res=max(res,abs(u[k]-clamp(u[k]-g[k],-limit,limit)));
      if(res<=tol||i==cap)return py::make_tuple(u,current.first,i,res,res<=tol?"converged":"iteration_limit_feasible");
      for(int j=0;j<=32;j++){
        double dir=0;
        for(size_t k=0;k<u.size();k++){
          test[k]=clamp(u[k]-step*g[k],-limit,limit);
          dir+=g[k]*(test[k]-u[k]);
        }
        auto next=objective(test);
        if(next.first<=current.first+.0001*dir){
          for(size_t k=0;k<u.size();k++){
            num+=sq(test[k]-u[k]);den+=(test[k]-u[k])*(next.second[k]-g[k]);
          }
          step=den>0?clamp(num/den,1e-6,8.):.5;
          swap(u,test);current=std::move(next);break;
        }
        step*=.5;
        if(j==32)throw runtime_error("MPC line search failed");
      }
    }
    throw invalid_argument("Invalid solver cap");
  }
};
void bindMPC(py::module_ &m){
  py::class_<Horizon>(m,"Horizon")
    .def(py::init<P,P,vector<U>,double,double,double,P,double,double,double,double,bool>())
    .def_readwrite("feed",&Horizon::feed).def_readonly("initial",&Horizon::initial).def("predict",&Horizon::predict)
    .def("objective",&Horizon::objective).def("solve",&Horizon::solve);
}
