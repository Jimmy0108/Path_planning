function result=planOne(M,pair,algorithm,weights,cfg)
% Metric map struct, [m m rad m m rad], planner ID, dimensionless [a b],
% protocol JSON struct -> samples [m m rad], expansions, status, latency ms.
h=M.h;
if strcmp(algorithm,'Hybrid')
    p=cfg.search; v=cfg.vehicle.assumed;
    radius=hypot(v.length_m,v.width_m)/2+v.d_safe_m;
    args=[h p.heading_bins p.position_bin_m p.primitive_m p.spin_penalty_m ...
        p.max_expanded p.max_time_s weights(1) weights(2) p.d0_m radius];
    t=tic;
    [path,info]=hybridMex(M.blocked,M.dcell,M.dV,pair,args);
    ms=toc(t)*1e3;
else
    assert(ismember(string(algorithm),["Grid","PaperGrid"]))
    rc=floor(pair([2 1 5 4])/h)+1;
    t=tic;
    plan=gridAStar(M.blocked,M.dV,rc(1:2),rc(3:4),strcmp(algorithm,'PaperGrid'),weights(2),weights(1),h);
    xy=(plan.pathRC(:,[2 1])-.5)*h;
    path=zeros(0,3);
    if size(xy,1)>1
        d=diff(xy); path=[xy [atan2(d(:,2),d(:,1));pair(6)]];
    end
    ms=toc(t)*1e3; info=[plan.expanded 0 double(plan.success)];
end
result=struct('path',path,'ms',ms,'expanded',info(1),'heuristic_expanded',info(2),'status',info(3));
end
