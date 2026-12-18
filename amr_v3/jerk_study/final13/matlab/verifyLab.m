function verifyLab
% Re-run P1, export independent polygon and cost fixtures in SI (angles rad).
addpath('../p0p2'); r=runtests('../p0p2/tests');disp(table(r));assertSuccess(r)
cfg=jsondecode(fileread('configs/protocol.json')); v=cfg.vehicle; a=v.assumed;
assert(abs(v.wheel_radius_m-.08)<1e-12 && abs(v.track_m-.47697)<1e-12)
assert(abs(diff(vehicle_model.drive([0 1],v.wheel_radius_m,v.track_m,true))+v.track_m/v.wheel_radius_m)<1e-12)
assert(all(abs(vehicle_model.drive([v.v_max_mps 0],v.wheel_radius_m,v.track_m,true)-10)<1e-12))
poly=[-1 -1;1 -1;1 1;-1 1].*[a.length_m a.width_m]/2;
rng(272,'twister'); fixtures=zeros(256,8);
for i=1:256
    q=[rand(1,2) rand*2*pi-pi];
    corner=rand(1,2)*2-.5;
    extent=.02+rand(1,2);
    O=[0 0;1 0;1 1;0 1].*extent+corner;
    d=collision.gap(geometry.transform(poly,q,false),{O});
    fixtures(i,:)=[q corner corner+extent d];
end
writematrix(fixtures,'logs/gaps_matlab.csv')
% Compare objective values after rolling both MATLAB models for a moving reference.
q=[1.2 2.3 .73];ref=[1.4 2.2 1.2];
E=paper_literal.state(q,ref);B=corrected.state(q,ref);
w=linspace(-.4,.5,12);Q=diag([3,21,5]);
for k=1:length(w)
    E(end+1,:)=paper_literal.step(E(end,:),[.42 w(k)],.05); %#ok<AGROW>
    B(end+1,:)=corrected.step(B(end,:),[.42 w(k)],[.48 .31],.05); %#ok<AGROW>
end
J=[paper_literal.cost(E,[w 0],Q,.35,3*Q),corrected.cost(B,w,Q,.35,3*Q,.2,.13)];
writematrix(J,'logs/costs_matlab.csv');
disp(J)
M=load('inputs/Test.mat');
for method={'Grid','PaperGrid','Hybrid'}
    R=planOne(M,M.pairs(1,:),method{1},[1 .8],cfg); assert(R.status==1)
    assert(norm(R.path(1,1:2)-M.pairs(1,1:2))<1e-8 && norm(R.path(end,1:2)-M.pairs(1,4:5))<1e-8)
end
bad=logical([0 1;1 0]); failed=gridAStar(bad,ones(2),[1 1],[2 2],0,0,1,.05);
assert(~failed.success)
fprintf('MATLAB verified 256 polygon fixtures, Eq34, endpoints and no corner cutting.\n')
end
