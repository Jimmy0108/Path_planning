function ok=limits(U,L,A,r,b,W,B,dt)
% Commands incl previous and limits [m/s rad/s], A [m/s² rad/s²], r,b m, W rad/s, B rad/s², dt s -> logical.
assert(size(U,1)>=2&&all(isfinite([A W B dt]))&&all([A W B]>=0)&&dt>0)
wheel=zeros(size(U));
for k=1:size(U,1)
    wheel(k,:)=vehicle_model.drive(U(k,:),r,b,true);
end
ok=paper_literal.limits(U,L)&&all(abs(diff(U))<=dt*A,'all')&&...
    all(abs(wheel)<=W,'all')&&all(abs(diff(wheel))<=dt*B,'all');
end
