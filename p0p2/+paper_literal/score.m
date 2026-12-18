function f=score(g,p,goal,w,edges)
% Eq24 g m, xy/goal m, dimensionless w, Voronoi segments [x1 y1 x2 y2] m -> f m.
assert(~isempty(edges)&&all(isfinite([g p goal w edges(:)'])))
a=edges(:,1:2);
v=edges(:,3:4)-a;
l=sum(v.^2,2);
assert(all(l>0))
t=max(0,min(1,sum((p-a).*v,2)./l));
f=g+norm(p-goal)+w*min(vecnorm(p-a-t.*v,2,2));
end
