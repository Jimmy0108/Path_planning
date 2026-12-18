function q=flow(q,u,t)
% Constant twist [m/s rad/s], time s, pose [m m rad] -> exact pose [m m rad].
assert(all(isfinite([q u t])))
a=t*u(2)/2;
scale=1;
if a~=0, scale=sin(a)/a; end
q=q+[t*u(1)*scale*[cos(q(3)+a) sin(q(3)+a)] 2*a];
end
