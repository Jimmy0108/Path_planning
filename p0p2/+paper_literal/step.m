function next=step(e,u,dt)
% Eq33 literal error [m m rad], actual [m/s rad/s], dt s -> error [m m rad].
assert(dt>0&&all(isfinite([e u dt])))
next=e+dt*[u(1)*cos(e(3)) u(1)*sin(e(3)) u(2)];
end
