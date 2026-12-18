function [next,de]=step(e,u,ur,dt)
% Body error [m m rad], actual/reference [m/s rad/s], dt s -> error and derivative [m/s m/s rad/s].
assert(dt>0&&all(isfinite([e u ur dt])))
de=[ur(1)*cos(e(3))-u(1)+u(2)*e(2),ur(1)*sin(e(3))-u(2)*e(1),ur(2)-u(2)];
next=e+dt*de;
next(3)=geometry.wrap(next(3));
end
