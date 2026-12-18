function out=drive(u,r,b,toWheels)
% [m/s rad/s] <-> [right left] rad/s, radius and track m, logical direction.
assert(all(isfinite([r b u]))&&r>0&&b>0)
if toWheels
    out=(u(1)+[1 -1]*b*u(2)/2)/r;
else
    out=[r*mean(u),r*(u(1)-u(2))/b];
end
end
