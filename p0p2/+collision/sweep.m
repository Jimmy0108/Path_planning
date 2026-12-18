function [blocked,lower,sampled]=sweep(P,O,a,b,h)
% Polygon m, static obstacles m, poses [m m unwrapped rad], max travel h m -> possible contact, lower and sampled gaps m.
assert(isfinite(h)&&h>0&&all(isfinite([a b])))
travel=norm(b(1:2)-a(1:2))+max(vecnorm(P,2,2))*abs(b(3)-a(3));
n=max(1,ceil(travel/h));
sampled=Inf;
for i=0:n
    q=a+(b-a)*(i/n);
    sampled=min(sampled,collision.gap(geometry.transform(P,q,false),O));
    if sampled==0, break; end
end
lower=max(0,sampled-travel/(2*n));
blocked=lower==0;
end
