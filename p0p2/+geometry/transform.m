function p=transform(p,q,inverse)
% Nx2 points m, pose [m m rad], logical inverse -> world or local points m.
assert(all(isfinite([p(:);q(:)])))
R=[cos(q(3)) -sin(q(3));sin(q(3)) cos(q(3))];
if inverse
    p=(p-q(1:2))*R;
else
    p=p*R.'+q(1:2);
end
end
