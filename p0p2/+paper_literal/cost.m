function J=cost(E,w,Q,R,F)
% Eq34 rows e0..eN [m m rad], w0..wN rad/s, reciprocal squared unit weights -> scalar unitless.
N=size(E,1)-1;
assert(N>=1&&numel(w)==N+1,'paper:omegaN','Literal Eq34 needs omega_N')
assert(all(isfinite([E(:);w(:);Q(:);R;F(:)])))
J=E(end,:)*F*E(end,:)';
for k=2:N+1
    J=J+E(k,:)*Q*E(k,:)'+R*w(k)^2;
end
end
