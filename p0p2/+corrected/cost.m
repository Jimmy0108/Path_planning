function J=cost(E,w,Q,R,F,S,prev)
% Rows e0..eN [m m rad], w0..w(N-1) and previous rad/s, reciprocal squared weights -> unitless.
assert(~isempty(w)&&numel(w)==size(E,1)-1)
assert(all(isfinite([E(:);w(:);Q(:);R;F(:);S;prev])))
J=E(end,:)*F*E(end,:)';
for k=1:numel(w)
    J=J+E(k,:)*Q*E(k,:)'+R*w(k)^2+S*(w(k)-prev)^2;
    prev=w(k);
end
end
