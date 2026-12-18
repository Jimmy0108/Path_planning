function ok=limits(U,L)
% Eq35 rows [m/s rad/s] and maxima same units -> logical.
assert(all(isfinite([U(:);L(:)]))&&all(L>=0)&&~isempty(U))
ok=all(abs(U)<=L,'all');
end
