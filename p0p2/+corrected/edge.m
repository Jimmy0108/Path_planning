function c=edge(ds,d,scale,lambda)
% Proposed accumulated edge increment m. Length, obstacle clearance and scale m, lambda unitless.
assert(all(isfinite([ds d scale lambda]))&&ds>=0&&d>=0&&scale>0&&lambda>=0)
c=ds*(1+lambda*exp(-d/scale));
end
