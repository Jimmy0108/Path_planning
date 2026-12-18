function a=wrap(a)
% rad -> rad in [-pi,pi).
assert(all(isfinite(a),'all'))
a=mod(a+pi,2*pi)-pi;
end
