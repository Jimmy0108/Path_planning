function out=convert(p,h,sz,origin,toWorld)
% 1-based [row col] <-> world [x y] m. h m/cell, sz cells, origin [m m rad].
assert(isfinite(h)&&h>0)
if toWorld
    rc=p;
    out=geometry.transform((rc(:,[2 1])-.5)*h,origin,false);
else
    xy=geometry.transform(p,origin,true);
    rc=floor(xy(:,[2 1])/h)+1;
    out=rc;
end
assert(all(rc>=1 & rc<=sz & rc==fix(rc),'all'),'maps:bounds','Invalid cell')
end
