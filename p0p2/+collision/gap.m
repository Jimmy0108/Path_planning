function d=gap(P,O)
% Simple footprint polygon Nx2 m and cell of simple obstacle polygons m -> clearance m (empty Inf).
assert(size(P,1)>=3&&all(isfinite(P),'all')&&polyarea(P(:,1),P(:,2))>0)
d=Inf;
for k=1:numel(O)
    Q=O{k};
    assert(size(Q,1)>=3&&all(isfinite(Q),'all')&&polyarea(Q(:,1),Q(:,2))>0)
    if any(inpolygon(P(:,1),P(:,2),Q(:,1),Q(:,2))) || ...
       any(inpolygon(Q(:,1),Q(:,2),P(:,1),P(:,2)))
        d=0;
        return
    end
    % Both vertex-to-edge directions. Separately catch interior crossings.
    for pass=1:2
        B=Q([2:end 1],:);
        v=B-Q;
        l=sum(v.^2,2);
        assert(all(l>0),'Use unclosed polygons without duplicate vertices')
        for j=1:size(P,1)
            a=P(j,:);
            u=P(mod(j,size(P,1))+1,:)-a;
            t=max(0,min(1,sum((a-Q).*v,2)./l));
            d=min(d,min(vecnorm(a-Q-t.*v,2,2)));
            normal=[-u(2);u(1)];
            side=(a-Q).*v(:,[2 1]);
            other=(a+u-Q).*v(:,[2 1]);
            if any(((Q-a)*normal).*((B-a)*normal)<0 & diff(side,1,2).*diff(other,1,2)<0)
                d=0;
                return
            end
        end
        tmp=P; P=Q; Q=tmp;
    end
end
if d<1e-12, d=0; end
end
