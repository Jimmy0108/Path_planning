function [O,D,tie] = paperObstacles(trackedXY,glassXY,queryXY)
% Eq.(21)-(23). Point sets in map coordinates [x,y] m. Outputs distinct
% obstacles [x,y] m, minimum distance m and logical nearest-site ties.
arguments
    trackedXY (:,2) double {mustBeReal,mustBeFinite}
    glassXY (:,2) double {mustBeReal,mustBeFinite}
    queryXY (:,2) double {mustBeReal,mustBeFinite}
end
O=union(trackedXY,glassXY,'rows');
D=inf(size(queryXY,1),1);tie=false(size(D));
if isempty(O), return; end
for i=1:numel(D)
    d=hypot(queryXY(i,1)-O(:,1),queryXY(i,2)-O(:,2));
    D(i)=min(d);
    tie(i)=nnz(abs(d-D(i))<=8*eps(max(1,D(i))))>1;
end
end
