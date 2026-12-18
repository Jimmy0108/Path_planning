function verifyPaperFields()
% Offline MATLAB checks of Eq.(21)-(24). All coordinates, distances in m.
[O,D,tie]=paperObstacles([0 0;2 0;0 0],[2 0;4 0],[0 0;1 0;2 0;3 4]);
assert(isequal(O,[0 0;2 0;4 0]))
assert(max(abs(D-[0;1;0;sqrt(17)]))<1e-12)
assert(isequal(tie,logical([0;1;0;1])))
[~,d,v]=paperObstacles(zeros(0,2),zeros(0,2),[1 2]);
assert(isinf(d) && ~v)
% Coincident measurements must not create fictitious Voronoi ties.
[~,~,v]=paperObstacles([1 2],[1 2],[3 4]); assert(~v)
addpath('../p0p2');rng(602);
nq=0;err=0;pixel=0;
for name=["M1","M2","M3","M4","M5","M6","Door","Crowd","Block","Test"]
    M=load(fullfile('inputs',name+'.mat'));
    d=segmentField(M.skeleton,M.h);
    g=logical(M.skeleton);edges=zeros(0,4);
    for dir=[1 0;0 1;1 1;1 -1]'
        [r,c]=find(g & circshift(g,-dir'));
        j=c+dir(2);i=r+dir(1);
        ok=j>=1 & j<=size(g,2) & i>=1 & i<=size(g,1);
        edges=[edges; ([c(ok) r(ok) j(ok) i(ok)]-.5)*M.h]; %#ok<AGROW>
    end
    assert(all(d(g)==0))
    pixel=max(pixel,max(abs(d-M.dV),[],'all'));
    assert(pixel<=M.h*(1-1/sqrt(2))+2e-6)
    idx=unique([randperm(numel(g),200)';find(abs(d-M.dV)>.005,100)]);
    for z=idx'
        [r,c]=ind2sub(size(g),z);
        pos=([c r]-.5)*M.h;
        val=paper_literal.score(0,pos,pos,1,edges);
        err=max(err,abs(val-d(z)));nq=nq+1;
    end
end
assert(err<1e-12)
fprintf('Offline Reproduced Eq.21-24 PASS. %d exact projections max error %.12g m, pixel discrepancy %.12g m\n',nq,err,pixel);
end
