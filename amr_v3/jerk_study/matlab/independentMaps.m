function independentMaps()
% Three new synthetic holdout fixtures (m,rad). Never used to tune a model.
assert(isfile('results/freeze.json'),'Freeze before opening new holdout')
cfg=jsondecode(fileread('configs/protocol.json'));
h=cfg.world.resolution_m;
for name=["H3","H4","H5"]
    assert(~isfile(fullfile('inputs',name+'.mat')),'Existing map')
    switch name
        case "H3" % connected orthogonal service corridors with a short side branch
            W=14; H=12;
            R=[.2 .2 13.8 1.3; .2 3.55 3.95 11.8;6.15 1.3 13.8 5.95;
               3.95 8.10 9.15 11.8;11.4 8.10 13.8 11.8;8.30 4.95 9.1 6.20];
            pairs=[1.35 2.35 0 10.25 10.65 pi/2];
        case "H4" % diagonal trip through an array of separated structural columns
            W=16; H=13;
            R=[2.65 2.1 4 3.25;2.65 6.2 4 7.35;2.65 9.95 4 11.1;
               6.15 3.65 7.5 5.2;6.15 7.9 7.5 9.45;
               9.65 2.1 11 3.25;9.65 6.2 11 7.35;9.65 9.95 11 11.1;
               13.15 3.65 14.5 5.2;13.15 7.9 14.5 9.45];
            pairs=[1.1 1.25 0 14.65 11.40 pi/2];
        case "H5" % clockwise inward spiral, single entrance and a recessed destination
            W=14; H=13;
            R=[2.45 2.5 2.85 12.8;2.85 2.5 11.25 2.9;10.85 2.9 11.25 10.6;
               5.05 10.2 10.85 10.6;5.05 5.05 5.45 10.2;5.45 5.05 8.65 5.45;
               8.25 5.45 8.65 7.95];
            pairs=[8.65 1.35 0 6.8 6.55 -pi/2];
    end
    R=[0 0 W .2;0 H-.2 W H;0 .2 .2 H-.2;W-.2 .2 W H-.2;R];
    R=round(R/h)*h;
    pairs(:,[1 2 4 5])=(floor(pairs(:,[1 2 4 5])/h+1e-9)+.5)*h;
    [x,y]=meshgrid((.5:W/h-.5)*h,(.5:H/h-.5)*h);
    occ=false(size(x));
    for j=1:size(R,1)
        a=R(j,:); occ=occ | (x>a(1)&x<a(3)&y>a(2)&y<a(4));
    end
    t=tic; [D,nearest]=bwdist(occ); D=double(D)*h;
    edt_ms=toc(t)*1e3;
    t=tic;
    % Discrete medial-axis approximations. Nearest labels must refer to
    % sufficiently separated source pixels, not just adjacent wall samples.
    [r,c]=ind2sub(size(occ),nearest);
    r=double(r);c=double(c);
    labelBoundary=false(size(occ));
    for shift=[1 0;0 1;1 1;1 -1]'
        labelBoundary=labelBoundary | hypot(r-circshift(r,shift'),c-circshift(c,shift'))*h>.5;
    end
    labelBoundary=labelBoundary & ~occ;
    % Infer the ridge before thinning. Thinning the entire free mask can
    % collapse even-width corridors to a point on this MATLAB release.
    boundaryMask=imclose(labelBoundary,strel('square',3)) & ~occ;
    unpruned=bwskel(boundaryMask);
    skeleton=bwskel(boundaryMask,'MinBranchLength',round(cfg.search.skeleton_prune_m/h));
    assert(any(skeleton,'all'))
    cols=find(any(skeleton,1)); assert((max(cols)-min(cols))*h>W*.55)
    dV=double(bwdist(skeleton))*h;
    skeleton_ms=toc(t)*1e3;
    % Conservative lower bound from grid centres to occupied square cells.
    dcell=max(0,D-h/sqrt(2)); veh=cfg.vehicle.assumed;
    radius=hypot(veh.length_m,veh.width_m)/2+veh.d_safe_m;
    blocked=dcell<radius+cfg.world.global_safety_pad_m;
    for j=1:size(pairs,1)
        for off=[0 3]
            indices=floor(pairs(j,off+(1:2))/h)+1;
            assert(~blocked(indices(2),indices(1)),'Invalid endpoint %s %d',name,j)
        end
    end
    save(fullfile('inputs',name+'.mat'),'h','W','H','R','pairs','occ','D','dcell','dV','nearest','skeleton', ...
        'unpruned','labelBoundary','blocked','edt_ms','skeleton_ms','-v7');
    fprintf('%s  %d pairs %d cells %d skeleton %d components\n',name,size(pairs,1),numel(occ),nnz(skeleton),bwconncomp(skeleton,8).NumObjects)
end
end
