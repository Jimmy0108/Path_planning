function worlds(phase)
% Create deterministic standard maps in m, rad. Rows increase with +y.
% Only generate holdout after the independent parameter freeze.
cfg=jsondecode(fileread('configs/protocol.json'));
h=cfg.world.resolution_m;
if strcmp(phase,'holdout')
    assert(isfile('results/freeze.json'),'Freeze before opening holdout')
    names=["H1","H2"];
else
    assert(strcmp(phase,'development'))
    names=["M1","M2","M3","M4","M5","M6","Door","Block","Crowd","Test"];
end
for name=names
    W=12; H=10;
    switch name
        case "M1" % straight enclosed corridor
            R=[.2 .2 11.8 3.7;.2 6.3 11.8 9.8];
            pairs=[1 5 0 11 5 0;1.5 4.6 0 10.4 5.4 0;11 5.3 pi 1.2 4.8 pi];
        case "M2" % L turn 2.1 m to 2 m
            R=[.2 .2 11.8 1.4;.2 3.5 7.5 9.8;9.5 1.4 11.8 9.8];
            pairs=[1.4 2.45 0 8.5 8.5 pi/2;8.4 8.4 -pi/2 1.3 2.3 pi;2.5 2.6 0 8.6 7.4 pi/2];
        case "M3" % alternating barriers and a choice of gates
            W=15; H=11;
            R=[3.2 .2 3.6 6.4;6.2 4.3 6.6 10.8;9.15 .2 9.6 6.5;12.1 3.7 12.5 8.6];
            pairs=[1.2 4.5 0 13.8 6 0;1.35 2 0 13.7 8.5 0;13.55 4 pi 1.2 7 pi];
        case "M4" % synthetic hospital ward
            W=14;
            R=[.2 3.6 3.1 3.95;5 3.6 9.4 3.95;11.5 3.6 13.8 3.95;
               .2 6.1 6.2 6.4;8.2 6.1 13.8 6.4;2.6 .8 3.45 2.65;
               5.65 .75 6.6 2.65;9 7.2 10 9.35;4.55 7 5.45 9.35;11.6 7 12.6 9.35];
            pairs=[1.15 5 0 7.2 8.7 pi/2;4.3 1.25 pi/2 12.7 5.2 0;10.45 1.45 pi/2 7.25 8.6 pi/2];
        case "M5" % several homotopy classes between bins
            W=14; H=11;
            R=[2.4 1 3.6 3.8;2.4 6 3.6 8.55;5.25 3.35 6.6 6.4;5.25 8.1 6.6 10.8;
               8.35 .2 9.4 2.45;8.35 4.4 9.4 7.55;11.05 2 11.95 5.3;11.05 7.5 11.95 9.15];
            pairs=[1.15 4.9 0 13 6.4 0;1.05 8.3 0 13 1.4 0;13.05 8.4 pi 1.15 2 pi];
        case "M6" % crossing tracks
            R=[.2 .2 4.4 3.35;7.5 6.65 11.8 9.8;.2 6.65 4.4 9.8;7.5 .2 11.8 3.35];
            pairs=[1.3 5 0 10.7 5 0];
        case "Door" % frames, open occupancy; closed door injected by event engine
            R=[7.4 .2 7.65 4.1;7.4 5.9 7.65 9.8;7.65 .2 11.8 3.5;7.65 6.5 11.8 9.8];
            pairs=[1.25 5 0 10.45 5 0;1.25 5 0 6.2 5 0;6.2 5 0 10.45 5 0];
        case "Block" % negative control: gap < width + 2 margins
            R=[5.2 .2 5.55 4.65;5.2 5.35 5.55 9.8];
            pairs=[1.25 5 0 10.45 5 0];
        case "Crowd"
            R=[4.2 3 7.8 6.5];
            pairs=[1.25 5 0 10.45 5 0];
        case "Test" % separate integration fixture, excluded from evaluation
            R=[4.8 .2 5.3 5.5;8 7.5 8.5 9.8];
            pairs=[1 4 0 10 6 0];
        case "H1" % offset passage with an island and two exits
            W=15; H=12;
            R=[3 .2 3.45 3.5;3 5.45 3.45 11.8;5.6 3.2 9.35 7.75;
                11.5 .2 12 2.3;11.5 4.3 12 8.15;11.5 10.15 12 11.8];
            pairs=[1.25 4.1 0 13.65 9.2 0];
        case "H2" % wrap around a U; no shared obstacle layout
            W=13; H=11;
            R=[3 2.55 3.5 8.2;3.5 2.55 9 3.05;8.5 3.05 9 8.2;5.5 6 6.45 7.25];
            pairs=[6 4.45 0 11.4 2.3 -pi/2];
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
