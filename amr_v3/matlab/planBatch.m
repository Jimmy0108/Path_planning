function planBatch(request)
% JSON batch path -> immutable per-job MAT files. Positions m, angles rad, latency ms.
cfg=jsondecode(fileread('configs/protocol.json'));
jobs=jsondecode(fileread(request));
maps=struct;
for i=1:numel(jobs)
    j=jobs(i);
    if ~isfield(maps,j.map), maps.(j.map)=load(fullfile('inputs',[j.map '.mat'])); end
    M=maps.(j.map);
    assert(~isfile(j.dest),'Refuse to replace an existing run')
    result=planOne(M,M.pairs(j.idx,:),j.method,j.weights,cfg);
    save([j.dest '.part'],'-struct','result','-v7');
    movefile([j.dest '.part'],j.dest)
end
fprintf('%d MATLAB planner outputs\n',numel(jobs))
end
