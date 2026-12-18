function planEdgeBatch(request)
% JSON list of Eq.(24) trials, starts and goals [m,m,rad], time [ms].
cfg=jsondecode(fileread('configs/protocol.json'));
jobs=jsondecode(fileread(request));M=load('inputs/Test.mat');
for k=1:2, planOne(M,M.pairs(1,:),'PaperGrid',[1 .8],cfg);end
maps=struct;
for i=1:numel(jobs)
    j=jobs(i);assert(strcmp(j.method,'PaperGrid') && ~isfile(j.dest))
    if ~isfield(maps,j.map)
        M=load(fullfile('inputs',[j.map '.mat']));
        M.dV=segmentField(M.skeleton,M.h);
        maps.(j.map)=M;
    end
    M=maps.(j.map);result=planOne(M,M.pairs(j.idx,:),j.method,j.weights,cfg);
    save(j.dest,'-struct','result','-v7');
end
fprintf('%d Eq.(24) segment distance trials\n',numel(jobs))
end
