function planService(folder)
% Worker for one isolated run directory. Batch JSON paths, SI inputs and outputs.
job=fullfile(folder,'request.json'); finished=fullfile(folder,'response.txt');
cfg=jsondecode(fileread('configs/protocol.json')); M=load('inputs/Test.mat');
for method={'Grid','PaperGrid','Hybrid'}
    for i=1:2
        planOne(M,M.pairs(1,:),method{1},[1 .55],cfg);
    end
end
fid=fopen(fullfile(folder,'ready'),'w'); fclose(fid);
timer=tic;
while ~isfile(fullfile(folder,'stop')) && toc(timer)<1800
    if isfile(job)
        msg="ok";
        try
            planBatch(job);
        catch err
            msg=string(getReport(err,'extended','hyperlinks','off'));
        end
        movefile(job,fullfile(folder,'last.json'),'f')
        writelines(msg,[finished '.part'])
        movefile([finished '.part'],finished,'f')
        timer=tic;
    else
        pause(.025)
    end
end
end
