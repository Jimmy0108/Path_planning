function plan = gridAStar(occ, dVor, startRC, goalRC, mode, weight, heuristicWeight, resolution)
% Adapted from the legacy gridAStar (read-only). Blocked logical grid, dVor m,
% start/goal [row col] 1-based, mode 0/1, unitless weights, m/cell -> cells/count.
assert(ismember(mode,[0 1]) && weight>=0 && heuristicWeight>=1);
if mode==1, assert(heuristicWeight==1); end
% A* with 8-connected motion, no diagonal corner cutting.
[nRows, nCols] = size(occ);
emptyPlan = struct('success', false, 'pathRC', zeros(0,2), 'expanded', 0);
if any(startRC < 1) || startRC(1) > nRows || startRC(2) > nCols || ...
   any(goalRC < 1) || goalRC(1) > nRows || goalRC(2) > nCols || ...
   occ(startRC(1),startRC(2)) || occ(goalRC(1),goalRC(2))
    plan = emptyPlan;
    return;
end

nCells = numel(occ);
startIdx = sub2ind(size(occ), startRC(1), startRC(2));
goalIdx = sub2ind(size(occ), goalRC(1), goalRC(2));
gScore = inf(nCells,1);
parent = zeros(nCells,1,'uint32');
closed = false(nCells,1);
gScore(startIdx) = 0;
heap = zeros(1024,3); % columns: f, g at insertion, linear cell index
heapCount = 0;
h0 = hypot(goalRC(1)-startRC(1), goalRC(2)-startRC(2))*resolution;
f0 = heuristicWeight*h0;
if mode == 1, f0 = f0 + weight*dVor(startIdx); end
[heap,heapCount] = heapPush(heap,heapCount,f0,0,startIdx);
expanded = 0;
dr = [-1 -1 -1 0 0 1 1 1];
dc = [-1 0 1 -1 1 -1 0 1];

while heapCount > 0
    [heap,heapCount,f,gEntry,current] = heapPop(heap,heapCount); %#ok<ASGLU>
    if closed(current) || gEntry > gScore(current) + 1e-12, continue; end
    if current == goalIdx
        idxPath = current;
        while idxPath(1) ~= startIdx
            prev = double(parent(idxPath(1)));
            if prev == 0, plan = emptyPlan; return; end
            idxPath = [prev; idxPath]; %#ok<AGROW>
        end
        [rr,cc] = ind2sub(size(occ),idxPath);
        plan = struct('success',true,'pathRC',[rr(:),cc(:)],'expanded',expanded);
        return;
    end
    closed(current) = true;
    expanded = expanded + 1;
    [r,c] = ind2sub(size(occ), current);
    for k = 1:8
        nr = r + dr(k); nc = c + dc(k);
        if nr < 1 || nr > nRows || nc < 1 || nc > nCols || occ(nr,nc), continue; end
        if dr(k) ~= 0 && dc(k) ~= 0 && (occ(r,nc) || occ(nr,c)), continue; end
        next = sub2ind(size(occ),nr,nc);
        if closed(next), continue; end
        stepLength = resolution * hypot(dr(k),dc(k));
        stepCost = stepLength;
        candidateG = gScore(current) + stepCost;
        if candidateG + 1e-12 < gScore(next)
            gScore(next) = candidateG;
            parent(next) = uint32(current);
            h = hypot(goalRC(1)-nr, goalRC(2)-nc)*resolution;
            fNext = candidateG + heuristicWeight*h;
            if mode == 1
                % Implements the paper's f = g + h + w_v*d_v form as written.
                fNext = fNext + weight*dVor(next);
            end
            [heap,heapCount] = heapPush(heap,heapCount,fNext,candidateG,next);
        end
    end
end
plan = emptyPlan;
plan.expanded = expanded;
end

function [heap,count] = heapPush(heap,count,f,g,node)
% Heap entries [score m, cost m, linear index] -> new heap and entry count.
count = count + 1;
if count > size(heap,1), heap(end+1:2*end,:) = 0; end %#ok<AGROW>
i = count;
while i > 1
    p = floor(i/2);
    if heap(p,1) <= f, break; end
    heap(i,:) = heap(p,:);
    i = p;
end
heap(i,:) = [f,g,node];
end

function [heap,count,f,g,node] = heapPop(heap,count)
% Remove minimum [score m, cost m, linear index], return residual heap/count.
f = heap(1,1); g = heap(1,2); node = heap(1,3);
tail = heap(count,:);
count = count - 1;
if count == 0, return; end
i = 1;
while true
    left = 2*i; right = left+1;
    if left > count, break; end
    child = left;
    if right <= count && heap(right,1) < heap(left,1), child = right; end
    if heap(child,1) >= tail(1), break; end
    heap(i,:) = heap(child,:);
    i = child;
end
heap(i,:) = tail;
end

