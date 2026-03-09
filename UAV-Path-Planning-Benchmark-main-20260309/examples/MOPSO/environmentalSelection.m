function archive = environmentalSelection(particles, archiveSize, nObj)
% 环境选择：非支配排序+拥挤度排序
% 修复：空粒子群容错、拥挤度计算适配

if isempty(particles)
    archive = [];
    return;
end

% 提取目标值
objVals = [particles.objs]; 
objVals = reshape(objVals, nObj, length(particles))';
if isempty(objVals)
    archive = [];
    return;
end

% 非支配排序
[FrontNo, ~] = fastNonDominatedSort(objVals); 

% 计算拥挤度
crowdDis = calculateCrowdingDistance(objVals, FrontNo); 

% 选择归档成员
next = false(1, length(particles));
fronts = unique(FrontNo);
for f = 1:length(fronts)
    if sum(next) >= archiveSize
        break;
    end
    frontIdx = find(FrontNo == fronts(f));
    if sum(next) + length(frontIdx) <= archiveSize
        next(frontIdx) = true;
    else
        crowdDis_front = crowdDis(frontIdx);
        [~, sortedIdx] = sort(crowdDis_front, 'descend'); 
        selectNum = archiveSize - sum(next);
        selectIdx = frontIdx(sortedIdx(1 : selectNum));
        next(selectIdx) = true;
        break;
    end
end

archive = particles(next);
end

% 内部函数：拥挤度计算
function crowdDis = calculateCrowdingDistance(popObj, frontNo)
[N, M] = size(popObj);
crowdDis = zeros(1, N);
fronts = unique(frontNo);

for f = 1:length(fronts)
    idx = find(frontNo == fronts(f));
    if length(idx) <= 2
        crowdDis(idx) = inf;
    else
        for m = 1:M
            [sortedVal, sortedIdx] = sort(popObj(idx, m));
            sortedIdx = idx(sortedIdx);
            crowdDis(sortedIdx(1)) = inf;
            crowdDis(sortedIdx(end)) = inf;
            if max(sortedVal) ~= min(sortedVal)
                range = max(sortedVal) - min(sortedVal);
                for i = 2:length(sortedIdx)-1
                    crowdDis(sortedIdx(i)) = crowdDis(sortedIdx(i)) + ...
                        (sortedVal(i+1) - sortedVal(i-1)) / range;
                end
            end
        end
    end
end
end