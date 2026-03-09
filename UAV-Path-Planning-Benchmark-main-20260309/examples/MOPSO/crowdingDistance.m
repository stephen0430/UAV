function [crowdDis, sortedObj] = crowdingDistance(popObj, nObj)
% 拥挤度计算（NSGA-II标准版）
% 修复：维度校验、空矩阵容错

if isempty(popObj)
    crowdDis = [];
    sortedObj = [];
    return;
end

[N, ~] = size(popObj);
crowdDis = zeros(1, N);
sortedObj = cell(1, nObj);

for m = 1:nObj
    [sortedVal, sortedIdx] = sort(popObj(:, m));
    sortedObj{m} = sortedIdx;
    crowdDis(sortedIdx(1)) = inf;
    crowdDis(sortedIdx(end)) = inf;
    if max(sortedVal) ~= min(sortedVal)
        range = max(sortedVal) - min(sortedVal);
        for i = 2:N-1
            crowdDis(sortedIdx(i)) = crowdDis(sortedIdx(i)) + ...
                (sortedVal(i+1) - sortedVal(i-1)) / range;
        end
    end
end
end