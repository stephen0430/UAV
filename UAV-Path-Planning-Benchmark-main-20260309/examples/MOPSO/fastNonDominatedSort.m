function [frontNo, maxFront] = fastNonDominatedSort(popObj)
% 快速非支配排序
% 修复：空矩阵容错、支配关系计算优化

if isempty(popObj)
    frontNo = [];
    maxFront = 0;
    return;
end

[N, M] = size(popObj);
frontNo = zeros(1, N);
maxFront = 0;
domSet = cell(1, N);  
domCount = zeros(1, N);

% 计算支配关系（优化循环效率）
for i = 1:N
    domSet{i} = [];
    for j = 1:N
        if i ~= j
            if dominates(popObj(i,:), popObj(j,:))
                domSet{i} = [domSet{i}, j];
            elseif dominates(popObj(j,:), popObj(i,:))
                domCount(i) = domCount(i) + 1;
            end
        end
    end
    if domCount(i) == 0
        frontNo(i) = 1;
    end
end

% 生成后续前沿
while sum(frontNo == maxFront + 1) > 0
    maxFront = maxFront + 1;
    currentFront = find(frontNo == maxFront);
    for i = currentFront
        for j = domSet{i}
            domCount(j) = domCount(j) - 1;
            if domCount(j) == 0
                frontNo(j) = maxFront + 1;
            end
        end
    end
end
end

% 支配判断
function flag = dominates(obj1, obj2)
flag = all(obj1 <= obj2) && any(obj1 < obj2);
end