function [population] = EnvironmentalSelection(population, popSize, M)
% EnvironmentalSelection.m: 环境选择（保留更多非支配解）
obj = [population.objs];
PopObj = reshape(obj, M, length(population))';

% 非支配排序
[FrontNo, ~] = fastNonDominatedSort(PopObj);
% 计算拥挤度
crowdDis = calculateCrowdingDistance(PopObj, FrontNo);

% 优化选择逻辑：优先保留非支配解，再按拥挤度筛选
non_dom_idx = find(FrontNo==1);
dom_idx = find(FrontNo>1);

% 非支配解足够时，仅在非支配解中筛选
if length(non_dom_idx) >= popSize
    [~, cd_idx] = sort(crowdDis(non_dom_idx), 'descend');
    selected_idx = non_dom_idx(cd_idx(1:popSize));
else
    % 非支配解不足时，补充支配解
    [~, cd_idx] = sort(crowdDis(dom_idx), 'descend');
    selected_idx = [non_dom_idx, dom_idx(cd_idx(1:popSize-length(non_dom_idx)))];
end

% 确保索引唯一
selected_idx = unique(selected_idx);
population = population(selected_idx);

% 兜底：不足则补充随机粒子
if length(population) < popSize
    need = popSize - length(population);
    rand_idx = randperm(length(population), need);
    for i = 1:need
        new_particle = population(rand_idx(i));
        % 微小扰动，增加多样性
        new_particle.rnvec(2:end-1,:) = new_particle.rnvec(2:end-1,:) + 0.05*(rand(size(new_particle.rnvec(2:end-1,:)))-0.5);
        new_particle = evaluateParticle(new_particle, struct('X',[],'Y',[],'H',[],'safeH',10));
        population = [population, new_particle];
    end
end
end

% 拥挤度计算辅助函数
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