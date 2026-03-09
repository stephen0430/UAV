function [Population, FrontNo, CrowdDis] = EnvironmentalSelectionNSGAIII(Population, N, M, ~)
% 终极稳定版环境选择（修复逻辑运算符错误，适配所有场景）
    %% 1. 基础校验
    if ~isobject(Population) || isempty(Population)
        Population = []; FrontNo = []; CrowdDis = [];
        return;
    end
    if N <= 0, N = length(Population); end

    %% 2. 安全提取目标值
    PopObj = [];
    valid_idx = [];
    for i = 1:length(Population)
        if isfield(Population(i), 'objs') && ~isempty(Population(i).objs)
            PopObj = [PopObj; Population(i).objs(1:min(M,end))];
            valid_idx = [valid_idx, i];
        end
    end
    if isempty(PopObj)
        Population = Population(1:min(N, length(Population)));
        FrontNo = ones(1, length(Population));
        CrowdDis = zeros(1, length(Population));
        return;
    end

    %% 3. 非支配排序（修复逻辑运算符错误）
    [FrontNo_all, ~] = NonDominatedSort_Fixed(PopObj);
    
    %% 4. 选择下一代（分层+拥挤度）
    Next = false(1, size(PopObj,1));
    f = 1;
    while sum(Next) + sum(FrontNo_all==f) <= N
        Next(FrontNo_all==f) = true;
        f = f + 1;
    end

    %% 5. 最后一层拥挤度选择
    LastFront = find(FrontNo_all == f);
    if ~isempty(LastFront) && sum(Next) < N
        CrowdDis_last = CrowdingDistance_Fixed(PopObj(LastFront,:));
        [~, idx] = sort(CrowdDis_last, 'descend');
        Selected = LastFront(idx(1:N-sum(Next)));
        Next(Selected) = true;
    end

    %% 6. 最终结果处理
    Population = Population(valid_idx(Next));
    FrontNo = FrontNo_all(Next);
    CrowdDis = CrowdingDistance_Fixed(PopObj(Next,:));

    %% 7. 兜底：确保种群数量
    if length(Population) < N
        padding = repmat(Population(end), 1, N-length(Population));
        Population = [Population, padding];
        FrontNo = [FrontNo, ones(1, length(padding))*max(FrontNo)];
        CrowdDis = [CrowdDis, zeros(1, length(padding))];
    end
end

% 修复版非支配排序（替换&&/||为&/| + any()）
function [FrontNo, DomCount] = NonDominatedSort_Fixed(PopObj)
    [Np, ~] = size(PopObj);
    FrontNo = zeros(1, Np);
    DomCount = zeros(1, Np);
    DomSet = cell(1, Np);

    % 计算支配关系（修复核心：用&替代&&，any()处理数组）
    for i = 1:Np
        for j = 1:Np
            if i ~= j
                % 支配判断：i支配j → i的所有目标≤j，且至少一个目标<j
                dom1 = all(PopObj(i,:) <= PopObj(j,:)); % 标量逻辑
                dom2 = any(PopObj(i,:) < PopObj(j,:));  % 标量逻辑
                if dom1 && dom2  % 此时都是标量，可安全用&&
                    DomSet{i} = [DomSet{i}, j];
                elseif all(PopObj(j,:) <= PopObj(i,:)) && any(PopObj(j,:) < PopObj(i,:))
                    DomCount(i) = DomCount(i) + 1;
                end
            end
        end
    end

    % 分层赋值
    f = 1;
    while sum(FrontNo==0) > 0
        current_front = find(DomCount==0 & FrontNo==0);
        FrontNo(current_front) = f;
        for i = current_front
            for j = DomSet{i}
                DomCount(j) = DomCount(j) - 1;
            end
        end
        f = f + 1;
    end
end

% 修复版拥挤度计算（防除零错误）
function CrowdDis = CrowdingDistance_Fixed(PopObj)
    [Np, M] = size(PopObj);
    CrowdDis = zeros(1, Np);
    if Np <= 2
        CrowdDis(:) = inf;
        return;
    end

    for m = 1:M
        [obj_sorted, idx] = sort(PopObj(:,m));
        CrowdDis(idx([1,end])) = inf;
        
        % 防除零错误
        obj_range = obj_sorted(end) - obj_sorted(1);
        if obj_range < 1e-8
            obj_range = 1e-8;
        end
        
        % 计算中间个体拥挤度
        for i = 2:Np-1
            CrowdDis(idx(i)) = CrowdDis(idx(i)) + ...
                (obj_sorted(i+1) - obj_sorted(i-1)) / obj_range;
        end
    end
end