function newpop = F_operator(population, MatingPool, Boundary, model)
% F_operator.m - 最终稳定版（多层索引防护+动态适配）
    %% 1. 终极索引防护（核心修复）
    % 强制转为列向量 + 过滤非数值 + 四舍五入 + 范围限制
    MatingPool = reshape(MatingPool, [], 1);
    MatingPool = MatingPool(~isnan(MatingPool) & ~isinf(MatingPool)); % 过滤NaN/Inf
    MatingPool = round(MatingPool); % 转为整数
    pop_len = length(population);
    if pop_len < 1
        newpop = [];
        return;
    end
    MatingPool(MatingPool < 1) = 1; % 下限保护
    MatingPool(MatingPool > pop_len) = pop_len; % 上限保护
    if isempty(MatingPool)
        MatingPool = 1:pop_len; % 空值兜底
    end

    %% 2. 动态适配交配池长度
    N = length(MatingPool);
    if N < 2
        MatingPool = [MatingPool; MatingPool(1)]; % 至少2个父代
        N = 2;
    end
    % 确保父代数量为偶数
    if mod(N, 2) ~= 0
        MatingPool = [MatingPool; MatingPool(end)];
        N = N + 1;
    end

    %% 3. 安全分割父代
    Parent1 = [];
    Parent2 = [];
    half_N = N / 2;
    for i = 1:half_N
        idx = MatingPool(i);
        if idx >= 1 && idx <= pop_len
            Parent1 = [Parent1; population(idx).rnvec];
        else
            Parent1 = [Parent1; population(1).rnvec]; % 兜底
        end
    end
    for i = half_N+1:N
        idx = MatingPool(i);
        if idx >= 1 && idx <= pop_len
            Parent2 = [Parent2; population(idx).rnvec];
        else
            Parent2 = [Parent2; population(1).rnvec]; % 兜底
        end
    end

    %% 4. 空父代终极兜底
    if isempty(Parent1)
        Parent1 = population(1).rnvec;
    end
    if isempty(Parent2)
        Parent2 = population(min(2, pop_len)).rnvec;
    end
    % 确保Parent1/Parent2维度一致
    min_rows = min(size(Parent1,1), size(Parent2,1));
    Parent1 = Parent1(1:min_rows, :);
    Parent2 = Parent2(1:min_rows, :);

    %% 5. 遗传算子（交叉+变异）
    D = size(Parent1,2); if D < 1, D = 3; end
    ProC = 1; ProM = 1/D; DisC = 20; DisM = 20;
    
    % 模拟二进制交叉
    beta = zeros(size(Parent1));
    miu = rand(size(Parent1));
    beta(miu<=0.5) = (2*miu(miu<=0.5)).^(1/(DisC+1));
    beta(miu>0.5)  = (2-2*miu(miu>0.5)).^(-1/(DisC+1));
    beta = beta.*(-1).^randi([0,1],size(Parent1));
    beta(rand(size(Parent1))<0.5) = 1;
    beta(repmat(rand(size(Parent1,1),1)>ProC,1,size(Parent1,2))) = 1;

    Offspring = [(Parent1+Parent2)/2 + beta.*(Parent1-Parent2)/2
                 (Parent1+Parent2)/2 - beta.*(Parent1-Parent2)/2];

    % 多项式变异
    MaxValue = repmat(Boundary(1,:),size(Offspring,1),1);
    MinValue = repmat(Boundary(2,:),size(Offspring,1),1);
    k = rand(size(Offspring));
    miu = rand(size(Offspring));
    
    Temp = k<=ProM & miu<0.5;
    Offspring(Temp) = Offspring(Temp) + (MaxValue(Temp)-MinValue(Temp)).*...
        ((2*miu(Temp)+(1-2*miu(Temp)).*(1-(Offspring(Temp)-MinValue(Temp))./...
        (MaxValue(Temp)-MinValue(Temp)+1e-8)).^(DisM+1)).^(1/(DisM+1)) - 1);
    
    Temp = k<=ProM & miu>=0.5;
    Offspring(Temp) = Offspring(Temp) + (MaxValue(Temp)-MinValue(Temp)).*...
        (1 - (2*(1-miu(Temp))+2*(miu(Temp)-0.5).*(1-(MaxValue(Temp)-Offspring(Temp))./...
        (MaxValue(Temp)-MinValue(Temp)+1e-8)).^(DisM+1)).^(1/(DisM+1)));

    %% 6. 生成新种群（安全赋值）
    newpop = population;
    offspring_rows = size(Offspring,1);
    rnvec_rows = size(population(1).rnvec,1);
    if rnvec_rows < 1, rnvec_rows = 1; end
    
    newpop_size = min(length(newpop), floor(offspring_rows / rnvec_rows));
    for pos = 1:newpop_size
        row_start = (pos-1)*rnvec_rows + 1;
        row_end = pos*rnvec_rows;
        if row_end > offspring_rows
            row_end = offspring_rows;
        end
        if row_start <= row_end
            newpop(pos).rnvec = Offspring(row_start:row_end, :);
        else
            newpop(pos).rnvec = population(pos).rnvec; % 兜底
        end
        
        % 边界检查 + 角度约束 + 目标函数计算
        for k = 1:size(newpop(pos).rnvec,1)
            newpop(pos).rnvec = Evolve.check_boundary(newpop(pos).rnvec, k, model);
        end
        newpop(pos).rnvec = sortrows(newpop(pos).rnvec, randi(size(newpop(pos).rnvec,2)));
        newpop(pos).path = testBspline([newpop(pos).rnvec(:,1)'; newpop(pos).rnvec(:,2)'], model.xmax)';
        newpop(pos) = adjust_constraint_turning_angle(newpop(pos), model);
        newpop(pos) = evaluate(newpop(pos));
    end
end