function [out] = Decomposition(type, varargin)
% Decomposition.m: MOEA/D分解策略实现（兼容所有MATLAB版本，修复运算符错误）
switch type
    case 'init'
        % 初始化权重向量（均匀分布）
        popSize = varargin{1};
        M = varargin{2};
        if M == 2
            % 二维目标：增加权重随机性，避免均匀分布导致解单一
            lambda = linspace(0,1,popSize)';
            % 修复：纯MATLAB基础语法，移除所有高级运算符
            lambda = lambda + 0.05 * (rand(popSize,1) - 0.5); % 微小扰动
            lambda = max(min(lambda,1),0); % 限制权重在0-1之间
            lambda = [lambda, 1-lambda];
        else
            % 高维目标：随机生成权重并归一化
            lambda = rand(popSize,M);
            lambda = lambda ./ sum(lambda,2); % 逐行归一化
        end
        out = lambda;
        
    case 'neighbor'
        % 构建邻域关系（增加随机邻域，修复索引越界）
        lambda = varargin{1};
        T = varargin{2};
        [popSize,M] = size(lambda);
        B = zeros(popSize,T);
        for i = 1:popSize
            % 计算欧氏距离（基础语法，无特殊运算符）
            dist = pdist2(lambda(i,:), lambda);
            [~,idx] = sort(dist);
            
            % 混合邻域：前T-2个近邻 + 2个随机邻域（纯if-else替代三元运算符）
            if T >= 3  % 确保有足够近邻数
                near_idx = idx(2:T-1); % 前T-2个近邻（排除自身）
                rand_idx = randperm(popSize, 2); % 2个随机邻域
                B(i,:) = [near_idx, rand_idx];
            elseif T == 2 % T=2时单独处理
                near_idx = idx(2); % 1个近邻
                rand_idx = randperm(popSize, 1); % 1个随机邻域
                B(i,:) = [near_idx, rand_idx];
            else % T=1时仅取近邻
                B(i,:) = idx(2);
            end
            
            % 强制索引不越界（基础语法）
            B(i,B(i,:)>popSize) = popSize;
            B(i,B(i,:)<1) = 1; % 补充：防止索引小于1
        end
        out = B;
        
    case 'select'
        % 邻域内选择（移除三元运算符，纯基础语法）
        neighborParticles = varargin{1};
        lambda = varargin{2};
        M = varargin{3};
        popSize = length(neighborParticles);
        obj = [neighborParticles.objs];
        PopObj = reshape(obj, M, popSize)';
        
        % 计算Tchebycheff值（修复理想点计算，纯基础语法）
        z_min = min(PopObj,[],1) - 1e-6; % 理想点偏移，避免除零
        tch = zeros(popSize,1);
        for i = 1:popSize
            % 纯基础运算：点乘+绝对值，无特殊运算符
            temp_val = lambda .* abs(PopObj(i,:) - z_min) + eps;
            tch(i) = max(temp_val); % 拆分赋值，避免行内复杂运算
        end
        
        % 选择最优+随机解（用if-else替代三元运算符）
        [~,bestIdx] = min(tch);
        if popSize > 3
            randIdx = randperm(popSize,1);
            % 修复：用if-else替代三元运算符，兼容所有MATLAB版本
            rand_flag = randi([1,2]);
            if rand_flag == 1
                bestIdx = bestIdx;
            else
                bestIdx = randIdx;
            end
        end
        out = neighborParticles(bestIdx);
end
end