% DK-MOPSO: MOPSO + 分解思想 + 拐点引导
% 最终修复版：解决收敛性差+HV异常+3D路径生成+解多样性问题
%------------------------------- Copyright --------------------------------
clear all;clc;format compact;tic;

%% 1. 全局变量初始化（核心：res_root提到最外层）
global START_POINT END_POINT
START_POINT = [7, 44, 9];    % UAV固定起点
END_POINT = [191, 167, 40];  % UAV固定终点

% 路径配置
dk_mopso_path = fileparts(mfilename('fullpath'));
cd(dk_mopso_path);

% 结果根目录（全局可见，解决未定义问题）
res_root = fullfile(dk_mopso_path, 'Results');
if ~isfolder(res_root)
    mkdir(res_root);
end

% 定义路径优先级
dk_problem_path = fullfile(dk_mopso_path, 'problems');
nsga2_problem_path = fullfile(dk_mopso_path, '../NSGA-II/problems');

% 检查地形文件
d_dk = dir(fullfile(dk_problem_path, '*.mat'));
d_nsga2 = dir(fullfile(nsga2_problem_path, '*.mat'));

if ~isempty(d_dk)
    problem_path = dk_problem_path;
    d = d_dk;
elseif ~isempty(d_nsga2)
    problem_path = nsga2_problem_path;
    d = d_nsga2;
else
    error('未找到地形文件！请将terrainStruct.mat放入以下任一目录：\n1. %s\n2. %s',dk_problem_path,nsga2_problem_path);
end

%% 2. 遍历地形文件
for pro_num = 1:numel(d)
    pro_nme = d(pro_num).name;
    full_pro_path = fullfile(problem_path, pro_nme);
    load(full_pro_path);
    fprintf('当前加载地形文件：%s\n', full_pro_path);
    
    % 解析问题名称（容错）
    tempp = split(pro_nme,'terrainStruct');
    if numel(tempp)>=2 && ~isempty(tempp{2})
        tempp = tempp{2};
        tempp = split(tempp,'.mat');
        tempp = tempp{1};
        fprintf('Current Problem: %s\n',tempp(2:end));
    else
        tempp = 'default';
        fprintf('Current Problem: default\n');
    end
    
    model = terrainStruct;
    model.start = START_POINT';
    model.end = END_POINT';
    
    %% 3. 算法参数优化（核心提升收敛性+多样性）
    nVar = model.n;                % 路径控制点数量
    MinValue = [model.xmin,model.ymin,model.zmin];
    MaxValue = [model.xmax,model.ymax,model.zmax];
    Boundary = [MaxValue; MinValue];
    
    Generations = 200;             % 增加迭代次数，确保收敛
    popSize = 100;                 % 大幅增大种群规模，提升多样性
    M = 2;                         % 目标数
    runTimes = 5;                 % 独立运行次数
    T = min(20, popSize-1);        % 增大邻域大小，增加解多样性
    nr = 8;                        % 增加邻域更新数量
    c1 = 2.0; c2 = 2.0; w = 0.9;   % 优化PSO参数，增强探索能力
    w_decay = 0.999;               % 极缓慢衰减惯性权重，保持后期探索
    
    %% 4. 初始化分解权重+邻域
    lambda = Decomposition('init', popSize, M); 
    B = Decomposition('neighbor', lambda, T);  
    B(B>popSize) = popSize;        % 强制邻域索引不越界
    B(B<1) = 1;                    % 补充：防止索引小于1
    
    %% 5. 多次运行验证
    bestScores = [];
    
    for runIdx = 1:runTimes
        fprintf('===== Run %d/%d =====\n', runIdx, runTimes);
        % 结果目录（对齐MOPSO结构）
        res_run_dir = fullfile(res_root, sprintf('Run_%d', runIdx));
        if ~isfolder(res_run_dir)
            mkdir(res_run_dir);
        end
        
        %% 6. 初始化粒子群（增强多样性，避免初始坍缩）
        population = struct('rnvec', {}, 'velocity', {}, 'objs', {}, 'pbest', {}, 'path', {});
        for i = 1 : popSize
            % 分层初始化控制点，避免随机过度集中
            rnvec_mid = MinValue + (MaxValue - MinValue) .* (rand(nVar, 3) + (i-1)/popSize/3);
            rnvec = [START_POINT; rnvec_mid; END_POINT];
            rnvec = checkBoundary_custom(rnvec, model); % 调用自定义边界函数
            
            % 粒子初始化（增大初始速度多样性）
            particle.rnvec = rnvec;
            particle.velocity = 0.15 * (rand(size(rnvec)) - 0.5); % 增大初始速度
            particle.velocity(1,:) = 0; particle.velocity(end,:) = 0;
            particle = evaluateParticle(particle, model);
            particle.pbest = particle;
            
            population(i) = particle;
        end
        
        % 初始化全局最优（弱化拐点引导，保留多样性）
        gbest = InflectionPoint('init', population, M);
        gen_hv = [];
        
        %% 7. 迭代优化（核心修复解坍缩+收敛性）
        for gen = 1 : Generations
            w = w * w_decay;
            currentPopSize = length(population);
            
            for i = 1 : currentPopSize
                %% 7.1 邻域选择（增强鲁棒性）
                neighborIdx = B(i,:);
                neighborIdx = neighborIdx(neighborIdx <= currentPopSize);
                if isempty(neighborIdx) || length(neighborIdx)<3
                    neighborIdx = randperm(currentPopSize, min(T, currentPopSize)); % 随机邻域，避免单一
                end
                neighborParticles = population(neighborIdx);
                
                % 分解引导粒子选择（容错）
                if length(neighborParticles) == 1
                    decompGuide = neighborParticles(1);
                else
                    decompGuide = Decomposition('select', neighborParticles, lambda(i,:), M);
                end
                
                %% 7.2 PSO更新（优化速度更新，增强探索）
                population(i) = PSOOperator('update', population(i), decompGuide, gbest, c1, c2, w, Boundary);
                
                %% 7.3 边界检查+评价
                population(i).rnvec = checkBoundary_custom(population(i).rnvec, model);
                population(i) = evaluateParticle(population(i), model);
                
                %% 7.4 个体最优更新（更宽松条件，保留更多优解）
                if dominates_custom(population(i).objs, population(i).pbest.objs) || ...
                        (sum(population(i).objs) < sum(population(i).pbest.objs)*1.05) % 更宽松的更新条件
                    population(i).pbest = population(i);
                end
            end
            
            %% 7.5 全局最优更新（极低频率，避免过度引导）
            if mod(gen, 10) == 0 % 每10代更新一次拐点，大幅降低引导强度
                gbest = InflectionPoint('update', population, gbest, M);
            end
            
            %% 7.6 环境选择（优先保留非支配解，提升多样性）
            population = EnvironmentalSelection(population, popSize, M);
            
            %% 7.7 HV计算（修复HV=0+初始值异常问题）
            obj = [population.objs];
            PopObj = reshape(obj, M, length(population))';
            
            % 手动计算HV（优化参考点，避免初始值异常）
            if size(PopObj,1)>=2
                % 参考点：目标值最大值+固定偏移，确保覆盖所有解且初始值合理
                ref_point = max(PopObj,[],1) + [200, 200]; % 根据目标值范围调整
                cur_hv = calculateHV(PopObj, ref_point);
            else
                cur_hv = 0;
            end
            gen_hv = [gen_hv; cur_hv];
            
            % 打印进度
            if mod(gen, 20) == 0
                fprintf('Gen %d | HV = %.4f | Archive Size = %d\n', gen, cur_hv, length(population));
            end
        end
        
        %% 8. 保存结果
        save(fullfile(res_run_dir, 'gen_hv.mat'), 'gen_hv');
        save(fullfile(res_run_dir, 'population.mat'), 'population');
        
        % 筛选最优解（容错+优先选择均衡解）
        obj = [population.objs];
        PopObj = reshape(obj, M, length(population))';
        [FrontNo, ~] = fastNonDominatedSort(PopObj);
        best_front = population(FrontNo==1);
        
        if ~isempty(best_front)
            best_objs = [best_front.objs];
            best_objs = reshape(best_objs, M, length(best_front))';
            % 选择目标值最均衡的解（避免极端解）
            [~, best_idx] = min(abs(best_objs(:,1)/max(best_objs(:,1)) - best_objs(:,2)/max(best_objs(:,2))));
            dt_sv.path = best_front(best_idx).path;
            dt_sv.objs = best_front(best_idx).objs;
            save(fullfile(res_run_dir, 'bp_1.mat'), 'dt_sv');
            bestScores(runIdx,:) = [dt_sv.objs, cur_hv];
        else
            bestScores(runIdx,:) = [inf, inf, 0];
        end
    end
    
    %% 9. 保存汇总结果
    save(fullfile(res_root, 'final_hv.mat'), 'bestScores');
    clearvars -except dk_mopso_path problem_path res_root START_POINT END_POINT
end

toc;
fprintf('DK-MOPSO算法运行完成！结果保存至：%s\n', res_root);

% ======================== 所有函数定义放在脚本末尾 ========================
% 1. 边界检查函数
function rnvec = checkBoundary_custom(rnvec, model)
global START_POINT END_POINT
rnvec(rnvec(:,1)<model.xmin,1) = model.xmin;
rnvec(rnvec(:,1)>model.xmax,1) = model.xmax;
rnvec(rnvec(:,2)<model.ymin,2) = model.ymin;
rnvec(rnvec(:,2)>model.ymax,2) = model.ymax;
rnvec(rnvec(:,3)<model.zmin,3) = model.zmin;
rnvec(rnvec(:,3)>model.zmax,3) = model.zmax;
rnvec(1,:) = START_POINT;
rnvec(end,:) = END_POINT;
end

% 2. 支配判断函数
function flag = dominates_custom(obj1, obj2)
flag = all(obj1 <= obj2) && any(obj1 < obj2);
end

% 3. 手动计算超体积（HV）函数（优化计算逻辑，避免异常）
function hv = calculateHV(popObj, ref_point)
% 二维HV计算：基于面积积分（修复边界条件）
if size(popObj,2)~=2
    hv = 0;
    return;
end

% 去重+过滤超出参考点的解
popObj = unique(popObj, 'rows'); 
popObj = popObj(popObj(:,1)<=ref_point(1) & popObj(:,2)<=ref_point(2),:);
if isempty(popObj)
    hv = 0;
    return;
end

% 按第一目标升序，第二目标降序排序
[~, idx] = sortrows(popObj, [1, -2]);
popObj = popObj(idx,:);

% 计算HV面积（修复最后一块面积计算）
hv = 0;
prev_y = ref_point(2);
for i = 1:size(popObj,1)
    x = popObj(i,1);
    y = popObj(i,2);
    if x < ref_point(1) && y < prev_y
        hv = hv + (ref_point(1) - x) * (prev_y - y);
        prev_y = y;
    end
end
% 修复最后一块面积计算
if size(popObj,1) > 0
    hv = hv + (ref_point(1) - popObj(end,1)) * prev_y;
end
% 确保HV值非负
hv = max(hv, 0);
end

% 4. 分解策略函数
function [out] = Decomposition(type, varargin)
% Decomposition.m: MOEA/D分解策略实现（兼容所有MATLAB版本）
switch type
    case 'init'
        % 初始化权重向量（增加随机性，避免均匀分布）
        popSize = varargin{1};
        M = varargin{2};
        if M == 2
            lambda = linspace(0,1,popSize)';
            lambda = lambda + 0.08 * (rand(popSize,1) - 0.5); % 增大扰动
            lambda = max(min(lambda,1),0); 
            lambda = [lambda, 1-lambda];
        else
            lambda = rand(popSize,M);
            lambda = lambda ./ sum(lambda,2); 
        end
        out = lambda;
        
    case 'neighbor'
        % 构建邻域关系（混合近邻+随机邻域）
        lambda = varargin{1};
        T = varargin{2};
        [popSize,M] = size(lambda);
        B = zeros(popSize,T);
        for i = 1:popSize
            dist = pdist2(lambda(i,:), lambda);
            [~,idx] = sort(dist);
            
            % 混合邻域：前T-3个近邻 + 3个随机邻域
            if T >= 4  
                near_idx = idx(2:T-2); 
                rand_idx = randperm(popSize, 3); 
                B(i,:) = [near_idx, rand_idx];
            elseif T == 3 
                near_idx = idx(2); 
                rand_idx = randperm(popSize, 2); 
                B(i,:) = [near_idx, rand_idx];
            elseif T == 2 
                near_idx = idx(2); 
                rand_idx = randperm(popSize, 1); 
                B(i,:) = [near_idx, rand_idx];
            else 
                B(i,:) = idx(2);
            end
            
            B(i,B(i,:)>popSize) = popSize;
            B(i,B(i,:)<1) = 1;
        end
        out = B;
        
    case 'select'
        % 邻域内选择（优化选择逻辑）
        neighborParticles = varargin{1};
        lambda = varargin{2};
        M = varargin{3};
        popSize = length(neighborParticles);
        obj = [neighborParticles.objs];
        PopObj = reshape(obj, M, popSize)';
        
        % 计算Tchebycheff值（优化理想点）
        z_min = min(PopObj,[],1) - 1e-8; 
        tch = zeros(popSize,1);
        for i = 1:popSize
            temp_val = lambda .* abs(PopObj(i,:) - z_min) + eps;
            tch(i) = max(temp_val);
        end
        
        % 选择最优+随机解（70%选最优，30%随机）
        [~,bestIdx] = min(tch);
        if popSize > 3
            randIdx = randperm(popSize,1);
            if rand() > 0.7
                bestIdx = randIdx;
            end
        end
        out = neighborParticles(bestIdx);
end
end

% 5. 环境选择函数
function [population] = EnvironmentalSelection(population, popSize, M)
% EnvironmentalSelection.m: 环境选择（优先保留非支配解）
obj = [population.objs];
PopObj = reshape(obj, M, length(population))';

% 非支配排序
[FrontNo, ~] = fastNonDominatedSort(PopObj);
% 计算拥挤度
crowdDis = calculateCrowdingDistance(PopObj, FrontNo);

% 优化选择逻辑：优先保留非支配解
non_dom_idx = find(FrontNo==1);
dom_idx = find(FrontNo>1);

% 非支配解足够时，按拥挤度筛选
if length(non_dom_idx) >= popSize
    [~, cd_idx] = sort(crowdDis(non_dom_idx), 'descend');
    selected_idx = non_dom_idx(cd_idx(1:popSize));
else
    % 非支配解不足时，补充支配解（按拥挤度）
    [~, cd_idx] = sort(crowdDis(dom_idx), 'descend');
    need = popSize - length(non_dom_idx);
    selected_idx = [non_dom_idx, dom_idx(cd_idx(1:min(need,length(dom_idx))))];
end

% 确保索引唯一
selected_idx = unique(selected_idx);
population = population(selected_idx);

% 兜底：不足则补充带扰动的粒子
if length(population) < popSize
    need = popSize - length(population);
    rand_idx = randperm(length(population), min(need,length(population)));
    for i = 1:length(rand_idx)
        new_particle = population(rand_idx(i));
        % 微小扰动，增加多样性
        new_particle.rnvec(2:end-1,:) = new_particle.rnvec(2:end-1,:) + 0.08*(rand(size(new_particle.rnvec(2:end-1,:)))-0.5);
        new_particle = evaluateParticle(new_particle, model);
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

% 6. 粒子评价函数（修复路径生成+目标计算）
function particle = evaluateParticle(particle, model)
% evaluateParticle.m: UAV路径粒子评价（修复3D路径生成）
global START_POINT END_POINT

% 容错
if isempty(particle.rnvec)
    particle.objs = [inf, inf];
    particle.path = [];
    return;
end

% 强制起终点
particle.rnvec(1,:) = START_POINT;
particle.rnvec(end,:) = END_POINT;

% 1. 生成二维路径（优先线性插值，确保稳定性）
n_points = 300; % 增加路径点数，提升平滑度
try
    path_2d = interp1(1:size(particle.rnvec,1), particle.rnvec(:,1:2),...
        linspace(1, size(particle.rnvec,1), n_points), 'linear');
    path_2d(1,:) = START_POINT(1:2);
    path_2d(end,:) = END_POINT(1:2);
catch
    path_2d = particle.rnvec(:,1:2);
end

% 2. 生成Z坐标（修复地形高度插值）
n_path = size(path_2d, 1);
z_coords = zeros(n_path, 1);
for i = 1:n_path
    x = path_2d(i,1); y = path_2d(i,2);
    x = max(min(x, model.xmax), model.xmin);
    y = max(min(y, model.ymax), model.ymin);
    
    % 地形高度插值（容错）
    if isfield(model, 'X') && isfield(model, 'Y') && isfield(model, 'H') && ~isempty(model.H)
        h_terrain = interp2(model.X, model.Y, model.H, x, y, 'linear');
    else
        h_terrain = 0;
    end
    
    % 强制起终点Z值，中间点平滑过渡
    if i==1
        z_coords(i) = START_POINT(3);
    elseif i==n_path
        z_coords(i) = END_POINT(3);
    else
        % 平滑高程，避免剧烈波动
        z_coords(i) = h_terrain + model.safeH + randn()*0.05;
    end
end

% 3. 拼接三维路径
particle.path = [path_2d, z_coords];
path = particle.path;

% 4. 计算目标1：路径长度（容错）
len = 0;
if size(path,1)>=2
    for i=2:size(path,1)
        len = len + norm(path(i,:)-path(i-1,:));
    end
else
    len = inf;
end

% 5. 计算目标2：安全惩罚（优化惩罚逻辑）
safety_penalty = 0;
safe_h_base = model.safeH;
for i=1:size(path,1)
    if i==1 || i==size(path,1)
        continue; 
    end
    x = path(i,1); y = path(i,2); z = path(i,3);
    
    % 地形高度插值
    if isfield(model, 'X') && isfield(model, 'Y') && isfield(model, 'H') && ~isempty(model.H)
        h_terrain = interp2(model.X, model.Y, model.H, x, y, 'linear');
    else
        h_terrain = 0;
    end
    
    safe_h = h_terrain + safe_h_base;
    if z < safe_h
        % 温和惩罚，避免目标值爆炸
        safety_penalty = safety_penalty + (safe_h - z)^2 * 50;
    end
end

% 赋值目标值（确保非负）
particle.objs = [len, max(safety_penalty, 1e-6)];
end

% 7. 快速非支配排序函数
function [frontNo, maxFront] = fastNonDominatedSort(popObj)
% fastNonDominatedSort.m: 快速非支配排序（修复逻辑运算）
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

% 计算支配关系
for i = 1:N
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

% 支配判断辅助函数
function flag = dominates(obj1, obj2)
flag = all(obj1 <= obj2) && any(obj1 < obj2);
end

% 8. 拐点引导函数（大幅弱化引导，保留多样性）
function [gbest] = InflectionPoint(type, population, varargin)
% InflectionPoint.m: 拐点引导（极低频率更新）
switch type
    case 'init'
        M = varargin{1};
        obj = [population.objs];
        PopObj = reshape(obj, M, length(population))';
        
        % 初始化：随机选择Pareto前沿解
        [~,FrontNo] = fastNonDominatedSort(PopObj);
        paretoFront = PopObj(FrontNo==1,:);
        
        if size(paretoFront,1) < 2
            gbest = population(randi(length(population)));
        else
            randIdx = randi(size(paretoFront,1));
            [~,idx] = ismember(paretoFront(randIdx,:),PopObj,'rows');
            if isempty(idx) || idx==0
                idx = randi(length(population));
            end
            gbest = population(idx);
        end
        
    case 'update'
        gbest = varargin{1};
        M = varargin{2};
        obj = [population.objs];
        PopObj = reshape(obj, M, length(population))';
        
        % 非支配排序
        [~,FrontNo] = fastNonDominatedSort(PopObj);
        paretoFront = PopObj(FrontNo==1,:);
        
        % 仅30%概率更新，大幅降低引导强度
        if size(paretoFront,1) < 2 || rand()>0.3
            return;
        end
        
        % 计算拐点
        paretoNorm = (paretoFront - min(paretoFront,[],1)) ./ ...
            (max(paretoFront,[],1) - min(paretoFront,[],1) + eps);
        slope = diff(paretoNorm(:,2))./diff(paretoNorm(:,1));
        curvature = abs(diff(slope));
        
        if ~isempty(curvature)
            [~,inflectIdx] = max(curvature);
            inflectIdx = inflectIdx + 1;
            
            [~,idx] = ismember(paretoFront(inflectIdx,:),PopObj,'rows');
            if isempty(idx) || idx==0
                idx = randi(length(population));
            end
            newGbest = population(idx);
            
            % 极严格的更新条件
            if dominates(newGbest.objs, gbest.objs) && sum(newGbest.objs) < sum(gbest.objs)*0.9
                gbest = newGbest;
            end
        end
end
end

% 9. PSO算子函数（优化速度更新，增强探索）
function [particle] = PSOOperator(type, particle, guide1, guide2, c1, c2, w, Boundary)
% PSOOperator.m: PSO速度/位置更新算子
global START_POINT END_POINT
if strcmp(type,'update')
    MaxValue = Boundary(1,:);
    MinValue = Boundary(2,:);
    
    % 速度更新（优化权重，增加随机探索）
    r1 = rand(size(particle.velocity));
    r2 = rand(size(particle.velocity));
    r3 = rand(size(particle.velocity));
    
    particle.velocity = w * particle.velocity ...
                      + c1 * r1 .* (particle.pbest.rnvec - particle.rnvec) ...
                      + c2 * r2 .* (guide1.rnvec - particle.rnvec) ...
                      + 0.1 * r3 .* (guide2.rnvec - particle.rnvec) ... % 极弱化拐点引导
                      + 0.12 * (rand(size(particle.velocity)) - 0.5); % 增加随机探索
                      
    % 速度限制（更宽松，避免过度约束）
    vel_max = 0.12 * (MaxValue - MinValue);
    for d = 1:3
        particle.velocity(:,d) = max(min(particle.velocity(:,d), vel_max(d)), -vel_max(d));
    end
                      
    % 强制起终点速度为0
    particle.velocity(1,:) = 0;
    particle.velocity(end,:) = 0;
                      
    % 位置更新
    particle.rnvec = particle.rnvec + particle.velocity;
    
    % 边界限制
    particle.rnvec = checkBoundary(particle.rnvec, struct('xmin',MinValue(1),'xmax',MaxValue(1),...
        'ymin',MinValue(2),'ymax',MaxValue(2),'zmin',MinValue(3),'zmax',MaxValue(3)));
end

% 边界检查辅助函数
function rnvec = checkBoundary(rnvec, model)
rnvec(rnvec(:,1)<model.xmin,1) = model.xmin;
rnvec(rnvec(:,1)>model.xmax,1) = model.xmax;
rnvec(rnvec(:,2)<model.ymin,2) = model.ymin;
rnvec(rnvec(:,2)>model.ymax,2) = model.ymax;
rnvec(rnvec(:,3)<model.zmin,3) = model.zmin;
rnvec(rnvec(:,3)>model.zmax,3) = model.zmax;
rnvec(1,:) = START_POINT;
rnvec(end,:) = END_POINT;
end
end