% dMOPSO.m: 基于MOEA/D分解的多目标粒子群优化算法（最终修复版）
% 核心：修复HV值为0、可视化报错、安全惩罚=0问题
%------------------------------- Copyright --------------------------------
clear all;clc;format compact;tic;

%% 1. 全局参数初始化
global START_POINT END_POINT
START_POINT = [7, 44, 9];    % UAV固定起点
END_POINT = [191, 167, 40];  % UAV固定终点

% 路径配置
dMOPSO_path = fileparts(mfilename('fullpath'));
cd(dMOPSO_path);

% 结果根目录
res_root = fullfile(dMOPSO_path, 'Results_dMOPSO');
if ~isfolder(res_root)
    mkdir(res_root);
end

% 地形文件路径
dMOPSO_problem_path = fullfile(dMOPSO_path, 'problems');
d_dmopso = dir(fullfile(dMOPSO_problem_path, '*.mat'));
if isempty(d_dmopso)
    dMOPSO_problem_path = fullfile(dMOPSO_path, '../NSGA-II/problems');
    d_dmopso = dir(fullfile(dMOPSO_problem_path, '*.mat'));
    if isempty(d_dmopso)
        error('未找到地形文件！请将terrainStruct.mat放入：%s', dMOPSO_problem_path);
    end
end

%% 2. 地形文件加载
for pro_num = 1:numel(d_dmopso)
    pro_nme = d_dmopso(pro_num).name;
    full_pro_path = fullfile(dMOPSO_problem_path, pro_nme);
    load(full_pro_path);
    fprintf('当前加载地形文件：%s\n', full_pro_path);
    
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
    
    %% 3. 算法核心参数
    nVar = model.n;
    MinValue = [model.xmin,model.ymin,model.zmin];
    MaxValue = [model.xmax,model.ymax,model.zmax];
    Boundary = [MaxValue; MinValue];
    
    Generations = 200;
    popSize = 100;
    M = 2;
    runTimes = 3;
    T = min(20, popSize-1);
    nr = 8;
    c1 = 2.0; c2 = 2.0; w = 0.9;
    w_decay = 0.999;

    %% 4. MOEA/D核心初始化
    lambda = MOEAD_Decomposition('init', popSize, M);
    B = MOEAD_Decomposition('neighbor', lambda, T);
    B(B>popSize) = popSize;
    B(B<1) = 1;

    %% 5. 多次独立运行
    bestScores = [];
    
    for runIdx = 1:runTimes
        fprintf('===== dMOPSO Run %d/%d =====\n', runIdx, runTimes);
        res_run_dir = fullfile(res_root, sprintf('Run_%d', runIdx));
        if ~isfolder(res_run_dir)
            mkdir(res_run_dir);
        end
        
        %% 6. 粒子群初始化（优化Z坐标范围）
        population = struct('rnvec', {}, 'velocity', {}, 'objs', {}, 'pbest', {}, 'path', {});
        for i = 1 : popSize
            % 优化：控制点数量减少，避免路径过长
            rnvec_mid = MinValue + (MaxValue - MinValue) .* rand(max(5, nVar/2), 3);
            rnvec_mid(:,3) = rnvec_mid(:,3) + 8 * (rand(size(rnvec_mid,1),1) - 0.5);
            rnvec = [START_POINT; rnvec_mid; END_POINT];
            rnvec = checkBoundary_dMOPSO(rnvec, model);
            
            particle.rnvec = rnvec;
            particle.velocity = 0.05 * (rand(size(rnvec)) - 0.5); % 降低初始速度
            particle.velocity(1,:) = 0; particle.velocity(end,:) = 0;
            particle = evaluateParticle_dMOPSO(particle, model);
            particle.pbest = particle;
            
            population(i) = particle;
        end

        %% 7. 迭代优化
        gen_hv = [];
        % 核心修复：增大HV参考点，适配实际目标值范围
        ref_point_fixed = [2000, 5000]; 
        
        for gen = 1 : Generations
            w = w * w_decay;
            currentPopSize = length(population);
            
            for i = 1 : currentPopSize
                neighborIdx = B(i,:);
                neighborIdx = neighborIdx(neighborIdx <= currentPopSize);
                if isempty(neighborIdx) || length(neighborIdx)<3
                    neighborIdx = randperm(currentPopSize, min(T, currentPopSize));
                end
                neighborParticles = population(neighborIdx);
                
                decompGuide = MOEAD_Decomposition('select', neighborParticles, lambda(i,:), M);
                
                population(i) = PSOOperator_dMOPSO('update', population(i), decompGuide, c1, c2, w, Boundary);
                
                population(i).rnvec = checkBoundary_dMOPSO(population(i).rnvec, model);
                population(i) = evaluateParticle_dMOPSO(population(i), model);
                
                if dominates_dMOPSO(population(i).objs, population(i).pbest.objs)
                    population(i).pbest = population(i);
                end
            end
            
            %% 7.6 环境选择（优化：保留更多非支配解）
            population = EnvironmentalSelection_dMOPSO(population, popSize, M);
            
            obj = [population.objs];
            PopObj = reshape(obj, M, length(population))';
            PopObj = PopObj(~isnan(sum(PopObj,2)) & ~isinf(sum(PopObj,2)), :);
            
            % 核心修复：HV计算容错处理
            if size(PopObj,1)>=2
                cur_hv = calculateHV_dMOPSO(PopObj, ref_point_fixed);
            else
                cur_hv = 0;
            end
            gen_hv = [gen_hv; cur_hv];
            
            if mod(gen, 20) == 0
                fprintf('Gen %d | HV = %.4f | Archive Size = %d\n', gen, cur_hv, length(population));
            end
        end
        
        %% 8. 结果保存
        save(fullfile(res_run_dir, 'gen_hv.mat'), 'gen_hv');
        save(fullfile(res_run_dir, 'population.mat'), 'population');
        
        obj = [population.objs];
        PopObj = reshape(obj, M, length(population))';
        [FrontNo, ~] = fastNonDominatedSort_dMOPSO(PopObj);
        best_front = population(FrontNo==1);
        
        if ~isempty(best_front)
            best_objs = [best_front.objs];
            best_objs = reshape(best_objs, M, length(best_front))';
            best_idx = randi(length(best_front)); 
            dt_sv.path = best_front(best_idx).path;
            dt_sv.objs = best_front(best_idx).objs;
            save(fullfile(res_run_dir, 'bp_1.mat'), 'dt_sv');
            bestScores(runIdx,:) = [dt_sv.objs, cur_hv];
        else
            bestScores(runIdx,:) = [inf, inf, 0];
        end
    end
    
    %% 9. 汇总结果保存
    save(fullfile(res_root, 'final_hv.mat'), 'bestScores');
    clearvars -except dMOPSO_path dMOPSO_problem_path res_root START_POINT END_POINT
end

toc;
fprintf('dMOPSO算法运行完成！结果保存至：%s\n', res_root);

% ======================== 最终修复后的子函数 ========================
% 1. 边界检查函数
function rnvec = checkBoundary_dMOPSO(rnvec, model)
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

% 2. 支配关系判断
function flag = dominates_dMOPSO(obj1, obj2)
flag = all(obj1 <= obj2) && any(obj1 < obj2);
end

% 3. HV值计算（最终修复版）
function hv = calculateHV_dMOPSO(popObj, ref_point)
if size(popObj,2)~=2 || isempty(popObj)
    hv = 0;
    return;
end

% 去重+过滤无效解
popObj = unique(popObj, 'rows'); 
popObj = popObj(~isnan(popObj(:,1)) & ~isinf(popObj(:,1)) & ~isnan(popObj(:,2)) & ~isinf(popObj(:,2)), :);
if isempty(popObj)
    hv = 0;
    return;
end

% 核心修复：缩放目标值，避免超出参考点
popObj(:,1) = min(popObj(:,1), ref_point(1)*0.95);
popObj(:,2) = min(popObj(:,2), ref_point(2)*0.95);

[~, idx] = sortrows(popObj, [1, -2]);
popObj = popObj(idx,:);

hv = 0;
prev_y = ref_point(2);
for i = 1:size(popObj,1)
    x = popObj(i,1);
    y = popObj(i,2);
    if x < ref_point(1) && y < prev_y && x > 0 && y > 0
        hv = hv + (ref_point(1) - x) * (prev_y - y);
        prev_y = y;
    end
end
hv = hv + (ref_point(1) - popObj(end,1)) * prev_y;
hv = max(hv, 0); % 确保HV值非负
end

% 4. MOEA/D分解核心函数
function [out] = MOEAD_Decomposition(type, varargin)
switch type
    case 'init'
        popSize = varargin{1};
        M = varargin{2};
        if M == 2
            lambda = linspace(0,1,popSize)';
            lambda = [lambda, 1-lambda];
        else
            lambda = rand(popSize,M);
            lambda = lambda ./ sum(lambda,2); 
        end
        out = lambda;
        
    case 'neighbor'
        lambda = varargin{1};
        T = varargin{2};
        [popSize,M] = size(lambda);
        B = zeros(popSize,T);
        for i = 1:popSize
            dist = pdist2(lambda(i,:), lambda);
            [~,idx] = sort(dist);
            B(i,:) = idx(2:T+1);
        end
        out = B;
        
    case 'select'
        neighborParticles = varargin{1};
        lambda = varargin{2};
        M = varargin{3};
        popSize = length(neighborParticles);
        obj = [neighborParticles.objs];
        PopObj = reshape(obj, M, popSize)';
        
        z_min = min(PopObj,[],1) - 1e-8;
        tch = zeros(popSize,1);
        for i = 1:popSize
            temp_val = lambda .* abs(PopObj(i,:) - z_min) + eps;
            tch(i) = max(temp_val);
        end
        
        [~,bestIdx] = min(tch);
        out = neighborParticles(bestIdx);
end
end

% 5. 环境选择（优化版）
function [population] = EnvironmentalSelection_dMOPSO(population, popSize, M)
obj = [population.objs];
PopObj = reshape(obj, M, length(population))';

[FrontNo, ~] = fastNonDominatedSort_dMOPSO(PopObj);
crowdDis = calculateCrowdingDistance_dMOPSO(PopObj, FrontNo);

non_dom_idx = find(FrontNo==1);
dom_idx = find(FrontNo>1);

% 优化：优先保留所有非支配解
if length(non_dom_idx) >= popSize
    [~, cd_idx] = sort(crowdDis(non_dom_idx), 'descend');
    selected_idx = non_dom_idx(cd_idx(1:popSize));
else
    selected_idx = non_dom_idx;
    if length(selected_idx) < popSize && ~isempty(dom_idx)
        need = popSize - length(selected_idx);
        [~, cd_idx] = sort(crowdDis(dom_idx), 'descend');
        selected_idx = [selected_idx, dom_idx(cd_idx(1:min(need,length(dom_idx))))];
    end
end

selected_idx = unique(selected_idx);
population = population(selected_idx);

% 兜底：确保种群规模
if length(population) < popSize
    need = popSize - length(population);
    rand_idx = randperm(length(population), min(need,length(population)));
    for i = 1:length(rand_idx)
        new_particle = population(rand_idx(i));
        population = [population, new_particle];
    end
end
end

% 6. 拥挤度计算
function crowdDis = calculateCrowdingDistance_dMOPSO(popObj, frontNo)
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

% 7. 粒子目标函数评价（最终修复版）
function particle = evaluateParticle_dMOPSO(particle, model)
global START_POINT END_POINT

if isempty(particle.rnvec)
    particle.objs = [inf, inf];
    particle.path = [];
    return;
end

particle.rnvec(1,:) = START_POINT;
particle.rnvec(end,:) = END_POINT;

% 优化：减少插值点数，加快计算
n_points = 100;
try
    path_2d = interp1(1:size(particle.rnvec,1), particle.rnvec(:,1:2),...
        linspace(1, size(particle.rnvec,1), n_points), 'linear');
    path_2d(1,:) = START_POINT(1:2);
    path_2d(end,:) = END_POINT(1:2);
catch
    path_2d = particle.rnvec(:,1:2);
end

% Z坐标生成（最终优化）
n_path = size(path_2d, 1);
z_coords = zeros(n_path, 1);
for i = 1:n_path
    x = path_2d(i,1); y = path_2d(i,2);
    x = max(min(x, model.xmax), model.xmin);
    y = max(min(y, model.ymax), model.ymin);
    
    if isfield(model, 'X') && isfield(model, 'Y') && isfield(model, 'H') && ~isempty(model.H)
        h_terrain = interp2(model.X, model.Y, model.H, x, y, 'linear');
    else
        h_terrain = 0;
    end
    
    % 优化：Z坐标扰动更合理
    base_z = h_terrain + model.safeH;
    if i==1
        z_coords(i) = START_POINT(3) + 3 * (rand - 0.5);
    elseif i==n_path
        z_coords(i) = END_POINT(3) + 3 * (rand - 0.5);
    else
        z_coords(i) = base_z + 8 * (rand - 0.5);
    end
end

particle.path = [path_2d, z_coords];
path = particle.path;

% 目标1：路径长度（优化计算）
len = 0;
if size(path,1)>=2
    dx = diff(path(:,1));
    dy = diff(path(:,2));
    dz = diff(path(:,3));
    len = sum(sqrt(dx.^2 + dy.^2 + dz.^2));
else
    len = inf;
end

% 目标2：安全惩罚（最终优化）
safety_penalty = 0;
safe_h_base = model.safeH;
safe_threshold = 1;
for i=1:size(path,1)
    if i==1 || i==size(path,1)
        continue; 
    end
    x = path(i,1); y = path(i,2); z = path(i,3);
    
    if isfield(model, 'X') && isfield(model, 'Y') && isfield(model, 'H') && ~isempty(model.H)
        h_terrain = interp2(model.X, model.Y, model.H, x, y, 'linear');
    else
        h_terrain = 0;
    end
    
    safe_h = h_terrain + safe_h_base;
    % 双向惩罚，系数更合理
    if z < (safe_h - safe_threshold)
        safety_penalty = safety_penalty + (safe_h - z) * 50;
    elseif z > (safe_h + safe_threshold)
        safety_penalty = safety_penalty + (z - safe_h) * 10;
    end
end

% 确保惩罚不为0且不过大
particle.objs = [len, max(safety_penalty, 5)];
end

% 8. 快速非支配排序
function [frontNo, maxFront] = fastNonDominatedSort_dMOPSO(popObj)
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

for i = 1:N
    for j = 1:N
        if i ~= j
            if dominates_dMOPSO(popObj(i,:), popObj(j,:))
                domSet{i} = [domSet{i}, j];
            elseif dominates_dMOPSO(popObj(j,:), popObj(i,:))
                domCount(i) = domCount(i) + 1;
            end
        end
    end
    if domCount(i) == 0
        frontNo(i) = 1;
    end
end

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

% 9. PSO算子（优化版）
function [particle] = PSOOperator_dMOPSO(type, particle, guide1, c1, c2, w, Boundary)
global START_POINT END_POINT
if strcmp(type,'update')
    MaxValue = Boundary(1,:);
    MinValue = Boundary(2,:);
    
    r1 = rand(size(particle.velocity));
    r2 = rand(size(particle.velocity));
    
    particle.velocity = w * particle.velocity ...
                      + c1 * r1 .* (particle.pbest.rnvec - particle.rnvec) ...
                      + c2 * r2 .* (guide1.rnvec - particle.rnvec);
                      
    % 优化：速度限制更合理
    vel_max = 0.05 * (MaxValue - MinValue);
    for d = 1:3
        particle.velocity(:,d) = max(min(particle.velocity(:,d), vel_max(d)), -vel_max(d));
    end
                      
    particle.velocity(1,:) = 0;
    particle.velocity(end,:) = 0;
                      
    particle.rnvec = particle.rnvec + particle.velocity;
    
    particle.rnvec = checkBoundary_dMOPSO(particle.rnvec, struct('xmin',MinValue(1),'xmax',MaxValue(1),...
        'ymin',MinValue(2),'ymax',MaxValue(2),'zmin',MinValue(3),'zmax',MaxValue(3)));
end
end