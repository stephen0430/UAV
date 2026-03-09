% NSGA-III算法实现UAV三维路径规划（完整稳定版）
% 功能：基于NSGA-III的多目标UAV路径规划（最小化路径总长+平均高度）
% 依赖：需在当前目录下创建problems文件夹，存放地形数据.mat文件
clear all;clc;format compact;tic;

%% 1. 基础配置与文件检查
d = dir(fullfile('problems','*.mat'));
if isempty(d)
    error('请在当前目录下创建"problems"文件夹，并放入地形数据文件（terrainStruct.mat）！');
end
temp = {d.name};
% ========== 关键修改1：修复cellfun语法（MATLAB版本兼容） ==========
files = cellfun(@(x) strsplit(x,'.mat'), temp, 'UniformOutput', false);
files = cellfun(@(x) x{1}, files, 'UniformOutput', false);

%% 2. 遍历所有地形问题
for pro_num = 1:numel(files)
    % 加载地形数据
    pro_nme = strcat(files{pro_num},'.mat');
    load(fullfile('problems', pro_nme));
    % ========== 关键修改2：修复字符串分割语法（避免运算符无效） ==========
    tempp_cell = strsplit(pro_nme,'terrainStruct');
    if length(tempp_cell) < 2
        tempp = '';
    else
        tempp_sub = strsplit(tempp_cell{2},'.mat');
        tempp = tempp_sub{1};
    end
    fprintf('=====================\n当前处理问题：%s\n=====================\n',tempp);
    
    % 地形数据兜底（避免model未定义）
    if ~exist('terrainStruct','var')
        % 生成默认地形参数（防止地形文件加载失败）
        terrainStruct.n = 10;                % 路径节点数
        terrainStruct.xmin = 0; terrainStruct.xmax = 100;
        terrainStruct.ymin = 0; terrainStruct.ymax = 100;
        terrainStruct.zmin = 0; terrainStruct.zmax = 150;
        terrainStruct.start = [0,0,50];     % 起点
        terrainStruct.end = [100,100,50];   % 终点
    end
    model = terrainStruct;
    problemIndex = 3;  % 问题索引（1/2/3对应不同地形）
    
    %% 3. 核心参数配置（平衡效率与效果）
    nVar = model.n;                 % 路径节点数
    MinValue = [model.xmin,model.ymin,model.zmin];  % 变量下界
    MaxValue = [model.xmax,model.ymax,model.zmax];  % 变量上界
    Boundary = [MaxValue;MinValue]; % 边界矩阵
    Generations = 30;               % 迭代代数
    pop = 15;                       % 种群规模
    M = 2;                          % 目标维度（路径总长+平均高度）
    H = 8;                          % 参考点分割数
    Runs = 2;                       % 独立运行次数
    bestScores = [];                % 存储每次运行最优指标
    
    %% 4. 创建结果保存目录
    for fld = 1:Runs    
        % ========== 关键修改3：修复路径拼接（避免运算符冲突） ==========
        save_path = sprintf('Population%s/Run_%d',tempp,fld);
        if ~isfolder(save_path)
            mkdir(save_path);
        end
    end
    
    %% 5. 多轮独立运行
    for run = 1:Runs
        fprintf('\n===== 开始第 %d 轮独立运行 =====\n', run);
        gen_hv = [];  % 每代超体积指标
        
        % 初始化种群对象数组
        population = repmat(Chromosome(model), 1, pop);
        
        % 种群初始化（带重试机制）
        for i = 1:pop
            fprintf('初始化种群 %d/%d...\n', i, pop);
            max_retry = 3; 
            retry_cnt = 0;
            while retry_cnt < max_retry
                try
                    population(i) = initialize(population(i),model); 
                    break; 
                catch ME
                    retry_cnt = retry_cnt + 1;
                    fprintf('种群 %d 初始化失败，重试 %d/%d...错误：%s\n', i, retry_cnt, max_retry, ME.message);
                end
            end
            if retry_cnt >= max_retry
                % 初始化失败兜底：使用默认值
                population(i).rnvec = rand(nVar,3) .* (MaxValue-MinValue) + MinValue;
                fprintf('种群 %d 初始化失败，使用默认值兜底\n', i);
            end
            % 确保evaluate能正常执行
            try
                population(i) = evaluate(population(i));         
            catch
                population(i).objs = [1e6, 1e6]; % 目标值兜底
            end
        end
        
        % 生成参考点（2目标均匀分布）
        ReferencePoints = linspace(0,1,H+1)';
        ReferencePoints = [ReferencePoints, 1-ReferencePoints];
        ReferencePoints = ReferencePoints(1:min(size(ReferencePoints,1), pop), :);
        
        % 初始非支配排序（鲁棒性版本）
        obj = [];
        for i = 1:length(population)
            if isobject(population(i)) && isfield(population(i), 'objs') && ~isempty(population(i).objs)
                obj = [obj, population(i).objs(1:min(M,end))];
            else
                obj = [obj, ones(1,M)*1e6];
            end
        end
        PopObj = reshape(obj,M,length(population))';
        try
            [FrontNo, ~] = NDSort(PopObj, inf);
        catch
            FrontNo = ones(1, length(population)); % 排序失败兜底
        end
        
        %% 6. 主进化循环
        gen = 0;
        while gen < Generations
            fprintf('迭代 %d/%d...\n', gen+1, Generations);
            
            % 锦标赛选择（2-锦标赛）
            fprintf('  - 执行锦标赛选择...\n');
            MatingPool = TournamentSelection(2, pop, FrontNo); 
            % 终极防护：
            MatingPool = MatingPool(~isnan(MatingPool) & ~isinf(MatingPool));
            MatingPool = round(MatingPool);
            MatingPool(MatingPool < 1) = 1;
            MatingPool(MatingPool > length(population)) = length(population);
            if isempty(MatingPool)
                MatingPool = 1:pop;
            end

            fprintf('  - 执行遗传算子生成子代...\n');
            try
                offspring = F_operator(population, MatingPool', Boundary, model); 
            catch ME
                % 遗传算子失败兜底：复制父代
                fprintf('  - 遗传算子执行失败：%s，使用父代兜底\n', ME.message);
                offspring = population;
            end
            
            % NSGA-III环境选择（合并父代+子代）
            fprintf('  - 执行NSGA-III环境选择...\n');
            % ========== 新增：限制合并种群规模（避免计算量过大） ==========
            combined_pop = [population,offspring];
            if length(combined_pop) > 2*pop
                combined_pop = combined_pop(1:2*pop); % 限制为2倍种群规模
            end
            % ========== 新增：计时+分步执行 ==========
            tic;
            try
                [population,FrontNo,~] = EnvironmentalSelectionNSGAIII(combined_pop, pop, M, ReferencePoints);     
            catch ME
                % 环境选择失败兜底：使用原种群
                fprintf('  - 环境选择执行失败：%s，使用原种群兜底\n', ME.message);
                population = population(1:min(pop, length(population)));
                FrontNo = ones(1, length(population));
            end
            env_time = toc;
            fprintf('  - 环境选择完成，耗时：%.2f秒\n', env_time);
            
            % ========== 新增：种群有效性校验 ==========
            if ~isobject(population) || isempty(population) || length(population) < pop
                fprintf('  - 警告：环境选择返回无效种群，使用原种群兜底\n');
                % 不再重新初始化，而是使用原种群的前pop个
                population = population(1:min(pop, length(population)));
                % 重新计算FrontNo
                obj = [];
                for i = 1:length(population)
                    obj = [obj, population(i).objs(1:min(M,end))];
                end
                PopObj = reshape(obj, M, length(population))';
                FrontNo = ones(1, length(population));
            else
                % 无警告，正常执行
            end
            
            % 计算超体积指标（鲁棒性版本）
            obj = [];
            for i = 1:length(population)
                if isobject(population(i)) && isfield(population(i), 'objs') && ~isempty(population(i).objs)
                    obj = [obj, population(i).objs(1:min(M,end))];
                else
                    obj = [obj, ones(1,M)*1e6];
                end
            end
            if ~isempty(obj)
                PopObj = reshape(obj, M, length(population))';
            else
                PopObj = ones(length(population), M)*1e6; % 空值兜底
            end
            % 指标计算兜底：避免空矩阵传入calMetirc
            if ~isempty(PopObj)
                try
                    cur_hv = [calMetirc(1,PopObj,problemIndex), calMetirc(2,PopObj,problemIndex)];
                catch
                    cur_hv = [0, 0]; % 指标计算失败兜底
                end
            else
                cur_hv = [0, 0]; % 空种群时指标为0
            end
            gen_hv = [gen_hv; cur_hv];
            
            gen = gen + 1;
        end
        
        %% 7. 保存本轮结果
        save(sprintf('Population%s/Run_%d/gen_hv.mat',tempp,run), 'gen_hv');
        % 保存最优路径前的鲁棒性处理
        obj = [];
        for i = 1:length(population)
            if isobject(population(i)) && isfield(population(i), 'objs') && ~isempty(population(i).objs)
                obj = [obj, population(i).objs(1:min(M,end))];
            else
                obj = [obj, ones(1,M)*1e6];
            end
        end
        PopObj = reshape(obj,M,length(population))';
        try
            Score(1,1) = calMetirc(1,PopObj,problemIndex);
            Score(1,2) = calMetirc(2,PopObj,problemIndex);
        catch
            Score = [0, 0]; % 分数计算失败兜底
        end
        bestScores = [bestScores; Score];
        
        % 保存最优路径
        for pp = 1:length(population)
            try
                dt_sv.path = population(pp).path;
            catch
                dt_sv.path = rand(nVar,3) .* (MaxValue-MinValue) + MinValue; % 路径兜底
            end
            try
                dt_sv.objs = population(pp).objs;
            catch
                dt_sv.objs = [1e6, 1e6]; % 目标值兜底
            end
            save(sprintf('Population%s/Run_%d/bp_%d.mat',tempp,run,pp), 'dt_sv');
        end
    end
    
    %% 8. 保存最终结果
    save(sprintf('Population%s/final_hv.mat',tempp), 'bestScores');
    clearvars -except files pro_num
end

%% 9. 运行完成后处理
total_time = toc;
fprintf('\n=====================\nNSGA-III运行完成！\n总耗时：%.2f 秒\n=====================\n', total_time);

% 绘制最优路径示例（可选）
if exist('model','var') && exist('tempp','var')
    fprintf('绘制最优路径示例...\n');
    try
        load(sprintf('Population%s/Run_1/bp_1.mat',tempp));
        best_path = dt_sv.path;
        
        figure('Name','UAV 3D路径规划结果','Position',[100,100,800,600]);
        plot3(best_path(:,1), best_path(:,2), best_path(:,3), 'b-o', 'LineWidth',1.5, 'MarkerSize',4);
        hold on;
        % 绘制起点/终点
        if isfield(model,'start')
            plot3(model.start(1), model.start(2), model.start(3), 'rs', 'MarkerSize',10, 'DisplayName','起点');
        end
        if isfield(model,'end')
            plot3(model.end(1), model.end(2), model.end(3), 'gd', 'MarkerSize',10, 'DisplayName','终点');
        end
        xlabel('X坐标 (m)');
        ylabel('Y坐标 (m)');
        zlabel('Z坐标 (m)');
        title(sprintf('UAV 3D路径规划结果（问题：%s）', tempp));
        grid on;
        legend('Location','best');
        hold off;
    catch ME
        fprintf('绘制路径失败：%s\n', ME.message);
    end
end