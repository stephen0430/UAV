% 标准MOPSO算法（适配UAV路径规划基准库）
% 核心修复：固定起终点、最优解筛选、迭代逻辑优化
clear all; clc; format compact; tic;

%% 1. 固定起终点配置（核心修改）
global START_POINT END_POINT
START_POINT = [7, 44, 9];    % 固定起点 (X,Y,Z)
END_POINT = [191, 167, 40];  % 固定终点 (X,Y,Z)

%% 2. 加载问题配置
mopso_path = fileparts(mfilename('fullpath'));
cd(mopso_path);

% 加载地形数据
nsga2_path = fullfile(mopso_path, '../NSGA-II');
problem_path = fullfile(nsga2_path, 'problems');
d = dir(fullfile(problem_path, '*.mat')); 
if isempty(d)
    error('请先运行Problem Generation/City_nofly.m生成terrainStruct.mat，并复制到%s', problem_path);
end
pro_nme = d(1).name;
load(fullfile(problem_path, pro_nme));
model = terrainStruct;

% 覆盖地形默认起终点
model.start = START_POINT';
model.end = END_POINT';

%% 3. 算法参数配置
params = struct();
params.popSize = 50;          % 粒子群规模
params.maxGen = 80;          % 最大迭代次数
params.w = 0.729;             % 惯性权重
params.c1 = 1.49445;          % 个体学习因子
params.c2 = 1.49445;          % 全局学习因子
params.w_min = 0.4;           % 惯性权重最小值
params.w_max = 0.9;           % 惯性权重最大值
params.archiveSize = 100;     % 外部档案最大规模
params.runs = 3;             % 独立运行次数

% UAV路径规划约束
params.boundary = [model.xmin, model.ymin, model.zmin; ...
                   model.xmax, model.ymax, model.zmax]; 
params.nVar = model.n;        % 路径控制点数量（不含起终点）
params.nObj = 2;              % 目标数（路径长度+安全惩罚）

%% 4. 多轮运行主循环
if ~isfolder('Results')
    mkdir('Results');
end

for run = 1:params.runs
    fprintf('==================== Run %d/%d ====================\n', run, params.runs);
    
    res_dir = fullfile('Results', sprintf('Run_%d', run));
    if ~isfolder(res_dir)
        mkdir(res_dir);
    end
    
    %% 4.1 初始化粒子群（强制起终点）
    [particles, archive] = initParticles(params, model);
    
    %% 4.2 迭代优化
    gen_hv = [];
    addpath(nsga2_path);
    
    for gen = 1:params.maxGen
        % 动态调整惯性权重（线性递减）
        params.w = params.w_max - (params.w_max - params.w_min) * gen / params.maxGen;
        
        % 更新粒子位置和速度
        particles = updateParticles(particles, archive, params, model);
        
        % 评价新粒子（强制起终点校验）
        for i = 1:params.popSize
            particles(i) = evaluateParticle(particles(i), model);
        end
        
        % 更新外部档案
        archive = environmentalSelection([archive, particles], params.archiveSize, params.nObj);
        
        % 计算HV指标
        if ~isempty(archive)
            popObj = [archive.objs];
            popObj = reshape(popObj, params.nObj, length(archive))';
            hv = calMetirc(1, popObj, 3); 
            gen_hv = [gen_hv; hv];
        else
            gen_hv = [gen_hv; 0];
        end
        
        % 打印进度
        if mod(gen, 10) == 0
            fprintf('Gen %d | HV = %.4f | Archive Size = %d\n', gen, gen_hv(end), length(archive));
        end
    end
    
    rmpath(nsga2_path);
    
    %% 4.3 筛选最优解（核心修改：帕累托最优解筛选）
    if ~isempty(archive)
        % 提取归档目标值
        all_objs = [archive.objs];
        all_objs = reshape(all_objs, params.nObj, length(archive))';
        
        % 筛选帕累托最优解（第一前沿）
        [FrontNo, ~] = fastNonDominatedSort(all_objs);
        best_front_idx = find(FrontNo == 1);
        best_archive = archive(best_front_idx);
        
        % 选择最优解：路径长度最短 + 惩罚最小（多目标折中）
        best_objs = [best_archive.objs];
        best_objs = reshape(best_objs, params.nObj, length(best_archive))';
        % 归一化目标值（消除量纲）
        norm_len = (best_objs(:,1) - min(best_objs(:,1))) / (max(best_objs(:,1)) - min(best_objs(:,1)) + 1e-6);
        norm_penalty = (best_objs(:,2) - min(best_objs(:,2))) / (max(best_objs(:,2)) - min(best_objs(:,2)) + 1e-6);
        combined_score = norm_len + norm_penalty; % 综合得分（越小越优）
        [~, best_idx] = min(combined_score);
        
        % 保存最优解
        dt_sv.path = best_archive(best_idx).path;
        dt_sv.objs = best_archive(best_idx).objs;
        save(fullfile(res_dir, 'bp_1.mat'), 'dt_sv');
        % 保存完整归档
        save(fullfile(res_dir, 'archive.mat'), 'archive');
        save(fullfile(res_dir, 'gen_hv.mat'), 'gen_hv');
        
        fprintf('Run %d 最优解：路径长度=%.2f | 安全惩罚=%.2f\n', run, dt_sv.objs(1), dt_sv.objs(2));
    else
        save(fullfile(res_dir, 'archive.mat'), 'archive');
        save(fullfile(res_dir, 'gen_hv.mat'), 'gen_hv');
        fprintf('Run %d 无有效归档解\n', run);
    end
end

fprintf('所有运行完成！总耗时：%.2f 秒\n', toc);

% 可视化最优运行结果（选Run_1）
path_visualizer_mopso(1);