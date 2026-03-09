% path_visualizer_dkmopso.m: DK-MOPSO 路径可视化工具（最终修复版）
% 调用方式：
% 1. path_visualizer_dkmopso();        % 自动选HV最高的Run
% 2. path_visualizer_dkmopso(3);       % 可视化第3次Run的结果
function path_visualizer_dkmopso(run_idx_input)
    % 处理输入参数（无参数时自动选最优）
    if nargin < 1 || isempty(run_idx_input)
        run_idx_input = -1; % 标记为自动选择
    end

    %% 1. 强制定义全局起终点（核心修复：避免空值）
    global START_POINT END_POINT
    if ~exist('START_POINT', 'var') || isempty(START_POINT)
        START_POINT = [7, 44, 9];    % 硬编码兜底，确保不为空
    end
    if ~exist('END_POINT', 'var') || isempty(END_POINT)
        END_POINT = [191, 167, 40];  % 硬编码兜底
    end

    %% 2. 路径配置与结果加载
    % 获取脚本所在路径
    visualizer_path = fileparts(mfilename('fullpath'));
    cd(visualizer_path);

    % 结果根目录（与DKMOPSO.m对应）
    res_root = fullfile(visualizer_path, 'Results');
    if ~isfolder(res_root)
        error('未找到结果目录！请先运行DKMOPSO.m生成结果，目录路径：%s', res_root);
    end

    % 加载地形文件（与DKMOPSO.m共用）
    dk_problem_path = fullfile(visualizer_path, 'problems');
    d_dk = dir(fullfile(dk_problem_path, '*.mat'));
    if isempty(d_dk)
        % 尝试NSGA-II目录
        dk_problem_path = fullfile(visualizer_path, '../NSGA-II/problems');
        d_dk = dir(fullfile(dk_problem_path, '*.mat'));
        if isempty(d_dk)
            error('未找到地形文件！请将terrainStruct.mat放入：%s', dk_problem_path);
        end
    end
    load(fullfile(dk_problem_path, d_dk(1).name));
    model = terrainStruct;

    % 加载汇总结果
    load(fullfile(res_root, 'final_hv.mat'), 'bestScores');
    runTimes = size(bestScores, 1);

    %% 3. 选择要可视化的运行次数
    if run_idx_input == -1 || run_idx_input > runTimes || run_idx_input < 1
        % 自动选HV最高的Run
        [best_hv, best_run_idx] = max(bestScores(:,3));
        fprintf('输入的Run次数无效，自动选择第 %d 次运行结果（HV值最高：%.4f）\n', best_run_idx, best_hv);
        best_run_idx = best_run_idx;
    else
        % 使用用户指定的Run次数
        best_run_idx = run_idx_input;
        best_hv = bestScores(best_run_idx, 3);
        fprintf('可视化第 %d 次运行结果（HV值：%.4f）\n', best_run_idx, best_hv);
    end

    % 加载该次运行的详细结果
    res_run_dir = fullfile(res_root, sprintf('Run_%d', best_run_idx));
    if ~isfolder(res_run_dir)
        error('第 %d 次运行的结果目录不存在！', best_run_idx);
    end
    load(fullfile(res_run_dir, 'bp_1.mat'), 'dt_sv');
    load(fullfile(res_run_dir, 'gen_hv.mat'), 'gen_hv');
    load(fullfile(res_run_dir, 'population.mat'), 'population');

    %% 4. 提取路径与目标信息
    best_path = dt_sv.path;          % 最优路径坐标
    best_objs = dt_sv.objs;          % 最优目标函数值
    generations = length(gen_hv);    % 迭代代数

    % 提取所有非支配解的目标值（用于帕累托前沿）
    obj = [population.objs];
    PopObj = reshape(obj, 2, length(population))';
    % 过滤无效值（NaN/Inf），避免排序报错
    PopObj = PopObj(~isnan(sum(PopObj,2)) & ~isinf(sum(PopObj,2)), :);
    [FrontNo, ~] = fastNonDominatedSort(PopObj);
    pareto_obj = PopObj(FrontNo==1, :);

    % 硬编码起终点（双重保障，彻底解决空值问题）
    start_pt = START_POINT;  % [7, 44, 9]
    end_pt   = END_POINT;    % [191, 167, 40]
    % 最终兜底：如果仍为空，直接赋值
    if isempty(start_pt)
        start_pt = [7, 44, 9];
    end
    if isempty(end_pt)
        end_pt = [191, 167, 40];
    end

    %% 5. 可视化绘图（分4个子图，修复3D地形显示 + 起终点标注）
    figure('Position', [100, 100, 1400, 1000], 'Color', 'white');

    % ========== 子图1：3D地形+最优路径（核心修复起终点标注） ==========
    subplot(2,2,1);
    % 绘制真实地形网格（优先使用model中的高程数据）
    if isfield(model, 'X') && isfield(model, 'Y') && isfield(model, 'H') && ~isempty(model.H)
        % 绘制彩色地形（按高程着色）
        surf(model.X, model.Y, model.H, 'CData', model.H, 'FaceAlpha', 0.7, 'EdgeColor', 'none'); 
        colormap(jet); 
        cbar = colorbar;
        set(cbar, 'FontSize', 9); % 兼容旧版本，不直接设置Label
        hold on;
    else
        % 兜底：绘制带高程渐变的平面
        [x, y] = meshgrid(model.xmin:5:model.xmax, model.ymin:5:model.ymax);
        z = zeros(size(x));
        surf(x, y, z, 'CData', z, 'FaceAlpha', 0.5, 'EdgeColor', 'none'); 
        colormap(jet); 
        cbar = colorbar;
        set(cbar, 'FontSize', 9);
        hold on;
    end

    % 绘制无人机路径（加粗+醒目颜色）
    plot3(best_path(:,1), best_path(:,2), best_path(:,3), ...
        'r-', 'LineWidth', 3, 'Marker', 'o', 'MarkerSize', 5, 'MarkerFaceColor', 'r');
    % 标记起点和终点（使用兜底后的坐标，绝对不会空）
    plot3(start_pt(1), start_pt(2), start_pt(3), ...
        'go', 'MarkerSize', 12, 'MarkerFaceColor', 'g', 'DisplayName', '起点 [7, 44, 9]');
    plot3(end_pt(1), end_pt(2), end_pt(3), ...
        'ms', 'MarkerSize', 12, 'MarkerFaceColor', 'm', 'DisplayName', '终点 [191, 167, 40]');

    xlabel('X 坐标 (m)', 'FontSize', 10); 
    ylabel('Y 坐标 (m)', 'FontSize', 10); 
    zlabel('Z 坐标 (m)', 'FontSize', 10);
    title(sprintf('DK-MOPSO 最优路径（Run %d）\n目标1（路径长度）：%.2f，目标2（安全惩罚）：%.2f', ...
        best_run_idx, best_objs(1), best_objs(2)), 'FontSize', 11);
    grid on; axis equal; view(3); 
    legend('show', 'Location', 'best', 'FontSize', 9);
    lighting gouraud; % 开启光照，增强3D效果

    % ========== 子图2：HV值收敛曲线（优化显示） ==========
    subplot(2,2,2);
    plot(1:generations, gen_hv, 'b-', 'LineWidth', 2);
    hold on;
    % 绘制HV均值线
    hv_mean = mean(gen_hv);
    plot([1, generations], [hv_mean, hv_mean], 'r--', 'LineWidth', 1.5, 'DisplayName', 'HV均值');
    xlabel('迭代代数', 'FontSize', 10); 
    ylabel('超体积（HV）值', 'FontSize', 10);
    title('HV值收敛曲线', 'FontSize', 11);
    grid on; xlim([1, generations]);
    ylim([min(gen_hv)*0.9, max(gen_hv)*1.1]); % 优化Y轴范围
    legend('show', 'Location', 'best', 'FontSize', 9);

    % ========== 子图3：帕累托前沿（修复：只画散点，不连线） ==========
    subplot(2,2,3);
    if ~isempty(pareto_obj)
        % 只画帕累托前沿散点，不连线
        scatter(pareto_obj(:,1), pareto_obj(:,2), 80, 'c', 'filled', 'DisplayName', '帕累托解');
        hold on;
        % 标记最优解
        scatter(best_objs(1), best_objs(2), 100, 'r', '*', 'DisplayName', '最优解', 'LineWidth', 2);
    else
        scatter(best_objs(1), best_objs(2), 100, 'r', '*', 'DisplayName', '最优解', 'LineWidth', 2);
    end
    xlabel('目标1（路径长度，m）', 'FontSize', 10); 
    ylabel('目标2（安全惩罚）', 'FontSize', 10);
    title('帕累托前沿与最优解', 'FontSize', 11);
    grid on; legend('show', 'Location', 'best', 'FontSize', 9);

    % ========== 子图4：多次运行HV值对比（优化显示） ==========
    subplot(2,2,4);
    bar(1:runTimes, bestScores(:,3), 'FaceColor', [0.2,0.6,0.8], 'EdgeColor', 'none');
    hold on;
    % 标记当前可视化的Run
    plot(best_run_idx, best_hv, 'ro', 'MarkerSize', 12, 'MarkerFaceColor', 'r', 'DisplayName', '当前Run');
    % 绘制HV均值线
    plot(1:runTimes, ones(1,runTimes)*mean(bestScores(:,3)), 'k--', 'LineWidth', 1.5, 'DisplayName', '平均HV');
    xlabel('运行次数', 'FontSize', 10); 
    ylabel('HV 值', 'FontSize', 10);
    title(sprintf('%d次独立运行HV值对比（均值：%.4f）', runTimes, mean(bestScores(:,3))), 'FontSize', 11);
    grid on; xlim([0, runTimes+1]);
    xticks(1:runTimes);
    legend('show', 'Location', 'best', 'FontSize', 9);

    %% 6. 保存图片（高清）
    save_path = fullfile(res_root, sprintf('DKMOPSO_可视化结果_Run%d.png', best_run_idx));
    print(gcf, save_path, '-dpng', '-r300'); % 300dpi高清保存
    fprintf('可视化结果已保存至：%s\n', save_path);

    %% 7. 额外：单独的3D路径细节图（修复ColorBar报错）
    figure('Position', [200, 200, 1000, 800], 'Color', 'white');
    % 绘制地形背景
    if isfield(model, 'X') && isfield(model, 'Y') && isfield(model, 'H') && ~isempty(model.H)
        surf(model.X, model.Y, model.H, 'CData', model.H, 'FaceAlpha', 0.5, 'EdgeColor', 'none'); 
        colormap(jet); 
        cbar = colorbar;
        set(cbar, 'FontSize', 10);
        hold on;
    else
        [x, y] = meshgrid(model.xmin:5:model.xmax, model.ymin:5:model.ymax);
        z = zeros(size(x));
        surf(x, y, z, 'CData', z, 'FaceAlpha', 0.3, 'EdgeColor', 'none'); 
        colormap(jet); 
        cbar = colorbar;
        set(cbar, 'FontSize', 10);
        hold on;
    end
    % 绘制路径细节（按高程着色）
    plot3(best_path(:,1), best_path(:,2), best_path(:,3), ...
        'r-', 'LineWidth', 3, 'Marker', 'o', 'MarkerSize', 4, 'MarkerFaceColor', 'r');
    % 标记路径点（颜色表示高程）
    scatter3(best_path(:,1), best_path(:,2), best_path(:,3), 50, best_path(:,3), 'filled');
    % 标记起终点（使用兜底后的坐标）
    plot3(start_pt(1), start_pt(2), start_pt(3), ...
        'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g', 'DisplayName', '起点 [7, 44, 9]');
    plot3(end_pt(1), end_pt(2), end_pt(3), ...
        'ms', 'MarkerSize', 10, 'MarkerFaceColor', 'm', 'DisplayName', '终点 [191, 167, 40]');
    xlabel('X (m)', 'FontSize', 12); 
    ylabel('Y (m)', 'FontSize', 12); 
    zlabel('Z (m)', 'FontSize', 12);
    title('无人机路径细节（颜色表示高程）', 'FontSize', 14);
    % 兼容旧版本：不直接设置Label，改用title或text
    text(cbar.Position(1)+0.02, mean(cbar.Position(2:3)), '高程 (m)', 'Rotation', 90, 'FontSize', 10);
    grid on; axis equal; view(3); 
    legend('show', 'Location', 'best', 'FontSize', 11);
    lighting gouraud;

    % 保存细节图
    save_path_detail = fullfile(res_root, sprintf('DKMOPSO_路径细节_Run%d.png', best_run_idx));
    print(gcf, save_path_detail, '-dpng', '-r300');
    fprintf('路径细节图已保存至：%s\n', save_path_detail);
end

%% 辅助函数：快速非支配排序（修复逻辑运算错误）
function [FrontNo, MaxFNo] = fastNonDominatedSort(PopObj)
    [N, M] = size(PopObj);
    if N == 0
        FrontNo = [];
        MaxFNo = 0;
        return;
    end
    FrontNo = zeros(1, N);
    MaxFNo = 0;
    Dominate = false(N);
    
    % 逐行计算支配关系，避免数组维度不匹配
    for i = 1:N
        for j = 1:N
            if i ~= j
                % 确保逻辑运算结果为标量
                dom1 = all(PopObj(i,:) <= PopObj(j,:));
                dom2 = any(PopObj(i,:) < PopObj(j,:));
                Dominate(i,j) = dom1 && dom2;
            end
        end
    end
    
    % 非支配排序（拆分逻辑运算，确保标量判断）
    while true
        MaxFNo = MaxFNo + 1;
        CurrentFront = [];
        for i = 1:N
            if FrontNo(i) == 0
                cond1 = FrontNo == MaxFNo - 1;
                cond2 = Dominate(:,i) & cond1;
                cond3 = any(cond2);
                if ~cond3
                    CurrentFront = [CurrentFront, i];
                end
            end
        end
        if isempty(CurrentFront)
            MaxFNo = MaxFNo - 1;
            break;
        end
        FrontNo(CurrentFront) = MaxFNo;
    end
end