% path_visualizer_dMOPSO.m: dMOPSO算法结果可视化工具（最终修复版）
function path_visualizer_dMOPSO(run_idx_input)
    if nargin < 1 || isempty(run_idx_input)
        run_idx_input = -1;
    end

    %% 1. 强制定义全局起终点
    global START_POINT END_POINT
    if ~exist('START_POINT', 'var') || isempty(START_POINT)
        START_POINT = [7, 44, 9];
    end
    if ~exist('END_POINT', 'var') || isempty(END_POINT)
        END_POINT = [191, 167, 40];
    end

    %% 2. 路径配置
    visualizer_path = fileparts(mfilename('fullpath'));
    cd(visualizer_path);

    res_root = fullfile(visualizer_path, 'Results_dMOPSO');
    if ~isfolder(res_root)
        error('未找到dMOPSO结果目录！请先运行dMOPSO.m生成结果，目录路径：%s', res_root);
    end

    %% 3. 地形文件加载
    dMOPSO_problem_path = fullfile(visualizer_path, 'problems');
    d_dmopso = dir(fullfile(dMOPSO_problem_path, '*.mat'));
    if isempty(d_dmopso)
        dMOPSO_problem_path = fullfile(visualizer_path, '../NSGA-II/problems');
        d_dmopso = dir(fullfile(dMOPSO_problem_path, '*.mat'));
        if isempty(d_dmopso)
            error('未找到地形文件！请将terrainStruct.mat放入：%s', dMOPSO_problem_path);
        end
    end
    load(fullfile(dMOPSO_problem_path, d_dmopso(1).name));
    model = terrainStruct;

    %% 4. 实验结果加载
    load(fullfile(res_root, 'final_hv.mat'), 'bestScores');
    runTimes = size(bestScores, 1);

    %% 5. 选择要可视化的运行次数
    if run_idx_input == -1 || run_idx_input > runTimes || run_idx_input < 1
        % 修复：处理HV全为0的情况
        hv_values = bestScores(:,3);
        if all(hv_values == 0)
            best_run_idx = 1;
            best_hv = 0;
            fprintf('所有Run的HV值均为0，自动选择第 1 次运行结果\n');
        else
            [best_hv, best_run_idx] = max(hv_values);
            fprintf('输入的Run次数无效，自动选择第 %d 次运行结果（HV值最高：%.4f）\n', best_run_idx, best_hv);
        end
    else
        best_run_idx = run_idx_input;
        best_hv = bestScores(best_run_idx, 3);
        fprintf('可视化第 %d 次运行结果（HV值：%.4f）\n', best_run_idx, best_hv);
    end

    res_run_dir = fullfile(res_root, sprintf('Run_%d', best_run_idx));
    if ~isfolder(res_run_dir)
        error('第 %d 次运行的结果目录不存在！', best_run_idx);
    end
    load(fullfile(res_run_dir, 'bp_1.mat'), 'dt_sv');
    load(fullfile(res_run_dir, 'gen_hv.mat'), 'gen_hv');
    load(fullfile(res_run_dir, 'population.mat'), 'population');

    %% 6. 提取路径与目标信息
    best_path = dt_sv.path;
    best_objs = dt_sv.objs;
    generations = length(gen_hv);
    
    obj = [population.objs];
    PopObj = reshape(obj, 2, length(population))';
    PopObj = PopObj(~isnan(sum(PopObj,2)) & ~isinf(sum(PopObj,2)), :);
    [FrontNo, ~] = fastNonDominatedSort_dMOPSO(PopObj);
    pareto_obj = PopObj(FrontNo==1, :);

    start_pt = START_POINT;
    end_pt   = END_POINT;
    if isempty(start_pt)
        start_pt = [7, 44, 9];
    end
    if isempty(end_pt)
        end_pt = [191, 167, 40];
    end

    %% 7. 可视化绘图
    figure('Position', [100, 100, 1400, 1000], 'Color', 'white');

    % ========== 子图1：3D地形+最优路径 ==========
    subplot(2,2,1);
    if isfield(model, 'X') && isfield(model, 'Y') && isfield(model, 'H') && ~isempty(model.H)
        surf(model.X, model.Y, model.H, 'CData', model.H, 'FaceAlpha', 0.7, 'EdgeColor', 'none'); 
        colormap(jet); 
        cbar = colorbar;
        set(cbar, 'FontSize', 9);
        hold on;
    else
        [x, y] = meshgrid(model.xmin:5:model.xmax, model.ymin:5:model.ymax);
        z = zeros(size(x));
        surf(x, y, z, 'CData', z, 'FaceAlpha', 0.5, 'EdgeColor', 'none'); 
        colormap(jet); 
        cbar = colorbar;
        set(cbar, 'FontSize', 9);
        hold on;
    end

    plot3(best_path(:,1), best_path(:,2), best_path(:,3), ...
        'r-', 'LineWidth', 3, 'Marker', 'o', 'MarkerSize', 5, 'MarkerFaceColor', 'r');
    plot3(start_pt(1), start_pt(2), start_pt(3), ...
        'go', 'MarkerSize', 12, 'MarkerFaceColor', 'g', 'DisplayName', '起点 [7, 44, 9]');
    plot3(end_pt(1), end_pt(2), end_pt(3), ...
        'ms', 'MarkerSize', 12, 'MarkerFaceColor', 'm', 'DisplayName', '终点 [191, 167, 40]');

    xlabel('X 坐标 (m)', 'FontSize', 10); 
    ylabel('Y 坐标 (m)', 'FontSize', 10); 
    zlabel('Z 坐标 (m)', 'FontSize', 10);
    title(sprintf('dMOPSO 最优路径（Run %d）\n路径长度：%.2f，安全惩罚：%.2f', ...
        best_run_idx, best_objs(1), best_objs(2)), 'FontSize', 11);
    grid on; axis equal; view(3); 
    legend('show', 'Location', 'best', 'FontSize', 9);
    lighting gouraud;

    % ========== 子图2：HV值收敛曲线（修复ylim报错） ==========
    subplot(2,2,2);
    plot(1:generations, gen_hv, 'b-', 'LineWidth', 2);
    hold on;
    hv_mean = mean(gen_hv);
    plot([1, generations], [hv_mean, hv_mean], 'r--', 'LineWidth', 1.5, 'DisplayName', 'HV均值');
    xlabel('迭代代数', 'FontSize', 10); 
    ylabel('超体积（HV）值', 'FontSize', 10);
    title('dMOPSO HV值收敛曲线', 'FontSize', 11);
    grid on; xlim([1, generations]);
    
    % 核心修复：ylim容错处理
    if all(gen_hv == 0)
        ylim([0, 100]); % 手动设置范围
    else
        ylim([min(gen_hv)*0.9, max(gen_hv)*1.1]);
    end
    legend('show', 'Location', 'best', 'FontSize', 9);

    % ========== 子图3：帕累托前沿 ==========
    subplot(2,2,3);
    if ~isempty(pareto_obj)
        scatter(pareto_obj(:,1), pareto_obj(:,2), 80, 'c', 'filled', 'DisplayName', '帕累托解');
        hold on;
        scatter(best_objs(1), best_objs(2), 100, 'r', '*', 'DisplayName', '最优解', 'LineWidth', 2);
    else
        scatter(best_objs(1), best_objs(2), 100, 'r', '*', 'DisplayName', '最优解', 'LineWidth', 2);
    end
    xlabel('目标1（路径长度，m）', 'FontSize', 10); 
    ylabel('目标2（安全惩罚）', 'FontSize', 10);
    title('dMOPSO 帕累托前沿与最优解', 'FontSize', 11);
    grid on; legend('show', 'Location', 'best', 'FontSize', 9);

    % ========== 子图4：多次运行HV值对比 ==========
    subplot(2,2,4);
    bar(1:runTimes, bestScores(:,3), 'FaceColor', [0.2,0.6,0.8], 'EdgeColor', 'none');
    hold on;
    plot(best_run_idx, best_hv, 'ro', 'MarkerSize', 12, 'MarkerFaceColor', 'r', 'DisplayName', '当前Run');
    plot(1:runTimes, ones(1,runTimes)*mean(bestScores(:,3)), 'k--', 'LineWidth', 1.5, 'DisplayName', '平均HV');
    xlabel('运行次数', 'FontSize', 10); 
    ylabel('HV 值', 'FontSize', 10);
    title(sprintf('%d次独立运行HV值对比（均值：%.4f）', runTimes, mean(bestScores(:,3))), 'FontSize', 11);
    grid on; xlim([0, runTimes+1]);
    xticks(1:runTimes);
    % 修复：HV值全为0时的y轴范围
    if all(bestScores(:,3) == 0)
        ylim([0, 100]);
    end
    legend('show', 'Location', 'best', 'FontSize', 9);

    %% 8. 高清图片保存
    save_path = fullfile(res_root, sprintf('dMOPSO_可视化结果_Run%d.png', best_run_idx));
    print(gcf, save_path, '-dpng', '-r300');
    fprintf('可视化结果已保存至：%s\n', save_path);

    %% 9. 3D路径细节图
    figure('Position', [200, 200, 1000, 800], 'Color', 'white');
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
    plot3(best_path(:,1), best_path(:,2), best_path(:,3), ...
        'r-', 'LineWidth', 3, 'Marker', 'o', 'MarkerSize', 4, 'MarkerFaceColor', 'r');
    scatter3(best_path(:,1), best_path(:,2), best_path(:,3), 50, best_path(:,3), 'filled');
    plot3(start_pt(1), start_pt(2), start_pt(3), ...
        'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g', 'DisplayName', '起点 [7, 44, 9]');
    plot3(end_pt(1), end_pt(2), end_pt(3), ...
        'ms', 'MarkerSize', 10, 'MarkerFaceColor', 'm', 'DisplayName', '终点 [191, 167, 40]');
    xlabel('X (m)', 'FontSize', 12); 
    ylabel('Y (m)', 'FontSize', 12); 
    zlabel('Z (m)', 'FontSize', 12);
    title('dMOPSO 无人机路径细节（颜色表示高程）', 'FontSize', 14);
    text(cbar.Position(1)+0.02, mean(cbar.Position(2:3)), '高程 (m)', 'Rotation', 90, 'FontSize', 10);
    grid on; axis equal; view(3); 
    legend('show', 'Location', 'best', 'FontSize', 11);
    lighting gouraud;

    save_path_detail = fullfile(res_root, sprintf('dMOPSO_路径细节_Run%d.png', best_run_idx));
    print(gcf, save_path_detail, '-dpng', '-r300');
    fprintf('路径细节图已保存至：%s\n', save_path_detail);
end

%% 辅助函数：快速非支配排序
function [FrontNo, MaxFNo] = fastNonDominatedSort_dMOPSO(PopObj)
    [N, M] = size(PopObj);
    if N == 0
        FrontNo = [];
        MaxFNo = 0;
        return;
    end
    FrontNo = zeros(1, N);
    MaxFNo = 0;
    Dominate = false(N);
    
    for i = 1:N
        for j = 1:N
            if i ~= j
                dom1 = all(PopObj(i,:) <= PopObj(j,:));
                dom2 = any(PopObj(i,:) < PopObj(j,:));
                Dominate(i,j) = dom1 && dom2;
            end
        end
    end
    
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