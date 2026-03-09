% UAV路径规划结果可视化工具
% 功能：1. 单路径3D展示 2. 多路径对比 3. 关键指标标注 4. 地形轮廓参考
clear; clc; close all;

%% ===================== 配置参数 =====================
result_path = 'Population/Run_1/';  % 结果文件路径
best_path_idx = 1;                  % 要展示的最优路径编号（1~15）
show_multi_paths = true;            % 是否展示多路径对比（前5个）
show_terrain_outline = true;        % 是否展示地形轮廓参考
terrain_z_range = [0, 150];         % 地形Z轴范围（适配你的model参数）

%% ===================== 加载数据 =====================
% 加载最优路径
load(fullfile(result_path, sprintf('bp_%d.mat', best_path_idx)));
best_path = dt_sv.path;
best_objs = dt_sv.objs;

% 加载多路径（用于对比）
multi_paths = {};
if show_multi_paths
    for i = 1:min(5, 15)  % 最多展示前5条路径
        try
            load(fullfile(result_path, sprintf('bp_%d.mat', i)));
            multi_paths{i} = dt_sv.path;
        catch
            continue;
        end
    end
end

% 加载地形参数（若存在）
model = [];
if exist('terrainStruct.mat', 'file')
    load('terrainStruct.mat');
    if isfield(terrainStruct, 'start'), model.start = terrainStruct.start; end
    if isfield(terrainStruct, 'end'), model.end = terrainStruct.end; end
    if isfield(terrainStruct, 'zmin'), terrain_z_range(1) = terrainStruct.zmin; end
    if isfield(terrainStruct, 'zmax'), terrain_z_range(2) = terrainStruct.zmax; end
end

%% ===================== 计算关键指标 =====================
% 路径总长
path_length = 0;
for i = 2:size(best_path, 1)
    path_length = path_length + norm(best_path(i,:) - best_path(i-1,:));
end
% 平均高度
avg_height = mean(best_path(:,3));
% 最大/最小高度
max_height = max(best_path(:,3));
min_height = min(best_path(:,3));

%% ===================== 绘制3D路径图 =====================
figure('Name','UAV 3D路径规划结果','Position',[100, 100, 1200, 800]);
set(gcf, 'Color','white');

% 1. 绘制多路径对比（半透明）
if show_multi_paths && ~isempty(multi_paths)
    colors = lines(length(multi_paths));  % 生成配色
    for i = 1:length(multi_paths)
        if ~isempty(multi_paths{i})
            plot3(multi_paths{i}(:,1), multi_paths{i}(:,2), multi_paths{i}(:,3), ...
                'Color', [colors(i,:), 0.3], 'LineWidth', 1, 'DisplayName', sprintf('路径%d', i));
            hold on;
        end
    end
end

% 2. 绘制最优路径（高亮）
plot3(best_path(:,1), best_path(:,2), best_path(:,3), ...
    'b-o', 'LineWidth', 2, 'MarkerSize', 6, ...
    'MarkerFaceColor', [0,0.5,1], 'DisplayName', '最优路径');
hold on;

% 3. 绘制起点/终点
if ~isempty(model)
    if isfield(model, 'start')
        plot3(model.start(1), model.start(2), model.start(3), ...
            'rs', 'MarkerSize', 12, 'MarkerFaceColor','r', 'DisplayName','起点');
    end
    if isfield(model, 'end')
        plot3(model.end(1), model.end(2), model.end(3), ...
            'gd', 'MarkerSize', 12, 'MarkerFaceColor','g', 'DisplayName','终点');
    end
end

% 4. 绘制地形轮廓参考（XY平面）
if show_terrain_outline
    % 绘制地面基准面
    [X,Y] = meshgrid(min(best_path(:,1)):5:max(best_path(:,1)), ...
                     min(best_path(:,2)):5:max(best_path(:,2)));
    Z = ones(size(X)) * terrain_z_range(1);
    surf(X,Y,Z, 'FaceColor', [0.8,0.8,0.8], 'EdgeColor','none', 'FaceAlpha',0.2);
    hold on;
end

%% ===================== 图表美化 =====================
% 坐标轴设置
xlabel('X 坐标 (m)', 'FontSize', 12, 'FontWeight','bold');
ylabel('Y 坐标 (m)', 'FontSize', 12, 'FontWeight','bold');
zlabel('Z 坐标 (m)', 'FontSize', 12, 'FontWeight','bold');
zlim(terrain_z_range);
grid on; grid minor;
alpha(0.8);  % 透明度

% 标题（包含关键指标）
title({
    sprintf('UAV 3D路径规划结果 (Run_1 - 最优路径%d)', best_path_idx);
    sprintf('路径总长: %.2fm | 平均高度: %.2fm | 最大高度: %.2fm', path_length, avg_height, max_height)
}, 'FontSize', 14, 'FontWeight','bold');

% 图例
legend('Location','best', 'FontSize', 10);

% 视角调整
view(45, 30);  % 45°水平视角，30°仰角
camlight right;  % 右侧补光
lighting gouraud;  % 平滑光照

%% ===================== 输出关键指标 =====================
fprintf('\n===================== 路径关键指标 =====================\n');
fprintf('最优路径编号：%d\n', best_path_idx);
fprintf('路径总长：%.2f 米\n', path_length);
fprintf('平均高度：%.2f 米\n', avg_height);
fprintf('最大高度：%.2f 米\n', max_height);
fprintf('最小高度：%.2f 米\n', min_height);
fprintf('目标函数值（总长/高度）：[%.2f, %.2f]\n', best_objs(1), best_objs(2));
fprintf('========================================================\n');

%% ===================== 可选：2D投影图 =====================
figure('Name','UAV路径2D投影','Position',[200, 200, 1000, 600]);
set(gcf, 'Color','white');

% XY平面投影
subplot(2,1,1);
if show_multi_paths
    for i = 1:length(multi_paths)
        plot(multi_paths{i}(:,1), multi_paths{i}(:,2), 'Color', [colors(i,:), 0.3], 'LineWidth', 1);
        hold on;
    end
end
plot(best_path(:,1), best_path(:,2), 'b-o', 'LineWidth', 2, 'MarkerSize', 5);
if ~isempty(model)
    plot(model.start(1), model.start(2), 'rs', 'MarkerSize', 10);
    plot(model.end(1), model.end(2), 'gd', 'MarkerSize', 10);
end
xlabel('X (m)'); ylabel('Y (m)');
title('XY平面路径投影');
grid on; legend('最优路径','起点','终点');

% XZ高度剖面
subplot(2,1,2);
if show_multi_paths
    for i = 1:length(multi_paths)
        plot(multi_paths{i}(:,1), multi_paths{i}(:,3), 'Color', [colors(i,:), 0.3], 'LineWidth', 1);
        hold on;
    end
end
plot(best_path(:,1), best_path(:,3), 'r-o', 'LineWidth', 2, 'MarkerSize', 5);
xlabel('X (m)'); ylabel('Z (m)');
title('XZ平面高度剖面');
grid on; ylim(terrain_z_range);