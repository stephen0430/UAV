function path_visualizer_mopso(run_idx, terrain_path)
% 可视化MOPSO生成的UAV路径结果
% 核心修复：固定起终点显示、帕累托最优解标注、可视化细节优化
global START_POINT END_POINT

%% 1. 参数校验与默认值
if nargin < 1
    run_idx = 1;
end
if nargin < 2
    terrain_path = fullfile('../NSGA-II/problems', 'terrainStruct.mat');
end

% 检查文件
res_dir = fullfile('Results', sprintf('Run_%d', run_idx));
res_file = fullfile(res_dir, 'bp_1.mat');
archive_file = fullfile(res_dir, 'archive.mat');

if ~exist(res_file, 'file')
    error('运行%d最优解不存在：%s', run_idx, res_file);
end
if ~exist(terrain_path, 'file')
    error('地形文件不存在：%s', terrain_path);
end

%% 2. 加载数据
load(res_file, 'dt_sv');
uav_path = dt_sv.path; 
uav_objs = dt_sv.objs; 

% 重新计算路径长度（防止存储误差）
len_val = 0;
if size(uav_path,1)>=2
    for i=2:size(uav_path,1)
        len_val = len_val + norm(uav_path(i,:)-uav_path(i-1,:));
    end
end
penalty_val = uav_objs(2);

% 加载地形数据
load(terrain_path, 'terrainStruct');
model = terrainStruct;
x_grid = model.X;    
y_grid = model.Y;    
terrain_h = model.H; 
safeH = model.safeH; 

%% 3. 可视化设置
figure('Position', [100, 100, 1200, 800], 'Color', 'white');

% 子图1：三维路径 + 地形（核心修复：起终点标注）
subplot(2,2,1);
h_surf = surf(x_grid, y_grid, terrain_h, 'EdgeColor', 'none');
alpha(h_surf, 0.6); 
hold on;

% 绘制UAV路径
if size(uav_path,1)>=2
    plot3(uav_path(:,1), uav_path(:,2), uav_path(:,3), ...
          'r-', 'LineWidth', 2, 'DisplayName', 'UAV路径');
else
    plot3(uav_path(1,1), uav_path(1,2), uav_path(1,3), ...
          'ro', 'MarkerSize', 8, 'DisplayName', 'UAV单点');
end

% 安全高度面
h_safe = surf(x_grid, y_grid, terrain_h + safeH, 'EdgeColor', 'none', 'FaceColor', 'red');
alpha(h_safe, 0.2); 
% 固定起终点标注（核心修改）
plot3(START_POINT(1), START_POINT(2), START_POINT(3), ...
      'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g', 'DisplayName', '起点(7,44,9)');
plot3(END_POINT(1), END_POINT(2), END_POINT(3), ...
      'mo', 'MarkerSize', 10, 'MarkerFaceColor', 'm', 'DisplayName', '终点(191,167,40)');

xlabel('X坐标 (m)');
ylabel('Y坐标 (m)');
zlabel('Z坐标 (m)');
title(sprintf('Run_%d - UAV三维路径\n路径长度=%.2f m | 安全惩罚=%.2f', ...
              run_idx, len_val, penalty_val));
grid on;
legend('Location', 'best');
view(3); 
camlight; 
lighting gouraud;

% 子图2：X-Y平面投影
subplot(2,2,2);
contourf(x_grid, y_grid, terrain_h, 20, 'EdgeColor', 'none');
hold on;
if size(uav_path,1)>=2
    plot(uav_path(:,1), uav_path(:,2), 'r-', 'LineWidth', 2);
end
% 固定起终点
plot(START_POINT(1), START_POINT(2), 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
plot(END_POINT(1), END_POINT(2), 'mo', 'MarkerSize', 10, 'MarkerFaceColor', 'm');
xlabel('X坐标 (m)');
ylabel('Y坐标 (m)');
title('X-Y平面路径投影');
colorbar;
grid on;

% 子图3：路径高度变化
subplot(2,2,3);
path_terrain_h = interp2(x_grid, y_grid, terrain_h, uav_path(:,1), uav_path(:,2), 'linear');
plot(1:length(uav_path), uav_path(:,3), 'r-', 'LineWidth', 2, 'DisplayName', 'UAV高度');
hold on;
plot(1:length(uav_path), path_terrain_h, 'k-', 'LineWidth', 1, 'DisplayName', '地形高度');
plot(1:length(uav_path), path_terrain_h + safeH, 'b--', 'LineWidth', 1, 'DisplayName', '安全高度');
% 起终点高度标注
plot(1, START_POINT(3), 'go', 'MarkerSize', 8, 'MarkerFaceColor', 'g');
plot(length(uav_path), END_POINT(3), 'mo', 'MarkerSize', 8, 'MarkerFaceColor', 'm');
xlabel('路径点序号');
ylabel('高度 (m)');
title('路径高度变化');
legend('Location', 'best');
grid on;

% 子图4：帕累托前沿（核心修改：标注最优解）
subplot(2,2,4);
if exist(archive_file, 'file')
    load(archive_file, 'archive');
    all_objs = [archive.objs];
    all_objs = reshape(all_objs, 2, length(archive))';
    % 过滤无效0值
    all_objs(all_objs < 1e-6) = 1e-6;
    
    % 归一化后绘制帕累托前沿
    norm_len = (all_objs(:,1) - min(all_objs(:,1))) / (max(all_objs(:,1)) - min(all_objs(:,1)) + 1e-6);
    norm_penalty = (all_objs(:,2) - min(all_objs(:,2))) / (max(all_objs(:,2)) - min(all_objs(:,2)) + 1e-6);
    scatter(all_objs(:,1)/1000, all_objs(:,2)/1000, 50, 'b.', 'DisplayName', '帕累托解');
    hold on;
    
    % 标注最优解（核心修改：替换“当前解”为“最优解”）
    scatter(len_val/1000, penalty_val/1000, 100, 'ro', 'MarkerFaceColor', 'r', 'DisplayName', '帕累托最优解');
    xlabel('路径长度 (km)');
    ylabel('安全惩罚 (×10⁻³)');
    title(sprintf('帕累托前沿（Run_%d）', run_idx));
    legend('Location', 'best');
    grid on;
else
    text(0.5, 0.5, '归档文件不存在', 'HorizontalAlignment', 'center', 'FontSize', 12);
    xlabel('路径长度 (km)');
    ylabel('安全惩罚 (×10⁻³)');
    title(sprintf('目标值统计（Run_%d）', run_idx));
end

% 保存图片（高分辨率）
save_path = fullfile(res_dir, 'path_visualization.png');
print(gcf, save_path, '-dpng', '-r300');
fprintf('可视化结果已保存：%s\n', save_path);
end