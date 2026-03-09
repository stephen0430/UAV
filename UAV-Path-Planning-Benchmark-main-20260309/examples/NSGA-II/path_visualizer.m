clear all;clc;

% ========== 1. 基础配置（无需修改） ==========
terrainSize = 200; % 地形尺寸，与算法一致
target_run = 1; % 选择要可视化的Run（可改为2、3...）

% ========== 2. 路径配置（已适配Population文件夹） ==========
% 切换到NSGA-II目录（确保路径正确）
nsga2_path = 'C:\Users\19948\Desktop\UAV-Path-Planning-Benchmark-main\examples\NSGA-II';
cd(nsga2_path);

% 加载地形数据（确保problems下有terrainStruct.mat）
terrain_data = load('problems/terrainStruct.mat');
model = terrain_data.terrainStruct;

% ========== 3. 自动查找Run文件夹下的路径文件 ==========
% 拼接Run文件夹路径
run_folder = sprintf('Population/Run_%d', target_run);
% 查找该Run下的所有bp_*.mat文件
bp_files = dir(fullfile(run_folder, 'bp_*.mat'));

% 空值校验（避免randi报错）
if isempty(bp_files)
    error('Run_%d文件夹下未找到bp_*.mat文件，请检查：\n%s', target_run, run_folder);
end

% 随机选择一个路径文件（或固定选第一个）
file_count = length(bp_files);
if file_count == 1
    selected_idx = 1;
else
    selected_idx = randi([1, file_count], 1); % 随机选一个
end

% 加载选中的路径数据
bp_file_path = fullfile(run_folder, bp_files(selected_idx).name);
bp_data = load(bp_file_path);
uav_path = bp_data.dt_sv.path; % UAV路径坐标（x,y,z）

% ========== 4. 可视化地形+UAV路径 ==========
% 提取地形高度矩阵和坐标网格
terrain_height = model.H;
X = model.X;
Y = model.Y;

% 创建绘图窗口
figure('Color','white','Position',[100,100,1000,800]);
% 绘制地形曲面
surf(X, Y, terrain_height);
shading interp; % 平滑着色
colormap(jet); % 配色方案
colorbar; % 高度色标

% 设置坐标轴标签和标题
xlabel('X Coordinate (m)','FontSize',12);
ylabel('Y Coordinate (m)','FontSize',12);
zlabel('Height (m)','FontSize',12);
title(sprintf('UAV Path Planning Result (Run %d)', target_run),'FontSize',14,'FontWeight','bold');

% 叠加绘制UAV路径
hold on;
plot3(uav_path(:,1), uav_path(:,2), uav_path(:,3), ...
      'r-', 'LineWidth', 2, 'Marker', 'o', 'MarkerSize', 4, 'MarkerFaceColor','r');

% 添加图例
legend('Terrain Height','UAV Path','Location','best','FontSize',10);

% 视角调整（可选）
view(45, 30); % 45°水平视角，30°垂直视角
grid on;
hold off;