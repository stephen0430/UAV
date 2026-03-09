function particle = evaluateParticle(particle, model)
% 粒子评价：生成路径+计算双目标
% 核心修复：强制起终点、路径长度精确计算、安全惩罚优化
global START_POINT END_POINT

% 容错
if isempty(particle.rnvec)
    particle.objs = [inf, inf];
    particle.path = [];
    return;
end

% 1. 强制起终点校验
if ~isequal(particle.rnvec(1,:), START_POINT) || ~isequal(particle.rnvec(end,:), END_POINT)
    particle.rnvec(1,:) = START_POINT;
    particle.rnvec(end,:) = END_POINT;
end

% 2. 生成二维路径（B样条插值，强制包含起终点）
try
    % 提取x/y控制点（起终点+中间点）
    xy_ctrl = [particle.rnvec(:,1)'; particle.rnvec(:,2)'];
    % 调用testBspline生成二维路径（确保输出N×2矩阵）
    path_2d = testBspline(xy_ctrl, model.xmax)';
    % 强制path_2d为N×2矩阵，过滤无效列
    if size(path_2d,2) > 2
        path_2d = path_2d(:,1:2);
    elseif size(path_2d,2) < 2
        error('二维路径维度错误，需N×2矩阵');
    end
    % 强制路径起点=START_POINT(1:2)，终点=END_POINT(1:2)
    path_2d(1,:) = START_POINT(1:2);
    path_2d(end,:) = END_POINT(1:2);
catch
    % 降级：线性插值生成固定点数的二维路径（避免B样条失败）
    n_points = 200; % 固定插值点数
    path_2d = interp1(1:size(particle.rnvec,1), particle.rnvec(:,1:2), ...
                       linspace(1, size(particle.rnvec,1), n_points), 'linear');
    % 强制起终点
    path_2d(1,:) = START_POINT(1:2);
    path_2d(end,:) = END_POINT(1:2);
end

% 3. 生成Z坐标（结合地形高度+安全高度，强制起终点Z值）
n_path = size(path_2d, 1); % 获取二维路径行数
z_coords = zeros(n_path, 1); % 初始化Z坐标

% 逐点计算Z坐标（地形高度+安全高度）
for i = 1:n_path
    x = path_2d(i,1);
    y = path_2d(i,2);
    
    % 地形高度插值（防止越界）
    x = max(min(x, model.xmax), model.xmin);
    y = max(min(y, model.ymax), model.ymin);
    
    % 适配地形网格的插值
    if isfield(model, 'X') && isfield(model, 'Y') && isfield(model, 'H')
        h_terrain = interp2(model.X, model.Y, model.H, x, y, 'linear');
    else
        h_terrain = 0; % 兜底：无地形数据时默认0
    end
    
    % 强制起终点Z值
    if i == 1
        z_coords(i,1) = START_POINT(3);
    elseif i == n_path
        z_coords(i,1) = END_POINT(3);
    else
        % Z坐标 = 地形高度 + 安全高度（避免高度为0）
        z_coords(i,1) = h_terrain + model.safeH + randn()*0.1;
    end
end

% 4. 维度校验+拼接三维路径
if size(path_2d,1) ~= size(z_coords,1)
    error('路径维度不匹配：path_2d=%d行，z_coords=%d行', size(path_2d,1), size(z_coords,1));
end
particle.path = [path_2d, z_coords];
path = particle.path;

% 5. 计算目标1：路径长度（精确累加欧式距离）
len = 0;
if size(path,1) >= 2 % 至少2个点才计算长度
    for i = 2:size(path,1)
        seg_len = norm(path(i,:) - path(i-1,:));
        len = len + seg_len;
    end
else
    len = inf; % 单点路径设为无穷大（无效解）
end

% 6. 计算目标2：安全高度惩罚（仅惩罚低于安全高度的点）
safety_penalty = 0;
for i = 1:size(path,1)
    x = path(i,1);
    y = path(i,2);
    z = path(i,3);
    
    % 跳过起终点（强制固定高度，不惩罚）
    if i == 1 || i == size(path,1)
        continue;
    end
    
    % 重新获取地形高度
    h_terrain = interp2(model.X, model.Y, model.H, x, y, 'linear');
    safe_h = h_terrain + model.safeH;
    
    % 低于安全高度则计算惩罚（平方惩罚放大违规）
    if z < safe_h
        safety_penalty = safety_penalty + (safe_h - z)^2 * 100;
    end
end

% 赋值目标值（确保非0、非负）
particle.objs = [len, max(safety_penalty, 1e-6)];
end