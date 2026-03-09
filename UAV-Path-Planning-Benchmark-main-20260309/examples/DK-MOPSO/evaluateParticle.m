function particle = evaluateParticle(particle, model)
% evaluateParticle.m: UAV路径粒子评价（路径长度+安全惩罚）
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

% 1. 生成二维路径（B样条插值）
try
    xy_ctrl = [particle.rnvec(:,1)'; particle.rnvec(:,2)'];
    if exist('testBspline','file')
        path_2d = testBspline(xy_ctrl, model.xmax)';
    else
        % 降级：线性插值
        n_points = 200;
        path_2d = interp1(1:size(particle.rnvec,1), particle.rnvec(:,1:2),...
            linspace(1, size(particle.rnvec,1), n_points), 'linear');
    end
    path_2d(1,:) = START_POINT(1:2);
    path_2d(end,:) = END_POINT(1:2);
catch
    n_points = 200;
    path_2d = interp1(1:size(particle.rnvec,1), particle.rnvec(:,1:2),...
        linspace(1, size(particle.rnvec,1), n_points), 'linear');
    path_2d(1,:) = START_POINT(1:2);
    path_2d(end,:) = END_POINT(1:2);
end

% 2. 生成Z坐标（地形高度+安全高度）
n_path = size(path_2d, 1);
z_coords = zeros(n_path, 1);
for i = 1:n_path
    x = path_2d(i,1); y = path_2d(i,2);
    x = max(min(x, model.xmax), model.xmin);
    y = max(min(y, model.ymax), model.ymin);
    
    % 地形高度插值
    if isfield(model, 'X') && isfield(model, 'Y') && isfield(model, 'H')
        h_terrain = interp2(model.X, model.Y, model.H, x, y, 'linear');
    else
        h_terrain = 0;
    end
    
    % 强制起终点Z值
    if i==1
        z_coords(i) = START_POINT(3);
    elseif i==n_path
        z_coords(i) = END_POINT(3);
    else
        z_coords(i) = h_terrain + model.safeH + randn()*0.1;
    end
end

% 3. 拼接三维路径
particle.path = [path_2d, z_coords];
path = particle.path;

% 4. 计算目标1：路径长度
len = 0;
if size(path,1)>=2
    for i=2:size(path,1)
        len = len + norm(path(i,:)-path(i-1,:));
    end
else
    len = inf;
end

% 5. 计算目标2：安全惩罚
safety_penalty = 0;
for i=1:size(path,1)
    if i==1 || i==size(path,1)
        continue; % 跳过起终点
    end
    x = path(i,1); y = path(i,2); z = path(i,3);
    h_terrain = interp2(model.X, model.Y, model.H, x, y, 'linear');
    safe_h = h_terrain + model.safeH;
    if z < safe_h
        safety_penalty = safety_penalty + (safe_h - z)^2 * 100;
    end
end

% 赋值目标值
particle.objs = [len, max(safety_penalty, 1e-6)];
end