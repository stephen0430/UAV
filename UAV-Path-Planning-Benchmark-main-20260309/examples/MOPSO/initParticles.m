function [particles, archive] = initParticles(params, model)
% 初始化粒子群和外部档案
% 核心修复：强制粒子路径包含固定起终点
global START_POINT END_POINT

particles = struct();
for i = 1:params.popSize
    % 初始化控制点（仅中间点随机，起终点固定）
    rnvec_mid = rand(params.nVar, 3) .* (params.boundary(2,:) - params.boundary(1,:)) + params.boundary(1,:);
    % 拼接：起点 + 中间控制点 + 终点
    rnvec = [START_POINT; rnvec_mid; END_POINT];
    rnvec = checkBoundary(rnvec, model);
    
    % 初始化速度（仅中间点有速度，起终点速度为0）
    velocity_mid = rand(params.nVar, 3) * 2 - 1;
    velocity = [zeros(1,3); velocity_mid; zeros(1,3)];
    
    % 粒子结构体
    particles(i).rnvec = rnvec;       
    particles(i).velocity = velocity; 
    particles(i).pbest = rnvec;       
    particles(i).pbest_objs = [inf, inf]; 
    particles(i).objs = [inf, inf];  
    particles(i).path = [];           
end

% 评价初始粒子（强制起终点校验）
for i = 1:params.popSize
    particles(i) = evaluateParticle(particles(i), model);
    particles(i).pbest = particles(i).rnvec;
    particles(i).pbest_objs = particles(i).objs;
end

% 初始化外部档案
archive = environmentalSelection(particles, params.archiveSize, params.nObj);
end

% 辅助函数：边界检查
function rnvec = checkBoundary(rnvec, model)
rnvec(rnvec(:,1) < model.xmin, 1) = model.xmin;
rnvec(rnvec(:,1) > model.xmax, 1) = model.xmax;
rnvec(rnvec(:,2) < model.ymin, 2) = model.ymin;
rnvec(rnvec(:,2) > model.ymax, 2) = model.ymax;
rnvec(rnvec(:,3) < model.zmin, 3) = model.zmin;
rnvec(rnvec(:,3) > model.zmax, 3) = model.zmax;

% 强制起终点不被边界修改
global START_POINT END_POINT
rnvec(1,:) = START_POINT;
rnvec(end,:) = END_POINT;
end