function particles = updateParticles(particles, archive, params, model)
% 更新粒子速度和位置
% 核心修复：强制起终点速度为0、个体最优更新逻辑优化
global START_POINT END_POINT

popSize = params.popSize;
nVar = params.nVar;

for i = 1:popSize
    % 选择全局最优
    if ~isempty(archive)
        gbest_idx = randi(length(archive));
        gbest = archive(gbest_idx).rnvec;
    else
        gbest = particles(i).rnvec;
    end
    
    % 更新速度（仅中间点更新，起终点速度强制为0）
    r1 = rand(size(particles(i).rnvec,1), 3);
    r2 = rand(size(particles(i).rnvec,1), 3);
    particles(i).velocity = params.w * particles(i).velocity ...
        + params.c1 * r1 .* (particles(i).pbest - particles(i).rnvec) ...
        + params.c2 * r2 .* (gbest - particles(i).rnvec);
    % 强制起终点速度为0
    particles(i).velocity(1,:) = 0;
    particles(i).velocity(end,:) = 0;
    
    % 更新位置
    particles(i).rnvec = particles(i).rnvec + particles(i).velocity;
    particles(i).rnvec = checkBoundary(particles(i).rnvec, model);
    
    % 更新个体最优（支配关系判断）
    new_particle = evaluateParticle(particles(i), model);
    new_objs = new_particle.objs;
    
    if dominates(new_objs, particles(i).pbest_objs)
        particles(i).pbest = particles(i).rnvec;
        particles(i).pbest_objs = new_objs;
    elseif ~dominates(particles(i).pbest_objs, new_objs)
        if rand < 0.5
            particles(i).pbest = particles(i).rnvec;
            particles(i).pbest_objs = new_objs;
        end
    end
end
end

% 支配判断
function flag = dominates(obj1, obj2)
flag = all(obj1 <= obj2) && any(obj1 < obj2);
end

% 边界检查（强制起终点）
function rnvec = checkBoundary(rnvec, model)
global START_POINT END_POINT
rnvec(rnvec(:,1) < model.xmin, 1) = model.xmin;
rnvec(rnvec(:,1) > model.xmax, 1) = model.xmax;
rnvec(rnvec(:,2) < model.ymin, 2) = model.ymin;
rnvec(rnvec(:,2) > model.ymax, 2) = model.ymax;
rnvec(rnvec(:,3) < model.zmin, 3) = model.zmin;
rnvec(rnvec(:,3) > model.zmax, 3) = model.zmax;

% 强制起终点不被修改
rnvec(1,:) = START_POINT;
rnvec(end,:) = END_POINT;
end