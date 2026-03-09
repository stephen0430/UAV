function [particle] = PSOOperator(type, particle, guide1, guide2, c1, c2, w, Boundary)
% PSOOperator.m: PSO速度/位置更新算子（增强探索性）
global START_POINT END_POINT
if strcmp(type,'update')
    MaxValue = Boundary(1,:);
    MinValue = Boundary(2,:);
    
    % 速度更新（弱化拐点引导，增加随机项）
    r1 = rand(size(particle.velocity));
    r2 = rand(size(particle.velocity));
    r3 = rand(size(particle.velocity)); % 随机探索项
    
    particle.velocity = w * particle.velocity ...
                      + c1 * r1 .* (particle.pbest.rnvec - particle.rnvec) ...
                      + c2 * r2 .* (guide1.rnvec - particle.rnvec) ...
                      + 0.2 * r3 .* (guide2.rnvec - particle.rnvec) ... % 弱化拐点引导
                      + 0.1 * (rand(size(particle.velocity)) - 0.5); % 随机探索
                      
    % 速度限制（避免过快收敛）
    vel_max = 0.1 * (MaxValue - MinValue);
    for d = 1:3
        particle.velocity(:,d) = max(min(particle.velocity(:,d), vel_max(d)), -vel_max(d));
    end
                      
    % 强制起终点速度为0
    particle.velocity(1,:) = 0;
    particle.velocity(end,:) = 0;
                      
    % 位置更新
    particle.rnvec = particle.rnvec + particle.velocity;
    
    % 边界限制
    particle.rnvec = checkBoundary(particle.rnvec, struct('xmin',MinValue(1),'xmax',MaxValue(1),...
        'ymin',MinValue(2),'ymax',MaxValue(2),'zmin',MinValue(3),'zmax',MaxValue(3)));
end

% 边界检查辅助函数
function rnvec = checkBoundary(rnvec, model)
rnvec(rnvec(:,1)<model.xmin,1) = model.xmin;
rnvec(rnvec(:,1)>model.xmax,1) = model.xmax;
rnvec(rnvec(:,2)<model.ymin,2) = model.ymin;
rnvec(rnvec(:,2)>model.ymax,2) = model.ymax;
rnvec(rnvec(:,3)<model.zmin,3) = model.zmin;
rnvec(rnvec(:,3)>model.zmax,3) = model.zmax;
rnvec(1,:) = START_POINT;
rnvec(end,:) = END_POINT;
end
end