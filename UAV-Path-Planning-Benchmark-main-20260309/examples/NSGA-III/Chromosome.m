classdef Chromosome < handle
    % Chromosome - UAV路径规划染色体类（三维路径）
    % 属性：存储路径节点、插值路径、目标值、约束违反度等
    
    properties
        rnvec;          % 路径节点坐标 [n×3]（x,y,z）
        path;           % B样条插值后的3D路径 [m×3]
        objs;           % 目标函数值 [路径总长, 平均高度]
        front;          % 非支配层
        vel;            % 速度（预留）
        CD;             % 拥挤度
        rank;           % 排名
        cons;           % 约束违反度
        dominationcount;% 被支配次数
        dominatedset;   % 支配的个体集合
        dominatedsetlength; % 支配集合长度
        highBound;      % 节点上界
        Qtable;         % Q表（预留）
        currentState;   % 当前状态（预留）
        reward;         % 奖励（预留）
    end
    
    methods
        function object = Chromosome(model)
            % 构造函数：初始化染色体属性
            if nargin == 0
                % 空构造函数
                object.rnvec = [];
                object.path = [];
                object.objs = [];
                object.front = [];
                object.vel = [];
                object.CD = [];
                object.rank = [];
                object.cons = [];
                object.dominationcount = [];
                object.dominatedset = [];
                object.dominatedsetlength = [];
                object.highBound = [];
                object.Qtable = [];
                object.currentState = [];
                object.reward = [];
                return;
            end
            
            dim = model.n;
            bound = model.xmax;
            object.highBound = zeros(1, dim);
            object.highBound(1) = model.xmin;
            for i = 2 : dim-1
                object.highBound(i) = i*bound/model.n; 
            end
            % 初始化三维节点（x,y,z）
            object.rnvec = zeros(dim, 3);
            object.rnvec(1,:) = model.start;  % 起点（含高度z）
            object.rnvec(model.n,:) = model.end;    % 终点（含高度z）
        end

        function object = initialize(object, model)
            % initialize - 路径节点初始化（三维）
            % 输入：model - 地形模型结构体
            % 输出：object - 初始化后的染色体对象
            
            % 1. 随机范围设置
            if model.ymax == 200
                varRange = [-10, 10]; 
            else
                varRange = [-3, 3];
            end
            bound = model.xmax;
            i = 2;
            max_iter = 10;
            iter_cnt = 0;
            
            % 2. 节点初始化（放宽递增约束）
            while i < model.n && iter_cnt < max_iter
                base_x = i*bound/model.n;
                base_y = i*bound/model.n;
                object.rnvec(i,1) = base_x + rand(1)*(varRange(2)-varRange(1))+varRange(1);
                object.rnvec(i,2) = base_y + rand(1)*(varRange(2)-varRange(1))+varRange(1);
                
                if object.rnvec(i,1) > object.rnvec(1,1) && object.rnvec(i,1) < object.rnvec(model.n,1) && ...
                   object.rnvec(i,2) > object.rnvec(1,2) && object.rnvec(i,2) < object.rnvec(model.n,2)
                    i = i + 1;
                end
                iter_cnt = iter_cnt + 1;
            end
            
            % 3. 兜底：强制填充均匀节点
            if i < model.n
                for j = i : model.n-1
                    object.rnvec(j,1) = j*bound/model.n;
                    object.rnvec(j,2) = j*bound/model.n;
                end
            end
            
            % 4. 边界裁剪
            object.rnvec(:,1) = max(min(object.rnvec(:,1), model.xmax), model.xmin);
            object.rnvec(:,2) = max(min(object.rnvec(:,2), model.ymax), model.ymin);
            
            % 5. 初始化z坐标（地形适配）
            for i = 1:model.n
                x_idx = max(1, min(floor(object.rnvec(i,1)), size(model.H,2)));
                y_idx = max(1, min(floor(object.rnvec(i,2)), size(model.H,1)));
                object.rnvec(i,3) = max(model.H(y_idx, x_idx) + model.safeH, model.safeH);
            end
            
            % 6. B样条插值生成光滑路径
            n_points = 100;
            z_heights = object.rnvec(:,3)'; 
            ctrl_pts_2d = [object.rnvec(:,1)';object.rnvec(:,2)'];
            object.path = testBspline(ctrl_pts_2d, model.xmax, n_points, z_heights)'; 
            
            % 7. 角度约束调整
            object = adjust_constraint_turning_angle(object, model);
        end
        
        function object = custom_cv(object, model)
            % custom_cv - 约束违反度计算（三维）
            const_viol = 0;
            path_len = size(object.path,1);
            for k = 2 : path_len-1 
                if k>3
                    % 水平转弯角度约束（70度）
                    L1 = sqrt((object.path(k,1)-object.path(k-1,1))^2 + ...
                              (object.path(k,2)-object.path(k-1,2))^2);
                    L2 = sqrt((object.path(k-1,1)-object.path(k-2,1))^2 + ...
                              (object.path(k-1,2)-object.path(k-2,2))^2);
                    L3 = sqrt((object.path(k,1)-object.path(k-2,1))^2 + ...
                              (object.path(k,2)-object.path(k-2,2))^2);
                    if L1>0 && L2>0
                        alpha = 180 - acosd((L1^2+L2^2-L3^2)/(2*L1*L2)); % 转弯角 = 180° - 夹角
                        if alpha < 70
                            const_viol = const_viol + abs(alpha-70)*0.1;
                        end
                    end
                    % x/y边界裁剪
                    object.path(k,1) = max(min(object.path(k,1),model.xmax),model.xmin);
                    object.path(k,2) = max(min(object.path(k,2),model.ymax),model.ymin);
                end
                % 垂直转弯角度约束（65度）
                L4 = sqrt((object.path(k,1)-object.path(k-1,1))^2 + ...
                          (object.path(k,2)-object.path(k-1,2))^2); 
                if L4>0
                    beta = atand(abs(object.path(k,3)-object.path(k-1,3))/L4); 
                    if beta > 65
                        const_viol = const_viol + abs(beta-65)*0.1;
                    end
                end
                % z轴高度约束
                object.path(k,3) = max(object.path(k,3), model.safeH);
            end
            object.cons = const_viol;
        end
    
        function object = get_cv(object, model)            
            % get_cv - 约束违反度计算（备用）
            cv = 0;
            object.path(1,3) = model.start(3);
            path_len = size(object.path,1);
            for i = 2 : path_len-1                 
                if i>3
                    % 水平角度约束
                    L1 = sqrt((object.path(i,1)-object.path(i-1,1))^2 + ...
                              (object.path(i,2)-object.path(i-1,2))^2);
                    L2 = sqrt((object.path(i-1,1)-object.path(i-2,1))^2 + ...
                              (object.path(i-1,2)-object.path(i-2,2))^2);
                    L3 = sqrt((object.path(i,1)-object.path(i-2,1))^2 + ...
                              (object.path(i,2)-object.path(i-2,2))^2);
                    if L1>0 && L2>0
                        alpha = acosd((L1^2+L2^2-L3^2)/(2*L1*L2));
                        if alpha < 70
                            cv = cv + abs(alpha-70)*0.1;
                        end
                    end
                    % 边界裁剪
                    object.path(i,1) = max(min(object.path(i,1),model.xmax),model.xmin);
                    object.path(i,2) = max(min(object.path(i,2),model.ymax),model.ymin);
                    object.path(i,3) = max(min(object.path(i,3),model.zmax),model.safeH);
                end
                % 垂直角度约束
                L4 = sqrt((object.path(i,1)-object.path(i-1,1))^2 + ...
                          (object.path(i,2)-object.path(i-1,2))^2); 
                if L4>0
                    beta = atand(abs(object.path(i,3)-object.path(i-1,3))/L4); 
                    if beta > 65
                        cv = cv + abs(beta-65)*0.1;
                    end
                end
                % 地形高度适配
                x_idx = max(1, min(floor(object.path(i,1)), size(model.H,2)));
                y_idx = max(1, min(floor(object.path(i,2)), size(model.H,1)));
                if model.xmax == 20
                    h_val = model.H(min(y_idx*10, size(model.H,1)), min(x_idx*10, size(model.H,2)));
                else
                    h_val = model.H(y_idx, x_idx);
                end
                object.path(i,3) = max(h_val + model.safeH, model.safeH);
            end
            object.path(end,3) = model.end(3);
            object.cons = cv;
        end
                
        function object = adjust_constraint_turning_angle(object, model)
            % adjust_constraint_turning_angle - 三维路径角度约束调整
            max_angle_iter = 10;
            path_len = size(object.path,1);
            
            % 起点约束
            object.path(1,3) = max(model.H(1,1), model.safeH);
            object.path(1,1) = model.start(1);
            object.path(1,2) = model.start(2);
            
            % 角度调整范围
            if model.ymax == 200
                varRange = [-1,3];
            else
                varRange = [-1,1];
            end
            
            % 遍历路径点调整角度
            for i = 2 : path_len-1
                object.path = Evolve.check_boundary(object.path,i,model);
                
                % 水平角度约束调整
                angle_iter = 0;
                while i > 3 && check_constraint_horizontal_turning_angle(object,i) ~= 0 && angle_iter < max_angle_iter
                    if rand(1) < 0.5
                        object.path(i,2) = object.path(i-1,2) + rand*(varRange(2)-varRange(1))+varRange(1);
                    else
                        object.path(i,1) = object.path(i-1,1) + rand*(varRange(2)-varRange(1))+varRange(1);                                                                        
                    end
                    object.path = Evolve.check_boundary(object.path,i,model);
                    angle_iter = angle_iter + 1;
                end
                
                % 高度计算
                x_idx = max(1, min(floor(object.path(i,1)), size(model.H,2)));
                y_idx = max(1, min(floor(object.path(i,2)), size(model.H,1)));
                if model.xmax == 20
                    h_val = model.H(min(y_idx*10, size(model.H,1)), min(x_idx*10, size(model.H,2)));
                else
                    h_val = model.H(y_idx, x_idx);
                end
                object.path(i,3) = max(h_val + model.safeH, model.safeH);
                
                % 垂直角度约束调整
                angle_iter = 0;
                while check_constraint_vertical_turning_angle(object,i) ~= 0 && angle_iter < max_angle_iter
                    if object.path(i,3) < object.path(i-1,3)
                        object.path(i,3) = object.path(i,3) + rand*(object.path(i-1,3)-object.path(i,3))*0.3;
                    else
                        object.path(i,3) = max(object.path(i,3) - rand*(object.path(i,3)-object.path(i-1,3))*0.3, model.safeH);
                    end
                    angle_iter = angle_iter + 1;
                end
            end
            
            % 终点约束
            object.path(end,3) = model.end(3);
            object.path(end,1) = model.end(1);
            object.path(end,2) = model.end(2);
        end
        
        function flag = check_constraint_horizontal_turning_angle(object, i)
            % check_constraint_horizontal_turning_angle - 水平转弯角度检查
            flag = 0;
            L1 = sqrt((object.path(i,1)-object.path(i-1,1))^2 + ...
                      (object.path(i,2)-object.path(i-1,2))^2);
            L2 = sqrt((object.path(i-1,1)-object.path(i-2,1))^2 + ...
                      (object.path(i-1,2)-object.path(i-2,2))^2);
            L3 = sqrt((object.path(i,1)-object.path(i-2,1))^2 + ...
                      (object.path(i,2)-object.path(i-2,2))^2);
            if L1>0 && L2>0
                alpha = acosd((L1^2+L2^2-L3^2)/(2*L1*L2));
                if alpha < 70
                    flag = 1;
                end
            end
        end

        function flag = check_constraint_vertical_turning_angle(object, i)
            % check_constraint_vertical_turning_angle - 垂直转弯角度检查
            flag = 0;
            L1 = sqrt((object.path(i,1)-object.path(i-1,1))^2 + ...
                      (object.path(i,2)-object.path(i-1,2))^2); 
            if L1>0
                beta = atand(abs(object.path(i,3)-object.path(i-1,3))/L1); 
                if beta > 65
                    flag = 1;
                end
            end
        end
        
        function object = evaluate(object)
            % evaluate - 目标函数计算（三维路径总长+平均高度）
            x_all = object.path(:,1);
            y_all = object.path(:,2);
            z_all = object.path(:,3);
            N = size(x_all,1); 
            J1 = 0;
            for i = 1:N-1
                % 三维欧氏距离计算路径总长
                diff = [x_all(i+1) - x_all(i); 
                        y_all(i+1) - y_all(i); 
                        z_all(i+1) - z_all(i)];
                J1 = J1 + norm(diff);
            end
            J2 = sum(z_all)/ length(z_all); % 平均高度
            object.objs = [J1, J2];
        end
    end    
end