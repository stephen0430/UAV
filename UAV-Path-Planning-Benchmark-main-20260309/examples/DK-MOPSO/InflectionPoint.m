function [gbest] = InflectionPoint(type, population, varargin)
% InflectionPoint.m: 拐点引导（弱化引导，避免解坍缩）
switch type
    case 'init'
        M = varargin{1};
        obj = [population.objs];
        PopObj = reshape(obj, M, length(population))';
        
        % 非支配排序
        [~,FrontNo] = fastNonDominatedSort(PopObj);
        paretoFront = PopObj(FrontNo==1,:);
        
        % 初始化：随机选择Pareto前沿解，而非强制拐点
        if size(paretoFront,1) < 2
            gbest = population(randi(length(population)));
        else
            randIdx = randi(size(paretoFront,1));
            [~,idx] = ismember(paretoFront(randIdx,:),PopObj,'rows');
            if isempty(idx) || idx==0
                idx = randi(length(population));
            end
            gbest = population(idx);
        end
        
    case 'update'
        gbest = varargin{1};
        M = varargin{2};
        obj = [population.objs];
        PopObj = reshape(obj, M, length(population))';
        
        % 非支配排序
        [~,FrontNo] = fastNonDominatedSort(PopObj);
        paretoFront = PopObj(FrontNo==1,:);
        
        % 更新：50%概率用拐点，50%概率随机，保留多样性
        if size(paretoFront,1) < 2
            return;
        end
        
        if rand()>0.5 % 随机选择是否更新
            return;
        end
        
        % 计算拐点
        paretoNorm = (paretoFront - min(paretoFront,[],1)) ./ ...
            (max(paretoFront,[],1) - min(paretoFront,[],1) + eps);
        slope = diff(paretoNorm(:,2))./diff(paretoNorm(:,1));
        curvature = abs(diff(slope));
        
        if ~isempty(curvature)
            [~,inflectIdx] = max(curvature);
            inflectIdx = inflectIdx + 1;
            
            [~,idx] = ismember(paretoFront(inflectIdx,:),PopObj,'rows');
            if isempty(idx) || idx==0
                idx = randi(length(population));
            end
            newGbest = population(idx);
            
            % 宽松更新条件：仅当新解显著更优时更新
            if dominates(newGbest.objs, gbest.objs) && sum(newGbest.objs) < sum(gbest.objs)*0.95
                gbest = newGbest;
            end
        end
end
end