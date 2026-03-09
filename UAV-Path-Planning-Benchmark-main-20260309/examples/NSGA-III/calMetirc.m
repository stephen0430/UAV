function [Score] = calMetirc(MetricIndex, PopObj, problemIndex)
% calMetirc - 多目标优化指标计算（HV超体积/PD间距）
% 输入：
%   MetricIndex - 指标类型（1=HV超体积，2=PD间距）
%   PopObj      - 种群目标值矩阵 [N×M]
%   problemIndex - 问题索引（用于设置HV参考点）
% 输出：
%   Score       - 计算得到的指标值

    % 鲁棒性处理：空输入/少量个体直接返回0
    if isempty(PopObj) || size(PopObj,1) < 2
        Score = 0;
        return;
    end

    if MetricIndex == 1
        % HV超体积计算（设置参考点）
        if problemIndex == 1
            a = [4000, 4000];    % 问题1参考点
        elseif problemIndex == 2
            a = [50, 10];        % 问题2参考点
        else
            a = [4000, 4000];    % 默认参考点
        end
        % 调用HV计算函数（需确保HV.m存在）
        try
            Score = HV(PopObj, a);
        catch
            Score = 0;  % 函数缺失时兜底
        end
    else
        % PD间距计算
        try
            Score = PD(PopObj);
        catch
            Score = 0;  % 函数缺失时兜底
        end
    end
end