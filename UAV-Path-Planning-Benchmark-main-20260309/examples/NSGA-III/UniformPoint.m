function [Points, Weights] = UniformPoint(N, M)
% UniformPoint - 生成均匀分布的参考点（NSGA-III核心）
% 输入：
%   N - 参考点数量
%   M - 目标数
% 输出：
%   Points - M维参考点矩阵 [N×M]
%   Weights - 参考点权重 [N×1]

    if M == 2
        % 2目标：线性生成均匀参考点
        nPoints = max(N, 2);
        Points = linspace(0, 1, nPoints)';
        Points = [Points, 1 - Points];
    else
        % 多目标：Simplex-Lattice法
        H = 1;
        while nchoosek(H + M, M - 1) < N
            H = H + 1;
        end
        nPoints = nchoosek(H + M - 1, M - 1);
        Points = nchoosek(1:H+M-1, M-1) - repmat(0:M-2, nPoints, 1) - 1;
        Points = [zeros(nPoints, 1), Points, H*ones(nPoints, 1)] - [Points, H*ones(nPoints, 1), zeros(nPoints, 1)];
        Points = Points ./ repmat(sum(Points, 2), 1, M);
        % 随机采样到N个点
        if size(Points, 1) > N
            idx = randsample(1:size(Points, 1), N);
            Points = Points(idx, :);
        end
    end
    
    % 参考点权重初始化
    Weights = ones(size(Points, 1), 1) / size(Points, 1);
end