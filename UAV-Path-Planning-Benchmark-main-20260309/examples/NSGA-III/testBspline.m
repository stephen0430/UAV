function [path] = testBspline(ctrl_pts_2d, xmax, num_points, z_values)
% testBspline - 三维B样条插值生成光滑的UAV 3D路径
% 输入：
%   ctrl_pts_2d : 二维控制节点矩阵 [2×n]
%   xmax        : x轴最大值
%   num_points  : 插值后路径点数量（默认100）
%   z_values    : 控制节点的z坐标（默认生成平滑高度）
% 输出：
%   path        : 插值后的3D路径矩阵 [m×3]

    % 默认参数设置
    if nargin < 3 || isempty(num_points)
        num_points = 100;
    end
    if nargin < 4 || isempty(z_values)
        n = size(ctrl_pts_2d, 2);
        z_values = linspace(50, 100, n);
    end
    
    % 输入校验
    if size(ctrl_pts_2d,1) ~= 2
        error('二维控制节点必须是2行的矩阵（第一行x，第二行y）');
    end
    n = size(ctrl_pts_2d,2);
    if n < 2
        error('至少需要2个控制节点生成路径');
    end
    
    % 限制控制节点数不超过6个（避免索引越界）
    max_ctrl_num = 6;
    if n > max_ctrl_num
        idx = linspace(1, n, max_ctrl_num);
        idx = round(idx);
        ctrl_pts_2d = ctrl_pts_2d(:, idx);
        z_values = z_values(idx);
        n = max_ctrl_num;
    end
    
    % 合并为三维控制节点
    ctrl_pts_3d = [ctrl_pts_2d; z_values];
    
    % 生成B样条节点向量
    k = min(2, n-1);
    knot_num = n + k;
    knots = linspace(0, 1, knot_num);
    
    % 生成插值参数t
    t = linspace(0, 1, num_points);
    
    % 计算B样条基函数并插值
    path = zeros(num_points, 3);
    for i = 1:num_points
        try
            basis = bspline_basis(knots, k, t(i), n);
        catch
            % 基函数计算失败时用线性插值兜底
            basis = zeros(1, n);
            for j = 1:n-1
                if t(i) >= (j-1)/(n-1) && t(i) < j/(n-1)
                    basis(j) = 1 - (t(i)-(j-1)/(n-1))*(n-1);
                    basis(j+1) = (t(i)-(j-1)/(n-1))*(n-1);
                    break;
                end
            end
            if t(i) == 1
                basis(n) = 1;
            end
        end
        path(i,1) = basis * ctrl_pts_3d(1,:)';
        path(i,2) = basis * ctrl_pts_3d(2,:)';
        path(i,3) = basis * ctrl_pts_3d(3,:)';
    end
    
    % 边界裁剪
    path(:,1) = max(min(path(:,1), xmax), 0);
    path(:,2) = max(min(path(:,2), xmax), 0);
    path(:,3) = max(path(:,3), 10);
    
    % 高度平滑优化
    path(:,3) = smooth(path(:,3), 5);
end

% 子函数：计算B样条基函数值（De Boor算法）
function [basis] = bspline_basis(knots, k, t, n_ctrl)
    m = length(knots) - 1;
    basis_len = m - k;
    basis_len = min(basis_len, n_ctrl);
    basis = zeros(1, basis_len);
    
    % 初始化0阶基函数
    for i = 1:basis_len
        if (knots(i) <= t && t < knots(i+1)) || (t == 1 && i == basis_len)
            basis(i) = 1;
        else
            basis(i) = 0;
        end
    end
    
    % 递推计算k阶基函数
    for d = 1:k
        new_basis = zeros(1, basis_len - d);
        for i = 1:(basis_len - d)
            denom1 = knots(i + d) - knots(i);
            term1 = 0;
            if denom1 ~= 0 && i <= length(basis)
                term1 = (t - knots(i)) / denom1 * basis(i);
            end
            
            denom2 = knots(i + d + 1) - knots(i + 1);
            term2 = 0;
            if denom2 ~= 0 && (i+1) <= length(basis)
                term2 = (knots(i + d + 1) - t) / denom2 * basis(i + 1);
            end
            
            new_basis(i) = term1 + term2;
        end
        basis = new_basis;
    end
    
    % 补零至控制节点数
    if length(basis) < n_ctrl
        basis = [basis, zeros(1, n_ctrl - length(basis))];
    end
end