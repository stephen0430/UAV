function index = TournamentSelection(K,N,varargin)
% TournamentSelection.m - 强化版（源头保证索引有效性）
    %% 1. 输入校验
    if K < 2, K = 2; end % 锦标赛规模至少2
    if N < 1, N = 1; end  % 选择数量至少1
    
    % 统一输入为列向量
    varargin = cellfun(@(S) reshape(S, [], 1), varargin, 'UniformOutput', false);
    if isempty(varargin) || length(varargin{1}) < 1
        index = 1:N; % 空输入兜底
        return;
    end
    fitness_len = length(varargin{1});
    if fitness_len < 1
        index = 1:N;
        return;
    end

    %% 2. 安全生成锦标赛候选
    Parents = randi([1, fitness_len], K, N); % 仅生成1~fitness_len的正整数
    Parents(Parents < 1) = 1;
    Parents(Parents > fitness_len) = fitness_len;

    %% 3. 锦标赛选择（最小适应度胜出）
    [~, rank] = sortrows([varargin{:}]);
    [~, rank] = sort(rank); % 适应度越小，排名越前
    
    rank_parents = rank(Parents);
    [~, best_idx] = min(rank_parents, [], 1); % 选择排名最前的个体
    index = Parents(best_idx + (0:N-1)*K);

    %% 4. 最终索引防护（终极兜底）
    index = round(index);
    index(index < 1) = 1;
    index(index > fitness_len) = fitness_len;
    index = index(~isnan(index) & ~isinf(index)); % 过滤NaN/Inf
    
    % 确保输出长度为N
    if length(index) < N
        index = [index; repmat(index(end), 1, N-length(index))];
    else
        index = index(1:N);
    end
end