classdef GMPGlobalOptimizer < handle
    % GMPGlobalOptimizer - GMP 全局轨迹选择器
    %
    % 功能：
    %   - 在若干条候选轨迹中，根据代价函数选择一条“最优轨迹”
    %   - 为 Section 5 实验和 test_GMPMainPlanner 提供
    %     statistics.numConfigs / numSuccess / optimalIdx 等统计量
    %
    % 设计说明（当前简化版本）：
    %   - 输入的 trajectoryList 由 GMPMainPlanner 提供，
    %     其元素形如：
    %         struct('trajectory', trajStruct, 'exploration', k)
    %   - 这里假定 GMPMainPlanner / GMPPlanner 在加入列表前
    %     已经确保轨迹满足动力学约束与端点约束，
    %     因此本类只做“代价评价 + 选择”，不再重复可行性检查。
    %
    %   - 代价函数采用简单的“时间–路径长度”加权形式：
    %         J = T + lambda_T * L
    %     其中
    %         T 为轨迹总时间（trajectory.T）
    %         L 为几何路径长度（由 trajectory.p 计算）
    %         lambda_T 由构造函数参数设置（默认 0.1）
    %
    %   - 若所有候选轨迹均为空或无效，则返回空最优轨迹，
    %     并将 statistics.numConfigs 与 numSuccess 置零。
    %
    
    properties
        % 规划配置（目前主要用于占位，与 GMPPlanner 保持接口一致）
        cfg
        
        % 优化策略（当前仅支持 'min_cost'）
        optimizationStrategy char = 'min_cost'
        
        % 时间权重参数 lambda_T
        lambda_T double = 0.1
        
        % 调试输出开关
        verbose logical = false
    end
    
    methods
        function obj = GMPGlobalOptimizer(varargin)
            % 构造函数（Name-Value 形式）
            %
            % 支持的 Name-Value：
            %   'cfg'                  : 规划配置结构体（可选，仅占位）
            %   'optimizationStrategy' : 优化策略（当前支持 'min_cost'）
            %   'lambda_T'             : 时间权重参数
            %   'verbose'              : 是否输出调试信息
            
            cfg = struct();
            optimizationStrategy = 'min_cost';
            lambda_T = 0.1;
            verbose = false;
            
            i = 1;
            while i <= length(varargin)
                key = lower(varargin{i});
                value = varargin{i+1};
                
                switch key
                    case 'cfg'
                        cfg = value;
                    case 'optimizationstrategy'
                        optimizationStrategy = value;
                    case 'lambda_t'
                        lambda_T = value;
                    case 'verbose'
                        verbose = logical(value);
                end
                
                i = i + 2;
            end
            
            obj.cfg = cfg;
            obj.optimizationStrategy = optimizationStrategy;
            obj.lambda_T = lambda_T;
            obj.verbose = verbose;
        end
        
        function [optimalTrajectory, optimalIdx, statistics] = optimize(obj, trajectoryList, morphologyPlanner) %#ok<INUSD>
            % optimize - 在候选轨迹集合中选择一条最优轨迹
            %
            % 输入：
            %   trajectoryList   : 1×N cell，每个元素为结构体：
            %                      - trajectory : 轨迹结构体（含字段 p, T 等）
            %                      - exploration: （可选）来源探索编号
            %   morphologyPlanner: GMPPlanner 实例（当前版本未直接使用，
            %                      作为接口预留）
            %
            % 输出：
            %   optimalTrajectory: 被选中的最优轨迹结构体；若无可用轨迹则为空
            %   optimalIdx       : 最优轨迹在 trajectoryList 中的索引；若无则为 []
            %   statistics       : 统计信息结构体，至少包含字段：
            %                      - numConfigs   : 候选配置（轨迹）数量
            %                      - numSuccess   : 成功配置数量（当前等于 numConfigs）
            %                      - optimalIdx   : 同上输出
            %                      - costList     : 每条候选轨迹的代价
            
            %#ok<*NASGU>
            optimalTrajectory = [];
            optimalIdx = [];
            
            statistics = struct();
            statistics.numConfigs = 0;
            statistics.numSuccess = 0;
            statistics.optimalIdx = [];
            statistics.costList   = [];
            
            if isempty(trajectoryList)
                if obj.verbose
                    fprintf('[GMPGlobalOptimizer] WARNING: Empty trajectory list.\n');
                end
                return;
            end
            
            numConfigs = numel(trajectoryList);
            costList = inf(numConfigs, 1);
            
            % 遍历每条候选轨迹，计算代价
            for k = 1:numConfigs
                item = trajectoryList{k};
                
                if isempty(item) || ~isfield(item, 'trajectory') || isempty(item.trajectory)
                    if obj.verbose
                        fprintf('[GMPGlobalOptimizer] Config %d: empty trajectory, skipped.\n', k);
                    end
                    continue;
                end
                
                traj = item.trajectory;
                
                % 要求至少包含位置和总时间
                if ~isfield(traj, 'p') || ~isfield(traj, 'T') || isempty(traj.p)
                    if obj.verbose
                        fprintf('[GMPGlobalOptimizer] Config %d: invalid trajectory fields, skipped.\n', k);
                    end
                    continue;
                end
                
                % 计算几何路径长度
                pts = traj.p;
                if size(pts, 1) >= 2
                    diffs = diff(pts, 1, 1);
                    segLens = vecnorm(diffs, 2, 2);
                    L = sum(segLens);
                else
                    L = 0;
                end
                
                T = traj.T;
                
                % 简单代价函数：J = T + lambda_T * L
                J = T + obj.lambda_T * L;
                
                costList(k) = J;
                
                if obj.verbose
                    fprintf('[GMPGlobalOptimizer] Config %d: T = %.3f, L = %.3f, J = %.3f\n', ...
                        k, T, L, J);
                end
            end
            
            % 过滤掉 inf 代价（无效轨迹）
            validIdx = find(isfinite(costList));
            if isempty(validIdx)
                if obj.verbose
                    fprintf('[GMPGlobalOptimizer] WARNING: No valid trajectories after cost evaluation.\n');
                end
                return;
            end
            
            % 选择代价最小的轨迹
            [~, localBestIdx] = min(costList(validIdx));
            optimalIdx = validIdx(localBestIdx);
            optimalTrajectory = trajectoryList{optimalIdx}.trajectory;
            
            % 填充统计量
            statistics.numConfigs = numConfigs;
            statistics.numSuccess = numel(validIdx);
            statistics.optimalIdx = optimalIdx;
            statistics.costList   = costList;
            
            if obj.verbose
                fprintf('[GMPGlobalOptimizer] Selected config %d as optimal (J = %.3f).\n', ...
                    optimalIdx, costList(optimalIdx));
            end
        end
    end
end


