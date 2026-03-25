classdef GMPPlanner < handle
    % GMPPlanner - Guided Morphological Planning 主规划器（先验约束版本）
    %
    % 该类按照论文中第3节的思路，提供一个带“先验机动性约束”的引导形态生成与全局规划接口。
    % 当前版本重点实现：
    %   - 将动力学约束 C_dynamics 直接编码到引导形态生成过程中（先验满足约束），
    %   - 提供单次从起点到终点的全局引导轨迹生成（不含障碍物重构，只验证动力学可行性）。
    %
    % 后续可在此基础上逐步接入：
    %   - 虚拟探测与碰撞检测（可复用 GuidedMorphologicalPlanner_V3 中的 scanSector 等几何函数），
    %   - 多分辨率回溯搜索与局部重构（基于本类的先验约束引导形态生成器）。

    properties
        % 动力学约束与规划参数（对应论文中的 C_dynamics 和规划器参数）
        cfg
    end

    methods
        function obj = GMPPlanner(varargin)
            % 构造函数（Name-Value 形式）
            %
            % 支持的 Name-Value：
            %   'vCruise'       : 巡航速度，用于近似时间尺度          (m/s)
            %   'vMin'          : 最小速度（失速速度）                (m/s)
            %   'vMax'          : 最大速度                            (m/s)
            %   'nYMax'         : 最大法向过载 ny,max                 (g)
            %   'nZMax'         : 最大垂直过载 nz,max                  (g)
            %   'maxClimbRate'  : 最大爬升/下降率                     (m/s)
            %   'stepSize'      : 轨迹生成的离散步长（弧长步长近似）  (m)
            %
            % 注意：这里不显式使用控制输入 u，而是通过上述物理参数
            %       将动力学约束前移到轨迹几何参数中。

            cfg = struct();

            % 基本速度与过载参数（可由用户覆盖）
            cfg.vCruise      = 70;   % 巡航速度
            cfg.vMin         = 45;   % 最小速度
            cfg.vMax         = 90;   % 最大速度
            cfg.nYMax        = 3.0;  % 法向最大过载（g）
            cfg.nZMax        = 3.0;  % 垂直最大过载（g）
            cfg.maxClimbRate = 10;   % 最大爬升率 (m/s)

            % 离散步长（轨迹采样分辨率）
            % 选取相对较小的步长，以便在接近最小转弯半径的情况下形成可见的圆弧而非近似直线
            cfg.stepSize     = 100;  % m

            % 若只传入一个结构体参数，则用该结构体覆盖以上默认值
            if nargin == 1 && isstruct(varargin{1})
                userCfg = varargin{1};
                fieldList = {'vCruise','vMin','vMax','nYMax','nZMax','maxClimbRate','stepSize'};
                for k = 1:numel(fieldList)
                    name = fieldList{k};
                    if isfield(userCfg, name) && ~isempty(userCfg.(name))
                        cfg.(name) = userCfg.(name);
                    end
                end
                % 结构体方式已处理完，避免后续 Name-Value 解析再次覆盖
                varargin = {};
            end
            
            % 解析 Name-Value 覆盖默认配置
            for i = 1:2:length(varargin)
                key = lower(varargin{i});
                value = varargin{i+1};
                switch key
                    case 'vcruise'
                        cfg.vCruise = value;
                    case 'vmin'
                        cfg.vMin = value;
                    case 'vmax'
                        cfg.vMax = value;
                    case 'nymax'
                        cfg.nYMax = value;
                    case 'nzmax'
                        cfg.nZMax = value;
                    case 'maxclimbrate'
                        cfg.maxClimbRate = value;
                    case 'stepsize'
                        cfg.stepSize = value;
                end
            end

            % 根据 ny,max 计算最小转弯半径（先验约束）
            g = 9.81;
            cfg.minTurnRadius = (cfg.vCruise^2) / (g * cfg.nYMax);    % m
            cfg.maxCurvature  = 1 / cfg.minTurnRadius;               % 1/m

            % 根据 nz,max 和 vCruise 计算最大允许坡度（基于爬升率约束的一致性检查）
            % v_z,max = g * n_z,max，理论上；与 maxClimbRate 取更严格者
            vz_from_overload  = g * cfg.nZMax;
            cfg.vzMax         = min(vz_from_overload, cfg.maxClimbRate);
            cfg.maxSlope      = cfg.vzMax / max(1e-6, cfg.vCruise);  % |dz/ds| 最大值

            obj.cfg = cfg;
        end

        function [path, info] = planSingleShot(obj, xStart, xGoal)
            % planSingleShot - 在无障碍物情形下，从起点到终点生成一条
            %                  满足起终点状态约束且尽量满足 C_dynamics 的引导轨迹。
            %
            % 输入：
            %   xStart, xGoal: [1×6] 状态向量 [px, py, pz, vx, vy, vz]
            %
            % 输出：
            %   path:  [N×3]  轨迹点序列（位置）
            %   info:  结构体，包含约束检查、长度因子等信息

            arguments
                obj
                xStart (1,6) double
                xGoal  (1,6) double
            end

            % 内部采用多组 scaleT 因子进行简单搜索，选择在满足
            % 曲率/坡度约束的前提下长度因子最小的引导形态。

            scaleCandidates = [0.5, 1.0, 1.5, 2.0];
            numCands = numel(scaleCandidates);

            bestIdx   = 1;
            bestPath  = [];
            bestInfo  = [];

            for i = 1:numCands
                scaleT = scaleCandidates(i);
                [path_i, info_i] = obj.planSingleShotWithScale(xStart, xGoal, scaleT);

                % 初始化
                if isempty(bestPath)
                    bestPath = path_i;
                    bestInfo = info_i;
                    bestIdx  = i;
                    continue;
                end

                % 优先选择满足动力学且长度因子合格的解
                if info_i.isFeasible && info_i.isLengthOk
                    if ~(bestInfo.isFeasible && bestInfo.isLengthOk) || ...
                            info_i.lengthFactor < bestInfo.lengthFactor
                        bestPath = path_i;
                        bestInfo = info_i;
                        bestIdx  = i;
                    end
                else
                    % 若当前最优解不可行，则选取违反程度更小者
                    if ~(bestInfo.isFeasible && bestInfo.isLengthOk)
                        violBest = double(bestInfo.curvatureExceed) + double(bestInfo.slopeExceed);
                        violNow  = double(info_i.curvatureExceed)  + double(info_i.slopeExceed);
                        if violNow < violBest
                            bestPath = path_i;
                            bestInfo = info_i;
                            bestIdx  = i;
                        end
                    end
                end
            end

            path = bestPath;
            info = bestInfo;
            info.chosenScaleT      = scaleCandidates(bestIdx);
            info.scaleTCandidates  = scaleCandidates;
        end

        function kappa = computeCurvature3D(obj, path)
            % computeCurvature3D - 计算3D路径上每个点的曲率
            %
            % 输入：
            %   path - [N×3] 路径点矩阵，每行为一个3D位置点
            %
            % 输出：
            %   kappa - [N×1] 每个点的曲率值 (1/m)
            %
            % 该方法基于离散路径点的切线方向变化率计算曲率，
            % 适用于任意3D空间曲线。

            arguments
                obj
                path (:,:) double  % 至少需要3个点才能计算曲率
            end

            N = size(path, 1);
            kappa = zeros(N, 1);

            if N < 3
                return;  % 点数太少，无法计算曲率
            end

            % 对第一个点：使用前两个点计算
            v1 = path(2, :) - path(1, :);
            v2 = path(3, :) - path(2, :);
            ds1 = norm(v1);
            ds2 = norm(v2);
            if ds1 > 1e-10 && ds2 > 1e-10
                T1 = v1 / ds1;
                T2 = v2 / ds2;
                dT = T2 - T1;
                ds_avg = (ds1 + ds2) / 2;
                kappa(1) = norm(dT) / ds_avg;
            end

            % 对中间点：使用前后各一个点
            for i = 2:(N-1)
                v1 = path(i, :) - path(i-1, :);
                v2 = path(i+1, :) - path(i, :);
                ds1 = norm(v1);
                ds2 = norm(v2);
                if ds1 > 1e-10 && ds2 > 1e-10
                    T1 = v1 / ds1;
                    T2 = v2 / ds2;
                    dT = T2 - T1;
                    ds_avg = (ds1 + ds2) / 2;
                    kappa(i) = norm(dT) / ds_avg;
                end
            end

            % 对最后一个点：使用后两个点计算
            v1 = path(N-1, :) - path(N-2, :);
            v2 = path(N, :) - path(N-1, :);
            ds1 = norm(v1);
            ds2 = norm(v2);
            if ds1 > 1e-10 && ds2 > 1e-10
                T1 = v1 / ds1;
                T2 = v2 / ds2;
                dT = T2 - T1;
                ds_avg = (ds1 + ds2) / 2;
                kappa(N) = norm(dT) / ds_avg;
            end
        end

        function [path, info] = planSingleShotWithScale(obj, xStart, xGoal, scaleFactor)
            % planSingleShotWithScale - 使用给定 scaleT 因子生成单次引导轨迹
            %
            % 输入：scaleFactor 为无量纲标度，内部实际切向长度为 scaleFactor * L

            arguments
                obj
                xStart (1,6) double
                xGoal  (1,6) double
                scaleFactor (1,1) double = 1.0
            end

            % 生成单段引导形态（几何轨迹）
            path = obj.generateConstrainedSegment(xStart, xGoal, scaleFactor);

            % 约束检查（离散曲率与坡度）
            infoDyn = obj.checkPathConstraints(path);

            % 轨迹长度与直线距离
            if size(path,1) >= 2
                diffs = diff(path,1,1);
                segLens = vecnorm(diffs,2,2);
                pathLength = sum(segLens);
            else
                pathLength = 0;
            end
            straightDist = norm(xGoal(1:3) - xStart(1:3));
            if straightDist < 1e-6
                lengthFactor = 1.0;
            else
                lengthFactor = pathLength / straightDist;
            end

            % 长度因子上界（论文中建议不超过直线距离的 2 倍）
            maxLengthFactor = 2.0;
            isLengthOk = (lengthFactor <= maxLengthFactor + 1e-6);

            % 汇总信息
            info = infoDyn;
            info.pathLength      = pathLength;
            info.straightDist    = straightDist;
            info.lengthFactor    = lengthFactor;
            info.maxLengthFactor = maxLengthFactor;
            info.isLengthOk      = isLengthOk;
            info.scaleTFactor    = scaleFactor;

            if infoDyn.isFeasible && isLengthOk
                info.status = 'ok';
            elseif ~infoDyn.isFeasible && ~isLengthOk
                info.status = 'infeasible_dynamics_and_length';
            elseif ~infoDyn.isFeasible
                info.status = 'infeasible_dynamics';
            else
                info.status = 'infeasible_length';
            end
        end

        function [trajectory, success] = timeParameterize(obj, path, xStart, xGoal)
            % timeParameterize - 将几何路径转换为时间参数化轨迹
            %
            % 输入：
            %   path:    [N×3] 几何路径（位置序列）
            %   xStart:  [1×6] 起点状态 [px, py, pz, vx, vy, vz]
            %   xGoal:   [1×6] 终点状态 [px, py, pz, vx, vy, vz]
            %
            % 输出：
            %   trajectory: 结构体，包含时间参数化轨迹信息
            %     - t:      [N×1] 时间戳序列
            %     - p:      [N×3] 位置序列
            %     - v:      [N×1] 速度大小序列
            %     - v_vec:  [N×3] 速度向量序列
            %     - a:      [N×1] 加速度大小序列（总加速度模长）
            %     - a_vec:  [N×3] 加速度向量序列
            %     - a_tangential: [N×1] 切向加速度序列（合速度方向的加速度，速度大小变化率）
            %     - a_normal:    [N×1] 法向加速度序列（速度方向变化率）
            %     - a_XY:        [N×1] XY平面加速度序列（水平面加速度，表征水平机动能力）
            %     - a_XZ:        [N×1] XZ平面加速度序列（垂直面加速度，表征垂直机动能力）
            %     - omega:  [N×1] 角速度大小序列 (单位: degree/s)
            %     - T:      [1×1] 总时间
            %   success: 逻辑值，是否成功生成时间参数化轨迹

            arguments
                obj
                path (:,:) double
                xStart (1,6) double
                xGoal  (1,6) double
            end

            cfg = obj.cfg;
            g = 9.81;

            % 初始化输出
            trajectory = struct();
            success = false;

            N = size(path, 1);
            if N < 2
                return;
            end

            % ========== 步骤1：计算路径几何属性 ==========
            % 计算曲率
            kappa = obj.computeCurvature3D(path);

            % 计算切向量和坡度
            tangents = zeros(N, 3);  % 切向量（单位向量）
            slopes = zeros(N, 1);    % 坡度

            % 起点切向量
            if N >= 2
                v1 = path(2, :) - path(1, :);
                ds1 = norm(v1);
                if ds1 > 1e-6
                    tangents(1, :) = v1 / ds1;
                else
                    tangents(1, :) = [1, 0, 0];  % 默认方向
                end
            end

            % 中间点切向量
            for i = 2:(N-1)
                v1 = path(i, :) - path(i-1, :);
                v2 = path(i+1, :) - path(i, :);
                ds1 = norm(v1);
                ds2 = norm(v2);
                if ds1 > 1e-6 && ds2 > 1e-6
                    t1 = v1 / ds1;
                    t2 = v2 / ds2;
                    tangents(i, :) = (t1 + t2) / 2;  % 平均切向量
                    tangents(i, :) = tangents(i, :) / norm(tangents(i, :));
                elseif ds1 > 1e-6
                    tangents(i, :) = v1 / ds1;
                elseif ds2 > 1e-6
                    tangents(i, :) = v2 / ds2;
                else
                    tangents(i, :) = tangents(i-1, :);  % 继承前一个
                end

                % 计算坡度
                ds = 0.5 * (ds1 + ds2);
                if ds > 1e-6
                    dz = path(i+1, 3) - path(i-1, 3);
                    slopes(i) = dz / (2 * ds);
                end
            end

            % 终点切向量
            if N >= 2
                v1 = path(N, :) - path(N-1, :);
                ds1 = norm(v1);
                if ds1 > 1e-6
                    tangents(N, :) = v1 / ds1;
                else
                    tangents(N, :) = tangents(N-1, :);
                end
            end

            % ========== 步骤2：检查端点速度方向匹配 ==========
            vStart = xStart(4:6);
            vGoal = xGoal(4:6);
            vStartNorm = norm(vStart);
            vGoalNorm = norm(vGoal);

            if vStartNorm > 1e-6
                vStartDir = vStart / vStartNorm;
                tStart = tangents(1, :);
                cosAngleStart = dot(vStartDir, tStart);
                if cosAngleStart < 0.95  % 约18度误差
                    fprintf('警告: 起点速度方向与路径切向量不匹配 (cos=%.3f)\n', cosAngleStart);
                    return;  % 报告不可行
                end
            end

            if vGoalNorm > 1e-6
                vGoalDir = vGoal / vGoalNorm;
                tGoal = tangents(N, :);
                cosAngleGoal = dot(vGoalDir, tGoal);
                if cosAngleGoal < 0.95  % 约18度误差
                    fprintf('警告: 终点速度方向与路径切向量不匹配 (cos=%.3f)\n', cosAngleGoal);
                    return;  % 报告不可行
                end
            end

            % ========== 步骤3：计算速度约束上界 ==========
            % 直接使用 cfg.vMax，不根据路径几何动态计算
            vMaxAllowed = repmat(cfg.vMax, N, 1);

            % ========== 步骤4：速度分配（平滑均匀变化策略） ==========
            % 加速度限制（基于纵向过载约束，假设 n_x,max ≈ n_y,max）
            aMax = g * cfg.nYMax;  % 最大加速度 (m/s²)
            aMin = -aMax;           % 最大减速度 (m/s²)

            % 设置端点速度
            vStartTarget = vStartNorm;
            if vStartTarget < 1e-6
                vStartTarget = cfg.vCruise;
            end
            vGoalTarget = vGoalNorm;
            if vGoalTarget < 1e-6
                vGoalTarget = cfg.vCruise;
            end

            % 检查并调整端点速度到允许范围内（而不是直接失败）
            if vStartTarget > vMaxAllowed(1) + 1e-3
                fprintf('警告: 起点速度 %.2f 超出允许范围 [%.2f, %.2f]，调整为 %.2f\n', ...
                    vStartTarget, cfg.vMin, vMaxAllowed(1), vMaxAllowed(1));
                vStartTarget = vMaxAllowed(1);
            end
            if vStartTarget < cfg.vMin - 1e-3
                fprintf('警告: 起点速度 %.2f 低于最小速度 %.2f，调整为 %.2f\n', ...
                    vStartTarget, cfg.vMin, cfg.vMin);
                vStartTarget = cfg.vMin;
            end
            
            if vGoalTarget > vMaxAllowed(N) + 1e-3
                fprintf('警告: 终点速度 %.2f 超出允许范围 [%.2f, %.2f]，调整为 %.2f\n', ...
                    vGoalTarget, cfg.vMin, vMaxAllowed(N), vMaxAllowed(N));
                vGoalTarget = vMaxAllowed(N);
            end
            if vGoalTarget < cfg.vMin - 1e-3
                fprintf('警告: 终点速度 %.2f 低于最小速度 %.2f，调整为 %.2f\n', ...
                    vGoalTarget, cfg.vMin, cfg.vMin);
                vGoalTarget = cfg.vMin;
            end

            % 计算累积弧长（用于插值）
            s = zeros(N, 1);
            s(1) = 0;
            for i = 2:N
                ds = norm(path(i, :) - path(i-1, :));
                s(i) = s(i-1) + ds;
            end
            sTotal = s(N);

            % ========== 步骤4.1：构建理想速度曲线（平滑过渡） ==========
            % 时间参数化策略：使得合速度方向上的加速度（切向加速度）尽量均匀分布
            % 等价表述：速度沿时间轴均匀分布（线性变化）v(t) = vStart + (vGoal - vStart) * (t / T)
            % 这要求切向加速度恒定：a_tangential = (vGoal - vStart) / T = 常数
            % 需要迭代求解，因为时间是在速度确定后才计算的
            
            % 首先进行一次基于弧长的初始时间参数化，得到初始时间估计
            vIdeal_init = zeros(N, 1);
            if sTotal > 1e-6
                for i = 1:N
                    % 归一化弧长参数 [0, 1]
                    u = s(i) / sTotal;
                    % 线性插值：从起点速度到终点速度（初始估计）
                    vIdeal_init(i) = vStartTarget + (vGoalTarget - vStartTarget) * u;
                end
            else
                vIdeal_init(:) = (vStartTarget + vGoalTarget) / 2;
            end
            
            % 限制初始理想速度在允许范围内
            for i = 1:N
                vIdeal_init(i) = max(cfg.vMin, min(vIdeal_init(i), vMaxAllowed(i)));
            end
            
            % 使用初始速度进行时间积分，得到初始时间估计
            t_init = zeros(N, 1);
            t_init(1) = 0;
            for i = 2:N
                ds = norm(path(i, :) - path(i-1, :));
                vAvg = 0.5 * (vIdeal_init(i-1) + vIdeal_init(i));
                if vAvg > 1e-6
                    dt = ds / vAvg;
                else
                    dt = 0;
                end
                t_init(i) = t_init(i-1) + dt;
            end
            T_init = t_init(N);
            
            % 基于时间参数重新分配理想速度（实现切向加速度均匀分布）
            % 速度线性变化：v(t) = vStart + (vGoal - vStart) * (t / T)
            % 这确保切向加速度恒定：a_tangential = (vGoal - vStart) / T
            vIdeal = zeros(N, 1);
            if T_init > 1e-6
                for i = 1:N
                    % 归一化时间参数 [0, 1]
                    tau = t_init(i) / T_init;
                    % 线性插值：从起点速度到终点速度（基于时间）
                    vIdeal(i) = vStartTarget + (vGoalTarget - vStartTarget) * tau;
                end
            else
                vIdeal(:) = (vStartTarget + vGoalTarget) / 2;
            end

            % 限制理想速度在允许范围内
            for i = 1:N
                vIdeal(i) = max(cfg.vMin, min(vIdeal(i), vMaxAllowed(i)));
            end

            % ========== 步骤4.2：根据约束调整速度（只能向下调整） ==========
            v = vIdeal;

            % 前向传播：确保加速度约束和曲率约束
            for i = 2:N
                ds = norm(path(i, :) - path(i-1, :));
                if ds > 1e-6
                    % 基于加速度限制的最大可达速度
                    % v^2 = v_prev^2 + 2*a*ds
                    vMaxFromAccel = sqrt(v(i-1)^2 + 2 * aMax * ds);
                    % 取约束上界、加速度限制、当前速度的较小值（只能降低，不能提高）
                    v(i) = min([vMaxAllowed(i), vMaxFromAccel, v(i)]);
                end
                v(i) = max(cfg.vMin, v(i));
            end

            % 后向传播：确保减速度约束
            for i = (N-1):-1:1
                ds = norm(path(i+1, :) - path(i, :));
                if ds > 1e-6
                    % 基于减速度限制的最大可达速度（从后往前看是加速）
                    vMaxFromDecel = sqrt(v(i+1)^2 + 2 * aMax * ds);
                    % 只能降低，不能提高
                    v(i) = min([vMaxAllowed(i), vMaxFromDecel, v(i)]);
                end
                v(i) = max(cfg.vMin, v(i));
            end

            % 保持端点速度
            v(1) = vStartTarget;
            v(N) = vGoalTarget;

            % ========== 步骤4.3：迭代优化，确保切向加速度尽量均匀分布 ==========
            % 策略：使得合速度方向上的加速度（切向加速度）尽量均匀分布
            % 等价表述：速度随时间线性变化 v(t) = vStart + (vGoal - vStart) * (t / T)
            % 这要求切向加速度恒定：a_tangential = (vGoal - vStart) / T = 常数
            % 需要迭代求解，因为时间 T 依赖于速度分布
            maxIter = 10;  % 增加迭代次数，确保收敛
            for iter = 1:maxIter
                % 计算当前速度分布对应的时间
                t_current = zeros(N, 1);
                t_current(1) = 0;
                for i = 2:N
                    ds = norm(path(i, :) - path(i-1, :));
                    vAvg = 0.5 * (v(i-1) + v(i));
                    if vAvg > 1e-6
                        dt = ds / vAvg;
                    else
                        dt = 0;
                    end
                    t_current(i) = t_current(i-1) + dt;
                end
                T_current = t_current(N);
                
                if T_current < 1e-6
                    break;  % 时间无效，退出
                end
                
                % 基于当前时间分布计算理想速度（实现切向加速度均匀分布）
                % 速度线性变化：v(t) = vStart + (vGoal - vStart) * (t / T)
                % 这确保切向加速度恒定：a_tangential = (vGoal - vStart) / T
                for i = 1:N
                    % 归一化时间参数 [0, 1]
                    tau = t_current(i) / T_current;
                    % 线性插值：从起点速度到终点速度（基于时间）
                    vIdeal(i) = vStartTarget + (vGoalTarget - vStartTarget) * tau;
                    % 限制在允许范围内
                    vIdeal(i) = max(cfg.vMin, min(vIdeal(i), vMaxAllowed(i)));
                end
                
                % 在满足约束的前提下，尽量接近理想速度
                % 前向传播：确保加速度约束和曲率约束
                v_new = vIdeal;
                for i = 2:N
                    ds = norm(path(i, :) - path(i-1, :));
                    if ds > 1e-6
                        % 基于加速度限制的最大可达速度
                        vMaxFromAccel = sqrt(v_new(i-1)^2 + 2 * aMax * ds);
                        % 在约束范围内，尽量接近理想速度
                        v_new(i) = min([vMaxAllowed(i), vMaxFromAccel, vIdeal(i)]);
                    end
                    v_new(i) = max(cfg.vMin, v_new(i));
                end
                
                % 后向传播：确保减速度约束
                for i = (N-1):-1:1
                    ds = norm(path(i+1, :) - path(i, :));
                    if ds > 1e-6
                        vMaxFromDecel = sqrt(v_new(i+1)^2 + 2 * aMax * ds);
                        v_new(i) = min([vMaxAllowed(i), vMaxFromDecel, vIdeal(i), v_new(i)]);
                    end
                    v_new(i) = max(cfg.vMin, v_new(i));
                end
                
                % 保持端点速度
                v_new(1) = vStartTarget;
                v_new(N) = vGoalTarget;
                
                % 检查收敛
                vDiff = max(abs(v_new - v));
                if vDiff < 1e-3
                    break;  % 收敛
                end
                
                v = v_new;
            end

            % 最终确保端点速度
            v(1) = vStartTarget;
            v(N) = vGoalTarget;

            % ========== 步骤5：移除平滑处理 ==========
            % 为了保持切向加速度均匀分布（速度线性变化），不再进行平滑处理
            % 平滑处理会破坏速度的线性分布，导致切向加速度不是常数，违背时间参数化策略

            % ========== 步骤6：时间积分 ==========
            t = zeros(N, 1);
            t(1) = 0;

            for i = 2:N
                ds = norm(path(i, :) - path(i-1, :));
                vAvg = 0.5 * (v(i-1) + v(i));
                if vAvg > 1e-6
                    dt = ds / vAvg;
                else
                    dt = 0;
                end
                t(i) = t(i-1) + dt;
            end

            T = t(N);

            % ========== 步骤7：计算速度向量 ==========
            v_vec = zeros(N, 3);
            for i = 1:N
                v_vec(i, :) = v(i) * tangents(i, :);
            end

            % ========== 步骤8：计算加速度 ==========
            % 加速度分解为三个分量，用于表征飞机的机动能力：
            % 1. a_tangential: 合速度方向的加速度（切向加速度，速度大小变化率）
            % 2. a_XY: XY平面的加速度（水平面加速度，表征水平机动能力）
            % 3. a_XZ: XZ平面的加速度（垂直面加速度，表征垂直机动能力）
            a_vec = zeros(N, 3);
            a = zeros(N, 1);
            a_tangential = zeros(N, 1);  % 切向加速度（速度大小变化率）
            a_normal = zeros(N, 1);      % 法向加速度（速度方向变化率）
            a_XY = zeros(N, 1);         % XY平面加速度（水平面加速度）
            a_XZ = zeros(N, 1);         % XZ平面加速度（垂直面加速度）

            % 起点加速度（使用外推法，与第二个点一致）
            % 对于起点，使用与第二个点相同的加速度值，避免前向差分的不准确性
            if N >= 3
                % 使用第二个点的加速度（中心差分）
                dt1 = t(2) - t(1);
                dt2 = t(3) - t(2);
                if dt1 > 1e-6 && dt2 > 1e-6
                    dt_avg = 0.5 * (dt1 + dt2);
                    a_vec(1, :) = (v_vec(3, :) - v_vec(1, :)) / (2 * dt_avg);
                    a(1) = norm(a_vec(1, :));
                    a_tangential(1) = (v(3) - v(1)) / (2 * dt_avg);
                    if norm(tangents(1, :)) > 1e-6 && norm(tangents(3, :)) > 1e-6
                        tangent_change = (tangents(3, :) - tangents(1, :)) / (2 * dt_avg);
                        a_normal(1) = v(1) * norm(tangent_change);
                    end
                    a_XY(1) = norm(a_vec(1, 1:2));
                    a_XZ(1) = norm([a_vec(1, 1), a_vec(1, 3)]);
                elseif dt1 > 1e-6
                    % 如果只有两个点，使用前向差分
                    a_vec(1, :) = (v_vec(2, :) - v_vec(1, :)) / dt1;
                    a(1) = norm(a_vec(1, :));
                    a_tangential(1) = (v(2) - v(1)) / dt1;
                    if norm(tangents(1, :)) > 1e-6 && norm(tangents(2, :)) > 1e-6
                        tangent_change = (tangents(2, :) - tangents(1, :)) / dt1;
                        a_normal(1) = v(1) * norm(tangent_change);
                    end
                    a_XY(1) = norm(a_vec(1, 1:2));
                    a_XZ(1) = norm([a_vec(1, 1), a_vec(1, 3)]);
                end
            elseif N >= 2
                % 如果只有两个点，使用前向差分
                dt1 = t(2) - t(1);
                if dt1 > 1e-6
                    a_vec(1, :) = (v_vec(2, :) - v_vec(1, :)) / dt1;
                    a(1) = norm(a_vec(1, :));
                    a_tangential(1) = (v(2) - v(1)) / dt1;
                    if norm(tangents(1, :)) > 1e-6 && norm(tangents(2, :)) > 1e-6
                        tangent_change = (tangents(2, :) - tangents(1, :)) / dt1;
                        a_normal(1) = v(1) * norm(tangent_change);
                    end
                    a_XY(1) = norm(a_vec(1, 1:2));
                    a_XZ(1) = norm([a_vec(1, 1), a_vec(1, 3)]);
                end
            end

            % 中间点加速度（中心差分）
            for i = 2:(N-1)
                dt_prev = t(i) - t(i-1);
                dt_next = t(i+1) - t(i);
                if dt_prev > 1e-6 && dt_next > 1e-6
                    dt_avg = 0.5 * (dt_prev + dt_next);
                    a_vec(i, :) = (v_vec(i+1, :) - v_vec(i-1, :)) / (2 * dt_avg);
                    a(i) = norm(a_vec(i, :));
                    
                    % 切向加速度
                    a_tangential(i) = (v(i+1) - v(i-1)) / (2 * dt_avg);
                    
                    % 法向加速度
                    if norm(tangents(i-1, :)) > 1e-6 && norm(tangents(i+1, :)) > 1e-6
                        tangent_change = (tangents(i+1, :) - tangents(i-1, :)) / (2 * dt_avg);
                        a_normal(i) = v(i) * norm(tangent_change);
                    end
                    
                    % XY平面加速度（水平面加速度）
                    a_XY(i) = norm(a_vec(i, 1:2));
                    
                    % XZ平面加速度（垂直面加速度）
                    a_XZ(i) = norm([a_vec(i, 1), a_vec(i, 3)]);
                elseif dt_prev > 1e-6
                    a_vec(i, :) = (v_vec(i, :) - v_vec(i-1, :)) / dt_prev;
                    a(i) = norm(a_vec(i, :));
                    a_tangential(i) = (v(i) - v(i-1)) / dt_prev;
                    if norm(tangents(i-1, :)) > 1e-6 && norm(tangents(i, :)) > 1e-6
                        tangent_change = (tangents(i, :) - tangents(i-1, :)) / dt_prev;
                        a_normal(i) = v(i) * norm(tangent_change);
                    end
                    
                    % XY平面加速度（水平面加速度）
                    a_XY(i) = norm(a_vec(i, 1:2));
                    
                    % XZ平面加速度（垂直面加速度）
                    a_XZ(i) = norm([a_vec(i, 1), a_vec(i, 3)]);
                elseif dt_next > 1e-6
                    a_vec(i, :) = (v_vec(i+1, :) - v_vec(i, :)) / dt_next;
                    a(i) = norm(a_vec(i, :));
                    a_tangential(i) = (v(i+1) - v(i)) / dt_next;
                    if norm(tangents(i, :)) > 1e-6 && norm(tangents(i+1, :)) > 1e-6
                        tangent_change = (tangents(i+1, :) - tangents(i, :)) / dt_next;
                        a_normal(i) = v(i) * norm(tangent_change);
                    end
                    
                    % XY平面加速度（水平面加速度）
                    a_XY(i) = norm(a_vec(i, 1:2));
                    
                    % XZ平面加速度（垂直面加速度）
                    a_XZ(i) = norm([a_vec(i, 1), a_vec(i, 3)]);
                end
            end

            % 终点加速度（使用外推法，与倒数第二个点一致）
            % 对于终点，使用与倒数第二个点相同的加速度值，避免后向差分的不准确性
            if N >= 3
                % 使用倒数第二个点的加速度（中心差分）
                dtN_prev = t(N-1) - t(N-2);
                dtN = t(N) - t(N-1);
                if dtN_prev > 1e-6 && dtN > 1e-6
                    dt_avg = 0.5 * (dtN_prev + dtN);
                    a_vec(N, :) = (v_vec(N, :) - v_vec(N-2, :)) / (2 * dt_avg);
                    a(N) = norm(a_vec(N, :));
                    a_tangential(N) = (v(N) - v(N-2)) / (2 * dt_avg);
                    if norm(tangents(N-2, :)) > 1e-6 && norm(tangents(N, :)) > 1e-6
                        tangent_change = (tangents(N, :) - tangents(N-2, :)) / (2 * dt_avg);
                        a_normal(N) = v(N) * norm(tangent_change);
                    end
                    a_XY(N) = norm(a_vec(N, 1:2));
                    a_XZ(N) = norm([a_vec(N, 1), a_vec(N, 3)]);
                elseif dtN > 1e-6
                    % 如果只有两个点，使用后向差分
                    a_vec(N, :) = (v_vec(N, :) - v_vec(N-1, :)) / dtN;
                    a(N) = norm(a_vec(N, :));
                    a_tangential(N) = (v(N) - v(N-1)) / dtN;
                    if norm(tangents(N-1, :)) > 1e-6 && norm(tangents(N, :)) > 1e-6
                        tangent_change = (tangents(N, :) - tangents(N-1, :)) / dtN;
                        a_normal(N) = v(N) * norm(tangent_change);
                    end
                    a_XY(N) = norm(a_vec(N, 1:2));
                    a_XZ(N) = norm([a_vec(N, 1), a_vec(N, 3)]);
                end
            elseif N >= 2
                % 如果只有两个点，使用后向差分
                dtN = t(N) - t(N-1);
                if dtN > 1e-6
                    a_vec(N, :) = (v_vec(N, :) - v_vec(N-1, :)) / dtN;
                    a(N) = norm(a_vec(N, :));
                    a_tangential(N) = (v(N) - v(N-1)) / dtN;
                    if norm(tangents(N-1, :)) > 1e-6 && norm(tangents(N, :)) > 1e-6
                        tangent_change = (tangents(N, :) - tangents(N-1, :)) / dtN;
                        a_normal(N) = v(N) * norm(tangent_change);
                    end
                    a_XY(N) = norm(a_vec(N, 1:2));
                    a_XZ(N) = norm([a_vec(N, 1), a_vec(N, 3)]);
                end
            end

            % ========== 步骤9：计算角速度 ==========
            omega = zeros(N, 1);
            for i = 1:N
                omega(i) = v(i) * kappa(i) * 180 / pi;  % ω = v · κ (单位: degree/s)
            end

            % ========== 构建输出结构 ==========
            trajectory.t = t;
            trajectory.p = path;
            trajectory.v = v;
            trajectory.v_vec = v_vec;
            trajectory.a = a;
            trajectory.a_vec = a_vec;
            trajectory.a_tangential = a_tangential;  % 合速度方向的加速度（切向加速度）
            trajectory.a_normal = a_normal;           % 法向加速度（速度方向变化率）
            trajectory.a_XY = a_XY;                   % XY平面加速度（水平面加速度）
            trajectory.a_XZ = a_XZ;                   % XZ平面加速度（垂直面加速度）
            trajectory.omega = omega;
            trajectory.T = T;

            success = true;
        end

        %================== 约束分析与评价相关方法 ==================%

        function M_integral = computeManeuverabilityMargin(obj, trajectory, dt, vMin, vMax, aMax, nYMax, nZMax)
            % computeManeuverabilityMargin - 计算机动性裕度积分项
            %
            % M(ξ(t)) = -Σ_i log(margin_i)，其中 margin_i 为各约束的归一化裕度
            %
            % 输入：
            %   trajectory : 时间参数化轨迹结构体，至少包含字段：
            %                p, v, v_vec, a, omega
            %   dt         : [N×1] 相邻采样点时间间隔
            %   vMin,vMax  : 速度下/上限
            %   aMax       : 加速度模长上限
            %   nYMax      : 法向过载上限 (g)
            %   nZMax      : 垂直过载上限 (g)
            %
            % 若部分参数省略，则使用 obj.cfg 中的默认值。

            cfg = obj.cfg;

            if nargin < 4 || isempty(vMin),  vMin  = cfg.vMin;  end
            if nargin < 5 || isempty(vMax),  vMax  = cfg.vMax;  end
            if nargin < 6 || isempty(aMax),  aMax  = 9.81 * cfg.nYMax; end
            if nargin < 7 || isempty(nYMax), nYMax = cfg.nYMax; end
            if nargin < 8 || isempty(nZMax), nZMax = cfg.nZMax; end

            N = size(trajectory.p,1);
            M_values = zeros(N,1);
            g = 9.81;

            v_center = (vMin + vMax) / 2;
            v_range  = (vMax - vMin) / 2;

            for i = 1:N
                v_i = trajectory.v(i);

                % 1. 速度裕度
                if v_range > 1e-6
                    margin_v = 1 - abs(v_i - v_center) / v_range;
                    margin_v = max(eps, min(1, margin_v));
                    M_values(i) = M_values(i) - log(margin_v);
                end

                % 2. 总加速度裕度
                a_i = trajectory.a(i);
                if aMax > 1e-6
                    margin_a = 1 - abs(a_i) / aMax;
                    margin_a = max(eps, min(1, margin_a));
                    M_values(i) = M_values(i) - log(margin_a);
                end

                % 3. 法向加速度裕度（基于角速度）
                if v_i > 1e-6
                    a_y_i = v_i * trajectory.omega(i) * pi / 180;
                    a_y_max = g * nYMax;
                    if a_y_max > 1e-6
                        margin_a_y = 1 - abs(a_y_i) / a_y_max;
                        margin_a_y = max(eps, min(1, margin_a_y));
                        M_values(i) = M_values(i) - log(margin_a_y);
                    end
                end

                % 4. 垂直加速度裕度（基于垂直速度变化率）
                if i > 1 && i < N
                    v_z_prev = trajectory.v_vec(i-1,3);
                    v_z_curr = trajectory.v_vec(i,3);
                    v_z_next = trajectory.v_vec(i+1,3);
                    dt_avg = 0.5 * (dt(i-1) + dt(i));
                    if dt_avg > 1e-6
                        a_z_i = (v_z_next - v_z_prev) / (2*dt_avg);
                        a_z_max = g * nZMax;
                        if a_z_max > 1e-6
                            margin_a_z = 1 - abs(a_z_i) / a_z_max;
                            margin_a_z = max(eps, min(1, margin_a_z));
                            M_values(i) = M_values(i) - log(margin_a_z);
                        end
                    end
                end
            end

            M_integral = sum(M_values .* dt);
        end

        function rate = computeConstraintSatisfaction(obj, flags)
            % computeConstraintSatisfaction - 计算约束满足率（百分比）
            %
            % 输入：
            %   flags: 结构体，至少包含逻辑字段
            %          vOK, aOK, nOK, endpointOK
            %
            % 输出：
            %   rate: 满足率（0~100）

            %#ok<*INUSD>
            if nargin < 2 || isempty(flags)
                rate = 0;
                return;
            end

            vals = [logical(flags.vOK), ...
                    logical(flags.aOK), ...
                    logical(flags.nOK), ...
                    logical(flags.endpointOK)];
            rate = sum(vals) / numel(vals) * 100;
        end
    end

    methods (Access = private)
        function path = generateConstrainedSegment(obj, xStart, xGoal, scaleFactor)
            % generateConstrainedSegment - 基于空间三次Hermite样条的引导形态生成器
            %
            % 给定起止位置和速度方向，在三维空间中构造一条满足
            % 起点/终点位置与切向方向约束的平滑曲线，用作理想引导基线。

            cfg = obj.cfg;

            if nargin < 4 || isempty(scaleFactor)
                scaleFactor = 1.0;
            end

            p0 = xStart(1:3);
            p1 = xGoal(1:3);

            v0 = xStart(4:6);
            if norm(v0) < 1e-6
                v0 = p1 - p0;
            end
            v1 = xGoal(4:6);
            if norm(v1) < 1e-6
                v1 = p1 - p0;
            end

            % 起终速度方向单位向量
            d0 = v0 / max(1e-6, norm(v0));
            d1 = v1 / max(1e-6, norm(v1));

            delta = p1 - p0;
            L = norm(delta);
            if L < 1e-6
                path = [p0; p1];
                return;
            end

            % 选择切向向量长度尺度（与端点间距离同量级），再乘以外部给定因子
            scaleT = scaleFactor * L;
            m0 = d0 * scaleT;
            m1 = d1 * scaleT;

            % 采样点数（固定为1000个点，确保高精度）
            N = 1000;
            t = linspace(0, 1, N+1)';   % N+1 个点，含起终点

            % 三次Hermite基函数
            h00 =  2*t.^3 - 3*t.^2 + 1;
            h10 =      t.^3 - 2*t.^2 + t;
            h01 = -2*t.^3 + 3*t.^2;
            h11 =      t.^3 -     t.^2;

            % 利用外积形式生成空间曲线：每个 hxx 为 [N+1×1]，p0/m0/p1/m1 为 [1×3]
            % 得到的 path 为 [N+1×3]
            path = h00*p0 + h10*m0 + h01*p1 + h11*m1;
        end

        function info = checkPathConstraints(obj, path)
            % checkPathConstraints - 对生成的轨迹做一次基于离散点的约束检查
            %
            % 该检查主要用于验证“先验构造”的正确性，便于调试。

            cfg = obj.cfg;

            info = struct();
            info.isFeasible      = true;
            info.maxCurvature    = 0;
            info.maxSlope        = 0;
            info.curvatureExceed = false;
            info.slopeExceed     = false;

            if size(path,1) < 3
                return;
            end

            % 估计离散曲率与坡度
            N = size(path,1);
            curvatures = zeros(N,1);
            slopes     = zeros(N,1);

            for i = 2:N-1
                pPrev = path(i-1,:);
                pCur  = path(i,:);
                pNext = path(i+1,:);

                v1 = pCur  - pPrev;
                v2 = pNext - pCur;

                ds1 = norm(v1);
                ds2 = norm(v2);

                if ds1 > 1e-6 && ds2 > 1e-6
                    t1 = v1 / ds1;
                    t2 = v2 / ds2;
                    angle = acos(max(-1,min(1, dot(t1,t2))));
                    avgLen = 0.5*(ds1+ds2);
                    if avgLen > 1e-6
                        curvatures(i) = angle / avgLen;
                    end
                end

                % 坡度估计（基于局部弧长与高度变化）
                ds = 0.5*(ds1+ds2);
                if ds > 1e-6
                    dz = pNext(3) - pPrev(3);
                    slopes(i) = dz / (2*ds);
                end
            end

            info.maxCurvature = max(curvatures);
            info.maxSlope     = max(abs(slopes));
            
            if info.maxCurvature > cfg.maxCurvature * 1.05
                info.curvatureExceed = true;
                info.isFeasible = false;
            end

            if info.maxSlope > cfg.maxSlope * 1.05
                info.slopeExceed = true;
                info.isFeasible = false;
            end
        end
    end

    methods
        function result = checkTrajectoryCollision(obj, path, obstacles, cfg)
            % checkTrajectoryCollision - 对离散轨迹进行虚拟碰撞检测的便捷接口
            %
            % 输入：
            %   path      : [N×3] 位置序列，或包含字段 p 的结构体（p 为 [N×3]）
            %   obstacles : 1×K 结构体数组，每个元素包含 center, size（与 demoObstacles 一致）
            %   cfg       : （可选）结构体，包含检测相关配置，如：
            %                   - collisionMargin: 碰撞膨胀距离（默认 0）
            %
            % 输出：
            %   result    : 结构体，字段包括
            %                   - isCollision      : 是否发生碰撞
            %                   - collisionIndices : 发生碰撞的采样点索引
            %                   - minDistance      : 轨迹到障碍物的最小距离
            %                   - minDistanceIdx   : 对应采样点索引
            %                   - distances        : 每个采样点到最近障碍物的距离
            %
            if nargin < 4 || isempty(cfg)
                cfg = struct();
            end

            if isstruct(path) && isfield(path, 'p')
                pts = path.p;
            else
                pts = path;
            end

            result = obj.virtualCollisionCheck(pts, obstacles, cfg);
        end

        function result = virtualCollisionCheck(~, pts, obstacles, cfg)
            % virtualCollisionCheck - 基于长方体障碍物的虚拟碰撞检测
            %
            % 输入：
            %   pts       : [N×3] 轨迹位置采样点
            %   obstacles : 1×K 结构体数组，字段：center[1×3], size[1×3]
            %   cfg       : （可选）结构体，字段：
            %                   - collisionMargin: 碰撞膨胀距离（默认 0）
            %
            % 输出：
            %   result    : 结构体，字段包括
            %                   - isCollision
            %                   - collisionIndices
            %                   - minDistance
            %                   - minDistanceIdx
            %                   - distances
            %
            if nargin < 4 || ~isfield(cfg, 'collisionMargin')
                collisionMargin = 0.0;
            else
                collisionMargin = max(0, cfg.collisionMargin);
            end

            N = size(pts, 1);
            K = numel(obstacles);

            result = struct();
            result.isCollision      = false;
            result.collisionIndices = [];
            result.minDistance      = inf;
            result.minDistanceIdx   = NaN;
            result.distances        = inf(N,1);

            if N == 0 || K == 0
                return;
            end

            % 逐点逐障碍物计算距离与碰撞
            for i = 1:N
                p = pts(i, :);
                dMinPoint = inf;

                for k = 1:K
                    c  = obstacles(k).center;
                    sz = obstacles(k).size;

                    halfSz = 0.5 * sz(:)';
                    boxMin = c - halfSz - collisionMargin;
                    boxMax = c + halfSz + collisionMargin;

                    % 计算到长方体的欧氏距离（若在盒内则为 0）
                    dx = max([boxMin(1) - p(1), 0, p(1) - boxMax(1)]);
                    dy = max([boxMin(2) - p(2), 0, p(2) - boxMax(2)]);
                    dz = max([boxMin(3) - p(3), 0, p(3) - boxMax(3)]);
                    dist = sqrt(dx*dx + dy*dy + dz*dz);

                    if dist < dMinPoint
                        dMinPoint = dist;
                    end

                    % 碰撞判定：在膨胀盒内
                    if p(1) >= boxMin(1) && p(1) <= boxMax(1) && ...
                       p(2) >= boxMin(2) && p(2) <= boxMax(2) && ...
                       p(3) >= boxMin(3) && p(3) <= boxMax(3)
                        result.isCollision = true;
                        result.collisionIndices(end+1,1) = i; %#ok<AGROW>
                    end
                end

                result.distances(i) = dMinPoint;

                if dMinPoint < result.minDistance
                    result.minDistance    = dMinPoint;
                    result.minDistanceIdx = i;
                end
            end
        end
    end

    methods (Static)
        function obstacles = demoObstacles()
            % demoObstacles - 返回用于论文场景示意图的示例禁飞区集合
            %
            % 输出：
            %   obstacles: 1×K 结构体数组，每个元素包含：
            %       - center: [1×3] 长方体中心位置 [x,y,z]
            %       - size:   [1×3] 长方体尺寸 [lx,ly,lz]
            %
            % 说明：这里只提供一个与论文Fig.1一致的示例场景，
            %       实际规划时可根据需要替换为真实禁飞区数据。

            obstacles = struct( ...
                'center', {}, ...
                'size',   {}  );

            obstacles(1).center = [400, 300, 120];
            obstacles(1).size   = [150, 150, 200];

            obstacles(2).center = [650, 550, 150];
            obstacles(2).size   = [180, 160, 220];

            obstacles(3).center = [250, 550, 100];
            obstacles(3).size   = [120, 140, 160];
        end
    end
end
