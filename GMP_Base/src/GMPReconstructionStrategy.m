classdef GMPReconstructionStrategy < handle
    % GMPReconstructionStrategy - GMP引导形态重构策略模块
    %
    % 功能：
    %   - 在初始引导形态和碰撞信息的基础上，生成避障控制点
    %   - 调用引导形态规划器（GMPPlanner）来重构引导形态，避开障碍物
    %   - 支持分段重构，逐步绕过障碍物
    
    properties
        % 配置参数
        cfg
        
        % 禁飞区信息（用于计算外法线）
        zones          % struct 数组，字段：vertices [N×2], zMin, zMax, id
        
        % 环境边界（用于裁剪控制点）
        envBounds      % [2×3] 环境边界 [xMin, yMin, zMin; xMax, yMax, zMax]
        
        % 调试标志
        verbose logical = false
    end
    
    methods
        function obj = GMPReconstructionStrategy(varargin)
            % 构造函数（Name-Value 形式）
            %
            % 支持的 Name-Value：
            %   'zones'            : 禁飞区列表（polygon_prism格式）
            %   'safetyDistanceXY'    : 水平安全距离 (m)
            %   'controlPointScore'     : 控制点选点评分权重（struct，见 defaultControlPointScoreWeights）
            %   'weightLevelFlightZ'    : 兼容旧接口：仅覆盖 controlPointScore.weightLevelFlightZ
            %   'envBounds'        : [2×3] 环境边界 [xMin, yMin, zMin; xMax, yMax, zMax]
            %   'verbose'          : 是否输出调试信息
            
            cfg = struct();
            cfg.safetyDistanceXY = 150;  % 150 m (更合理的默认值)
            cfg.controlPointScore = GMPReconstructionStrategy.defaultControlPointScoreWeights();
            
            zones_raw = {};
            envBounds = [];
            
            for i = 1:2:length(varargin)
                key = lower(varargin{i});
                value = varargin{i+1};
                switch key
                    case 'zones'
                        zones_raw = value;
                    case 'safetydistancexy'
                        cfg.safetyDistanceXY = value;
                    case 'controlpointscore'
                        if isstruct(value)
                            fn = fieldnames(value);
                            for kk = 1:numel(fn)
                                cfg.controlPointScore.(fn{kk}) = value.(fn{kk});
                            end
                        end
                    case 'weightlevelflightz'
                        cfg.controlPointScore.weightLevelFlightZ = value;
                    case 'envbounds'
                        envBounds = value;
                    case 'verbose'
                        obj.verbose = value;
                end
            end
            
            obj.cfg = cfg;
            obj.zones = zones_raw;
            obj.envBounds = envBounds;
            obj.envBounds = envBounds;
        end
        
        function [newPath, success, debugInfo] = reconstructMorphology(obj, collisionInfo, currentState, goalState, planner, varargin)
            % reconstructMorphology - 重构引导形态以避开障碍物
            %
            % 输入：
            %   collisionInfo: 结构体，包含：
            %                   - hitPoint: [1×3] 碰撞点位置
            %                   - zoneId: 碰撞的禁飞区ID
            %                   - controlPoints: 结构体，包含 left, right 边界点
            %   currentState: [1×6] 当前状态 [px, py, pz, vx, vy, vz]
            %   goalState:   [1×6] 目标状态 [px, py, pz, vx, vy, vz]
            %   planner:    GMPPlanner 实例
            %   varargin:   可选参数
            %               - 'contourPoints3D': [N×3] 投影轮廓点（3.4节生成）
            %               - 'currentPath': [M×3] 当前引导形态路径（用于距离计算）
            %
            % 输出：
            %   newPath: [N×3] 重构后的路径点序列
            %   success: 逻辑值，是否成功重构
            %   debugInfo: 调试信息结构体（即使失败也返回中间结果）
            
            newPath = [];
            success = false;
            debugInfo = struct();
            debugInfo.zone = [];
            debugInfo.controlPointCandidates = [];
            debugInfo.selectedControlPoint = [];
            debugInfo.finalControlPoint = [];  % 加上安全距离后的最终控制点
            debugInfo.path1 = [];
            debugInfo.info1 = [];
            debugInfo.path2 = [];
            debugInfo.info2 = [];
            debugInfo.failureStage = '';
            
            % 解析可选参数
            contourPoints3D = [];
            currentPath = [];
            finalControlPoint_predefined = [];  % 预定义的最终控制点（包含位置和方向）
            contourPlaneP0 = [];  % 轮廓线投影平面的中心点（碰撞点）
            contourPlaneD0 = [];  % 轮廓线投影平面的法向量（引导轨迹在碰撞点处的切向量）
            scaleT = [];  % scaleT参数（如果提供，使用planSingleShotWithScale）
            for i = 1:2:length(varargin)
                if strcmpi(varargin{i}, 'contourPoints3D')
                    contourPoints3D = varargin{i+1};
                elseif strcmpi(varargin{i}, 'currentPath')
                    currentPath = varargin{i+1};
                elseif strcmpi(varargin{i}, 'finalControlPoint')
                    finalControlPoint_predefined = varargin{i+1};
                elseif strcmpi(varargin{i}, 'scaleT')
                    scaleT = varargin{i+1};
                elseif strcmpi(varargin{i}, 'contourPlaneP0')
                    contourPlaneP0 = varargin{i+1};
                elseif strcmpi(varargin{i}, 'contourPlaneD0')
                    contourPlaneD0 = varargin{i+1};
                end
            end
            
            if isempty(collisionInfo) || isempty(collisionInfo.zoneId)
                debugInfo.failureStage = 'no_collision_info';
                return;
            end
            
            % 找到对应的禁飞区
            zone = [];
            for i = 1:numel(obj.zones)
                if obj.zones(i).id == collisionInfo.zoneId
                    zone = obj.zones(i);
                    break;
                end
            end
            debugInfo.zone = zone;
            
            if isempty(zone)
                if obj.verbose
                    fprintf('[GMPReconstructionStrategy] 警告: 无法找到禁飞区 ID=%d\n', collisionInfo.zoneId);
                end
                debugInfo.failureStage = 'zone_not_found';
                return;
            end
            
            % 步骤1：计算控制点候选（使用轮廓点或回退到旧方法）
            controlPointCandidates = obj.computeControlPointCandidates(...
                collisionInfo, zone, currentState, goalState, contourPoints3D);
            debugInfo.controlPointCandidates = controlPointCandidates;
            
            if isempty(controlPointCandidates)
                if obj.verbose
                    fprintf('[GMPReconstructionStrategy] 警告: 无法计算控制点\n');
                end
                debugInfo.failureStage = 'no_control_points';
                return;
            end
            
            % 步骤2：如果提供了预定义的finalControlPoint，直接使用；否则计算
            if ~isempty(finalControlPoint_predefined)
                % 使用预定义的finalControlPoint（确保位置和方向一致）
                if ~isstruct(finalControlPoint_predefined) || ...
                   ~isfield(finalControlPoint_predefined, 'position') || ...
                   ~isfield(finalControlPoint_predefined, 'direction')
                    debugInfo.failureStage = 'invalid_predefined_final_control_point';
                    return;
                end
                finalControlPoint = finalControlPoint_predefined;
                debugInfo.selectedControlPoint = [];  % 未使用轮廓点选择
                debugInfo.finalControlPoint = finalControlPoint;
            else
                % 步骤2：选择最佳控制点（选择距离当前路径最近的点）
                selectedContourPoint = obj.selectBestControlPoint(...
                    controlPointCandidates, currentState, goalState, currentPath, collisionInfo, zone);
                debugInfo.selectedControlPoint = selectedContourPoint;  % 选中的轮廓点（未加安全距离）
                
                if isempty(selectedContourPoint)
                    debugInfo.failureStage = 'no_selected_control_point';
                    return;
                end
                
                % 步骤2.5：在选中的轮廓点基础上，加上安全距离，生成最终控制点
                % 需要投影平面信息（P0和d0）以便在轮廓线平面内移动
                % 优先使用显式传递的轮廓平面参数，否则从collisionInfo中提取
                if ~isempty(contourPlaneP0) && ~isempty(contourPlaneD0) && norm(contourPlaneD0) > 1e-6
                    % 使用显式传递的轮廓平面参数
                    P0 = contourPlaneP0;
                    d0 = contourPlaneD0;
                elseif isfield(collisionInfo, 'hitPoint') && isfield(collisionInfo, 'pathDirAtHit') ...
                        && ~isempty(collisionInfo.hitPoint) && ~isempty(collisionInfo.pathDirAtHit)
                    % 从collisionInfo中提取轮廓平面参数（碰撞点和路径切向量）
                    P0 = collisionInfo.hitPoint;
                    d0 = collisionInfo.pathDirAtHit;
                    if norm(d0) < 1e-6
                        error('[GMPReconstructionStrategy/reconstructMorphology] pathDirAtHit in collisionInfo has zero norm. Cannot determine reconstruction plane.');
                    end
                else
                    error('[GMPReconstructionStrategy/reconstructMorphology] Contour plane parameters are required. Either provide contourPlaneP0/contourPlaneD0 as parameters, or ensure collisionInfo contains hitPoint and pathDirAtHit.');
                end
                
                finalControlPoint = obj.addSafetyDistanceToControlPoint(...
                    selectedContourPoint, zone, currentState, P0, d0);
                debugInfo.finalControlPoint = finalControlPoint;
            end
            
            if isempty(finalControlPoint)
                debugInfo.failureStage = 'safety_distance_failed';
                return;
            end
            
            % 使用最终控制点进行后续规划（包含位置和方向）
            % finalControlPoint 为结构体：position [1×3], direction [1×3]
            if ~isstruct(finalControlPoint) || ...
               ~isfield(finalControlPoint, 'position') || ...
               ~isfield(finalControlPoint, 'direction')
                debugInfo.failureStage = 'invalid_final_control_point';
                return;
            end
            controlPointPos = finalControlPoint.position;   % 控制点位置
            controlPointDir = finalControlPoint.direction;  % 控制点方向（单位向量）
            
            % 步骤3：分段重构路径
            % 第一段：从当前点到控制点
            controlDist = norm(controlPointPos - currentState(1:3));
            if controlDist < 1e-6
                if obj.verbose
                    fprintf('[GMPReconstructionStrategy] 警告: 控制点与当前点距离太近\n');
                end
                debugInfo.failureStage = 'control_point_too_close_to_current';
                return;
            end
            
            % 使用当前速度的模长 + 控制点方向，构造控制点速度
            currentVelMag = norm(currentState(4:6));
            if currentVelMag < 1e-6
                currentVelMag = planner.cfg.vCruise;  % 如果当前速度为0，使用巡航速度
            end
            controlVel = controlPointDir * currentVelMag;
            
            controlState = [controlPointPos, controlVel];
            
            if obj.verbose
                fprintf('[GMPReconstructionStrategy] 第一段: 从 [%.1f,%.1f,%.1f] (vel: [%.2f,%.2f,%.2f]) 到 [%.1f,%.1f,%.1f] (vel: [%.2f,%.2f,%.2f]), 距离=%.1f m\n', ...
                    currentState(1:3), currentState(4:6), controlPointPos, controlVel, controlDist);
            end
            
            % 使用scaleT（如果提供）或默认方法生成第一段路径
            if ~isempty(scaleT) && isscalar(scaleT) && scaleT > 0
                [path1, info1] = planner.planSingleShotWithScale(currentState, controlState, scaleT);
            else
                [path1, info1] = planner.planSingleShot(currentState, controlState);
            end
            debugInfo.path1 = path1;
            debugInfo.info1 = info1;
            % 只检查路径是否生成成功，不检查几何约束（maxSlope、maxCurvature等）
            % 真正的约束检查在 Stage 3（时间参数化后的动力学约束）进行
            if isempty(path1) || size(path1, 1) < 2
                if obj.verbose
                    fprintf('[GMPReconstructionStrategy] 警告: 第一段路径生成失败 (pathLength=%d)\n', ...
                        size(path1, 1));
                end
                debugInfo.failureStage = 'first_segment_plan_failed';
            elseif obj.verbose
                fprintf('[GMPReconstructionStrategy] 第一段路径生成成功: %d 点\n', size(path1, 1));
                if ~isempty(info1) && isfield(info1, 'chosenScaleT')
                    fprintf('  → 使用的 scaleT: %.3f\n', info1.chosenScaleT);
                end
            end
            
            % 第二段：从控制点到目标点
            % 第二段起点直接使用控制点的位置和方向（确保所有回溯深度生成相同的第二段）
            controlDir2 = goalState(1:3) - controlPointPos;
            controlDist2 = norm(controlDir2);
            if controlDist2 < 1e-6
                if obj.verbose
                    fprintf('[GMPReconstructionStrategy] 警告: 控制点与目标点距离太近\n');
                end
                debugInfo.failureStage = 'control_point_too_close_to_goal';
                return;
            end
            
            % 第二段的起点状态：位置为控制点位置，速度使用控制点方向
            % 使用固定的速度模长（巡航速度），确保所有回溯深度生成相同的第二段轨迹
            % 注意：这里不使用第一段的controlVel，因为controlVel依赖于currentState的速度模长
            % 而不同回溯深度可能有不同的currentState速度，导致第二段不同
            controlVelMag2 = planner.cfg.vCruise;
            controlVel2 = controlPointDir * controlVelMag2;
            controlState2 = [controlPointPos, controlVel2];
            
            if obj.verbose
                fprintf('[GMPReconstructionStrategy] 第二段: 从 [%.1f,%.1f,%.1f] (vel: [%.2f,%.2f,%.2f]) 到 [%.1f,%.1f,%.1f] (vel: [%.2f,%.2f,%.2f]), 距离=%.1f m\n', ...
                    controlPointPos, controlVel2, goalState(1:3), goalState(4:6), controlDist2);
            end
            
            % 使用scaleT（如果提供）或默认方法生成第二段路径
            if ~isempty(scaleT) && isscalar(scaleT) && scaleT > 0
                [path2, info2] = planner.planSingleShotWithScale(controlState2, goalState, scaleT);
            else
                [path2, info2] = planner.planSingleShot(controlState2, goalState);
            end
            debugInfo.path2 = path2;
            debugInfo.info2 = info2;
            % 只检查路径是否生成成功，不检查几何约束（maxSlope、maxCurvature等）
            % 真正的约束检查在 Stage 3（时间参数化后的动力学约束）进行
            if isempty(path2) || size(path2, 1) < 2
                if obj.verbose
                    fprintf('[GMPReconstructionStrategy] 警告: 第二段路径生成失败 (pathLength=%d)\n', ...
                        size(path2, 1));
                end
                if isempty(debugInfo.failureStage)
                    debugInfo.failureStage = 'second_segment_plan_failed';
                end
            elseif obj.verbose
                fprintf('[GMPReconstructionStrategy] 第二段路径生成成功: %d 点\n', size(path2, 1));
                if ~isempty(info2) && isfield(info2, 'chosenScaleT')
                    fprintf('  → 使用的 scaleT: %.3f\n', info2.chosenScaleT);
                end
            end
            
            % 步骤4：合并路径（去除重复点）
            if ~isempty(path1) && ~isempty(path2)
                newPath = obj.mergePaths(path1, path2);
            else
                newPath = [];
            end
            
            % 只要两段路径都生成成功（路径不为空且点数>=2），就认为重构成功
            % 不检查几何约束（maxSlope、maxCurvature等），真正的约束检查在 Stage 3（时间参数化后的动力学约束）进行
            success = ~isempty(path1) && size(path1, 1) >= 2 ...
                      && ~isempty(path2) && size(path2, 1) >= 2;
            
            if success
                debugInfo.failureStage = 'success';
            elseif isempty(debugInfo.failureStage)
                debugInfo.failureStage = 'merge_failed';
            end
            
            if obj.verbose
                fprintf('[GMPReconstructionStrategy] 成功重构路径，总长度: %.1f m\n', ...
                    sum(vecnorm(diff(newPath, 1, 1), 2, 2)));
            end
        end
        
        function setZones(obj, zones)
            % setZones - 设置禁飞区列表
            obj.zones = zones;
        end
    end
    
    methods (Access = private)
        function controlPoints = computeControlPointCandidates(obj, collisionInfo, zone, currentState, goalState, contourPoints3D)
            % 计算控制点候选
            %
            % 输入：
            %   contourPoints3D: [N×3] 投影轮廓点（可选，如果提供则直接使用）
            %
            % 输出：
            %   controlPoints: [M×3] 候选控制点集合
            
            controlPoints = [];
            hitPoint = [];
            if isfield(collisionInfo, 'hitPoint') && ~isempty(collisionInfo.hitPoint)
                hitPoint = collisionInfo.hitPoint(:)';
            end
            
            % 优先使用轮廓点作为候选（新方法）
            % 即使只有1个控制点，也直接使用（用于3.6节的固定控制点场景）
            if ~isempty(contourPoints3D) && size(contourPoints3D, 1) >= 1
                % 直接使用所有轮廓点作为候选
                controlPoints = contourPoints3D;
                if obj.verbose
                    fprintf('[GMPReconstructionStrategy] 使用轮廓点作为候选: %d 个点\n', size(controlPoints, 1));
                end
            else
                % 回退到旧方法：基于碰撞点的外法线方向
                hitPoint = collisionInfo.hitPoint;
                if isempty(hitPoint)
                    return;
                end
                
                % 如果collisionInfo中已有controlPoints，优先使用
                if isfield(collisionInfo, 'controlPoints') && ...
                   ~isempty(collisionInfo.controlPoints) && ...
                   (isfield(collisionInfo.controlPoints, 'left') || isfield(collisionInfo.controlPoints, 'right'))
                    
                    if isfield(collisionInfo.controlPoints, 'left') && ...
                       ~isempty(collisionInfo.controlPoints.left)
                        H_L = collisionInfo.controlPoints.left;
                        % 这里保留“原始轮廓/边界点”，安全偏移统一在 addSafetyDistanceToControlPoint 中处理
                        if numel(H_L) >= 3
                            P_control_left = H_L(1:3);
                        else
                            P_control_left = [H_L(1:2), currentState(3)];
                        end
                        controlPoints = [controlPoints; P_control_left];
                    end
                    
                    if isfield(collisionInfo.controlPoints, 'right') && ...
                       ~isempty(collisionInfo.controlPoints.right)
                        H_R = collisionInfo.controlPoints.right;
                        % 同上：候选点保持在边界/轮廓上
                        if numel(H_R) >= 3
                            P_control_right = H_R(1:3);
                        else
                            P_control_right = [H_R(1:2), currentState(3)];
                        end
                        controlPoints = [controlPoints; P_control_right];
                    end
                else
                    % 无轮廓候选时：使用碰撞点本身作为边界候选点
                    % （避免在候选阶段提前偏移，保证 selected 更贴近真实相交轮廓）
                    if numel(hitPoint) >= 3
                        controlPoints = hitPoint(1:3);
                    else
                        controlPoints = [hitPoint(1:2), currentState(3)];
                    end
                end
            end

            % 清理退化候选：去除与 hitPoint 几乎重合的点（避免 selected 与 P0 重合）
            if ~isempty(hitPoint) && ~isempty(controlPoints) && size(controlPoints,2) >= 3
                dHit = vecnorm(controlPoints(:,1:3) - hitPoint(1:3), 2, 2);
                keepMask = dHit > 1e-3;
                controlPoints = controlPoints(keepMask, :);
            end

            % 若候选被清空（例如轮廓点只有命中点），构造两个平面内小偏移候选，避免重构失败
            if isempty(controlPoints) && ~isempty(hitPoint)
                dirAux = [];
                if isfield(collisionInfo, 'pathDirAtHit') && ~isempty(collisionInfo.pathDirAtHit)
                    n_plane = collisionInfo.pathDirAtHit(:)';
                    n_plane = n_plane / max(norm(n_plane), 1e-9);
                    n_xy = obj.computeOutwardNormal(hitPoint(1:2), zone.vertices);
                    dirAux = [n_xy(1), n_xy(2), 0];
                    dirAux = dirAux - dot(dirAux, n_plane) * n_plane; % 投影到重构平面
                end
                if isempty(dirAux) || norm(dirAux) < 1e-9
                    dirAux = [1, 0, 0];
                end
                dirAux = dirAux / max(norm(dirAux), 1e-9);
                epsOffset = max(1.0, 0.05 * obj.cfg.safetyDistanceXY);
                controlPoints = [hitPoint + dirAux * epsOffset; hitPoint - dirAux * epsOffset];
            end
            
            % 裁剪控制点到环境边界内
            if ~isempty(obj.envBounds) && ~isempty(controlPoints)
                controlPoints = obj.clipControlPointsToBounds(controlPoints);
            end
        end
        
        function clippedPoints = clipControlPointsToBounds(obj, points)
            % 将控制点裁剪到环境边界内
            if isempty(obj.envBounds) || isempty(points)
                clippedPoints = points;
                return;
            end
            
            clippedPoints = points;
            xMin = obj.envBounds(1, 1);
            yMin = obj.envBounds(1, 2);
            zMin = obj.envBounds(1, 3);
            xMax = obj.envBounds(2, 1);
            yMax = obj.envBounds(2, 2);
            zMax = obj.envBounds(2, 3);
            
            % 裁剪X坐标
            clippedPoints(:, 1) = max(xMin, min(xMax, clippedPoints(:, 1)));
            % 裁剪Y坐标
            clippedPoints(:, 2) = max(yMin, min(yMax, clippedPoints(:, 2)));
            % 裁剪Z坐标
            clippedPoints(:, 3) = max(zMin, min(zMax, clippedPoints(:, 3)));
        end
        
        function selected = selectBestControlPoint(obj, candidates, currentState, goalState, currentPath, collisionInfo, zone)
            % 选择最佳控制点（筛选 + 多目标评分，清障优先）
            %
            % 输入：
            %   candidates: [N×3] 候选控制点集合
            %   currentPath: [M×3] 当前引导形态路径（用于距离计算）
            %
            % 输出：
            %   selected: [1×3] 选中的控制点
            
            selected = [];
            
            if isempty(candidates)
                return;
            end

            % 兼容旧调用
            if nargin < 6 || isempty(collisionInfo)
                collisionInfo = struct();
            end
            if nargin < 7
                zone = [];
            end

            currentPos = currentState(1:3);
            goalPos = goalState(1:3);
            vCur = currentState(4:6);
            if norm(vCur) < 1e-9
                if ~isempty(currentPath) && size(currentPath,1) >= 2
                    vCur = currentPath(min(2,size(currentPath,1)),:) - currentPath(1,:);
                else
                    vCur = goalPos - currentPos;
                end
            end
            vCurU = vCur / max(norm(vCur), 1e-9);

            hitPoint = currentPos;
            if isfield(collisionInfo, 'hitPoint') && ~isempty(collisionInfo.hitPoint)
                hitPoint = collisionInfo.hitPoint(:)';
            end
            pathDir = vCurU;
            if isfield(collisionInfo, 'pathDirAtHit') && ~isempty(collisionInfo.pathDirAtHit)
                pd = collisionInfo.pathDirAtHit(:)';
                if norm(pd) > 1e-9
                    pathDir = pd / norm(pd);
                end
            end

            % 构造评分
            N = size(candidates,1);
            validMask = false(N,1);
            costs = inf(N,1);
            sideSigns = zeros(N,1);

            % 若有历史侧别，优先同侧（减少左右振荡）
            lastSide = 0;
            if isfield(obj.cfg, 'lastSideSign') && ~isempty(obj.cfg.lastSideSign)
                lastSide = obj.cfg.lastSideSign;
            end

            w = obj.getControlPointScoreWeights();
            dGoalRef = max(norm(goalPos - currentPos), 1e-6);
            for i = 1:N
                cp = candidates(i, :);
                vToCP = cp - currentPos;
                dCur = norm(vToCP);
                if dCur < 1e-3
                    continue;
                end
                vToCPU = vToCP / dCur;

                % 1) 基本筛选：避免明显“回头点”
                forwardness = dot(vToCPU, vCurU);  % [-1,1]
                if forwardness < w.forwardFilterThreshold
                    continue;
                end

                % 2) 多目标项
                dGoal = norm(goalPos - cp) / dGoalRef;                      % 越小越好
                turnIn = acos(max(-1,min(1,dot(vCurU, vToCPU)))) / pi;     % 越小越好
                vOut = goalPos - cp;
                vOutU = vOut / max(norm(vOut), 1e-9);
                turnOut = acos(max(-1,min(1,dot(vToCPU, vOutU)))) / pi;    % 越小越好

                pathDist = 0;
                if ~isempty(currentPath) && size(currentPath,1) >= 2
                    pathDist = min(vecnorm(currentPath - cp, 2, 2));
                end
                pathDistN = pathDist / max(obj.cfg.safetyDistanceXY, 1.0); % 越大越好

                % 障碍清障距离（越大越好）
                clearN = 0;
                if ~isempty(zone) && isfield(zone, 'vertices') && size(zone.vertices,1) >= 3
                    dPoly = obj.pointPolygonDistance2D(cp(1:2), zone.vertices);
                    dz = 0;
                    if isfield(zone, 'zMin') && isfield(zone, 'zMax')
                        if cp(3) < zone.zMin
                            dz = zone.zMin - cp(3);
                        elseif cp(3) > zone.zMax
                            dz = cp(3) - zone.zMax;
                        end
                    end
                    clearN = sqrt(dPoly^2 + dz^2) / max(obj.cfg.safetyDistanceXY, 1.0);
                end

                % 侧别与侧别惩罚（同侧连续）
                sideSigns(i) = obj.computeSideSign(pathDir, cp - hitPoint);
                sidePenalty = 0;
                if lastSide ~= 0 && sideSigns(i) ~= 0 && sideSigns(i) ~= lastSide
                    sidePenalty = w.sideChangePenalty;
                end

                % 平飞：与碰撞点同高度优先（|ΔZ| 归一化到 safetyDistanceXY 尺度）
                zRef = max(obj.cfg.safetyDistanceXY, 1.0);
                zLevelN = abs(cp(3) - hitPoint(3)) / zRef;

                turnMix = w.turnInFraction * turnIn + (1 - w.turnInFraction) * turnOut;
                cost = ...
                    w.weightClearance * (1/(clearN + 1e-3)) + ...
                    w.weightGoal * dGoal + ...
                    w.weightTurn * turnMix + ...
                    w.weightPath * (1/(pathDistN + 1e-3)) + ...
                    w.weightForward * (1 - max(forwardness, 0)) + ...
                    w.weightLevelFlightZ * zLevelN + ...
                    sidePenalty;

                validMask(i) = true;
                costs(i) = cost;
            end

            % 若全被筛掉，退化为“最接近目标”
            if ~any(validMask)
                d = vecnorm(candidates - goalPos, 2, 2);
                [~, bestIdx] = min(d);
                selected = candidates(bestIdx, :);
                if obj.verbose
                    fprintf('[GMPReconstructionStrategy] 候选筛选后为空，回退选择最近目标点 [%.1f, %.1f, %.1f]\n', ...
                        selected(1), selected(2), selected(3));
                end
                return;
            end

            [~, bestLocal] = min(costs(validMask));
            idxs = find(validMask);
            bestIdx = idxs(bestLocal);
            selected = candidates(bestIdx, :);

            if sideSigns(bestIdx) ~= 0
                obj.cfg.lastSideSign = sideSigns(bestIdx);
            end

            if obj.verbose
                fprintf('[GMPReconstructionStrategy] 选中控制点 [%.1f, %.1f, %.1f], score=%.3f, side=%d\n', ...
                    selected(1), selected(2), selected(3), costs(bestIdx), sideSigns(bestIdx));
            end
        end
        
        function finalPoint = addSafetyDistanceToControlPoint(obj, contourPoint, zone, currentState, P0, d0)
            % 在选中的轮廓点基础上，加上安全距离，生成最终控制点（包含位置和方向）
            %
            % 输入：
            %   contourPoint: [1×3] 选中的轮廓点（在投影平面上）
            %   zone: 禁飞区结构体
            %   currentState: [1×6] 当前状态
            %   P0: [1×3] 投影中心点（探测锥体顶点，可选，默认使用currentState(1:3)）
            %   d0: [1×3] 投影平面法向量（探测锥体轴向方向，可选）
            %
            % 输出：
            %   finalPoint: 结构体，包含：
            %               - position: [1×3] 最终控制点位置（在投影平面内，沿从P0指向轮廓点的方向移动安全距离）
            %               - direction: [1×3] 控制点方向（与当前点的速度方向一致，物理含义：将当前状态移动到控制点位置）
            
            finalPoint = [];
            
            if isempty(contourPoint) || isempty(zone) || isempty(currentState)
                return;
            end
            
            % 默认P0为当前点位置
            if nargin < 5 || isempty(P0)
                P0 = currentState(1:3);
            end
            
            % 如果提供了d0（投影平面法向量），则在投影平面内移动
            if nargin >= 6 && ~isempty(d0) && norm(d0) > 1e-6
                % 归一化法向量
                n_plane = d0(:)';
                n_plane = n_plane / norm(n_plane);
                
                % 确保轮廓点在重构平面上（重新投影，消除数值误差）
                % 计算从P0到轮廓点的向量，投影到平面上
                vec_to_contour = contourPoint - P0;
                vec_to_contour_proj = vec_to_contour - dot(vec_to_contour, n_plane) * n_plane;
                contourPoint_on_plane = P0 + vec_to_contour_proj;  % 轮廓点在平面上的位置
                
                % 计算从碰撞点（P0）指向被选中点（在平面上）的方向向量（已在平面内）
                dirToContour = contourPoint_on_plane - P0;
                dirToContour_mag = norm(dirToContour);
                
                if dirToContour_mag <= 1e-6
                    % 回退：当 selected 与 P0 重合时，使用障碍物外法线在重构平面内构造偏移方向
                    n_xy = obj.computeOutwardNormal(P0(1:2), zone.vertices);
                    dirFallback = [n_xy(1), n_xy(2), 0];
                    dirFallback = dirFallback - dot(dirFallback, n_plane) * n_plane;  % 投影到重构平面
                    dirFallbackMag = norm(dirFallback);
                    if dirFallbackMag <= 1e-9
                        dirFallback = cross(n_plane, [0, 0, 1]);
                        if norm(dirFallback) <= 1e-9
                            dirFallback = cross(n_plane, [1, 0, 0]);
                        end
                        dirFallbackMag = norm(dirFallback);
                    end
                    if dirFallbackMag <= 1e-9
                        error('[GMPReconstructionStrategy/addSafetyDistanceToControlPoint] Cannot determine fallback offset direction in reconstruction plane.');
                    end
                    dirToContour_norm = dirFallback / dirFallbackMag;
                    % 无“轮廓到P0”基距，仅施加安全偏移
                    finalPointPos = P0 + dirToContour_norm * obj.cfg.safetyDistanceXY;
                else
                    % 归一化方向（从碰撞点指向被选中点的方向）
                    dirToContour_norm = dirToContour / dirToContour_mag;
                    % 从碰撞点（P0）沿着从碰撞点指向被选中点的方向往外偏移
                    % 偏移距离 = 原距离（从碰撞点到被选中点的距离）+ 安全距离
                    finalPointPos = P0 + dirToContour_norm * (dirToContour_mag + obj.cfg.safetyDistanceXY);
                end
                
                % 控制点方向：使用碰撞点的方向（即投影平面法向量d0）
                % 物理含义：碰撞点处的引导轨迹切向量，确保控制点方向与碰撞点方向一致
                controlPointDir = n_plane;  % d0已经在第549行归一化为n_plane
            else
                % 如果没有提供d0（投影平面法向量），无法在重构平面内计算偏移
                error('[GMPReconstructionStrategy/addSafetyDistanceToControlPoint] Projection plane normal vector (d0) is required but not provided. Cannot compute control point offset in reconstruction plane.');
            end
            
            % 裁剪到环境边界内
            if ~isempty(obj.envBounds)
                finalPointPos = obj.clipControlPointsToBounds(finalPointPos);
            end
            
            % 构建最终控制点结构体
            finalPoint = struct();
            finalPoint.position = finalPointPos;
            finalPoint.direction = controlPointDir;
            
            if obj.verbose
                fprintf('[GMPReconstructionStrategy] 最终控制点 [%.1f, %.1f, %.1f], 方向 [%.3f, %.3f, %.3f] (轮廓点 + %.1f m 安全距离，在投影平面内)\n', ...
                    finalPointPos(1), finalPointPos(2), finalPointPos(3), ...
                    controlPointDir(1), controlPointDir(2), controlPointDir(3), ...
                    obj.cfg.safetyDistanceXY);
            end
        end
        
        function n = computeOutwardNormal(obj, hitPoint_xy, vertices)
            % 计算命中点处的禁飞区外法线方向（XY平面）
            
            numV = size(vertices, 1);
            if numV < 3
                n = [1, 0];
                return;
            end
            
            % 找到命中点所在的多边形边（距离最近的边）
            minDist = inf;
            closestEdgeIdx = 1;
            closestPointOnEdge = vertices(1, :);
            
            for i = 1:numV
                v1 = vertices(i, :);
                v2 = vertices(mod(i, numV) + 1, :);
                
                edgeVec = v2 - v1;
                edgeLen = norm(edgeVec);
                if edgeLen < 1e-9
                    continue;
                end
                
                t = dot(hitPoint_xy - v1, edgeVec) / (edgeLen * edgeLen);
                t = max(0, min(1, t));
                pointOnEdge = v1 + t * edgeVec;
                
                dist = norm(hitPoint_xy - pointOnEdge);
                if dist < minDist
                    minDist = dist;
                    closestEdgeIdx = i;
                    closestPointOnEdge = pointOnEdge;
                end
            end
            
            % 计算该边的法向量
            v1 = vertices(closestEdgeIdx, :);
            v2 = vertices(mod(closestEdgeIdx, numV) + 1, :);
            edgeVec = v2 - v1;
            edgeLen = norm(edgeVec);
            if edgeLen < 1e-9
                n = [1, 0];
                return;
            end
            
            % 边的法向量（有两个方向）
            normal1 = [-edgeVec(2), edgeVec(1)] / edgeLen;
            normal2 = [edgeVec(2), -edgeVec(1)] / edgeLen;
            
            % 使用多边形中心点判断哪个法向量指向外部
            center_xy = mean(vertices, 1);
            toCenter = center_xy - closestPointOnEdge;
            toCenter_norm = toCenter / max(1e-9, norm(toCenter));
            
            dot1 = dot(normal1, toCenter_norm);
            dot2 = dot(normal2, toCenter_norm);
            
            if dot1 < dot2
                n = normal1;
            else
                n = normal2;
            end
            
            % 验证：如果法向量指向内部，需要反向
            if dot(n, toCenter_norm) > 0
                n = -n;
            end
        end

        function d = pointPolygonDistance2D(obj, p, vertices)
            % 点到多边形边界的最小距离（2D）
            if isempty(vertices) || size(vertices,1) < 2
                d = inf;
                return;
            end
            d = inf;
            nv = size(vertices,1);
            for i = 1:nv
                j = mod(i, nv) + 1;
                v1 = vertices(i,:);
                v2 = vertices(j,:);
                e = v2 - v1;
                le2 = dot(e,e);
                if le2 < 1e-12
                    di = norm(p - v1);
                else
                    t = dot(p - v1, e) / le2;
                    t = max(0, min(1, t));
                    q = v1 + t*e;
                    di = norm(p - q);
                end
                d = min(d, di);
            end
        end

        function s = computeSideSign(obj, pathDir, vecFromHit)
            %#ok<INUSD>
            % 侧别符号（XY平面）
            vxy = vecFromHit(1:2);
            dxy = pathDir(1:2);
            if norm(vxy) < 1e-9 || norm(dxy) < 1e-9
                s = 0;
                return;
            end
            zc = dxy(1)*vxy(2) - dxy(2)*vxy(1);
            if zc > 1e-9
                s = 1;
            elseif zc < -1e-9
                s = -1;
            else
                s = 0;
            end
        end
        
        function mergedPath = mergePaths(obj, path1, path2)
            % 合并两条路径（去除重复点）
            
            if isempty(path1)
                mergedPath = path2;
                return;
            end
            if isempty(path2)
                mergedPath = path1;
                return;
            end
            
            % 检查path1的最后一个点与path2的第一个点是否重复
            dist = norm(path1(end, :) - path2(1, :));
            if dist < 1e-3
                % 去除重复点
                mergedPath = [path1; path2(2:end, :)];
            else
                mergedPath = [path1; path2];
            end
        end

        function w = getControlPointScoreWeights(obj)
            % 合并默认与 cfg.controlPointScore，并兼容旧字段 cfg.weightLevelFlightZ
            w = GMPReconstructionStrategy.defaultControlPointScoreWeights();
            if isfield(obj.cfg, 'controlPointScore') && ~isempty(obj.cfg.controlPointScore)
                u = obj.cfg.controlPointScore;
                fn = fieldnames(u);
                for kk = 1:numel(fn)
                    w.(fn{kk}) = u.(fn{kk});
                end
            end
            if isfield(obj.cfg, 'weightLevelFlightZ') && ~isempty(obj.cfg.weightLevelFlightZ)
                w.weightLevelFlightZ = obj.cfg.weightLevelFlightZ;
            end
            w.turnInFraction = max(0, min(1, w.turnInFraction));
        end
    end

    methods (Static)
        function s = defaultControlPointScoreWeights()
            % 控制点选点评分权重（与 selectBestControlPoint 中各项一一对应）
            s = struct();
            s.weightClearance = 0.54;   % 清障（障碍边界距离）
            s.weightGoal = 0.16;      % 目标推进
            s.weightTurn = 0.12;      % 转弯平滑
            s.turnInFraction = 0.6;   % 转弯项中 turnIn 占比，其余为 turnOut
            s.weightPath = 0.06;      % 与当前路径几何接近
            s.weightForward = 0.04;   % 前向性
            s.weightLevelFlightZ = 0.08; % 平飞：|Z_候选 - Z_P_hit| 小优先
            s.sideChangePenalty = 0.20; % 换侧惩罚（与 lastSide 不一致）
            s.forwardFilterThreshold = -0.35; % 候选筛选：dot(速度,切向) 下限
        end
    end
end

