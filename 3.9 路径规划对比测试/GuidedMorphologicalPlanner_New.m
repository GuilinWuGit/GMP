classdef GuidedMorphologicalPlanner_New < handle
    % GuidedMorphologicalPlanner - 引导形态学规划（GMP）路径规划器
    % 三阶段规划方法：
    % 1. 理想形态生成（分段三次样条 + SLERP方向控制）
    % 2. 构造可行路径（前视自适应形态学引导采样）
    % 3. 全局择优重构（遍历分叉树，选择最短路径）
    
    properties
        noFlyZones        % 禁飞区列表
        noFlyZonesExpanded % 禁飞区安全边界（扩展后的边界，静态，在初始化时计算）
        expandedVerticesCache % 扩展顶点缓存（用于快速查找，避免重复计算）
        minAltitude       % 最小飞行高度（米）
        maxAltitude       % 最大飞行高度（米）
        safetyMargin      % 安全边距（米）
        numCurvePoints    % 曲线采样点数
        verbose           % 是否输出详细信息
        
        % GMP特定参数
        lookAheadDistance    % 前视距离L（米）
        lookAheadAngle       % 前视角θ（弧度，例如π/3 = 60°）
        minTurnRadius        % 最小转弯半径ρmin（米）
        stepSize             % 固定步长step（米）
        timeStep             % 时间步长（参数t的增量，范围0-1，例如0.01表示每次前进1%）
        
        % 分叉树管理
        branchTree           % 分叉树（存储所有分支节点）
        branchIdCounter      % 分支ID计数器
        
        % 可视化相关
        lastBaseline         % 最后一次生成的基线（用于可视化）
        lastFeasiblePath     % 最后一次生成的可行路径（用于可视化）
        allBranches          % 所有分支（用于可视化）
        enableRealtimeViz    % 是否启用实时可视化
        vizAxes              % 可视化坐标轴句柄
        vizFigure            % 可视化图形句柄
        lastStartDir         % 起点方向（用于可视化）
        lastGoalDir          % 终点方向（用于可视化）
        appTargetAxes        % App Designer 目标坐标轴（用于实时可视化碰撞）
        
        % 最后一次碰撞可视化数据（用于App Designer实时可视化）
        lastSector              % 最后一次的探测扇面
        lastGuideLine           % 最后一次的引导基线
        lastCurrentPos          % 最后一次的当前点
        lastCenterLine          % 扇形的中心线（从当前点到弧线中点的线段）
        lastCollisionSegment    % 最后一次的碰撞段
        lastCollisionPoints     % 最后一次的碰撞禁飞区列表
        lastIntersectionPoints  % 最后一次的交点
        lastControlPoint_left   % 最后一次的左侧控制点
        lastControlPoint_right  % 最后一次的右侧控制点
        lastControlDir_left     % 最后一次的左侧控制点方向
        lastControlDir_right    % 最后一次的右侧控制点方向
        lastStartPos            % 最后一次的起点位置
        lastGoalPos             % 最后一次的终点位置
        
        % 逐步执行规划相关状态
        planningState        % 规划状态结构体（用于逐步执行）
        isPlanningComplete   % 规划是否完成
        
        % ==== 临时调试开关（仅用于“航线5 vs 禁飞区2 二次进入漏检”问题排查）====
        % 默认关闭；在外部脚本中可设置 gmpPlanner.debugZone2 = true 启用详细日志
        debugZone2 = false
    end
    
    methods
        % 构造函数
        function obj = GuidedMorphologicalPlanner_New(varargin)
            % 构造函数
            obj.noFlyZones = {};
            obj.minAltitude = 100;
            obj.maxAltitude = 30000;
            obj.safetyMargin = 500;
            obj.numCurvePoints = 200;
            obj.verbose = false;
            
            % GMP默认参数
            obj.lookAheadDistance = 5000;      % 前视距离5km
            obj.lookAheadAngle = pi/3;         % 前视角60°
            obj.minTurnRadius = 5000;          % 最小转弯半径5km
            obj.stepSize = 1000;               % 固定步长1km
            obj.timeStep = 0.01;               % 时间步长（参数t的增量，默认0.01=1%）
            
            % 初始化分叉树
            obj.branchTree = {};
            obj.branchIdCounter = 0;
            
            % 可视化相关
            obj.lastBaseline = [];
            obj.lastFeasiblePath = [];
            obj.allBranches = {};
            obj.enableRealtimeViz = false;
            obj.vizAxes = [];
            obj.vizFigure = [];
            obj.lastStartDir = [];  % 保存起点方向，用于可视化
            obj.lastGoalDir = [];   % 保存终点方向，用于可视化
            
            % 逐步执行规划相关状态
            obj.planningState = [];
            obj.isPlanningComplete = false;
            
            % 解析输入参数
            for i = 1:2:length(varargin)
                switch lower(varargin{i})
                    case 'noflyzones'
                        obj.noFlyZones = varargin{i+1};
                    case 'minaltitude'
                        obj.minAltitude = varargin{i+1};
                    case 'maxaltitude'
                        obj.maxAltitude = varargin{i+1};
                    case 'safetymargin'
                        obj.safetyMargin = varargin{i+1};
                    case 'numcurvepoints'
                        obj.numCurvePoints = varargin{i+1};
                    case 'verbose'
                        obj.verbose = varargin{i+1};
                    case 'lookaheaddistance'
                        obj.lookAheadDistance = varargin{i+1};
                    case 'lookaheadangle'
                        obj.lookAheadAngle = varargin{i+1};
                    case 'minturnradius'
                        obj.minTurnRadius = varargin{i+1};
                    case 'stepsize'
                        obj.stepSize = varargin{i+1};
                    case 'timestep'
                        obj.timeStep = varargin{i+1};
                    case 'enablerealtimeviz'
                        obj.enableRealtimeViz = varargin{i+1};
                    case 'vizaxes'
                        obj.vizAxes = varargin{i+1};
                end
            end
        end
        
        % 初始化规划
        function initialize(obj, startState, goalState, baseline)
            % 初始化规划状态
            % startState: [x, y, z, phi, theta] 起点状态
            % goalState: [x, y, z, phi, theta] 终点状态
            % baseline: 理想形态基线 [Nx3] 矩阵
            
            % 解析状态
            [startPos, startDir] = obj.parseState(startState);
            [goalPos, goalDir] = obj.parseState(goalState);
            
            % ========== 步骤0：预先计算所有禁飞区的安全边界（静态） ==========
            % 重要：为所有禁飞区分配唯一编号，确保禁飞区和安全边界的对应关系
            obj.noFlyZonesExpanded = {};
            obj.expandedVerticesCache = containers.Map('KeyType', 'char', 'ValueType', 'any');  % 缓存扩展顶点
            if ~isempty(obj.noFlyZones)
                zones = obj.noFlyZones;
                if ~iscell(zones)
                    zones = {zones};
                end
                
                % 确保 noFlyZones 是 cell 数组
                obj.noFlyZones = zones;
                
                for i = 1:length(zones)
                    zone = zones{i};
                    zoneExpanded = zone;  % 复制禁飞区结构
                    
                    % 为禁飞区分配唯一编号（从1开始）
                    zone.zoneIndex = i;
                    zoneExpanded.zoneIndex = i;  % 扩展禁飞区也保存相同的编号
                    
                    % 更新原始禁飞区（保存编号）
                    obj.noFlyZones{i} = zone;
                    
                    % 根据类型计算扩展后的安全边界
                    if strcmpi(zone.type, 'cylinder')
                        % 圆柱体：半径增加安全边距
                        zoneExpanded.params.radius = zone.params.radius + obj.safetyMargin;
                    elseif strcmpi(zone.type, 'box')
                        % 长方体：计算扩展后的多边形顶点
                        boxVertices = obj.getBoxVertices(zone);
                        zoneExpanded.params.expandedVertices = obj.expandPolygonBySafetyMargin(boxVertices, obj.safetyMargin);
                        % 同时缓存原始box顶点，避免重复计算
                        zoneExpanded.params.originalVertices = boxVertices;
                        % 建立缓存键（基于编号和类型，确保唯一性）
                        cacheKey = sprintf('box_%d', i);
                        obj.expandedVerticesCache(cacheKey) = zoneExpanded.params.expandedVertices;
                    elseif strcmpi(zone.type, 'hexagon_prism')
                        % 多边形柱体：计算扩展后的多边形顶点
                        if isfield(zone.params, 'vertices')
                            % 保存原始顶点，确保碰撞检测时使用原始边界
                            zoneExpanded.params.originalVertices = zone.params.vertices;
                            zoneExpanded.params.expandedVertices = obj.expandPolygonBySafetyMargin(zone.params.vertices, obj.safetyMargin);
                            % 建立缓存键（基于编号和类型，确保唯一性）
                            cacheKey = sprintf('hex_%d', i);
                            obj.expandedVerticesCache(cacheKey) = zoneExpanded.params.expandedVertices;
                        end
                    end
                    
                    % 确保索引对应关系：noFlyZonesExpanded{i} 对应 noFlyZones{i}
                    obj.noFlyZonesExpanded{i} = zoneExpanded;
                end
                
            end
            
            % 初始化规划状态
            obj.planningState = struct();
            obj.planningState.startPos = startPos(:)';
            obj.planningState.startDir = startDir;
            obj.planningState.goalPos = goalPos(:)';
            obj.planningState.goalDir = goalDir;
            obj.planningState.baseline = baseline;
            
            % 当前状态
            obj.planningState.currentPos = startPos(:)';
            obj.planningState.currentDir = startDir;
            if numel(startDir) == 2
                obj.planningState.currentDirVec = obj.directionToVector(startDir);
            else
                obj.planningState.currentDirVec = startDir(:)';
                obj.planningState.currentDirVec = obj.planningState.currentDirVec / max(1e-9, norm(obj.planningState.currentDirVec));
            end
            
            % 引导基线（动态更新）
            obj.planningState.currentGuideLine = baseline;
            obj.planningState.currentGuideLineT = 0.0;
            
            % 路径段
            obj.planningState.pathSegments = {};
            
            % 规划状态
            obj.isPlanningComplete = false;
            obj.planningState.stepCount = 0;
        end
        
        % 更新函数：执行一步规划
        function [nextPos, isComplete, status] = update(obj)
            if isempty(obj.planningState)
                nextPos = [];
                isComplete = true;
                status = 'failed';
                return;
            end
            
            if obj.isPlanningComplete
                nextPos = [];
                isComplete = true;
                status = 'complete';
                return;
            end
            
            state = obj.planningState;
            currentPos = state.currentPos;
            goalPos = state.goalPos;
            
            obj.planningState.stepCount = state.stepCount + 1;
            
            % 构建探测扇面
            % 计算当前点沿引导线的方向（用于构建扇面）
            currentGuideLineT = obj.findBaselineParameter(currentPos, state.currentGuideLine);
            nextT = min(1.0, currentGuideLineT + 0.01);
            nextPos_onBaseline = obj.interpolateBaseline(state.currentGuideLine, nextT);
            currentDirVec = (nextPos_onBaseline - currentPos) / max(1e-9, norm(nextPos_onBaseline - currentPos));
            currentDir = obj.vectorToDirection(currentDirVec);
            sector = obj.buildLookAheadSector(currentPos, currentDir, obj.lookAheadDistance, obj.lookAheadAngle);
            arcCenterPoint = currentPos(1:2) + sector.centerDir_xy * obj.lookAheadDistance;
            centerLine = [currentPos(1:2); arcCenterPoint];
            
            % 检测碰撞
            [hasCollision, collisionPoint, collidingZones, collidingZonesExpanded, collisionZoneIndex] = ...
                obj.checkCollision(centerLine, currentPos, arcCenterPoint);
            
            % ================== 调试代码：专项排查“航线5 vs 禁飞区2 二次进入漏检” ==================
            % 说明：
            % - 只在 hasCollision == false 时再做一次针对 noFlyZones{2} 的几何检查；
            % - 不改变原有逻辑，仅在命令行打印信息，便于分析具体几何配置。
            % 使用方法：
            % - 在 Test_GMP_Multi_New.m 中只跑航线5（for i = 5:5），观察禁飞区2附近的 [DEBUG] 输出。
            if ~hasCollision && ~isempty(obj.noFlyZones) && numel(obj.noFlyZones) >= 2
                try
                    zone_debug = obj.noFlyZones{2};
                    if isstruct(zone_debug) && isfield(zone_debug, 'type') && strcmpi(zone_debug.type, 'hexagon_prism') ...
                            && isfield(zone_debug, 'params') && isfield(zone_debug.params, 'vertices')
                        verts_debug = zone_debug.params.vertices;
                        debugIntersections = obj.lineSegmentPolygonIntersection(centerLine(1, :), centerLine(2, :), verts_debug);
                        if ~isempty(debugIntersections)
                            fprintf('[DEBUG-GMP] step=%d: centerLine 与 禁飞区2 多边形有 %d 个交点，但 checkCollision 返回 hasCollision=false。\n', ...
                                obj.planningState.stepCount, size(debugIntersections, 1));
                            fprintf('             currentPos = [%.3f, %.3f, %.3f]\n', currentPos(1), currentPos(2), currentPos(3));
                            fprintf('             arcCenterPoint = [%.3f, %.3f]\n', arcCenterPoint(1), arcCenterPoint(2));
                            fprintf('             centerLine P1 = [%.3f, %.3f], P2 = [%.3f, %.3f]\n', ...
                                centerLine(1, 1), centerLine(1, 2), centerLine(2, 1), centerLine(2, 2));
                            fprintf('             debugIntersections(1,:) = [%.3f, %.3f]\n', ...
                                debugIntersections(1, 1), debugIntersections(1, 2));
                        end
                    end
                catch
                    % 调试代码失败时静默忽略，避免影响主流程
                end
            end
            
            % 处理碰撞或无碰撞
            if ~hasCollision
                status = 'normal';
                nextPos = obj.advanceAlongBaseline(currentPos, state.currentGuideLine, currentGuideLineT);
                obj.clearVisualizationData();
            else
                status = 'collision';
                
                % 步骤1：根据碰撞点确定禁飞区并查找交点
                intersectionPoints = [];
                targetZone = [];
                targetZoneExpanded = [];
                
                % 优先处理碰撞点对应的禁飞区
                if ~isempty(collisionPoint) && ~isempty(collisionZoneIndex) && collisionZoneIndex > 0 && collisionZoneIndex <= length(collidingZones)
                    targetZone = collidingZones{collisionZoneIndex};
                    targetZoneExpanded = collidingZonesExpanded{collisionZoneIndex};
                    intersectionPoints = obj.findSectorBoundarySafetyMarginIntersections(sector, {targetZone}, {targetZoneExpanded});
                end
                
                % 如果优先禁飞区没有交点，尝试所有碰撞的禁飞区
                if isempty(intersectionPoints)
                    for z = 1:length(collidingZones)
                        targetZone = collidingZones{z};
                        targetZoneExpanded = collidingZonesExpanded{z};
                        intersectionPoints = obj.findSectorBoundarySafetyMarginIntersections(sector, {targetZone}, {targetZoneExpanded});
                        if ~isempty(intersectionPoints)
                            break;
                        end
                    end
                end
                
                if isempty(intersectionPoints)
                    obj.isPlanningComplete = true;
                    nextPos = [];
                    isComplete = true;
                    status = 'failed';
                    return;
                end
                
                % 步骤2：在所有交点中选择控制点并生成新的导航路径
                [newGuideLine, ~, ~, P_control_left, P_control_right, controlDir_left, controlDir_right] = ...
                    obj.constructNewFeasibleTrajectories(currentPos, currentDir, state.currentGuideLine, ...
                    intersectionPoints, state.goalPos, state.goalDir, collisionPoint, state.startPos, state.startDir);
                
                if isempty(newGuideLine)
                    obj.isPlanningComplete = true;
                    nextPos = [];
                    isComplete = true;
                    status = 'failed';
                    return;
                end
                
                % 保存控制点信息
                obj.saveControlPoints(intersectionPoints, P_control_left, P_control_right, controlDir_left, controlDir_right);
                
                % 步骤3：在新的导航路径上获取下一个点
                obj.planningState.currentGuideLine = newGuideLine;
                newGuideLineT = obj.findBaselineParameter(currentPos, newGuideLine);
                obj.planningState.currentGuideLineT = newGuideLineT;
                currentPos_onBaseline = obj.interpolateBaseline(newGuideLine, newGuideLineT);
                obj.planningState.currentPos = currentPos_onBaseline;
                nextPos = obj.advanceAlongBaseline(currentPos_onBaseline, newGuideLine, newGuideLineT);
            end
            
            % 关键检查：在更新状态前，检查是否到达终点
            % 这是唯一一个终止检查点，必须确保不会漏掉
            % 使用更严格的阈值：stepSize * 1.5，避免在终点附近反复循环
            distToGoal = norm(nextPos - goalPos);
            if distToGoal <= obj.stepSize * 1.5
                % 已经到达终点，设置完成标志
                obj.isPlanningComplete = true;
                obj.planningState.currentPos = goalPos;  % 确保位置精确设置为终点
                isComplete = true;
                status = 'complete';
                if obj.verbose
                    fprintf('到达终点，总步数: %d, 距离: %.1f m (阈值: %.1f m)\n', ...
                        obj.planningState.stepCount, distToGoal, obj.stepSize * 1.5);
                end
                return;
            end
            
            % 更新状态（只有在未到达终点时才更新）
            obj.updateState(nextPos, goalPos);
            
            % 保存可视化数据
            obj.lastSector = sector;
            obj.lastGuideLine = obj.planningState.currentGuideLine;
            obj.lastCurrentPos = currentPos;
            obj.lastCenterLine = centerLine;
            if hasCollision
                obj.lastCollisionPoints = struct('position', [collisionPoint, currentPos(3)], 'zones', collidingZones);
            else
                obj.lastCollisionPoints = [];
            end
            
            isComplete = false;
        end
        
        % 检测碰撞
        function [hasCollision, collisionPoint, collidingZones, collidingZonesExpanded, collisionZoneIndex] = checkCollision(obj, centerLine, currentPos, arcCenterPoint)
            hasCollision = false;
            collidingZones = {};
            collidingZonesExpanded = {};
            allCollisionPoints = [];
            allCollisionZoneIndices = [];
            
            if isempty(obj.noFlyZones)
                collisionPoint = [];
                collisionZoneIndex = [];
                return;
            end
            
                zones = obj.noFlyZones;
                if ~iscell(zones)
                    zones = {zones};
                end
                
                for z = 1:length(zones)
                    zone = zones{z};
                collisionPoint_zone = [];
                    startInZone = obj.checkPointInZoneWithoutSafetyMargin([currentPos(1:2), currentPos(3)], zone, z);
                    endInZone = obj.checkPointInZoneWithoutSafetyMargin([arcCenterPoint, currentPos(3)], zone, z);
                    
                % 多边形类型统一处理
                if strcmpi(zone.type, 'box') || (strcmpi(zone.type, 'hexagon_prism') && isfield(zone.params, 'vertices'))
                    vertices = obj.getOriginalVertices(zone, z);
                    if ~isempty(vertices)
                        intersections = obj.lineSegmentPolygonIntersection(centerLine(1, :), centerLine(2, :), vertices);
                        if ~isempty(intersections)
                            lineVec = centerLine(2, :) - centerLine(1, :);
                            lineLen = norm(lineVec);
                            if lineLen > 1e-9
                                distances = zeros(size(intersections, 1), 1);
                                for i = 1:size(intersections, 1)
                                    toPt = intersections(i, :) - centerLine(1, :);
                                    t = dot(toPt, lineVec) / (lineLen * lineLen);
                                    if t >= 0 && t <= 1 && norm(toPt - t * lineVec) < 1e-6
                                        distances(i) = norm(intersections(i, :) - centerLine(1, :));
                                    else
                                        distances(i) = inf;
                                    end
                                end
                                [minDist, nearestIdx] = min(distances);
                                if minDist < inf
                                    collisionPoint_zone = intersections(nearestIdx, :);
                                    hasCollision = true;
                                    collidingZones{end+1} = zone;
                                    collidingZonesExpanded{end+1} = obj.noFlyZonesExpanded{z};
                                end
                            end
                        end
                        
                        % ================== 采样兜底：处理“端点在外但中间穿越”的情况 ==================
                        % 仅在：
                        %   - 原始线段-多边形交点为空；
                        %   - 且当前点/终点都不在禁飞区内
                        % 时启用，避免与正常解析解重复。
                        if isempty(collisionPoint_zone) && ~startInZone && ~endInZone
                            numSamples = 40;  % 采样点数，越大越精细，但计算量增加
                            for sIdx = 1:numSamples
                                alpha = sIdx / (numSamples + 1);
                                sample_xy = (1 - alpha) * centerLine(1, :) + alpha * centerLine(2, :);
                                sample_pos = [sample_xy, currentPos(3)];
                                if obj.checkPointInZoneWithoutSafetyMargin(sample_pos, zone, z)
                                    collisionPoint_zone = sample_xy;
                                    hasCollision = true;
                                    collidingZones{end+1} = zone;
                                    collidingZonesExpanded{end+1} = obj.noFlyZonesExpanded{z};
                                    break;
                                end
                            end
                        end
                        % =======================================================================
                    end
                elseif strcmpi(zone.type, 'cylinder')
                        zoneCenter = zone.center(1:2);
                        radius = zone.params.radius;
                        lineDir = centerLine(2, :) - centerLine(1, :);
                        lineLen = norm(lineDir);
                        if lineLen > 1e-9
                            lineDir = lineDir / lineLen;
                            toCenter = zoneCenter - centerLine(1, :);
                        proj = max(0, min(lineLen, dot(toCenter, lineDir)));
                            closestPoint = centerLine(1, :) + proj * lineDir;
                        if norm(closestPoint - zoneCenter) <= radius
                            a = 1;
                                b = 2 * dot(centerLine(1, :) - zoneCenter, lineDir);
                                c = dot(centerLine(1, :) - zoneCenter, centerLine(1, :) - zoneCenter) - radius^2;
                                discriminant = b^2 - 4*a*c;
                                if discriminant >= 0
                                    sqrt_disc = sqrt(discriminant);
                                    t1 = (-b - sqrt_disc) / (2*a);
                                    t2 = (-b + sqrt_disc) / (2*a);
                                    candidates = [];
                                if t1 >= -1e-6 && t1 <= lineLen + 1e-6
                                    candidates = [candidates; centerLine(1, :) + max(0, min(lineLen, t1)) * lineDir];
                                    end
                                if t2 >= -1e-6 && t2 <= lineLen + 1e-6 && abs(t2 - t1) > 1e-6
                                    candidates = [candidates; centerLine(1, :) + max(0, min(lineLen, t2)) * lineDir];
                                        end
                                if ~isempty(candidates)
                                    [~, nearestIdx] = min(vecnorm(candidates - centerLine(1, :), 2, 2));
                                    collisionPoint_zone = candidates(nearestIdx, :);
                                        hasCollision = true;
                                        collidingZones{end+1} = zone;
                                        collidingZonesExpanded{end+1} = obj.noFlyZonesExpanded{z};
                                end
                            end
                        end
                    end
                end
                    
                    if isempty(collisionPoint_zone)
                        if startInZone
                            collisionPoint_zone = currentPos(1:2);
                        elseif endInZone
                            collisionPoint_zone = arcCenterPoint;
                    end
                    if ~isempty(collisionPoint_zone)
                            hasCollision = true;
                            collidingZones{end+1} = zone;
                            collidingZonesExpanded{end+1} = obj.noFlyZonesExpanded{z};
                        end
                    end
                    
                    if ~isempty(collisionPoint_zone)
                        allCollisionPoints = [allCollisionPoints; collisionPoint_zone];
                    allCollisionZoneIndices = [allCollisionZoneIndices; length(collidingZones)];
                    end
                end
                
                if ~isempty(allCollisionPoints)
                [~, nearestIdx] = min(vecnorm(allCollisionPoints - centerLine(1, :), 2, 2));
                    collisionPoint = allCollisionPoints(nearestIdx, :);
                    collisionZoneIndex = allCollisionZoneIndices(nearestIdx);
            else
                collisionPoint = [];
                collisionZoneIndex = [];
                    end
                end
            
        % 处理碰撞
        function [nextPos, status] = handleCollision(obj, currentPos, currentDir, state, sector, ...
                collisionPoint, collidingZones, collidingZonesExpanded, collisionZoneIndex)
                status = 'collision';
                
            % 优先处理碰撞点对应的禁飞区
            if ~isempty(collisionPoint) && ~isempty(collisionZoneIndex) && collisionZoneIndex > 0 && collisionZoneIndex <= length(collidingZones)
                    zone = collidingZones{collisionZoneIndex};
                    zoneExpanded = collidingZonesExpanded{collisionZoneIndex};
                    intersectionPoints = obj.findSectorBoundarySafetyMarginIntersections(sector, {zone}, {zoneExpanded});
                if ~isempty(intersectionPoints)
                    [trajectory, ~, ~, P_control_left, P_control_right, controlDir_left, controlDir_right] = ...
                        obj.constructNewFeasibleTrajectories(currentPos, currentDir, state.currentGuideLine, ...
                        intersectionPoints, state.goalPos, state.goalDir, collisionPoint, state.startPos, state.startDir);
                    if ~isempty(trajectory)
                        obj.saveControlPoints(intersectionPoints, P_control_left, P_control_right, controlDir_left, controlDir_right);
                        nextPos = obj.updateGuideLineAndAdvance(currentPos, trajectory);
                        return;
                    end
                end
                    end
                    
            % 尝试所有碰撞的禁飞区
                    for z = 1:length(collidingZones)
                        zone = collidingZones{z};
                zoneExpanded = collidingZonesExpanded{z};
                        intersectionPoints = obj.findSectorBoundarySafetyMarginIntersections(sector, {zone}, {zoneExpanded});
                        if isempty(intersectionPoints)
                            continue;
                        end
                [trajectory, ~, ~, P_control_left, P_control_right, controlDir_left, controlDir_right] = ...
                    obj.constructNewFeasibleTrajectories(currentPos, currentDir, state.currentGuideLine, ...
                    intersectionPoints, state.goalPos, state.goalDir, collisionPoint, state.startPos, state.startDir);
                        if ~isempty(trajectory)
                    obj.saveControlPoints(intersectionPoints, P_control_left, P_control_right, controlDir_left, controlDir_right);
                    nextPos = obj.updateGuideLineAndAdvance(currentPos, trajectory);
                    return;
                    end
                end
                
            % 无法找到可行轨迹
                    obj.isPlanningComplete = true;
                    nextPos = [];
                    status = 'failed';
        end
        
        % 更新引导线并前进
        function nextPos = updateGuideLineAndAdvance(obj, currentPos, newGuideLine)
            obj.planningState.currentGuideLine = newGuideLine;
            newGuideLineT = obj.findBaselineParameter(currentPos, newGuideLine);
            obj.planningState.currentGuideLineT = newGuideLineT;
            currentPos_onBaseline = obj.interpolateBaseline(newGuideLine, newGuideLineT);
            obj.planningState.currentPos = currentPos_onBaseline;
            nextPos = obj.advanceAlongBaseline(currentPos_onBaseline, newGuideLine, newGuideLineT);
        end
        
        % 保存控制点信息
        function saveControlPoints(obj, intersectionPoints, P_control_left, P_control_right, controlDir_left, controlDir_right)
                obj.lastIntersectionPoints = intersectionPoints;
                obj.lastControlPoint_left = P_control_left;
                obj.lastControlPoint_right = P_control_right;
                obj.lastControlDir_left = controlDir_left;
                obj.lastControlDir_right = controlDir_right;
        end
        
        % 清空可视化数据
        function clearVisualizationData(obj)
            obj.lastIntersectionPoints = [];
            obj.lastControlPoint_left = [];
            obj.lastControlPoint_right = [];
            obj.lastControlDir_left = [];
            obj.lastControlDir_right = [];
        end
        
        % 更新状态
        function updateState(obj, nextPos, goalPos)
            nextT = obj.findBaselineParameter(nextPos, obj.planningState.currentGuideLine);
            nextT2 = min(1.0, nextT + 0.01);
            nextPos2 = obj.interpolateBaseline(obj.planningState.currentGuideLine, nextT2);
            nextDirVec = (nextPos2 - nextPos) / max(1e-9, norm(nextPos2 - nextPos));
            nextDir = obj.vectorToDirection(nextDirVec);
            
            segment = obj.connectWithSpline(obj.planningState.currentPos, nextPos, obj.planningState.currentGuideLine);
            obj.planningState.pathSegments{end+1} = segment;
            
            obj.planningState.currentPos = nextPos;
            obj.planningState.currentDir = nextDir;
            obj.planningState.currentDirVec = nextDirVec;
            obj.planningState.currentGuideLineT = nextT;
        end
        
        % 沿基线前进一步
        function nextPos = advanceAlongBaseline(obj, currentPos, guideLine, currentT)
            % 沿引导基线前进一步
            % currentPos: 当前点位置
            % guideLine: 引导基线
            % currentT: 当前点在基线上的参数t
            % nextPos: 下一个点位置
            
            baselineLength = obj.calculatePathLength(guideLine);
            if baselineLength < 1e-9
                nextPos = currentPos;
                return;
            end
            
            % 确保currentPos在基线上
            currentPos_onBaseline = obj.interpolateBaseline(guideLine, currentT);
            if norm(currentPos - currentPos_onBaseline) > 1.0
                currentPos = currentPos_onBaseline;
            end
            
            % 计算t增量
            tIncrement = obj.stepSize / baselineLength;
            minTIncrement = max(tIncrement, 1e-4);
            nextT = min(0.99, currentT + minTIncrement);
            
            % 计算下一个点
            nextPos = obj.interpolateBaseline(guideLine, nextT);
            
            % 验证移动距离
            actualMoveDist = norm(nextPos - currentPos);
            if actualMoveDist < obj.stepSize * 0.1
                % 如果移动距离太小，增加t增量
                nextT = min(0.99, currentT + minTIncrement * 2);
                nextPos = obj.interpolateBaseline(guideLine, nextT);
            end
        end
        
        % 解析状态向量
        function [pos, dir] = parseState(obj, state)
            % 解析状态向量 [x, y, z, phi, theta] 为位置和方向
            % state: [x, y, z, phi, theta] 或 [x, y, z, vx, vy, vz]
            % pos: [x, y, z]
            % dir: [phi, theta] 或 [vx, vy, vz]
            
            if numel(state) >= 3
                pos = state(1:3);
            else
                error('状态向量必须至少包含3个元素（位置）');
            end
            
            if numel(state) >= 5
                % 球坐标方向 [phi, theta]
                dir = state(4:5);
            elseif numel(state) >= 6
                % 3D向量方向 [vx, vy, vz]
                dir = state(4:6);
            else
                % 默认方向
                dir = [0, pi/2];
            end
        end
        
        % 将方向转换为3D单位向量
        function vec = directionToVector(obj, dir)
            % 将方向转换为3D单位向量
            % dir: [phi, theta] 或 [vx, vy, vz]
            % vec: [vx, vy, vz] 单位向量
            
            if numel(dir) == 2
                % 球坐标 [phi, theta]
                phi = dir(1);
                theta = dir(2);
                vec = [cos(phi)*sin(theta), sin(phi)*sin(theta), cos(theta)];
            else
                % 已经是3D向量
                vec = dir(:)';
                vec = vec / max(1e-9, norm(vec));
            end
        end
        
        % 将3D单位向量转换为球坐标方向
        function dir = vectorToDirection(obj, vec)
            % 将3D单位向量转换为球坐标方向 [phi, theta]
            % vec: [vx, vy, vz] 单位向量
            % dir: [phi, theta] 球坐标方向
            
            vec = vec(:)';
            vec = vec / max(1e-9, norm(vec));
            
            x = vec(1);
            y = vec(2);
            z = vec(3);
            
            % 计算俯仰角theta（从Z轴向下）
            theta = acos(max(-1, min(1, z)));
            
            % 计算方位角phi（在XY平面内，从X轴逆时针）
            if abs(x) < 1e-9 && abs(y) < 1e-9
                phi = 0;  % 在Z轴上，方位角任意，设为0
            else
                phi = atan2(y, x);
            end
            
            dir = [phi, theta];
        end
        
        % 计算路径长度
        function length = calculatePathLength(obj, path)
            % 计算路径长度
            if size(path, 1) < 2
                length = 0;
                return;
            end
            diffs = diff(path, 1, 1);
            length = sum(sqrt(sum(diffs.^2, 2)));
        end
        
        % 找到点在基线上最接近的参数t
        function t = findBaselineParameter(obj, point, baseline)
            % 找到点在基线上最接近的参数t
            distances = vecnorm(baseline - point(:)', 2, 2);
            [~, idx] = min(distances);
            t = (idx - 1) / (size(baseline, 1) - 1);
            t = max(0, min(1, t));
        end
        
        % 在基线上插值
        function pt = interpolateBaseline(obj, baseline, t)
            % 在基线上插值
            t = max(0, min(1, t));
            idx = t * (size(baseline, 1) - 1) + 1;
            idxLow = floor(idx);
            idxHigh = ceil(idx);
            idxLow = max(1, min(size(baseline, 1), idxLow));
            idxHigh = max(1, min(size(baseline, 1), idxHigh));
            
            if idxLow == idxHigh
                pt = baseline(idxLow, :);
            else
                alpha = idx - idxLow;
                pt = (1 - alpha) * baseline(idxLow, :) + alpha * baseline(idxHigh, :);
            end
        end
        
        % 构建航迹坐标系
        function frame = buildTrajectoryFrame(obj, currentPos, currentDir)
            % 构建航迹坐标系
            % currentPos: 当前点位置 [x, y, z]
            % currentDir: 当前方向 [phi, theta] 或 3D单位向量
            % frame: 结构体，包含 e_x, e_y, e_z 三个坐标轴单位向量
            
            % 将方向转换为3D单位向量
            if numel(currentDir) == 2
                e_x = obj.directionToVector(currentDir);
            else
                e_x = currentDir(:)';
                e_x = e_x / max(1e-9, norm(e_x));
            end
            
            % X轴：沿当前方向
            % Y轴：在XY平面内垂直于X轴（右手坐标系）
            % Z轴：垂直向上
            
            % 计算Y轴（在XY平面内垂直于X轴）
            e_x_xy = e_x(1:2);
            e_x_xy = e_x_xy / max(1e-9, norm(e_x_xy));
            e_y_xy = [-e_x_xy(2), e_x_xy(1)];  % 逆时针旋转90度
            e_y = [e_y_xy, 0];
            
            % Z轴：垂直向上
            e_z = [0, 0, 1];
            
            frame = struct();
            frame.e_x = e_x;
            frame.e_y = e_y;
            frame.e_z = e_z;
        end
        
        % 构建前视感知扇面
        function sector = buildLookAheadSector(obj, currentPos, currentDir, lookAheadDistance, lookAheadAngle)
            % 构建前视感知扇面（左右对称）
            % currentPos: 当前点位置 [x, y, z]（扇面中心）
            % currentDir: 当前方向 [phi, theta] 或 3D单位向量（扇面中心方向）
            % lookAheadDistance: 前视距离L（米）（扇面半径）
            % lookAheadAngle: 前视角θ（弧度）（扇面总角度）
            % sector: 结构体，包含扇面的边界点
            
            % 构建航迹坐标系
            frame = obj.buildTrajectoryFrame(currentPos, currentDir);
            
            % 扇面中心方向（沿X轴，即当前方向）
            centerDir = frame.e_x;
            
            % 扇面角度的一半（确保左右对称）
            halfAngle = lookAheadAngle / 2;
            
            % 将中心方向转换到XY平面
            centerDir_xy = centerDir(1:2);
            centerDir_xy = centerDir_xy / max(1e-9, norm(centerDir_xy));
            
            % 计算左右边界方向（在XY平面内，相对于中心方向对称旋转）
            cos_half = cos(halfAngle);
            sin_half = sin(halfAngle);
            
            % 左侧边界：逆时针旋转 +halfAngle
            R_left = [cos_half, -sin_half; sin_half, cos_half];
            leftDir_xy = (R_left * centerDir_xy(:))';
            
            % 右侧边界：逆时针旋转 -halfAngle
            R_right = [cos_half, sin_half; -sin_half, cos_half];
            rightDir_xy = (R_right * centerDir_xy(:))';
            
            % 计算左右边界点（在XY平面）
            leftBoundary = currentPos(1:2) + leftDir_xy * lookAheadDistance;
            rightBoundary = currentPos(1:2) + rightDir_xy * lookAheadDistance;
            
            % 生成扇面圆弧点（在XY平面）
            numArcPoints = max(20, ceil(lookAheadDistance / 100));
            arcPoints = zeros(numArcPoints, 2);
            for i = 1:numArcPoints
                angle = -halfAngle + (i-1) * (2*halfAngle) / (numArcPoints-1);
                R_angle = [cos(angle), -sin(angle); sin(angle), cos(angle)];
                dir_xy = (R_angle * centerDir_xy(:))';
                arcPoints(i, :) = currentPos(1:2) + dir_xy * lookAheadDistance;
            end
            
            % 计算中心方向的角度（用于圆弧参数方程）
            centerAngle = atan2(centerDir_xy(2), centerDir_xy(1));
            
            % 构建扇面结构体
            sector = struct();
            sector.center = currentPos;
            sector.centerDir = centerDir;
            sector.centerDir_xy = centerDir_xy;
            sector.centerAngle = centerAngle;  % 中心方向的角度（弧度）
            sector.halfAngle = halfAngle;  % 半角（弧度）
            sector.lookAheadDistance = lookAheadDistance;
            sector.lookAheadAngle = lookAheadAngle;
            sector.leftBoundary = [leftBoundary, currentPos(3)];
            sector.rightBoundary = [rightBoundary, currentPos(3)];
            sector.arcPoints = [arcPoints, repmat(currentPos(3), numArcPoints, 1)];
        end
        
        % 查找基线与禁飞区原始边界的交点（碰撞点）
        function collisionPoints = findBaselineSafetyMarginIntersections(obj, baseline, t_start, t_end, sector)
            % 查找在探测扇面内，引导基线与禁飞区原始边界的交点（碰撞点）
            % baseline: 引导基线
            % t_start, t_end: 参数范围
            % sector: 探测扇面
            % collisionPoints: 碰撞点列表（结构体数组）
            
            collisionPoints = [];
            
            if isempty(obj.noFlyZones)
                return;
            end
            
            zones = obj.noFlyZones;
            if ~iscell(zones)
                zones = {zones};
            end
            
            % 在参数范围内采样基线
            numSamples = max(50, ceil(obj.lookAheadDistance / 50));
            t_samples = linspace(t_start, t_end, numSamples);
            
            for z = 1:length(zones)
                zone = zones{z};
                
                % 检查每个采样点是否在禁飞区内（不加安全距离）
                for i = 1:length(t_samples)
                    t = t_samples(i);
                    pt = obj.interpolateBaseline(baseline, t);
                    
                    % 检查点是否在探测扇面内
                    if ~obj.isPointInSector(pt, sector)
                        continue;
                    end
                    
                    % 检查点是否在禁飞区内（不加安全距离）
                    if obj.checkPointInZoneWithoutSafetyMargin(pt, zone)
                        % 找到进入禁飞区的点，查找精确交点
                        if i > 1
                            t1 = t_samples(i-1);
                            pt1 = obj.interpolateBaseline(baseline, t1);
                            if ~obj.checkPointInZoneWithoutSafetyMargin(pt1, zone)
                                % 从外部进入，查找交点
                                t_intersect = obj.findIntersectionPointWithZoneBoundary(baseline, t1, t, zone, true);
                                if ~isempty(t_intersect)
                                    pt_intersect = obj.interpolateBaseline(baseline, t_intersect);
                                    collisionPoints = [collisionPoints; struct('position', pt_intersect, 'zone', zone)];
                                end
                            end
                        end
                    else
                        % 点在禁飞区外，检查是否从内部离开
                        if i > 1
                            t1 = t_samples(i-1);
                            pt1 = obj.interpolateBaseline(baseline, t1);
                            if obj.checkPointInZoneWithoutSafetyMargin(pt1, zone)
                                % 从内部离开，查找交点
                                t_intersect = obj.findIntersectionPointWithZoneBoundary(baseline, t1, t, zone, false);
                                if ~isempty(t_intersect)
                                    pt_intersect = obj.interpolateBaseline(baseline, t_intersect);
                                    collisionPoints = [collisionPoints; struct('position', pt_intersect, 'zone', zone)];
                                end
                            end
                        end
                    end
                end
            end
        end
        
        % 检查点是否在探测扇面内
        function inSector = isPointInSector(obj, point, sector)
            % 检查点是否在探测扇面内
            dist_to_center = norm(point(1:2) - sector.center(1:2));
            if dist_to_center > sector.lookAheadDistance
                inSector = false;
                return;
            end
            
            dir_to_point_xy = point(1:2) - sector.center(1:2);
            if norm(dir_to_point_xy) < 1e-9
                inSector = true;
                return;
            end
            dir_to_point_xy = dir_to_point_xy / norm(dir_to_point_xy);
            
            centerDir_xy = sector.centerDir(1:2);
            centerDir_xy = centerDir_xy / max(1e-9, norm(centerDir_xy));
            
            cos_angle = dot(dir_to_point_xy, centerDir_xy);
            cos_angle = max(-1, min(1, cos_angle));
            angle = acos(cos_angle);
            
            halfAngle = sector.lookAheadAngle / 2;
            inSector = (angle <= halfAngle);
        end
        
        % 检查点是否在禁飞区内（不加安全距离）
        function inZone = checkPointInZoneWithoutSafetyMargin(obj, position, zone, zoneIndex)
            % 检查点是否在禁飞区内（不加安全距离）
            % zoneIndex: 可选参数，如果提供，直接使用索引访问缓存数据，避免查找
            if nargin < 4
                zoneIndex = [];
            end
            
            if strcmpi(zone.type, 'cylinder')
                dist = norm(position(1:2) - zone.center(1:2));
                inZone = (dist <= zone.params.radius) && ...
                         (position(3) >= zone.params.zMin) && ...
                         (position(3) <= zone.params.zMax);
            elseif strcmpi(zone.type, 'box')
                % box类型：使用正确的点在多边形内判断
                % 如果提供了索引，直接使用索引访问（最安全、最快）
                boxVertices = [];
                if ~isempty(zoneIndex) && zoneIndex > 0 && zoneIndex <= length(obj.noFlyZonesExpanded)
                    if isfield(obj.noFlyZonesExpanded{zoneIndex}.params, 'originalVertices')
                        boxVertices = obj.noFlyZonesExpanded{zoneIndex}.params.originalVertices;
                    end
                elseif isfield(zone, 'zoneIndex') && zone.zoneIndex > 0 && zone.zoneIndex <= length(obj.noFlyZonesExpanded)
                    % 如果zone本身有编号，使用编号访问
                    if isfield(obj.noFlyZonesExpanded{zone.zoneIndex}.params, 'originalVertices')
                        boxVertices = obj.noFlyZonesExpanded{zone.zoneIndex}.params.originalVertices;
                    end
                end
                % 如果找不到缓存的，则计算
                if isempty(boxVertices)
                    boxVertices = obj.getBoxVertices(zone);
                end
                size_half = zone.params.size / 2;
                inZone = obj.isPointInPolygon(position(1:2), boxVertices) && ...
                         (position(3) >= zone.center(3) - size_half(3)) && ...
                         (position(3) <= zone.center(3) + size_half(3));
            elseif strcmpi(zone.type, 'hexagon_prism')
                % 使用点在多边形内的判断
                % 优先使用缓存的原始顶点（如果有编号）
                vertices = [];
                if ~isempty(zoneIndex) && zoneIndex > 0 && zoneIndex <= length(obj.noFlyZonesExpanded)
                    if isfield(obj.noFlyZonesExpanded{zoneIndex}.params, 'originalVertices')
                        vertices = obj.noFlyZonesExpanded{zoneIndex}.params.originalVertices;
                    end
                elseif isfield(zone, 'zoneIndex') && zone.zoneIndex > 0 && zone.zoneIndex <= length(obj.noFlyZonesExpanded)
                    % 如果zone本身有编号，使用编号访问
                    if isfield(obj.noFlyZonesExpanded{zone.zoneIndex}.params, 'originalVertices')
                        vertices = obj.noFlyZonesExpanded{zone.zoneIndex}.params.originalVertices;
                    end
                end
                % 如果找不到缓存的，使用原始禁飞区的vertices
                if isempty(vertices) && isfield(zone.params, 'vertices')
                    vertices = zone.params.vertices;
                end
                if ~isempty(vertices)
                    inZone = obj.isPointInPolygon(position(1:2), vertices) && ...
                             (position(3) >= zone.params.zMin) && ...
                             (position(3) <= zone.params.zMax);
                else
                    inZone = false;
                end
            else
                inZone = false;
            end
        end
        
        % 使用二分法查找基线与禁飞区原始边界的交点
        function t_intersect = findIntersectionPointWithZoneBoundary(obj, baseline, t1, t2, zone, isEntering)
            % 使用二分法查找基线与禁飞区原始边界的交点
            tolerance = 1e-6;
            maxIter = 20;
            
            pt1 = obj.interpolateBaseline(baseline, t1);
            pt2 = obj.interpolateBaseline(baseline, t2);
            
            in1 = obj.checkPointInZoneWithoutSafetyMargin(pt1, zone);
            in2 = obj.checkPointInZoneWithoutSafetyMargin(pt2, zone);
            
            if isEntering
                if in1 || ~in2
                    t_intersect = [];
                    return;
                end
            else
                if ~in1 || in2
                    t_intersect = [];
                    return;
                end
            end
            
            % 二分查找
            for iter = 1:maxIter
                t_mid = (t1 + t2) / 2;
                pt_mid = obj.interpolateBaseline(baseline, t_mid);
                in_mid = obj.checkPointInZoneWithoutSafetyMargin(pt_mid, zone);
                
                if abs(t2 - t1) < tolerance
                    t_intersect = t_mid;
                    return;
                end
                
                if isEntering
                    if in_mid
                        t2 = t_mid;
                    else
                        t1 = t_mid;
                    end
                else
                    if in_mid
                        t1 = t_mid;
                    else
                        t2 = t_mid;
                    end
                end
            end
            
            t_intersect = (t1 + t2) / 2;
        end
        
        % 检查点是否在多边形内
        function inPolygon = isPointInPolygon(obj, point_xy, vertices)
            % 使用射线法判断点是否在多边形内
            x = point_xy(1);
            y = point_xy(2);
            n = size(vertices, 1);
            inside = false;
            
            j = n;
            for i = 1:n
                xi = vertices(i, 1);
                yi = vertices(i, 2);
                xj = vertices(j, 1);
                yj = vertices(j, 2);
                
                if ((yi > y) ~= (yj > y)) && (x < (xj - xi) * (y - yi) / (yj - yi) + xi)
                    inside = ~inside;
                end
                j = i;
            end
            
            inPolygon = inside;
        end
        
        % 查找扇面边界与安全边距的交点
        function intersectionPoints = findSectorBoundarySafetyMarginIntersections(obj, sector, collidingZones, collidingZonesExpanded)
            % 计算扇面边界（圆弧和左右边界）与禁飞区安全边距的交点
            % sector: 扇面结构体
            % collidingZones: 发生碰撞的禁飞区列表（cell数组），如果为空或未提供，则对所有禁飞区查找
            % collidingZonesExpanded: 对应的扩展禁飞区列表（可选，如果提供则直接使用，避免查找）
            % intersectionPoints: 交点列表（每个交点包含position和zone）
            % 注意：使用预先计算的安全边界（obj.noFlyZonesExpanded）
            
            intersectionPoints = [];
            
            % 确定要处理的禁飞区列表（原始禁飞区）
            if nargin < 3 || isempty(collidingZones)
                % 如果没有提供碰撞的禁飞区，则对所有禁飞区查找（向后兼容）
                if isempty(obj.noFlyZones)
                    return;
                end
                zones = obj.noFlyZones;
                if ~iscell(zones)
                    zones = {zones};
                end
                zonesExpanded = obj.noFlyZonesExpanded;  % 直接使用所有扩展禁飞区
            else
                % 只对发生碰撞的禁飞区查找交点
                zones = collidingZones;
                if ~iscell(zones)
                    zones = {zones};
                end
                
                % 如果提供了扩展禁飞区列表，直接使用（避免查找）
                if nargin >= 4 && ~isempty(collidingZonesExpanded)
                    zonesExpanded = collidingZonesExpanded;
                    if ~iscell(zonesExpanded)
                        zonesExpanded = {zonesExpanded};
                    end
                else
                    % 否则需要查找对应的扩展禁飞区
                    zonesExpanded = {};
                    zones_original = obj.noFlyZones;
                    if ~iscell(zones_original)
                        zones_original = {zones_original};
                    end
                    for z = 1:length(zones)
                        zone = zones{z};
                        zoneExpanded_found = [];
                        % 使用isequal比较结构体（MATLAB中结构体不能使用==比较）
                        for i = 1:length(zones_original)
                            if isequal(zone, zones_original{i})
                                zoneExpanded_found = obj.noFlyZonesExpanded{i};
                                break;
                            end
                        end
                        zonesExpanded{end+1} = zoneExpanded_found;
                    end
                end
            end
            
            % 对每个禁飞区，查找扇面边界（圆弧和左右边界线段）与安全边距的交点
            % 注意：左右边界是线段（从扇面中心到左右边界点），不是射线
            % 使用预先计算的安全边界（obj.noFlyZonesExpanded）
            for z = 1:length(zones)
                zone = zones{z};
                zoneExpanded = zonesExpanded{z};  % 直接使用已提供的扩展禁飞区
                
                % 如果扩展禁飞区为空，跳过
                if isempty(zoneExpanded)
                    continue;
                end
                
                arc_intersections = obj.findAllArcSafetyMarginIntersections(sector, zoneExpanded);
                    for i = 1:size(arc_intersections, 1)
                        pt_xy = arc_intersections(i, :);
                    pt = [pt_xy, sector.center(3)];
                        intersectionPoints = [intersectionPoints; struct('position', pt, 'zone', zone, 'type', 'arc')];
                    end
                
                left_boundary_intersections = obj.findAllBoundarySegmentSafetyMarginIntersections(sector.center(1:2), sector.leftBoundary(1:2), zoneExpanded);
                for i = 1:length(left_boundary_intersections)
                    pt_left = left_boundary_intersections{i};
                    if numel(pt_left) == 2
                        pt_left = [pt_left, sector.center(3)];
                    end
                    isDuplicate = false;
                    for j = 1:length(intersectionPoints)
                        if norm(intersectionPoints(j).position(1:2) - pt_left(1:2)) < 2.0
                            isDuplicate = true;
                            break;
                        end
                    end
                    if ~isDuplicate
                        intersectionPoints = [intersectionPoints; struct('position', pt_left, 'zone', zone, 'type', 'boundary_left')];
                    end
                end
                
                right_boundary_intersections = obj.findAllBoundarySegmentSafetyMarginIntersections(sector.center(1:2), sector.rightBoundary(1:2), zoneExpanded);
                for i = 1:length(right_boundary_intersections)
                    pt_right = right_boundary_intersections{i};
                    if numel(pt_right) == 2
                        pt_right = [pt_right, sector.center(3)];
                    end
                    isDuplicate = false;
                    for j = 1:length(intersectionPoints)
                        if norm(intersectionPoints(j).position(1:2) - pt_right(1:2)) < 2.0
                            isDuplicate = true;
                            break;
                        end
                    end
                    if ~isDuplicate
                        intersectionPoints = [intersectionPoints; struct('position', pt_right, 'zone', zone, 'type', 'boundary_right')];
                    end
                end
            end
            
            % 按距离当前点的距离排序
            if ~isempty(intersectionPoints)
                distances = zeros(length(intersectionPoints), 1);
                for i = 1:length(intersectionPoints)
                    distances(i) = norm(intersectionPoints(i).position - sector.center);
                end
                [~, sortedIdx] = sort(distances);
                intersectionPoints = intersectionPoints(sortedIdx);
            end
        end
        
        % 构造新的可行轨迹（有障情况）
        function [bestTrajectory, alternativeTrajectory, branchNode, P_control_left, P_control_right, controlDir_left, controlDir_right] = constructNewFeasibleTrajectories(obj, currentPos, currentDir, baseline, intersectionPoints, goalPos, goalDir, collisionPoint, startPos, startDir)
            % 构造新的可行轨迹（有障情况）
            % intersectionPoints: 扇面边界与安全边距的交点（候选控制点）
            % collisionPoint: 中心线与原始边界的精确碰撞点（用于控制点选择）
            % 输出：bestTrajectory, alternativeTrajectory, branchNode, P_control_left, P_control_right, controlDir_left, controlDir_right
            
            % 处理可选参数
            if nargin < 8
                collisionPoint = [];
            end
            if nargin < 9
                startPos = [];
            end
            if nargin < 10
                startDir = [];
            end
            
            bestTrajectory = [];
            alternativeTrajectory = [];
            branchNode = [];
            P_control_left = [];
            P_control_right = [];
            controlDir_left = [];
            controlDir_right = [];
            
            if isempty(intersectionPoints)
                return;
            end
            
            % 步骤1：从交点中选择控制点
            % 注意：所有交点都应该是碰撞禁飞区对应的扩展安全边界与探测扇面的交点
            % （这已经在调用此方法时通过 findSectorBoundarySafetyMarginIntersections 确保）
            numIntersections = length(intersectionPoints);
            
            % 构建前视感知扇面（用于判断左右）
            frame = obj.buildTrajectoryFrame(currentPos, currentDir);
            
            % 计算碰撞点在当前引导基线上的参数t和切向方向（用于控制点方向计算）
            collisionPoint_t = [];
            collisionPoint_tangent = [];
            if ~isempty(collisionPoint)
                % 将碰撞点投影到当前引导基线上
                collisionPoint_3d = [collisionPoint, currentPos(3)];
                collisionPoint_t = obj.findBaselineParameter(collisionPoint_3d, baseline);
                % 计算该点的切向方向
                t_next = min(1.0, collisionPoint_t + 0.01);
                pt_current = obj.interpolateBaseline(baseline, collisionPoint_t);
                pt_next = obj.interpolateBaseline(baseline, t_next);
                collisionPoint_tangent = (pt_next - pt_current) / max(1e-9, norm(pt_next - pt_current));
            end
            
            if numIntersections >= 2
                % 有两个或更多交点：选择离碰撞点更近的两个交点
                % 注意：所有交点都应该是碰撞禁飞区对应的扩展安全边界与探测扇面的交点
                if numIntersections > 2
                    if ~isempty(collisionPoint)
                        % 使用碰撞点作为参考点
                        distances = zeros(numIntersections, 1);
                        collisionPoint_3d = [collisionPoint, currentPos(3)];
                        for i = 1:numIntersections
                            intersect_pos = intersectionPoints(i).position;
                            if numel(intersect_pos) == 2
                                intersect_pos = [intersect_pos, currentPos(3)];
                            end
                            distances(i) = norm(intersect_pos(1:2) - collisionPoint_3d(1:2));
                        end
                    else
                        % 如果没有碰撞点，使用当前点作为参考点
                        distances = zeros(numIntersections, 1);
                        for i = 1:numIntersections
                            intersect_pos = intersectionPoints(i).position;
                            if numel(intersect_pos) == 2
                                intersect_pos = [intersect_pos, currentPos(3)];
                            end
                            distances(i) = norm(intersect_pos(1:2) - currentPos(1:2));
                        end
                    end
                    [~, sortedIdx] = sort(distances);
                    nearestIdx1 = sortedIdx(1);
                    nearestIdx2 = sortedIdx(2);
                    intersect1 = intersectionPoints(nearestIdx1);
                    intersect2 = intersectionPoints(nearestIdx2);
                else
                    % 只有2个交点：如果有碰撞点，选择离碰撞点更近的那个作为第一个
                    if ~isempty(collisionPoint)
                        collisionPoint_3d = [collisionPoint, currentPos(3)];
                        dist1 = norm(intersectionPoints(1).position(1:2) - collisionPoint_3d(1:2));
                        dist2 = norm(intersectionPoints(2).position(1:2) - collisionPoint_3d(1:2));
                        if dist1 <= dist2
                            intersect1 = intersectionPoints(1);
                            intersect2 = intersectionPoints(2);
                        else
                            intersect1 = intersectionPoints(2);
                            intersect2 = intersectionPoints(1);
                        end
                    else
                        intersect1 = intersectionPoints(1);
                        intersect2 = intersectionPoints(2);
                    end
                end
                
                % 判断两个交点在左侧还是右侧
                centerDir_xy = frame.e_x(1:2);
                centerDir_xy = centerDir_xy / max(1e-9, norm(centerDir_xy));
                
                dir1_xy = intersect1.position(1:2) - currentPos(1:2);
                dir1_xy = dir1_xy / max(1e-9, norm(dir1_xy));
                dir2_xy = intersect2.position(1:2) - currentPos(1:2);
                dir2_xy = dir2_xy / max(1e-9, norm(dir2_xy));
                
                cross1 = centerDir_xy(1) * dir1_xy(2) - centerDir_xy(2) * dir1_xy(1);
                cross2 = centerDir_xy(1) * dir2_xy(2) - centerDir_xy(2) * dir2_xy(1);
                
                % 确定左右交点
                if cross1 >= cross2
                    P_control_left = intersect1.position;
                    P_control_right = intersect2.position;
                else
                    P_control_left = intersect2.position;
                    P_control_right = intersect1.position;
                end
                
                % 确保Z坐标
                if numel(P_control_left) == 2
                    P_control_left = [P_control_left, currentPos(3)];
                end
                if numel(P_control_right) == 2
                    P_control_right = [P_control_right, currentPos(3)];
                end
            elseif numIntersections == 1
                % 只有1个交点：使用该交点，并生成一个对称的控制点
                intersect1 = intersectionPoints(1);
                P_control = intersect1.position;
                
                % 计算该交点相对于当前点的方向
                dir_to_intersect = P_control(1:2) - currentPos(1:2);
                dir_to_intersect = dir_to_intersect / max(1e-9, norm(dir_to_intersect));
                
                % 计算当前方向
                centerDir_xy = frame.e_x(1:2);
                centerDir_xy = centerDir_xy / max(1e-9, norm(centerDir_xy));
                
                % 判断交点在左侧还是右侧
                cross = centerDir_xy(1) * dir_to_intersect(2) - centerDir_xy(2) * dir_to_intersect(1);
                
                % 生成另一个控制点：在当前方向的另一侧，距离相同
                perpDir = [-centerDir_xy(2), centerDir_xy(1)];  % 垂直于当前方向的向量
                if cross >= 0
                    % 交点在左侧，另一个控制点在右侧
                    P_control_left = P_control;
                    offset = norm(P_control(1:2) - currentPos(1:2)) * 0.3;  % 偏移距离
                    P_control_right = currentPos(1:2) + centerDir_xy * offset + perpDir * offset;
                else
                    % 交点在右侧，另一个控制点在左侧
                    P_control_right = P_control;
                    offset = norm(P_control(1:2) - currentPos(1:2)) * 0.3;  % 偏移距离
                    P_control_left = currentPos(1:2) + centerDir_xy * offset - perpDir * offset;
                end
                
                % 确保Z坐标
                if numel(P_control_left) == 2
                    P_control_left = [P_control_left, currentPos(3)];
                end
                if numel(P_control_right) == 2
                    P_control_right = [P_control_right, currentPos(3)];
                end
                
            else
                return;
            end
            
            % 步骤2：计算控制点方向并生成轨迹
            % 使用碰撞点所在的当前引导基线的切向方向作为控制点方向
            if ~isempty(collisionPoint_tangent)
                % 使用碰撞点的切向方向
                controlDir_left_vec = collisionPoint_tangent;
                controlDir_right_vec = collisionPoint_tangent;
            else
                % 如果没有碰撞点切向方向，使用从当前点到控制点的方向
                dir_left_vec = P_control_left - currentPos;
                dir_left_vec = dir_left_vec / max(1e-9, norm(dir_left_vec));
                
                dir_right_vec = P_control_right - currentPos;
                dir_right_vec = dir_right_vec / max(1e-9, norm(dir_right_vec));
                
                controlDir_left_vec = dir_left_vec;
                controlDir_right_vec = dir_right_vec;
            end
            
            % 将方向转换为球坐标
            if numel(currentDir) == 2
                controlDir_left = obj.vectorToDirection(controlDir_left_vec);
                controlDir_right = obj.vectorToDirection(controlDir_right_vec);
            else
                controlDir_left = controlDir_left_vec;
                controlDir_right = controlDir_right_vec;
            end
            
            % 步骤3：生成两条新轨迹
            middleControlPoint_left = struct('position', P_control_left, 'direction', controlDir_left);
            middleControlPoint_right = struct('position', P_control_right, 'direction', controlDir_right);
            
            % 生成左侧轨迹和右侧轨迹
            trajectory_left = obj.generateDirectionConstrainedBaselineWithMiddlePoints(...
                currentPos, currentDir, goalPos, goalDir, middleControlPoint_left);
            
            trajectory_right = obj.generateDirectionConstrainedBaselineWithMiddlePoints(...
                currentPos, currentDir, goalPos, goalDir, middleControlPoint_right);
            
            % 步骤4：选择最优轨迹
            % 检查两条轨迹是否穿过禁飞区
            collision_left = false;
            collision_right = false;
            
            if ~isempty(obj.noFlyZones)
                zones = obj.noFlyZones;
                if ~iscell(zones)
                    zones = {zones};
                end
                
                for i = 1:length(zones)
                    if obj.checkPathCollisionWithZone(trajectory_left, zones{i})
                        collision_left = true;
                        break;
                    end
                end
                
                for i = 1:length(zones)
                    if obj.checkPathCollisionWithZone(trajectory_right, zones{i})
                        collision_right = true;
                        break;
                    end
                end
            end
            
            % 计算轨迹长度
            length_left = obj.calculatePathLength(trajectory_left);
            length_right = obj.calculatePathLength(trajectory_right);
            
            % 选择逻辑：优先选择不穿过禁飞区的轨迹，否则选择控制点离碰撞点更近的轨迹
            if ~collision_left && collision_right
                % 只有左侧不碰撞，选择左侧
                bestTrajectory = trajectory_left;
                alternativeTrajectory = trajectory_right;
            elseif collision_left && ~collision_right
                % 只有右侧不碰撞，选择右侧
                bestTrajectory = trajectory_right;
                alternativeTrajectory = trajectory_left;
            else
                % 都穿过或都不穿过：选择控制点离碰撞点更近的轨迹
                % 注意：进入此函数时必然有碰撞点，否则不会生成两条轨迹
                if isempty(collisionPoint)
                    error('constructNewFeasibleTrajectories: 没有碰撞点，不应该调用此函数');
                end
                
                % 使用碰撞点作为参考点
                referencePoint = collisionPoint;
                if numel(referencePoint) == 2
                    referencePoint = [referencePoint, currentPos(3)];
                end
                
                % 计算左侧和右侧控制点到碰撞点的距离
                dist_left = norm(P_control_left(1:2) - referencePoint(1:2));
                dist_right = norm(P_control_right(1:2) - referencePoint(1:2));
                
                % 选择距离更近的控制点所在的轨迹
                if dist_left <= dist_right
                    bestTrajectory = trajectory_left;
                    alternativeTrajectory = trajectory_right;
                else
                    bestTrajectory = trajectory_right;
                    alternativeTrajectory = trajectory_left;
                end
            end
            
            % 创建分叉树节点
            branchNode = struct();
            branchNode.id = obj.branchIdCounter + 1;
            obj.branchIdCounter = obj.branchIdCounter + 1;
            branchNode.trajectory = alternativeTrajectory;
            branchNode.status = 'pending';
        end
        
        % 使用样条曲线连接两点
        function segment = connectWithSpline(obj, p1, p2, baseline)
            % 使用样条曲线连接两点（简化版本：直接连接）
            % 完整实现可以使用三次样条
            segment = [p1; p2];
        end
        
        % ========== 辅助方法：交点计算 ==========
        
        % 在整个扇面圆弧上查找所有与安全边距的交点（稳健方法：采样+二分查找）
        function intersectionPoints = findAllArcSafetyMarginIntersections(obj, sector, zoneExpanded)
            % 在整个扇面圆弧上查找所有与安全边距的交点
            % 使用稳健方法：先采样找到接近交点的区域，然后用二分查找精确定位
            % zoneExpanded: 扩展后的禁飞区（已包含安全边距）
            intersectionPoints = [];
            
            % 获取圆弧参数
            arcCenter = sector.center(1:2);
            arcRadius = sector.lookAheadDistance;
            centerAngle = sector.centerAngle;  % 中心方向的角度
            halfAngle = sector.halfAngle;  % 半角
            angleMin = centerAngle - halfAngle;  % 最小角度
            angleMax = centerAngle + halfAngle;  % 最大角度
            
            % 使用扩展后的禁飞区（已包含安全边距）
            isPolygon = false;
            expandedVertices = [];
            
            if strcmpi(zoneExpanded.type, 'cylinder') && isfield(zoneExpanded.params, 'radius')
                % 圆柱体：使用扩展后的半径（已包含安全边距）
                safetyRadius = zoneExpanded.params.radius;  % 已经是 radius + safetyMargin
                zoneCenter = zoneExpanded.center(1:2);
                
                if obj.verbose
                    fprintf('    检查圆弧与圆柱体交点: 圆弧中心[%.2f, %.2f], 半径=%.2f, 圆心[%.2f, %.2f], 半径=%.2f\n', ...
                        arcCenter(1), arcCenter(2), arcRadius, zoneCenter(1), zoneCenter(2), safetyRadius);
                end
                
                % 使用解析方法计算圆弧与圆的交点（更准确，避免采样方法的数值误差）
                % 圆弧方程：(x - arcCenter_x)^2 + (y - arcCenter_y)^2 = arcRadius^2
                % 圆方程：(x - zoneCenter_x)^2 + (y - zoneCenter_y)^2 = safetyRadius^2
                
                % 计算两圆心之间的距离
                d = norm(zoneCenter - arcCenter);
                
                if d > arcRadius + safetyRadius + 1e-6
                    % 两圆不相交（距离太大）
                    if obj.verbose
                        fprintf('    两圆不相交（距离太大，d=%.2f > r1+r2=%.2f）\n', d, arcRadius + safetyRadius);
                    end
                elseif d < abs(arcRadius - safetyRadius) - 1e-6
                    % 一个圆在另一个内部（不相交）
                    if obj.verbose
                        fprintf('    一个圆在另一个内部（不相交，d=%.2f < |r1-r2|=%.2f）\n', d, abs(arcRadius - safetyRadius));
                    end
                else
                    % 两圆相交，使用解析方法计算交点
                    % 参考：两圆交点公式
                    
                    % 计算两圆心之间的向量
                    dx = zoneCenter(1) - arcCenter(1);
                    dy = zoneCenter(2) - arcCenter(2);
                    
                    % 计算交点（最多2个）
                    % a = (r1^2 - r2^2 + d^2) / (2*d)
                    a = (arcRadius^2 - safetyRadius^2 + d^2) / (2 * d);
                    h_sq = arcRadius^2 - a^2;
                    
                    if h_sq < -1e-6
                        % 无实数解（数值误差）
                        if obj.verbose
                            fprintf('    两圆不相交（无实数解，h_sq=%.2f）\n', h_sq);
                        end
                    else
                        h_sq = max(0, h_sq);  % 处理数值误差
                        h = sqrt(h_sq);
                        
                        % 计算交点（在连接两圆心的直线上）
                        P2_x = arcCenter(1) + a * dx / d;
                        P2_y = arcCenter(2) + a * dy / d;
                        
                        % 计算垂直方向的偏移
                        offset_x = -h * dy / d;
                        offset_y = h * dx / d;
                        
                        % 两个交点（如果h=0，则相切，只有一个交点）
                        if h > 1e-6
                            % 两个交点
                            candidates = [P2_x + offset_x, P2_y + offset_y; ...
                                         P2_x - offset_x, P2_y - offset_y];
                        else
                            % 相切，只有一个交点
                            candidates = [P2_x, P2_y];
                        end
                        
                        % 检查每个交点是否在圆弧的角度范围内
                        for k = 1:size(candidates, 1)
                            pt = candidates(k, :);
                            
                            % 计算点在圆弧上的角度
                            vec = pt - arcCenter;
                            angle = atan2(vec(2), vec(1));
                            
                            % 归一化角度范围到 [-π, π]
                            angleMin_norm = angleMin;
                            angleMax_norm = angleMax;
                            while angleMin_norm > pi
                                angleMin_norm = angleMin_norm - 2*pi;
                            end
                            while angleMin_norm < -pi
                                angleMin_norm = angleMin_norm + 2*pi;
                            end
                            while angleMax_norm > pi
                                angleMax_norm = angleMax_norm - 2*pi;
                            end
                            while angleMax_norm < -pi
                                angleMax_norm = angleMax_norm + 2*pi;
                            end
                            
                            % 检查角度是否在范围内
                            angleTolerance = 0.01;  % 约0.57度
                            inRange = false;
                            
                            if angleMin_norm <= angleMax_norm
                                % 正常情况：角度范围在 [-π, π] 内，不跨越边界
                                inRange = (angle >= angleMin_norm - angleTolerance && angle <= angleMax_norm + angleTolerance);
                            else
                                % 跨越 -π/π 边界：角度范围被分成两部分
                                inRange = (angle >= angleMin_norm - angleTolerance || angle <= angleMax_norm + angleTolerance);
                            end
                            
                            if inRange
                                % 验证交点确实在安全边距上（容差10米）
                                distToCenter = norm(pt - zoneCenter);
                                if abs(distToCenter - safetyRadius) < 10.0
                                    % 检查是否与已有交点重复（容差5米）
                                    isDuplicate = false;
                                    for j = 1:size(intersectionPoints, 1)
                                        if norm(intersectionPoints(j, :) - pt) < 5.0
                                            isDuplicate = true;
                                            break;
                                        end
                                    end
                                    
                                    if ~isDuplicate
                                        intersectionPoints = [intersectionPoints; pt];
                                        if obj.verbose
                                            fprintf('    找到圆弧交点 %d: [%.2f, %.2f], 角度=%.4f, 距离=%.2f (期望=%.2f)\n', ...
                                                size(intersectionPoints, 1), pt(1), pt(2), angle, distToCenter, safetyRadius);
                                        end
                                    end
                                end
                            end
                        end
                        
                        if obj.verbose && size(intersectionPoints, 1) == 0
                            fprintf('    两圆相交，但交点不在圆弧角度范围内\n');
                        end
                    end
                end
                
                if obj.verbose
                    fprintf('    圆弧与圆柱体交点查找完成，共找到 %d 个交点\n', size(intersectionPoints, 1));
                end
                
            elseif strcmpi(zoneExpanded.type, 'box') && isfield(zoneExpanded.params, 'expandedVertices')
                % box类型：使用预先计算的扩展后的顶点
                isPolygon = true;
                expandedVertices = zoneExpanded.params.expandedVertices;
            elseif strcmpi(zoneExpanded.type, 'hexagon_prism') && isfield(zoneExpanded.params, 'expandedVertices')
                % 多边形类型：使用预先计算的扩展后的顶点
                isPolygon = true;
                expandedVertices = zoneExpanded.params.expandedVertices;
            else
                return;
            end
            
            % 多边形类型：直接计算圆弧与多边形每条边的交点（更直接、更可靠）
            if isPolygon
                if obj.verbose
                    fprintf('    检查圆弧与多边形交点: 多边形有 %d 条边, 圆弧中心[%.2f, %.2f], 半径=%.2f, 角度范围[%.4f, %.4f]\n', ...
                        size(expandedVertices, 1), arcCenter(1), arcCenter(2), arcRadius, angleMin, angleMax);
                    fprintf('      多边形顶点:\n');
                    for v = 1:size(expandedVertices, 1)
                        fprintf('        顶点%d: [%.2f, %.2f]\n', v, expandedVertices(v, 1), expandedVertices(v, 2));
                    end
                end
                
                % 直接计算圆弧与多边形每条边的交点
                numEdges = size(expandedVertices, 1);
                for e = 1:numEdges
                    v1 = expandedVertices(e, :);
                    v2 = expandedVertices(mod(e, numEdges) + 1, :);
                    
                    % 计算圆弧与这条边的交点
                    % 圆弧方程：(x - arcCenter(1))^2 + (y - arcCenter(2))^2 = arcRadius^2
                    % 边方程：从 v1 到 v2 的线段
                    
                    % 将边表示为参数方程：P(t) = v1 + t * (v2 - v1), t in [0, 1]
                    edgeVec = v2 - v1;  % 边的方向向量（不归一化）
                    edgeLen = norm(edgeVec);
                    if edgeLen < 1e-9
                        continue;
                    end
                    
                    % 将边的参数方程代入圆弧方程，求解 t
                    % P(t) = v1 + t * edgeVec
                    % (v1(1) + t*edgeVec(1) - arcCenter(1))^2 + (v1(2) + t*edgeVec(2) - arcCenter(2))^2 = arcRadius^2
                    % 展开：a*t^2 + b*t + c = 0
                    dv = v1 - arcCenter;
                    a = edgeVec(1)^2 + edgeVec(2)^2;
                    b = 2 * (dv(1)*edgeVec(1) + dv(2)*edgeVec(2));
                    c = dv(1)^2 + dv(2)^2 - arcRadius^2;
                    
                    discriminant = b^2 - 4*a*c;
                    if discriminant < 0
                        % 无交点
                        continue;
                    end
                    
                    sqrt_disc = sqrt(discriminant);
                    t1 = (-b - sqrt_disc) / (2*a);
                    t2 = (-b + sqrt_disc) / (2*a);
                    
                    % 检查每个解是否在边的范围内 [0, 1]，并且角度在圆弧范围内
                    for t = [t1, t2]
                        if t >= 0 && t <= 1
                            pt = v1 + t * edgeVec;  % 使用原始edgeVec，t在[0,1]范围内
                            
                            % 验证：检查点是否真的在圆弧上（距离圆弧中心的距离应该等于半径）
                            distToArcCenter = norm(pt - arcCenter);
                            distError = abs(distToArcCenter - arcRadius);
                            
                            if distError > 10.0  % 容差10米
                                if obj.verbose
                                    fprintf('      边 %d, t=%.4f: 点[%.2f, %.2f]不在圆弧上 (距离=%.2f, 期望=%.2f, 误差=%.2f)\n', ...
                                        e, t, pt(1), pt(2), distToArcCenter, arcRadius, distError);
                                end
                                continue;
                            end
                            
                            % 检查点是否在圆弧的角度范围内
                            vec = pt - arcCenter;
                            angle = atan2(vec(2), vec(1));  % 角度范围 [-π, π]
                            
                            % 改进的角度范围检查：使用更鲁棒的方法
                            % 方法1：将角度归一化到 [0, 2π] 范围
                            angle_normalized = mod(angle + 2*pi, 2*pi);
                            angleMin_normalized = mod(angleMin + 2*pi, 2*pi);
                            angleMax_normalized = mod(angleMax + 2*pi, 2*pi);
                            
                            angleTolerance = 0.15;  % 增大容差到约8.6度，避免数值误差导致漏检
                            inRange = false;
                            
                            if angleMin_normalized <= angleMax_normalized
                                % 正常情况：角度范围不跨越 0/2π 边界
                                inRange = (angle_normalized >= angleMin_normalized - angleTolerance && ...
                                          angle_normalized <= angleMax_normalized + angleTolerance);
                            else
                                % 跨越 0/2π 边界：角度范围被分成两部分
                                inRange = (angle_normalized >= angleMin_normalized - angleTolerance || ...
                                          angle_normalized <= angleMax_normalized + angleTolerance);
                            end
                            
                            % 方法2：如果方法1失败，尝试使用 [-π, π] 范围（考虑跨越-π/π边界的情况）
                            if ~inRange
                                angleMin_norm = mod(angleMin + pi, 2*pi) - pi;
                                angleMax_norm = mod(angleMax + pi, 2*pi) - pi;
                                
                                if angleMin_norm <= angleMax_norm
                                    inRange = (angle >= angleMin_norm - angleTolerance && angle <= angleMax_norm + angleTolerance);
                                else
                                    inRange = (angle >= angleMin_norm - angleTolerance || angle <= angleMax_norm + angleTolerance);
                                end
                            end
                            
                            if obj.verbose && ~inRange
                                fprintf('      边 %d, t=%.4f: 点[%.2f, %.2f]角度=%.4f不在范围内 [%.4f, %.4f] (归一化后: [%.4f, %.4f])\n', ...
                                    e, t, pt(1), pt(2), angle, angleMin, angleMax, angleMin_normalized, angleMax_normalized);
                            end
                            
                            if inRange
                                
                                % 检查是否与已有交点重复
                                isDuplicate = false;
                                for j = 1:size(intersectionPoints, 1)
                                    if norm(intersectionPoints(j, :) - pt) < 5.0
                                        isDuplicate = true;
                                        break;
                                    end
                                end
                                
                                if ~isDuplicate
                                    intersectionPoints = [intersectionPoints; pt];
                                    if obj.verbose
                                        fprintf('      找到圆弧与多边形交点: [%.2f, %.2f], 边%d, t=%.4f, 角度=%.4f\n', ...
                                            pt(1), pt(2), e, t, angle);
                                    end
                                end
                            end
                        end
                    end
                end
                
                if obj.verbose
                    fprintf('    多边形交点查找完成，共找到 %d 个交点\n', size(intersectionPoints, 1));
                end
                
                % 如果解析方法没有找到交点，使用采样+验证方法作为备选（提高鲁棒性）
                if size(intersectionPoints, 1) == 0
                    if obj.verbose
                        fprintf('    解析方法未找到交点，尝试采样+验证方法...\n');
                    end
                    
                    % 在圆弧上密集采样，检查每个采样点是否在多边形内/外
                    % 如果状态发生变化，说明有交点，使用二分法精确定位
                    numSamples = max(1000, ceil(arcRadius * 0.1));  % 至少1000个采样点，或每10米一个点
                    angles = linspace(angleMin, angleMax, numSamples);
                    prevInside = [];
                    
                    for s = 1:numSamples
                        angle = angles(s);
                        pt_sample = arcCenter + arcRadius * [cos(angle), sin(angle)];
                        inside = obj.isPointInPolygon(pt_sample, expandedVertices);
                        
                        if s > 1 && prevInside ~= inside
                            % 状态发生变化，说明有交点，使用二分法精确定位
                            angle1 = angles(s-1);
                            angle2 = angle;
                            pt1 = arcCenter + arcRadius * [cos(angle1), sin(angle1)];
                            pt2 = arcCenter + arcRadius * [cos(angle2), sin(angle2)];
                            
                            % 二分法查找精确交点
                            for iter = 1:20  % 最多20次迭代
                                angle_mid = (angle1 + angle2) / 2;
                                pt_mid = arcCenter + arcRadius * [cos(angle_mid), sin(angle_mid)];
                                inside_mid = obj.isPointInPolygon(pt_mid, expandedVertices);
                                
                                if inside_mid == prevInside
                                    angle1 = angle_mid;
                                    pt1 = pt_mid;
                                else
                                    angle2 = angle_mid;
                                    pt2 = pt_mid;
                                end
                                
                                if abs(angle2 - angle1) < 1e-6
                                    break;
                                end
                            end
                            
                            % 使用中点作为交点
                            pt_intersect = (pt1 + pt2) / 2;
                            
                            % 检查是否与已有交点重复
                            isDuplicate = false;
                            for j = 1:size(intersectionPoints, 1)
                                if norm(intersectionPoints(j, :) - pt_intersect) < 10.0  % 容差10米
                                    isDuplicate = true;
                                    break;
                                end
                            end
                            
                            if ~isDuplicate
                                intersectionPoints = [intersectionPoints; pt_intersect];
                                if obj.verbose
                                    fprintf('      采样方法找到交点: [%.2f, %.2f]\n', pt_intersect(1), pt_intersect(2));
                                end
                            end
                        end
                        
                        prevInside = inside;
                    end
                    
                    if obj.verbose && size(intersectionPoints, 1) > 0
                        fprintf('    采样方法共找到 %d 个交点\n', size(intersectionPoints, 1));
                    end
                end
            end
        end
        
        % 在边界线段上查找与安全边距的所有交点
        function intersectionPoints = findAllBoundarySegmentSafetyMarginIntersections(obj, startPoint_xy, endPoint_xy, zoneExpanded)
            % 在边界线段上查找与安全边距的所有交点
            % 注意：这是线段（从startPoint_xy到endPoint_xy），不是射线
            % startPoint_xy: 线段起点 [x, y]（扇面中心）
            % endPoint_xy: 线段终点 [x, y]（扇面边界点）
            % zoneExpanded: 扩展后的禁飞区（已包含安全边距）
            % intersectionPoints: 交点列表（每个交点是 [x, y]）
            
            intersectionPoints = {};
            
            segmentDir = endPoint_xy - startPoint_xy;
            segmentLength = norm(segmentDir);
            if segmentLength < 1e-9
                return;
            end
            segmentDir_normalized = segmentDir / segmentLength;
            
            % 使用扩展后的禁飞区（已包含安全边距）
            if strcmpi(zoneExpanded.type, 'cylinder') && isfield(zoneExpanded.params, 'radius')
                safetyRadius = zoneExpanded.params.radius;  % 已经是 radius + safetyMargin
                zoneCenter = zoneExpanded.center(1:2);
                
                % 计算线段到圆心的最近点
                toCenter = zoneCenter - startPoint_xy;
                proj = dot(toCenter, segmentDir_normalized);
                % 限制投影在[0, segmentLength]范围内（确保在线段上）
                proj = max(0, min(segmentLength, proj));
                closestPoint = startPoint_xy + proj * segmentDir_normalized;
                distToCenter = norm(closestPoint - zoneCenter);
                
                % 检查是否与安全边距圆相交
                if distToCenter <= safetyRadius
                    d = sqrt(safetyRadius^2 - distToCenter^2);
                    p1 = closestPoint - d * segmentDir_normalized;
                    p2 = closestPoint + d * segmentDir_normalized;
                    
                    % 检查交点是否在线段上（在起点和终点之间）
                    % 交点1
                    dist1 = norm(p1 - startPoint_xy);
                    if dist1 >= 0 && dist1 <= segmentLength
                        % 验证点确实在线段上（容差1米）
                        dist_to_segment = norm(p1 - (startPoint_xy + dot(p1 - startPoint_xy, segmentDir_normalized) * segmentDir_normalized));
                        if dist_to_segment < 1.0
                            intersectionPoints{end+1} = p1;
                        end
                    end
                    
                    % 交点2
                    dist2 = norm(p2 - startPoint_xy);
                    if dist2 >= 0 && dist2 <= segmentLength
                        % 验证点确实在线段上（容差1米）
                        dist_to_segment = norm(p2 - (startPoint_xy + dot(p2 - startPoint_xy, segmentDir_normalized) * segmentDir_normalized));
                        if dist_to_segment < 1.0
                            % 检查是否与交点1重复（容差5米）
                            isDuplicate = false;
                            for i = 1:length(intersectionPoints)
                                if norm(intersectionPoints{i} - p2) < 5.0
                                    isDuplicate = true;
                                    break;
                                end
                            end
                            if ~isDuplicate
                                intersectionPoints{end+1} = p2;
                            end
                        end
                    end
                end
            elseif strcmpi(zoneExpanded.type, 'box') && isfield(zoneExpanded.params, 'expandedVertices')
                % box类型：使用预先计算的扩展后的顶点（与多边形柱体使用相同的方法）
                if obj.verbose
                    fprintf('        box类型，使用预先计算的扩展后的安全边距\n');
                    fprintf('        扩展后多边形有 %d 个顶点\n', size(zoneExpanded.params.expandedVertices, 1));
                end
                expandedVertices = zoneExpanded.params.expandedVertices;
                
                % 计算线段与扩展后多边形的交点（线段从startPoint_xy到endPoint_xy）
                segmentIntersections = obj.lineSegmentPolygonIntersection(startPoint_xy, endPoint_xy, expandedVertices);
                
                if obj.verbose
                    fprintf('        线段与多边形交点计算完成，找到 %d 个交点\n', size(segmentIntersections, 1));
                end
                
                % 如果标准方法没有找到交点，使用采样+验证方法作为备选
                if isempty(segmentIntersections)
                    if obj.verbose
                        fprintf('        标准方法未找到交点，尝试采样+验证方法...\n');
                    end
                    
                    % 在线段上密集采样，检查每个采样点是否在多边形内/外
                    numSamples = max(500, ceil(segmentLength / 10));  % 至少500个采样点，或每10米一个点
                    t_samples = linspace(0, 1, numSamples);
                    prevInside = [];
                    
                    for s = 1:numSamples
                        t = t_samples(s);
                        pt_sample = startPoint_xy + t * segmentDir;
                        inside = obj.isPointInPolygon(pt_sample, expandedVertices);
                        
                        if s > 1 && prevInside ~= inside
                            % 状态发生变化，说明有交点，使用二分法精确定位
                            t1 = t_samples(s-1);
                            t2 = t;
                            pt1 = startPoint_xy + t1 * segmentDir;
                            pt2 = startPoint_xy + t2 * segmentDir;
                            
                            % 二分法查找精确交点
                            for iter = 1:20  % 最多20次迭代
                                t_mid = (t1 + t2) / 2;
                                pt_mid = startPoint_xy + t_mid * segmentDir;
                                inside_mid = obj.isPointInPolygon(pt_mid, expandedVertices);
                                
                                if inside_mid == prevInside
                                    t1 = t_mid;
                                    pt1 = pt_mid;
                                else
                                    t2 = t_mid;
                                    pt2 = pt_mid;
                                end
                                
                                if abs(t2 - t1) < 1e-6
                                    break;
                                end
                            end
                            
                            % 使用中点作为交点
                            pt_intersect = (pt1 + pt2) / 2;
                            
                            % ========== 关键修复：验证该点是否真的在多边形边界上 ==========
                            % 计算该点到多边形最近边的距离
                            minDistToEdge = inf;
                            numVertices = size(expandedVertices, 1);
                            for v = 1:numVertices
                                v1 = expandedVertices(v, :);
                                v2 = expandedVertices(mod(v, numVertices) + 1, :);
                                edgeVec = v2 - v1;
                                edgeLen = norm(edgeVec);
                                if edgeLen < 1e-9
                                    continue;
                                end
                                edgeDir = edgeVec / edgeLen;
                                toPt = pt_intersect - v1;
                                proj = dot(toPt, edgeDir);
                                proj = max(0, min(edgeLen, proj));  % 限制在边的范围内
                                closestOnEdge = v1 + proj * edgeDir;
                                distToEdge = norm(pt_intersect - closestOnEdge);
                                minDistToEdge = min(minDistToEdge, distToEdge);
                            end
                            
                            % 如果到最近边的距离超过阈值（1米），说明不是真正的边界交点，丢弃
                            if minDistToEdge > 1.0
                                if obj.verbose
                                    fprintf('          采样方法找到的点不在边界上（距最近边=%.3f m），丢弃\n', minDistToEdge);
                                end
                                continue;  % 跳过这个点
                            end
                            % =================================================================
                            
                            % 检查是否与已有交点重复
                            isDuplicate = false;
                            for i = 1:length(intersectionPoints)
                                if norm(intersectionPoints{i} - pt_intersect) < 10.0  % 容差10米
                                    isDuplicate = true;
                                    break;
                                end
                            end
                            
                            if ~isDuplicate
                                segmentIntersections = [segmentIntersections; pt_intersect];
                                if obj.verbose
                                    fprintf('          采样方法找到交点: [%.2f, %.2f] (距边界=%.3f m)\n', pt_intersect(1), pt_intersect(2), minDistToEdge);
                                end
                            end
                        end
                        
                        prevInside = inside;
                    end
                    
                    if obj.verbose && size(segmentIntersections, 1) > 0
                        fprintf('        采样方法共找到 %d 个交点\n', size(segmentIntersections, 1));
                    end
                end
                
                if ~isempty(segmentIntersections)
                    for k = 1:size(segmentIntersections, 1)
                        pt_intersect = segmentIntersections(k, :);
                        % 检查是否在线段上（在起点和终点之间）
                        dist_to_start = norm(pt_intersect - startPoint_xy);
                        if obj.verbose
                            fprintf('        候选交点 %d: [%.2f, %.2f], 距起点=%.2f, 线段长度=%.2f\n', ...
                                k, pt_intersect(1), pt_intersect(2), dist_to_start, segmentLength);
                        end
                        if dist_to_start >= 0 && dist_to_start <= segmentLength
                            % 检查是否与已有交点重复（容差5米）
                            isDuplicate = false;
                            for i = 1:length(intersectionPoints)
                                if norm(intersectionPoints{i} - pt_intersect) < 5.0
                                    isDuplicate = true;
                                    break;
                                end
                            end
                            if ~isDuplicate
                                intersectionPoints{end+1} = pt_intersect;
                                if obj.verbose
                                    fprintf('          添加交点: [%.2f, %.2f]\n', pt_intersect(1), pt_intersect(2));
                                end
                            else
                                if obj.verbose
                                    fprintf('          跳过重复交点: [%.2f, %.2f]\n', pt_intersect(1), pt_intersect(2));
                                end
                            end
                        else
                            if obj.verbose
                                fprintf('          交点不在线段范围内，跳过\n');
                            end
                        end
                    end
                end
            elseif strcmpi(zoneExpanded.type, 'hexagon_prism') && isfield(zoneExpanded.params, 'expandedVertices')
                % 多边形类型：使用预先计算的扩展后的顶点
                if obj.verbose
                    fprintf('        多边形类型，使用预先计算的扩展后的安全边距\n');
                    fprintf('        扩展后多边形有 %d 个顶点\n', size(zoneExpanded.params.expandedVertices, 1));
                end
                expandedVertices = zoneExpanded.params.expandedVertices;
                
                % 计算线段与扩展后多边形的交点（线段从startPoint_xy到endPoint_xy）
                segmentIntersections = obj.lineSegmentPolygonIntersection(startPoint_xy, endPoint_xy, expandedVertices);
                
                if obj.verbose
                    fprintf('        线段与多边形交点计算完成，找到 %d 个交点\n', size(segmentIntersections, 1));
                end
                
                % 如果标准方法没有找到交点，使用采样+验证方法作为备选
                if isempty(segmentIntersections)
                    if obj.verbose
                        fprintf('        标准方法未找到交点，尝试采样+验证方法...\n');
                    end
                    
                    % 在线段上密集采样，检查每个采样点是否在多边形内/外
                    numSamples = max(500, ceil(segmentLength / 10));  % 至少500个采样点，或每10米一个点
                    t_samples = linspace(0, 1, numSamples);
                    prevInside = [];
                    
                    for s = 1:numSamples
                        t = t_samples(s);
                        pt_sample = startPoint_xy + t * segmentDir;
                        inside = obj.isPointInPolygon(pt_sample, expandedVertices);
                        
                        if s > 1 && prevInside ~= inside
                            % 状态发生变化，说明有交点，使用二分法精确定位
                            t1 = t_samples(s-1);
                            t2 = t;
                            pt1 = startPoint_xy + t1 * segmentDir;
                            pt2 = startPoint_xy + t2 * segmentDir;
                            
                            % 二分法查找精确交点
                            for iter = 1:20  % 最多20次迭代
                                t_mid = (t1 + t2) / 2;
                                pt_mid = startPoint_xy + t_mid * segmentDir;
                                inside_mid = obj.isPointInPolygon(pt_mid, expandedVertices);
                                
                                if inside_mid == prevInside
                                    t1 = t_mid;
                                    pt1 = pt_mid;
                                else
                                    t2 = t_mid;
                                    pt2 = pt_mid;
                                end
                                
                                if abs(t2 - t1) < 1e-6
                                    break;
                                end
                            end
                            
                            % 使用中点作为交点
                            pt_intersect = (pt1 + pt2) / 2;
                            
                            % ========== 关键修复：验证该点是否真的在多边形边界上 ==========
                            % 计算该点到多边形最近边的距离
                            minDistToEdge = inf;
                            numVertices = size(expandedVertices, 1);
                            for v = 1:numVertices
                                v1 = expandedVertices(v, :);
                                v2 = expandedVertices(mod(v, numVertices) + 1, :);
                                edgeVec = v2 - v1;
                                edgeLen = norm(edgeVec);
                                if edgeLen < 1e-9
                                    continue;
                                end
                                edgeDir = edgeVec / edgeLen;
                                toPt = pt_intersect - v1;
                                proj = dot(toPt, edgeDir);
                                proj = max(0, min(edgeLen, proj));  % 限制在边的范围内
                                closestOnEdge = v1 + proj * edgeDir;
                                distToEdge = norm(pt_intersect - closestOnEdge);
                                minDistToEdge = min(minDistToEdge, distToEdge);
                            end
                            
                            % 如果到最近边的距离超过阈值（1米），说明不是真正的边界交点，丢弃
                            if minDistToEdge > 1.0
                                if obj.verbose
                                    fprintf('          采样方法找到的点不在边界上（距最近边=%.3f m），丢弃\n', minDistToEdge);
                                end
                                continue;  % 跳过这个点
                            end
                            % =================================================================
                            
                            % 检查是否与已有交点重复
                            isDuplicate = false;
                            for i = 1:length(intersectionPoints)
                                if norm(intersectionPoints{i} - pt_intersect) < 10.0  % 容差10米
                                    isDuplicate = true;
                                    break;
                                end
                            end
                            
                            if ~isDuplicate
                                segmentIntersections = [segmentIntersections; pt_intersect];
                                if obj.verbose
                                    fprintf('          采样方法找到交点: [%.2f, %.2f] (距边界=%.3f m)\n', pt_intersect(1), pt_intersect(2), minDistToEdge);
                                end
                            end
                        end
                        
                        prevInside = inside;
                    end
                    
                    if obj.verbose && size(segmentIntersections, 1) > 0
                        fprintf('        采样方法共找到 %d 个交点\n', size(segmentIntersections, 1));
                    end
                end
                
                if ~isempty(segmentIntersections)
                    for k = 1:size(segmentIntersections, 1)
                        pt_intersect = segmentIntersections(k, :);
                        % 检查是否在线段上（在起点和终点之间）
                        dist_to_start = norm(pt_intersect - startPoint_xy);
                        if obj.verbose
                            fprintf('        候选交点 %d: [%.2f, %.2f], 距起点=%.2f, 线段长度=%.2f\n', ...
                                k, pt_intersect(1), pt_intersect(2), dist_to_start, segmentLength);
                        end
                        if dist_to_start >= 0 && dist_to_start <= segmentLength
                            % 检查是否与已有交点重复（容差5米）
                            isDuplicate = false;
                            for i = 1:length(intersectionPoints)
                                if norm(intersectionPoints{i} - pt_intersect) < 5.0
                                    isDuplicate = true;
                                    break;
                                end
                            end
                            if ~isDuplicate
                                intersectionPoints{end+1} = pt_intersect;
                                if obj.verbose
                                    fprintf('          添加交点: [%.2f, %.2f]\n', pt_intersect(1), pt_intersect(2));
                                end
                            else
                                if obj.verbose
                                    fprintf('          交点重复，跳过\n');
                                end
                            end
                        else
                            if obj.verbose
                                fprintf('          交点不在线段范围内，跳过\n');
                            end
                        end
                    end
                end
            else
                return;  % 暂不支持其他类型
            end
        end
        
        % 在圆弧段上查找与安全边距的精确交点（二分法）
        function controlPoint = findArcSafetyMarginIntersection(obj, p1, p2, sector, zoneCenter, safetyRadius)
            % 在圆弧段上查找与安全边距的精确交点
            controlPoint = [];
            tolerance = 1.0;
            maxIter = 30;
            pointTolerance = 2.0;
            
            center_xy = sector.center(1:2);
            r = sector.lookAheadDistance;
            
            dir1 = p1 - center_xy;
            dir2 = p2 - center_xy;
            angle1 = atan2(dir1(2), dir1(1));
            angle2 = atan2(dir2(2), dir2(1));
            
            angleDiff = angle2 - angle1;
            if angleDiff > pi
                angleDiff = angleDiff - 2*pi;
            elseif angleDiff < -pi
                angleDiff = angleDiff + 2*pi;
            end
            
            dist1 = norm(p1 - zoneCenter);
            dist2 = norm(p2 - zoneCenter);
            
            if abs(dist1 - safetyRadius) < pointTolerance
                controlPoint = p1;
                return;
            end
            if abs(dist2 - safetyRadius) < pointTolerance
                controlPoint = p2;
                return;
            end
            
            a1 = angle1;
            a2 = angle2;
            for iter = 1:maxIter
                a_mid = (a1 + a2) / 2;
                p_mid = center_xy + r * [cos(a_mid), sin(a_mid)];
                dist_mid = norm(p_mid - zoneCenter);
                
                if abs(dist_mid - safetyRadius) < tolerance
                    controlPoint = p_mid;
                    return;
                end
                
                if abs(a2 - a1) < 1e-6
                    if abs(dist_mid - safetyRadius) < pointTolerance
                        controlPoint = p_mid;
                    end
                    return;
                end
                
                if dist_mid < safetyRadius
                    if dist1 < safetyRadius
                        a2 = a_mid;
                    else
                        a1 = a_mid;
                    end
                else
                    if dist1 > safetyRadius
                        a2 = a_mid;
                    else
                        a1 = a_mid;
                    end
                end
            end
            
            a_final = (a1 + a2) / 2;
            p_final = center_xy + r * [cos(a_final), sin(a_final)];
            dist_final = norm(p_final - zoneCenter);
            if abs(dist_final - safetyRadius) < pointTolerance
                controlPoint = p_final;
            end
        end
        
        % 获取box类型的顶点
        % 获取禁飞区的原始顶点（统一接口）
        function vertices = getOriginalVertices(obj, zone, zoneIndex)
            if nargin < 3
                zoneIndex = [];
            end
            
            if strcmpi(zone.type, 'box')
                if ~isempty(zoneIndex) && zoneIndex > 0 && zoneIndex <= length(obj.noFlyZonesExpanded)
                    if isfield(obj.noFlyZonesExpanded{zoneIndex}.params, 'originalVertices')
                        vertices = obj.noFlyZonesExpanded{zoneIndex}.params.originalVertices;
                        return;
                    end
                end
                vertices = obj.getBoxVertices(zone);
            elseif strcmpi(zone.type, 'hexagon_prism') && isfield(zone.params, 'vertices')
                if ~isempty(zoneIndex) && zoneIndex > 0 && zoneIndex <= length(obj.noFlyZonesExpanded)
                    if isfield(obj.noFlyZonesExpanded{zoneIndex}.params, 'originalVertices')
                        vertices = obj.noFlyZonesExpanded{zoneIndex}.params.originalVertices;
                        return;
                    end
                end
                vertices = zone.params.vertices;
            else
                vertices = [];
            end
        end
        
        function vertices = getBoxVertices(obj, zone)
            size_half = zone.params.size / 2;
            rotation = 0;
            if isfield(zone.params, 'rotation')
                rotation = zone.params.rotation;
            end
            corners_local = [
                -size_half(1), -size_half(2);
                 size_half(1), -size_half(2);
                 size_half(1),  size_half(2);
                -size_half(1),  size_half(2);
            ];
            if abs(rotation) > 1e-9
                cosR = cos(rotation);
                sinR = sin(rotation);
                R = [cosR, -sinR; sinR, cosR];
                corners_local = (R * corners_local')';
            end
            vertices = zeros(4, 2);
            for i = 1:4
                vertices(i, :) = zone.center(1:2) + corners_local(i, :);
            end
        end
        
        % 扩展多边形
        function expandedVertices = expandPolygonBySafetyMargin(obj, vertices, safetyMargin)
            % 计算多边形向外扩展安全距离后的顶点
            % 方法：
            % 1. 对每条边，构造一条平行直线（向外平移安全距离）
            % 2. 使用禁飞区中心点判断是否向外扩展（而不是向内扩展）
            % 3. 计算相邻两条平行直线的交点
            % 4. 形成扩展后的安全边界
            
            numVertices = size(vertices, 1);
            if numVertices < 3
                expandedVertices = vertices;
                return;
            end
            
            % 计算多边形中心点（用于判断扩展方向）
            center_xy = mean(vertices, 1);
            
            if obj.verbose
                fprintf('        扩展多边形: %d个顶点, 安全边距=%.2f, 中心点[%.2f, %.2f]\n', ...
                    numVertices, safetyMargin, center_xy(1), center_xy(2));
            end
            
            % 对每条边，构造一条平行直线（向外平移安全距离）
            % 直线方程：ax + by + c = 0
            % 对于边 v1->v2，直线方程为：(v2.y - v1.y) * x - (v2.x - v1.x) * y + (v2.x * v1.y - v2.y * v1.x) = 0
            % 法向量为 [v2.y - v1.y, -(v2.x - v1.x)]，归一化后为 [a, b]
            % 平移距离为 safetyMargin，新直线方程为：ax + by + c' = 0，其中 c' = c ± safetyMargin * ||[a, b]||
            
            expandedLines = zeros(numVertices, 3);  % 每行存储 [a, b, c]，表示直线方程 ax + by + c = 0
            
            for i = 1:numVertices
                v1 = vertices(i, :);
                v2 = vertices(mod(i, numVertices) + 1, :);
                
                % 计算边的方向向量
                edgeVec = v2 - v1;
                edgeLength = norm(edgeVec);
                if edgeLength < 1e-9
                    % 边长度为0，跳过
                    continue;
                end
                
                % 计算直线的法向量（指向多边形外部的方向）
                % 对于边 v1->v2，法向量为垂直于边的向量
                % 法向量有两个方向：[-edgeVec(2), edgeVec(1)] 和 [edgeVec(2), -edgeVec(1)]
                % 需要选择指向多边形外部的方向
                
                % 计算两个可能的法向量
                normal1 = [-edgeVec(2), edgeVec(1)];  % 逆时针旋转90度
                normal2 = [edgeVec(2), -edgeVec(1)];  % 顺时针旋转90度
                
                % 归一化
                normal1 = normal1 / max(1e-9, norm(normal1));
                normal2 = normal2 / max(1e-9, norm(normal2));
                
                % 使用中心点判断哪个法向量指向外部
                % 从边的中点向两个法向量方向移动，看哪个方向远离中心点
                midPoint = (v1 + v2) / 2;
                toCenter = center_xy - midPoint;
                toCenter_norm = toCenter / max(1e-9, norm(toCenter));
                
                % 计算两个法向量与指向中心方向的点积
                % 如果点积为负，说明法向量指向远离中心的方向（外部）
                dot1 = dot(normal1, toCenter_norm);
                dot2 = dot(normal2, toCenter_norm);
                
                % 选择点积更小的法向量（指向外部，远离中心）
                % 如果点积为负，说明法向量指向远离中心的方向
                if dot1 < dot2
                    normal = normal1;
                    dot_selected = dot1;
                else
                    normal = normal2;
                    dot_selected = dot2;
                end
                
                % 验证：如果法向量指向外部，点积应该为负
                % 如果点积为正，说明法向量指向内部，需要反向
                if dot_selected > 0
                    normal = -normal;
                    if obj.verbose
                        fprintf('          边 %d: 法向量方向错误，已反向 (dot1=%.4f, dot2=%.4f, selected=%.4f)\n', ...
                            i, dot1, dot2, dot_selected);
                    end
                end
                
                % 再次验证：从边的中点沿着法向量方向移动，应该远离中心点
                testPoint1 = midPoint + normal * safetyMargin;
                testPoint2 = midPoint - normal * safetyMargin;
                dist1 = norm(testPoint1 - center_xy);
                dist2 = norm(testPoint2 - center_xy);
                dist_original = norm(midPoint - center_xy);
                
                % 如果沿着法向量方向移动后距离中心更近，说明法向量指向内部，需要反向
                if dist1 < dist_original
                    normal = -normal;
                    if obj.verbose
                        fprintf('          边 %d: 法向量验证失败，已反向 (dist1=%.2f < dist_original=%.2f)\n', ...
                            i, dist1, dist_original);
                    end
                end
                
                % 构造直线方程 ax + by + c = 0
                % 法向量为 [a, b] = normal（现在确保指向外部）
                % 直线通过点 v1，所以 c = -(a * v1.x + b * v1.y)
                a = normal(1);
                b = normal(2);
                c = -(a * v1(1) + b * v1(2));
                
                % 计算中心点到原始直线的距离（带符号）
                % distToLine = a * center_xy(1) + b * center_xy(2) + c
                distToLine_original = a * center_xy(1) + b * center_xy(2) + c;
                
                % 计算中心点到原始直线的绝对距离
                dist_original = abs(distToLine_original);
                
                % 尝试两种平移方向，选择使距离增大的方向
                c_new1 = c + safetyMargin;  % 向正侧移动
                c_new2 = c - safetyMargin;  % 向负侧移动
                
                distToLine_new1 = a * center_xy(1) + b * center_xy(2) + c_new1;
                distToLine_new2 = a * center_xy(1) + b * center_xy(2) + c_new2;
                
                dist_new1 = abs(distToLine_new1);
                dist_new2 = abs(distToLine_new2);
                
                % 选择使距离增大的方向（向外扩展）
                if dist_new1 > dist_original
                    c_new = c_new1;
                    dist_new = dist_new1;
                elseif dist_new2 > dist_original
                    c_new = c_new2;
                    dist_new = dist_new2;
                else
                    % 如果两个方向都使距离减小，选择距离更大的那个
                    if dist_new1 > dist_new2
                        c_new = c_new1;
                        dist_new = dist_new1;
                    else
                        c_new = c_new2;
                        dist_new = dist_new2;
                    end
                    if obj.verbose
                        fprintf('          边 %d: 警告！两个方向都使距离减小，选择距离更大的 (原始=%.2f, 新1=%.2f, 新2=%.2f)\n', ...
                            i, dist_original, dist_new1, dist_new2);
                    end
                end
                
                if obj.verbose
                    fprintf('          边 %d: 中心点到原始边界距离=%.2f, 扩展后距离=%.2f, 增加=%.2f\n', ...
                        i, dist_original, dist_new, dist_new - dist_original);
                end
                
                expandedLines(i, :) = [a, b, c_new];
                
                if obj.verbose
                    fprintf('          边 %d: v1[%.2f, %.2f] -> v2[%.2f, %.2f], 法向量[%.4f, %.4f], c=%.2f -> c_new=%.2f\n', ...
                        i, v1(1), v1(2), v2(1), v2(2), normal(1), normal(2), c, c_new);
                end
            end
            
            % 计算相邻两条平行直线的交点，得到扩展后的顶点
            expandedVertices = zeros(numVertices, 2);
            for i = 1:numVertices
                line1 = expandedLines(mod(i-2, numVertices) + 1, :);  % 前一条边对应的直线
                line2 = expandedLines(i, :);  % 当前边对应的直线
                
                % 求解两条直线的交点
                % line1: a1*x + b1*y + c1 = 0
                % line2: a2*x + b2*y + c2 = 0
                a1 = line1(1); b1 = line1(2); c1 = line1(3);
                a2 = line2(1); b2 = line2(2); c2 = line2(3);
                
                denom = a1 * b2 - a2 * b1;
                if abs(denom) < 1e-9
                    % 两条直线平行，使用当前边的起点向外平移
                    v1 = vertices(i, :);
                    % 计算从边到扩展直线的法向量方向
                    edgeVec = vertices(mod(i, numVertices) + 1, :) - v1;
                    edgeVec = edgeVec / max(1e-9, norm(edgeVec));
                    normal = [-edgeVec(2), edgeVec(1)];
                    normal = normal / max(1e-9, norm(normal));
                    expandedVertices(i, :) = v1 + normal * safetyMargin;
                    if obj.verbose
                        fprintf('          顶点 %d: 两条直线平行，使用平移方法 [%.2f, %.2f]\n', ...
                            i, expandedVertices(i, 1), expandedVertices(i, 2));
                    end
                else
                    % 求解交点
                    x = (b1 * c2 - b2 * c1) / denom;
                    y = (a2 * c1 - a1 * c2) / denom;
                    expandedVertices(i, :) = [x, y];
                    
                    if obj.verbose
                        originalVertex = vertices(i, :);
                        distFromOriginal = norm(expandedVertices(i, :) - originalVertex);
                        fprintf('          顶点 %d: 原始[%.2f, %.2f] -> 扩展[%.2f, %.2f], 距离=%.2f\n', ...
                            i, originalVertex(1), originalVertex(2), x, y, distFromOriginal);
                    end
                end
            end
        end
        
        % 计算线段与多边形的交点
        function intersections = lineSegmentPolygonIntersection(obj, p1, p2, vertices)
            % 计算线段与多边形的所有交点
            intersections = [];
            numVertices = size(vertices, 1);
            
            if obj.verbose
                fprintf('          计算线段 [%.2f, %.2f] 到 [%.2f, %.2f] 与多边形的交点\n', ...
                    p1(1), p1(2), p2(1), p2(2));
            end
            
            % ========= 临时调试：如果是“禁飞区2 专项调试”，额外打印每条边的信息 =========
            % 触发条件：调用者在外层代码中设置 obj.debugZone2 = true
            % 注意：仅打印日志，不改变任何几何判断逻辑
            isDebugZone2 = isprop(obj, 'debugZone2') && ~isempty(obj.debugZone2) && obj.debugZone2;
            if isDebugZone2
                stepStr = '';
                try
                    if isfield(obj, 'planningState') && isfield(obj.planningState, 'stepCount')
                        stepStr = sprintf(', step=%d', obj.planningState.stepCount);
                    end
                catch
                    % 防御式写法，防止结构体访问异常
                end
                fprintf('[DEBUG-ZONE2] lineSegmentPolygonIntersection 被调用%s: P1=[%.3f, %.3f], P2=[%.3f, %.3f], numVertices=%d\n', ...
                    stepStr, p1(1), p1(2), p2(1), p2(2), numVertices);
            end
            % =================================================================
            
            for i = 1:numVertices
                v1 = vertices(i, :);
                v2 = vertices(mod(i, numVertices) + 1, :);
                
                if isDebugZone2
                    fprintf('[DEBUG-ZONE2]   边 %d: v1=[%.3f, %.3f], v2=[%.3f, %.3f]\n', ...
                        i, v1(1), v1(2), v2(1), v2(2));
                end
                
                intersection = obj.lineSegmentIntersection(p1, p2, v1, v2);
                if ~isempty(intersection)
                    if obj.verbose
                        fprintf('            边 %d ([%.2f, %.2f] 到 [%.2f, %.2f]) 有交点: [%.2f, %.2f]\n', ...
                            i, v1(1), v1(2), v2(1), v2(2), intersection(1), intersection(2));
                    end
                    if isDebugZone2
                        fprintf('[DEBUG-ZONE2]   边 %d: lineSegmentIntersection 返回交点 [%.3f, %.3f]\n', ...
                            i, intersection(1), intersection(2));
                    end
                    isDuplicate = false;
                    if ~isempty(intersections)
                        for j = 1:size(intersections, 1)
                            if norm(intersections(j, :) - intersection) < 5.0  % 容差5米
                                isDuplicate = true;
                                break;
                            end
                        end
                    end
                    if ~isDuplicate
                        intersections = [intersections; intersection];
                    else
                        if obj.verbose
                            fprintf('              交点重复，跳过\n');
                        end
                        if isDebugZone2
                            fprintf('[DEBUG-ZONE2]   边 %d: 交点被判定为重复，未加入列表\n', i);
                        end
                    end
                elseif obj.verbose && i <= 3
                    % 输出前3条边的调试信息
                    [t1, t2, denom] = obj.lineSegmentIntersectionDebug(p1, p2, v1, v2);
                    if abs(denom) < 1e-9
                        fprintf('            边 %d: 线段平行，无交点\n', i);
                    else
                        fprintf('            边 %d: t1=%.4f, t2=%.4f (不在[0,1]范围内)\n', i, t1, t2);
                    end
                else
                    if isDebugZone2
                        % 为避免输出过多，这里只在 verbose 不触发时简单说明“无交点”
                        fprintf('[DEBUG-ZONE2]   边 %d: lineSegmentIntersection 返回空（无交点）\n', i);
                    end
                end
            end
        end
        
        % 计算线段与线段的交点（调试版本，返回t1, t2, denom）
        function [t1, t2, denom] = lineSegmentIntersectionDebug(obj, p1, p2, p3, p4)
            % 计算两条线段的交点参数（用于调试）
            d1 = p2 - p1;
            d2 = p4 - p3;
            d3 = p1 - p3;
            
            denom = d1(1) * d2(2) - d1(2) * d2(1);
            if abs(denom) < 1e-9
                t1 = NaN;
                t2 = NaN;
                return;
            end
            
            t1 = (d3(1) * d2(2) - d3(2) * d2(1)) / denom;
            t2 = (d3(1) * d1(2) - d3(2) * d1(1)) / denom;
        end
        
        % 计算线段与线段的交点
        function intersection = lineSegmentIntersection(obj, p1, p2, p3, p4)
            % 计算两条线段的交点（2D）
            % 增强版：显式处理“近乎平行/共线 + 短重叠段”的情况，避免漏检二次进入
            intersection = [];
            
            d1 = p2 - p1;
            d2 = p4 - p3;
            d3 = p1 - p3;
            
            % 检查是否处于“禁飞区2 专项调试”模式
            isDebugZone2 = isprop(obj, 'debugZone2') && ~isempty(obj.debugZone2) && obj.debugZone2;
            
            % ================== 情形1：一般位置（不平行） ==================
            denom = d1(1) * d2(2) - d1(2) * d2(1);
            epsParallel = 1e-10;  % 平行判定阈值（只拦截真正极端接近平行的情形）
            
            if abs(denom) >= epsParallel
                % 常规解析解：先根据解析解求 t1,t2，再做数值稳定性检查
                t1 = (d3(1) * d2(2) - d3(2) * d2(1)) / denom;
                t2 = (d3(1) * d1(2) - d3(2) * d1(1)) / denom;
                
                if isDebugZone2
                    fprintf('[DEBUG-ZONE2]     一般位置分支: denom=%.6e, t1=%.8f, t2=%.8f\n', denom, t1, t2);
                end
                
                % 使用适当的容差，确保交点落在线段上
                tolerance = 1e-6;
                if t1 >= -tolerance && t1 <= 1 + tolerance && t2 >= -tolerance && t2 <= 1 + tolerance
                    % 将t1和t2限制在[0,1]范围内
                    t1_clamped = max(0, min(1, t1));
                    t2_clamped = max(0, min(1, t2));
                    
                    % 计算交点
                    intersection_candidate1 = p1 + t1_clamped * d1;
                    intersection_candidate2 = p3 + t2_clamped * d2;
                    
                    % 验证两个候选交点是否接近（数值误差范围内）
                    dist_between = norm(intersection_candidate1 - intersection_candidate2);
                    % 战场尺度下放宽到 0.5 m，避免误差放大导致误判
                    if dist_between < 0.5
                        if isDebugZone2
                            fprintf('[DEBUG-ZONE2]       dist_between=%.6f < 0.5, 接受为潜在交点\n', dist_between);
                        end
                        % 使用中点作为最终交点
                        intersection = (intersection_candidate1 + intersection_candidate2) / 2;
                        
                        % 最终验证：交点应接近两条线段
                        dist_to_seg1 = min(norm(intersection - p1), norm(intersection - p2));
                        dist_to_seg2 = min(norm(intersection - p3), norm(intersection - p4));
                        seg1_len = norm(d1);
                        seg2_len = norm(d2);
                        
                        if dist_to_seg1 > seg1_len * 1.1 || dist_to_seg2 > seg2_len * 1.1
                            if isDebugZone2
                                fprintf('[DEBUG-ZONE2]       最终验证失败: dist_to_seg1=%.3f, seg1_len=%.3f, dist_to_seg2=%.3f, seg2_len=%.3f\n', ...
                                    dist_to_seg1, seg1_len, dist_to_seg2, seg2_len);
                            end
                            intersection = [];
                        else
                            if isDebugZone2
                                fprintf('[DEBUG-ZONE2]       最终验证通过: 交点=[%.3f, %.3f]\n', intersection(1), intersection(2));
                            end
                        end
                    end
                end
                return;
            end
            
            % ========== 情形2：近乎平行（可能共线 + 短重叠段） ==========
            % 此时 denom 非常小，直接用解析解 t1/t2 数值不稳定。
            % 我们改用“共线 + 投影区间重叠”的方式来判断是否有交点。
            
            % 先检测是否共线：p3 相对于 p1->p2 这条直线的“到线距离”很小则认为共线
            if norm(d1) < 1e-9 || norm(d2) < 1e-9
                % 任一线段退化为点，直接返回无交点（这种情况在上层基本不会出现）
                return;
            end
            
            % 向量 (p3 - p1) 在 d1 上的法向距离
            v = p3 - p1;
            crossVal = abs(v(1) * d1(2) - v(2) * d1(1));
            distToLine = crossVal / norm(d1);
            colinearTol = 1.0;  % 共线判定的距离阈值（1 米）
            
            if isDebugZone2
                fprintf('[DEBUG-ZONE2]     近乎平行分支: denom=%.6e, distToLine=%.6f, colinearTol=%.3f\n', ...
                    denom, distToLine, colinearTol);
            end
            
            if distToLine > colinearTol
                % 近乎平行但不共线：真实几何上不会相交
                if isDebugZone2
                    fprintf('[DEBUG-ZONE2]       distToLine > colinearTol, 判定为不共线且无交点\n');
                end
                return;
            end
            
            % 共线情形：在主轴上做一维投影，判断区间是否重叠
            if abs(d1(1)) >= abs(d1(2))
                % 使用 x 轴投影
                a1 = p1(1); a2 = p2(1);
                b1 = p3(1); b2 = p4(1);
                axisDir = [1, 0];
            else
                % 使用 y 轴投影
                a1 = p1(2); a2 = p2(2);
                b1 = p3(2); b2 = p4(2);
                axisDir = [0, 1];
            end
            
            minA = min(a1, a2);
            maxA = max(a1, a2);
            minB = min(b1, b2);
            maxB = max(b1, b2);
            
            overlapStart = max(minA, minB);
            overlapEnd   = min(maxA, maxB);
            
            % 若无重叠（考虑数值容差），则视为无交点
            overlapTol = 0.5;  % 最小重叠尺度（0.5 m）以内才认为是真正的“撞上”
            if overlapEnd < overlapStart - overlapTol
                if isDebugZone2
                    fprintf('[DEBUG-ZONE2]       无重叠: overlapStart=%.3f, overlapEnd=%.3f, overlapTol=%.3f\n', ...
                        overlapStart, overlapEnd, overlapTol);
                end
                return;
            end
            
            % 取重叠区间的中点作为“代表性交点”
            midCoord = 0.5 * (overlapStart + overlapEnd);
            if isDebugZone2
                fprintf('[DEBUG-ZONE2]       存在重叠: overlapStart=%.3f, overlapEnd=%.3f, midCoord=%.3f\n', ...
                    overlapStart, overlapEnd, midCoord);
            end
            
            % 根据主轴反解回 d1 上的参数 t
            if axisDir(1) == 1
                if abs(d1(1)) < 1e-9
                    return;
                end
                t_on_d1 = (midCoord - p1(1)) / d1(1);
            else
                if abs(d1(2)) < 1e-9
                    return;
                end
                t_on_d1 = (midCoord - p1(2)) / d1(2);
            end
            
            % 将 t 限制在 [0,1]，得到交点
            t_on_d1 = max(0, min(1, t_on_d1));
            intersection = p1 + t_on_d1 * d1;
        end
        
        % 检查路径是否碰撞特定禁飞区
        function hasCollision = checkPathCollisionWithZone(obj, path, zone)
            % 检查路径是否碰撞特定禁飞区
            hasCollision = false;
            
            if size(path, 1) < 2
                return;
            end
            
            % 检查路径上的所有点
            for i = 1:size(path, 1)
                if obj.checkPointInZone(path(i, :), zone)
                    hasCollision = true;
                    return;
                end
            end
            
            % 在路径段之间增加密集采样检查
            for i = 1:size(path, 1)-1
                p1 = path(i, :);
                p2 = path(i+1, :);
                segmentLength = norm(p2 - p1);
                
                if segmentLength > 0
                    numSamplesPerSegment = max(10, ceil(segmentLength / 50));
                    for j = 1:numSamplesPerSegment
                        alpha = j / (numSamplesPerSegment + 1);
                        samplePoint = (1 - alpha) * p1 + alpha * p2;
                        if obj.checkPointInZone(samplePoint, zone)
                            hasCollision = true;
                            return;
                        end
                    end
                end
            end
        end
        
        % 检查点是否在禁飞区内（加安全距离）
        function inZone = checkPointInZone(obj, position, zone, zoneIndex)
            % 检查点是否在禁飞区内（加安全距离）
            % zoneIndex: 可选参数，如果提供，直接使用索引访问缓存数据，避免查找和缓存键冲突
            if nargin < 4
                zoneIndex = [];
            end
            
            % 优化：使用预先计算的扩展禁飞区，避免重复计算
            if strcmpi(zone.type, 'cylinder')
                dist = norm(position(1:2) - zone.center(1:2));
                inZone = (dist <= zone.params.radius + obj.safetyMargin) && ...
                         (position(3) >= zone.params.zMin) && ...
                         (position(3) <= zone.params.zMax);
            elseif strcmpi(zone.type, 'box')
                % box类型：使用预先计算的扩展顶点
                expandedVertices = [];
                % 如果提供了索引，直接使用索引访问（最安全、最快）
                if ~isempty(zoneIndex) && zoneIndex > 0 && zoneIndex <= length(obj.noFlyZonesExpanded)
                    if isfield(obj.noFlyZonesExpanded{zoneIndex}.params, 'expandedVertices')
                        expandedVertices = obj.noFlyZonesExpanded{zoneIndex}.params.expandedVertices;
                    end
                end
                % 如果没有索引，先验证zone是否在列表中，再使用缓存
                if isempty(expandedVertices) && ~isempty(obj.noFlyZonesExpanded)
                    zones_orig = obj.noFlyZones;
                    if ~iscell(zones_orig)
                        zones_orig = {zones_orig};
                    end
                    % 使用isequal比较结构体，确保zone在列表中
                    for i = 1:length(zones_orig)
                        if isequal(zone, zones_orig{i}) && i <= length(obj.noFlyZonesExpanded)
                            if isfield(obj.noFlyZonesExpanded{i}.params, 'expandedVertices')
                                expandedVertices = obj.noFlyZonesExpanded{i}.params.expandedVertices;
                                break;
                            end
                        end
                    end
                end
                % 如果找不到预计算的，则计算（向后兼容）
                if isempty(expandedVertices)
                    boxVertices = obj.getBoxVertices(zone);
                    expandedVertices = obj.expandPolygonBySafetyMargin(boxVertices, obj.safetyMargin);
                end
                size_half = zone.params.size / 2;
                inZone = obj.isPointInPolygon(position(1:2), expandedVertices) && ...
                         (position(3) >= zone.center(3) - size_half(3)) && ...
                         (position(3) <= zone.center(3) + size_half(3));
            elseif strcmpi(zone.type, 'hexagon_prism')
                if isfield(zone.params, 'vertices')
                    % 使用预先计算的扩展顶点
                    expandedVertices = [];
                    % 如果提供了索引，直接使用索引访问（最安全、最快）
                    if ~isempty(zoneIndex) && zoneIndex > 0 && zoneIndex <= length(obj.noFlyZonesExpanded)
                        if isfield(obj.noFlyZonesExpanded{zoneIndex}.params, 'expandedVertices')
                            expandedVertices = obj.noFlyZonesExpanded{zoneIndex}.params.expandedVertices;
                        end
                    end
                    % 如果没有索引，先验证zone是否在列表中，再使用缓存
                    if isempty(expandedVertices) && ~isempty(obj.noFlyZonesExpanded)
                        zones_orig = obj.noFlyZones;
                        if ~iscell(zones_orig)
                            zones_orig = {zones_orig};
                        end
                        % 使用isequal比较结构体，确保zone在列表中
                        for i = 1:length(zones_orig)
                            if isequal(zone, zones_orig{i}) && i <= length(obj.noFlyZonesExpanded)
                                if isfield(obj.noFlyZonesExpanded{i}.params, 'expandedVertices')
                                    expandedVertices = obj.noFlyZonesExpanded{i}.params.expandedVertices;
                                    break;
                                end
                            end
                        end
                    end
                    % 如果找不到预计算的，则计算（向后兼容）
                    if isempty(expandedVertices)
                        expandedVertices = obj.expandPolygonBySafetyMargin(zone.params.vertices, obj.safetyMargin);
                    end
                    inZone = obj.isPointInPolygon(position(1:2), expandedVertices) && ...
                             (position(3) >= zone.params.zMin) && ...
                             (position(3) <= zone.params.zMax);
                else
                    inZone = false;
                end
            else
                inZone = false;
            end
        end
        
        % 生成带中间控制点的方向约束基线
        function baseline = generateDirectionConstrainedBaselineWithMiddlePoints(obj, startPos, startDir, goalPos, goalDir, middleControlPoint)
            % 生成带中间控制点的方向约束基线（使用分段三次样条 + SLERP方向控制）
            % 与理想基线使用相同的方法
            % middleControlPoint: 结构体，包含 'position' 和 'direction'
            
            if nargin < 6 || isempty(middleControlPoint)
                % 没有中间控制点，使用简单连接
                baseline = [startPos; goalPos];
                return;
            end
            
            % 构建控制点序列
            p0 = startPos(:)';
            p1 = goalPos(:)';
            p_mid = middleControlPoint.position(:)';
            
            % 构建方向序列
            dir0 = startDir;
            dir1 = goalDir;
            dir_mid = middleControlPoint.direction;
            
            % 将方向转换为3D单位向量
            v0 = obj.directionToVector(dir0);
            v1 = obj.directionToVector(dir1);
            v_mid = obj.directionToVector(dir_mid);
            
            % 构建控制点序列和方向向量数组
            controlPoints = [p0; p_mid; p1];
            controlDirVectors = [v0; v_mid; v1];
            
            % 归一化方向向量
            for i = 1:size(controlDirVectors, 1)
                controlDirVectors(i, :) = controlDirVectors(i, :) / max(1e-9, norm(controlDirVectors(i, :)));
            end
            
            % 计算参数化（弦长参数化）
            numNodes = size(controlPoints, 1);
            numSegments = numNodes - 1;
            segmentLengths = zeros(numSegments, 1);
            for i = 1:numSegments
                segmentLengths(i) = norm(controlPoints(i+1, :) - controlPoints(i, :));
            end
            totalLength = sum(segmentLengths);
            if totalLength < 1e-9
                baseline = repmat(p0, obj.numCurvePoints, 1);
                return;
            end
            
            % 累积参数化
            t_control = zeros(numSegments + 1, 1);
            t_control(1) = 0;
            for i = 1:numSegments
                t_control(i+1) = t_control(i) + segmentLengths(i) / totalLength;
            end
            t_control(end) = 1;
            
            % 生成基线
            N = obj.numCurvePoints;
            t_global = linspace(0, 1, N)';
            baseline = zeros(N, 3);
            
            for dim = 1:3
                y_control = controlPoints(:, dim);
                baseline_dim = zeros(size(t_global));
                
                for i = 1:length(t_global)
                    t = t_global(i);
                    
                    % 找到t所在的段
                    segIdx = 1;
                    for j = 1:numSegments
                        if t >= t_control(j) && t <= t_control(j+1)
                            segIdx = j;
                            break;
                        end
                    end
                    
                    if t < t_control(1)
                        segIdx = 1;
                        t = t_control(1);
                    elseif t > t_control(end)
                        segIdx = numSegments;
                        t = t_control(end);
                    end
                    
                    t_start = t_control(segIdx);
                    t_end = t_control(segIdx + 1);
                    h_seg = t_end - t_start;
                    
                    if h_seg < 1e-9
                        baseline_dim(i) = y_control(segIdx);
                        continue;
                    end
                    
                    % 归一化参数到[0,1]
                    tau = (t - t_start) / h_seg;
                    tau = max(0, min(1, tau));
                    
                    % 获取该段的起点和终点位置（当前维度）
                    y0 = y_control(segIdx);
                    y1 = y_control(segIdx + 1);
                    
                    % 使用SLERP在该段的起点和终点方向之间插值
                    dir0_vec = controlDirVectors(segIdx, :);
                    dir1_vec = controlDirVectors(segIdx + 1, :);
                    dir_interp = obj.slerp(dir0_vec, dir1_vec, tau);
                    
                    % 计算切向量长度（使用3D段长度）
                    p0_3d = controlPoints(segIdx, :);
                    p1_3d = controlPoints(segIdx + 1, :);
                    seg_length_3d = norm(p1_3d - p0_3d);
                    tangent_scale = seg_length_3d;
                    
                    % 计算切向量（方向 * 长度），然后取当前维度的分量
                    tangent0_3d = dir0_vec * tangent_scale;
                    tangent1_3d = dir1_vec * tangent_scale;
                    
                    % 取当前维度的切向量分量
                    tangent0 = tangent0_3d(dim);
                    tangent1 = tangent1_3d(dim);
                    
                    % 使用三次Hermite插值
                    H00 = 2*tau^3 - 3*tau^2 + 1;
                    H10 = tau^3 - 2*tau^2 + tau;
                    H01 = -2*tau^3 + 3*tau^2;
                    H11 = tau^3 - tau^2;
                    
                    baseline_dim(i) = H00 * y0 + H10 * tangent0 + ...
                                     H01 * y1 + H11 * tangent1;
                end
                
                baseline(:, dim) = baseline_dim;
            end
            
            % 确保起点、中间点和终点精确
            baseline(1,:) = p0;
            baseline(end,:) = p1;
            
            % 确保高度在允许范围内
            baseline(:,3) = max(obj.minAltitude, min(obj.maxAltitude, baseline(:,3)));
        end
        
        % 球面线性插值（SLERP）
        function result = slerp(obj, v0, v1, t)
            % 球面线性插值（Spherical Linear Interpolation）
            % v0, v1: 两个单位向量
            % t: 插值参数 [0, 1]
            % result: 插值结果（单位向量）
            
            % 归一化输入向量
            v0 = v0(:) / max(1e-9, norm(v0));
            v1 = v1(:) / max(1e-9, norm(v1));
            
            % 计算点积
            dot_product = dot(v0, v1);
            
            % 限制点积在[-1, 1]范围内（避免数值误差）
            dot_product = max(-1, min(1, dot_product));
            
            % 如果两个向量几乎平行，使用线性插值
            if abs(dot_product) > 0.9995
                result = (1 - t) * v0 + t * v1;
                result = result / max(1e-9, norm(result));
                return;
            end
            
            % 计算角度
            theta = acos(dot_product);
            sin_theta = sin(theta);
            
            % 如果角度接近0，使用线性插值
            if abs(sin_theta) < 1e-9
                result = (1 - t) * v0 + t * v1;
                result = result / max(1e-9, norm(result));
                return;
            end
            
            % SLERP公式
            w0 = sin((1 - t) * theta) / sin_theta;
            w1 = sin(t * theta) / sin_theta;
            
            result = w0 * v0 + w1 * v1;
            result = result / max(1e-9, norm(result));
        end
    end
end
