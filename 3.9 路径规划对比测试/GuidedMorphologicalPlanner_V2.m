classdef GuidedMorphologicalPlanner_V2 < handle
    % GuidedMorphologicalPlanner_V2 - 基于 LiDAR 视角的引导形态学规划器（GMP V2）
    %
    % 设计思想：
    % - 使用统一几何内核：所有禁飞区统一为「二维足迹多边形 + 高度区间」的 3D 棱柱
    % - 使用 LiDAR 扇区扫描：当前点为原点，在前视扇区内发射多条射线，获得局部障碍轮廓
    % - 目前版本实现：
    %   1）几何建模与禁飞区转换
    %   2）射线 vs 禁飞区棱柱相交（rayIntersectZones）
    %   3）扇区扫描（scanSector）
    %   4）碰撞检测（detectCollisionFromScan）
    %   5）基于理想基线的简单前进（尚未实现完整避障与分叉树）
    %
    % 后续版本在此基础上补充：
    % - 控制点选择（selectControlPoints）
    % - 新引导线生成（generateGuidanceCurve）
    % - 分叉树记录与全局择优

    properties
        % 配置参数
        cfg

        % 统一格式的禁飞区列表（polygon_prism）
        zones          % struct 数组，字段：vertices [N×2], zMin, zMax, id

        % 规划状态
        state          % struct，包含 currentPos, currentDir, goalPos, goalDir, baseline, pathSegments
        isPlanningComplete logical = false
        
        % 可视化数据（用于实时显示）
        lastSector     % struct，包含扇区可视化数据
        lastCollisionInfo  % struct，包含碰撞信息（hitPoint, zoneId等）
        
        % 调试标志
        verbose logical = false
    end

    methods
        function obj = GuidedMorphologicalPlanner_V2(varargin)
            % 构造函数（Name-Value 形式）
            %
            % 支持的 Name-Value：
            %   'noFlyZones'        : 原始禁飞区（旧格式）
            %   'lookAheadDistance' : 前视距离 L
            %   'fovH'              : 水平视场半角（rad）
            %   'numRaysH'          : 水平射线数
            %   'safetyDistanceXY'  : 水平安全距离
            %   'stepSize'          : 沿基线前进步长
            %   'minAltitude'       : 最小高度
            %   'maxAltitude'       : 最大高度

            % 默认配置
            cfg = struct();
            cfg.lookAheadDistance  = 30000;  % 30 km
            cfg.fovH               = deg2rad(40);  % ±40°
            cfg.fovV               = 0;      % 先做 2.5D
            cfg.numRaysH           = 61;     % 每度一条约
            cfg.numRaysV           = 1;
            cfg.safetyDistanceXY   = 3000;   % 3 km
            cfg.safetyDistanceZ    = 500;    % 500 m
            cfg.minTurnRadius      = 5000;
            cfg.stepSize           = 20000;
            cfg.minAltitude        = 100;
            cfg.maxAltitude        = 30000;
            cfg.numCurvePoints     = 200;    % 样条曲线采样点数

            zones_raw = {};

            for i = 1:2:length(varargin)
                key = lower(varargin{i});
                value = varargin{i+1};
                switch key
                    case 'noflyzones'
                        zones_raw = value;
                    case 'lookaheaddistance'
                        cfg.lookAheadDistance = value;
                    case 'fovh'
                        cfg.fovH = value;
                    case 'numraysh'
                        cfg.numRaysH = value;
                    case 'safetydistancexy'
                        cfg.safetyDistanceXY = value;
                    case 'safetydistancez'
                        cfg.safetyDistanceZ = value;
                    case 'stepsize'
                        cfg.stepSize = value;
                    case 'minaltitude'
                        cfg.minAltitude = value;
                    case 'maxaltitude'
                        cfg.maxAltitude = value;
                    case 'numcurvepoints'
                        cfg.numCurvePoints = value;
                    case 'verbose'
                        obj.verbose = value;
                end
            end

            obj.cfg = cfg;
            obj.zones = obj.convertZonesToPolygonPrism(zones_raw);
            obj.state = [];
            obj.isPlanningComplete = false;
        end

        %====================== 对外主接口 ======================%

        function initialize(obj, startState, goalState, baseline)
            % 初始化规划状态
            %
            % startState, goalState: [x, y, z, phi, theta] 或 [x, y, z, vx, vy, vz]
            % baseline: 理想基线 [N×3]

            [startPos, startDir] = obj.parseState(startState);
            [goalPos, goalDir]   = obj.parseState(goalState);

            if nargin < 4 || isempty(baseline)
                % 若未提供基线，简单用直线近似（后续可替换为 V1 的理想基线生成）
                baseline = [startPos; goalPos];
            end

            s = struct();
            s.currentPos    = startPos;
            s.currentDir    = startDir;
            s.goalPos       = goalPos;
            s.goalDir       = goalDir;
            s.baseline      = baseline;
            s.pathSegments  = {};

            obj.state = s;
            obj.isPlanningComplete = false;
        end

        function [nextPos, isComplete, status] = update(obj)
            % 执行一步规划（V2 简化版）：
            % - 若前视扇区内无碰撞 → 沿基线前进一步
            % - 若有碰撞 → 暂时仅报告碰撞，不重构新引导线

            if obj.isPlanningComplete || isempty(obj.state)
                nextPos    = [];
                isComplete = true;
                status     = 'complete';
                return;
            end

            s = obj.state;
            P0 = s.currentPos;

            % LiDAR 扇区扫描
            hits = obj.scanSector(P0, s.currentDir, obj.cfg, obj.zones);
            
            % 生成扇区可视化数据
            obj.lastSector = obj.generateSectorVisualization(P0, s.currentDir, obj.cfg);

            % 碰撞检测：基于探测扇区扫描结果，检测基线与被"看到"的禁飞区的碰撞
            [hasCollision, collisionInfo] = obj.detectCollisionFromBaseline(P0, s.baseline, hits, obj.lastSector, obj.cfg, obj.zones);
            
            % 保存碰撞信息用于可视化
            if hasCollision
                obj.lastCollisionInfo = collisionInfo;
            else
                obj.lastCollisionInfo = [];  % 无碰撞时清空
            end

            if ~hasCollision
                % 无碰撞：沿基线前进一步
                nextPos = obj.advanceAlongBaseline(P0, s.baseline);
                obj.appendPathSegment(P0, nextPos);
                obj.state.currentPos = nextPos;
                obj.state.currentDir = obj.updateDirection(nextPos, s.baseline);

                % 终点判定
                if norm(nextPos - s.goalPos) <= obj.cfg.stepSize * 1.5
                    obj.isPlanningComplete = true;
                    isComplete = true;
                    status = 'complete';
                else
                    isComplete = false;
                    status = 'normal';
                end
            else
                % 有碰撞：尝试避障
                [nextPos, newBaseline] = obj.avoidObstacle(P0, s.currentDir, hits, collisionInfo, s.baseline, s.goalPos);
                
                if isempty(nextPos)
                    % 避障失败：停止规划
                    nextPos = P0;
                    isComplete = true;
                    status = sprintf('collision_detected_zone_%d_avoidance_failed', collisionInfo.zoneId);
                    obj.isPlanningComplete = true;
                else
                    % 避障成功：更新状态并继续
                    obj.appendPathSegment(P0, nextPos);
                    obj.state.currentPos = nextPos;
                    obj.state.currentDir = obj.updateDirection(nextPos, newBaseline);
                    
                    % 更新基线（使用新的避障引导线）
                    if ~isempty(newBaseline)
                        obj.state.baseline = newBaseline;
                    end
                    
                    % 终点判定
                    if norm(nextPos - s.goalPos) <= obj.cfg.stepSize * 1.5
                        obj.isPlanningComplete = true;
                        isComplete = true;
                        status = 'complete';
                    else
                        isComplete = false;
                        status = sprintf('avoiding_zone_%d', collisionInfo.zoneId);
                    end
                end
            end
        end
    end

    %====================== 几何与工具函数 ======================%

    methods (Access = private)
        function zones = convertZonesToPolygonPrism(obj, zones_raw)
            % 将旧格式的禁飞区列表转换为统一的 polygon_prism 表示

            zones = struct('vertices', {}, 'zMin', {}, 'zMax', {}, 'id', {});
            if isempty(zones_raw)
                return;
            end
            if ~iscell(zones_raw)
                zones_raw = {zones_raw};
            end

            idCounter = 0;
            for i = 1:numel(zones_raw)
                z = zones_raw{i};
                if isempty(z)
                    continue;
                end

                idCounter = idCounter + 1;
                zone.id = idCounter;

                if isfield(z, 'type') && strcmpi(z.type, 'cylinder')
                    % 圆柱体：用正多边形近似
                    center = z.center(1:2);
                    r      = z.params.radius;
                    zMin   = z.params.zMin;
                    zMax   = z.params.zMax;
                    numSides = 32;
                    ang = linspace(0, 2*pi, numSides+1)';
                    ang(end) = [];
                    verts = center + r * [cos(ang), sin(ang)];
                    zone.vertices = verts;
                    zone.zMin = zMin;
                    zone.zMax = zMax;
                elseif isfield(z, 'type') && strcmpi(z.type, 'box')
                    % box：由中心 + size + rotation 生成矩形
                    c = z.center(:)';
                    sz = z.params.size(:)';
                    rot = 0;
                    if isfield(z.params, 'rotation')
                        rot = z.params.rotation;
                    end
                    half = sz(1:2) / 2;
                    corners = [
                        -half(1), -half(2);
                         half(1), -half(2);
                         half(1),  half(2);
                        -half(1),  half(2)
                    ];
                    if abs(rot) > 1e-9
                        R = [cos(rot), -sin(rot); sin(rot), cos(rot)];
                        corners = (R * corners')';
                    end
                    verts = corners + c(1:2);
                    zone.vertices = verts;
                    zone.zMin = c(3) - sz(3)/2;
                    zone.zMax = c(3) + sz(3)/2;
                elseif isfield(z, 'type') && strcmpi(z.type, 'hexagon_prism') ...
                        && isfield(z.params, 'vertices')
                    % 多边形柱体：直接使用给定顶点
                    verts = z.params.vertices(:,1:2);
                    zone.vertices = verts;
                    zone.zMin = z.params.zMin;
                    zone.zMax = z.params.zMax;
                else
                    % 其他类型暂不支持，跳过
                    continue;
                end

                zones(end+1) = zone; %#ok<AGROW>
            end
        end

        function [pos, dir] = parseState(~, state)
            % 解析状态向量 [x, y, z, phi, theta] 或 [x, y, z, vx, vy, vz]
            % 与 V1 的 directionToVector 保持一致：vec = [cos(phi)*sin(theta), sin(phi)*sin(theta), cos(theta)]

            pos = state(1:3);
            if numel(state) == 5
                phi   = state(4);
                theta = state(5);
                % 球坐标转换：phi 是偏航角（水平），theta 是俯仰角（从垂直向上测量）
                % 与 V1 的 directionToVector 公式一致
                dir = [cos(phi)*sin(theta), sin(phi)*sin(theta), cos(theta)];
            elseif numel(state) == 6
                v = state(4:6);
                if norm(v) < 1e-9
                    dir = [1,0,0];
                else
                    dir = v / norm(v);
                end
            else
                dir = [1,0,0];
            end
        end

        function hits = scanSector(obj, P0, d0, cfg, zones)
            % LiDAR 扇区扫描（当前实现为 2.5D，仅水平方向）

            numRaysH = cfg.numRaysH;
            fovH     = cfg.fovH;
            L        = cfg.lookAheadDistance;

            % 航迹坐标系
            e_x = d0(:)';  % 前向
            if norm(e_x) < 1e-9
                e_x = [1,0,0];
            else
                e_x = e_x / norm(e_x);
            end
            up_world = [0,0,1];
            e_z = up_world - dot(up_world, e_x) * e_x;
            if norm(e_z) < 1e-6
                e_z = [0,0,1];
            else
                e_z = e_z / norm(e_z);
            end
            e_y = cross(e_z, e_x);

            phi_list = linspace(-fovH, fovH, numRaysH);

            hits(numRaysH) = struct('phi', [], 'theta', 0, 'dirWorld', [], ...
                                    'hasHit', false, 'sHit', inf, ...
                                    'hitPoint', [], 'zoneId', []);

            for k = 1:numRaysH
                phi = phi_list(k);
                r_body = [cos(phi), sin(phi), 0];
                % 机体系 -> 世界系
                r_world = r_body(1)*e_x + r_body(2)*e_y;
                if norm(r_world) < 1e-9
                    r_world = e_x;
                else
                    r_world = r_world / norm(r_world);
                end

                [hit, sHit, hitPoint, zoneId] = obj.rayIntersectZones(P0, r_world, L, zones);

                hits(k).phi      = phi;
                hits(k).theta    = 0;
                hits(k).dirWorld = r_world;
                hits(k).hasHit   = hit;
                hits(k).sHit     = sHit;
                hits(k).hitPoint = hitPoint;
                hits(k).zoneId   = zoneId;
            end
        end

        function [hit, sHit_best, hitPoint_best, zoneId_best] = rayIntersectZones(obj, P0, r, L, zones)
            % 对所有禁飞区计算射线最近命中

            hit = false;
            sHit_best = inf;
            hitPoint_best = [];
            zoneId_best = [];

            if isempty(zones)
                return;
            end

            P0_xy = P0(1:2);
            r_xy  = r(1:2);

            for i = 1:numel(zones)
                z = zones(i);

                % 高度裁剪
                z0 = P0(3);
                rz = r(3);
                s_low = 0;
                s_high = L;

                if abs(rz) < 1e-9
                    if z0 < z.zMin || z0 > z.zMax
                        continue;
                    end
                else
                    s1 = (z.zMin - z0) / rz;
                    s2 = (z.zMax - z0) / rz;
                    s_zmin = min(s1,s2);
                    s_zmax = max(s1,s2);
                    s_low  = max(s_low, s_zmin);
                    s_high = min(s_high, s_zmax);
                    if s_low > s_high
                        continue;
                    end
                end

                if s_high < 0
                    continue;
                end

                s_low  = max(s_low, 0);
                s_high = min(s_high, L);

                if s_high - s_low < 1e-3
                    continue;
                end

                % 在线段 [P0_xy + s_low*r_xy, P0_xy + s_high*r_xy] 上找与多边形交点
                p1 = P0_xy + s_low  * r_xy;
                p2 = P0_xy + s_high * r_xy;

                pts = obj.lineSegmentPolygonIntersection2D(p1, p2, z.vertices);
                if isempty(pts)
                    continue;
                end

                % 选择最近交点
                for j = 1:size(pts,1)
                    v = pts(j,:) - P0_xy;
                    if norm(r_xy) < 1e-9
                        continue;
                    end
                    s_candidate = dot(v, r_xy) / max(1e-9, dot(r_xy, r_xy));
                    if s_candidate < s_low - 1e-3 || s_candidate > s_high + 1e-3
                        continue;
                    end
                    if s_candidate < 0 || s_candidate > L
                        continue;
                    end
                    if s_candidate < sHit_best
                        sHit_best = s_candidate;
                        hitPoint_best = [pts(j,:), P0(3) + s_candidate * r(3)];
                        zoneId_best = z.id;
                        hit = true;
                    end
                end
            end
        end

        function pts = lineSegmentPolygonIntersection2D(obj, p1, p2, vertices)
            % 计算二维线段与多边形的所有交点
            % 遍历多边形的所有边，检查每条边与线段的相交
            % 
            % 输入：
            %   p1, p2: 线段的起点和终点 [1×2] (XY平面)
            %   vertices: 多边形顶点 [N×2] 或 [N×3]，只使用前两列 (XY平面)

            pts = [];
            numV = size(vertices,1);
            if numV < 3
                return;
            end
            
            % 确保 p1 和 p2 是2D的
            p1 = p1(1:2);
            p2 = p2(1:2);
            
            for i = 1:numV
                % 确保只取前两列（XY坐标），忽略Z坐标
                q1 = vertices(i, 1:2);
                q2 = vertices(mod(i,numV)+1, 1:2);
                ip = obj.segmentSegmentIntersection2D(p1, p2, q1, q2);
                if ~isempty(ip)
                    % 去重（使用更合理的阈值，根据场景尺度）
                    isDup = false;
                    dupThreshold = 0.1;  % 0.1米，更严格的去重阈值
                    for k = 1:size(pts,1)
                        if norm(pts(k,:) - ip) < dupThreshold
                            isDup = true;
                            break;
                        end
                    end
                    if ~isDup
                        pts = [pts; ip]; %#ok<AGROW>
                    end
                end
            end
        end

        function ip = segmentSegmentIntersection2D(obj, p1, p2, q1, q2)
            % 二维线段相交（标准算法）
            % 线段1: p1 -> p2，参数化：P(t1) = p1 + t1 * (p2 - p1), t1 ∈ [0, 1]
            % 线段2: q1 -> q2，参数化：Q(t2) = q1 + t2 * (q2 - q1), t2 ∈ [0, 1]
            % 返回交点（如果存在）
            %
            % 输入：
            %   p1, p2: 线段1的起点和终点 [1×2] (XY平面)
            %   q1, q2: 线段2的起点和终点 [1×2] (XY平面)
            %
            % 注意：所有输入点必须都在同一个XY平面上（Z坐标被忽略）
            % 
            % 数学推导：
            % P(t1) = Q(t2)
            % p1 + t1 * d1 = q1 + t2 * d2
            % t1 * d1 - t2 * d2 = q1 - p1
            % 
            % 写成矩阵形式：
            % [d1(1)  -d2(1)] [t1]   [q1(1) - p1(1)]
            % [d1(2)  -d2(2)] [t2] = [q1(2) - p1(2)]
            %
            % 使用克莱姆法则：
            % denom = det([d1(1)  -d2(1); d1(2)  -d2(2)]) = d1(1)*(-d2(2)) - d1(2)*(-d2(1))
            %       = -d1(1)*d2(2) + d1(2)*d2(1) = d1(2)*d2(1) - d1(1)*d2(2)
            %
            % 注意：对于封闭多边形，如果线段与某条边平行且确实碰撞，
            % 那么必然会与多边形的其他边相交，所以不需要特殊处理平行情况

            ip = [];
            
            % 确保所有输入都是2D的（只取前两列）
            p1 = p1(1:2);
            p2 = p2(1:2);
            q1 = q1(1:2);
            q2 = q2(1:2);
            
            % 线段1的方向向量
            d1 = p2 - p1;
            % 线段2的方向向量
            d2 = q2 - q1;
            % 从q1到p1的向量（用于建立方程）
            % 注意：方程是 p1 + t1*d1 = q1 + t2*d2
            % 移项：t1*d1 - t2*d2 = q1 - p1
            % 所以 d3 = q1 - p1（不是 p1 - q1！）
            d3 = q1 - p1;

            % 计算行列式（叉积）
            % 矩阵方程：[d1(1)  -d2(1)] [t1]   [d3(1)]
            %          [d1(2)  -d2(2)] [t2] = [d3(2)]
            % denom = det([d1(1)  -d2(1); d1(2)  -d2(2)])
            %       = d1(1)*(-d2(2)) - d1(2)*(-d2(1))
            %       = -d1(1)*d2(2) + d1(2)*d2(1)
            %       = d1(2)*d2(1) - d1(1)*d2(2)
            denom = d1(2)*d2(1) - d1(1)*d2(2);
            
            % 如果平行（denom接近0），直接返回无交点
            % 因为对于封闭多边形，如果确实碰撞，会与其他边相交
            if abs(denom) < 1e-10
                return;
            end

            % 计算参数 t1 和 t2
            % 根据克莱姆法则：
            % t1 = det([d3(1)  -d2(1); d3(2)  -d2(2)]) / denom
            %    = (d3(1)*(-d2(2)) - d3(2)*(-d2(1))) / denom
            %    = (-d3(1)*d2(2) + d3(2)*d2(1)) / denom
            %    = (d3(2)*d2(1) - d3(1)*d2(2)) / denom
            %
            % t2 = det([d1(1)  d3(1); d1(2)  d3(2)]) / denom
            %    = (d1(1)*d3(2) - d1(2)*d3(1)) / denom
            t1 = (d3(2)*d2(1) - d3(1)*d2(2)) / denom;
            t2 = (d1(1)*d3(2) - d1(2)*d3(1)) / denom;

            % 检查交点是否在两条线段上
            % 使用合理的容差（1毫米）
            tolerance = 1e-3;
            if t1 >= -tolerance && t1 <= 1 + tolerance && t2 >= -tolerance && t2 <= 1 + tolerance
                % 将参数限制在 [0,1] 范围内
                t1_clamped = max(0, min(1, t1));
                t2_clamped = max(0, min(1, t2));
                
                % 计算交点（从两条线段分别计算，用于验证）
                ip1 = p1 + t1_clamped * d1;
                ip2 = q1 + t2_clamped * d2;
                
                % 验证：两个交点应该非常接近（数值误差范围内）
                dist_between = norm(ip1 - ip2);
                if dist_between < 1e-3  % 1毫米容差
                    % 使用中点作为最终交点
                    ip = (ip1 + ip2) / 2;
                else
                    % 验证失败，说明计算有误
                    ip = [];
                end
            end
        end

        function [hasCollision, info] = detectCollisionFromBaseline(obj, P0, baseline, hits, sector, cfg, zones)
            % 基于探测扇区扫描结果，检测基线与被"看到"的禁飞区的碰撞
            % P0: 当前点 [1×3]
            % baseline: 基线 [M×3]
            % hits: 扇区扫描结果（struct数组）
            % sector: 扇区信息（struct，包含center, leftBoundary, rightBoundary等）
            % cfg: 配置参数
            % zones: 禁飞区列表
            %
            % 逻辑：
            % 1. 从hits中提取所有被扫描到的禁飞区ID（只有被"看到"的禁飞区才参与碰撞检测）
            % 2. 对于每个被"看到"的禁飞区，检测基线是否会与它碰撞
            % 3. 如果基线会碰撞，且碰撞点在探测扇区内，则判定为碰撞
            
            hasCollision = false;
            info = struct('hitRayIndex', [], 'hitPoint', [], 'zoneId', []);
            
            if isempty(hits) || isempty(zones) || size(baseline, 1) < 2
                return;
            end
            
            % 步骤1：从hits中提取所有被扫描到的禁飞区ID
            detectedZoneIds = [];
            for k = 1:numel(hits)
                if hits(k).hasHit && ~isempty(hits(k).zoneId)
                    if isempty(detectedZoneIds) || ~any(detectedZoneIds == hits(k).zoneId)
                        detectedZoneIds = [detectedZoneIds, hits(k).zoneId];
                    end
                end
            end
            
            if isempty(detectedZoneIds)
                % 没有探测到任何禁飞区，无碰撞
                return;
            end
            
            % 步骤2：计算从当前点沿基线方向前进一段距离的线段
            % 找到当前点在基线上的位置
            dists = vecnorm(baseline - P0, 2, 2);
            [~, idx] = min(dists);
            if idx >= size(baseline, 1)
                idx = size(baseline, 1) - 1;
            end
            
            % 计算基线方向（从当前点沿基线前进的方向）
            p1 = baseline(idx, :);
            p2 = baseline(min(idx+1, size(baseline, 1)), :);
            baselineDir = p2 - p1;
            baselineLen = norm(baselineDir);
            if baselineLen < 1e-9
                return;
            end
            baselineDir = baselineDir / baselineLen;
            
            % 基线段：从当前点沿基线方向前进前视距离
            L = cfg.lookAheadDistance;
            P0_xy = P0(1:2);
            baselineDir_xy = baselineDir(1:2);
            if norm(baselineDir_xy) < 1e-9
                baselineDir_xy = [1, 0];
            else
                baselineDir_xy = baselineDir_xy / norm(baselineDir_xy);
            end
            P_end_xy = P0_xy + baselineDir_xy * L;
            
            % 步骤3：对于每个被"看到"的禁飞区，检测基线段是否与它碰撞
            z0 = P0(3);
            bestHitPoint = [];
            bestZoneId = [];
            minDist = inf;
            
            for zoneId = detectedZoneIds
                % 找到对应的禁飞区
                zone = [];
                for i = 1:numel(zones)
                    if zones(i).id == zoneId
                        zone = zones(i);
                        break;
                    end
                end
                
                if isempty(zone)
                    continue;
                end
                
                % 检查高度是否匹配
                if z0 < zone.zMin || z0 > zone.zMax
                    continue;
                end
                
                % 检测基线段与禁飞区多边形的交点
                pts = obj.lineSegmentPolygonIntersection2D(P0_xy, P_end_xy, zone.vertices);
                
                if ~isempty(pts)
                    % 找到最近的交点，并检查是否在探测扇区内
                    for j = 1:size(pts, 1)
                        hitPoint_xy = pts(j, :);
                        dist = norm(hitPoint_xy - P0_xy);
                        
                        if dist < minDist && dist > 1e-6  % 确保交点不在起点
                            % 检查交点是否在探测扇区内
                            hitPoint_3d = [hitPoint_xy, z0];
                            if obj.isPointInSector(hitPoint_3d, sector, cfg)
                                minDist = dist;
                                bestHitPoint = hitPoint_3d;
                                bestZoneId = zoneId;
                            end
                        end
                    end
                end
            end
            
            % 步骤4：如果找到碰撞点，判定为碰撞
            if ~isempty(bestHitPoint) && minDist < L && minDist > 1e-6
                hasCollision = true;
                info.hitPoint = bestHitPoint;
                info.zoneId = bestZoneId;
            end
        end
        
        function inSector = isPointInSector(obj, point, sector, cfg)
            % 检查点是否在探测扇区内
            % point: [1×3] 点坐标
            % sector: 扇区信息（struct，包含center, leftBoundary, rightBoundary等）
            % cfg: 配置参数
            
            inSector = false;
            
            if isempty(sector) || isempty(point)
                return;
            end
            
            P0_xy = sector.center;
            point_xy = point(1:2);
            
            % 检查距离：点必须在探测距离内
            dist_to_center = norm(point_xy - P0_xy);
            if dist_to_center > cfg.lookAheadDistance
                return;
            end
            
            % 检查角度：点必须在扇区角度范围内
            dir_to_point_xy = point_xy - P0_xy;
            if norm(dir_to_point_xy) < 1e-9
                inSector = true;  % 点在中心，认为在扇区内
                return;
            end
            dir_to_point_xy = dir_to_point_xy / norm(dir_to_point_xy);
            
            % 计算中心方向
            centerDir_xy = sector.leftBoundary - P0_xy;
            if norm(centerDir_xy) < 1e-9
                centerDir_xy = sector.rightBoundary - P0_xy;
            end
            if norm(centerDir_xy) < 1e-9
                return;
            end
            centerDir_xy = centerDir_xy / norm(centerDir_xy);
            
            % 计算角度
            cos_angle = dot(dir_to_point_xy, centerDir_xy);
            cos_angle = max(-1, min(1, cos_angle));
            angle = acos(cos_angle);
            
            halfAngle = cfg.fovH;
            inSector = (angle <= halfAngle);
        end

        function nextPos = advanceAlongBaseline(obj, currentPos, baseline)
            % 沿基线前进一步，确保步长为 stepSize
            % 如果当前段不够长，继续沿着后续段前进，直到总共前进了 stepSize 的距离

            if size(baseline,1) < 2
                nextPos = currentPos;
                return;
            end

            % 找到 currentPos 在基线上的最近点索引
            dists = vecnorm(baseline - currentPos, 2, 2);
            [minDist, idx] = min(dists);
            
            % 如果当前点已经非常接近基线的最后一个点，直接返回终点
            if idx >= size(baseline, 1)
                nextPos = baseline(end, :);
                return;
            end
            
            % 从当前点开始，沿着基线累计前进 stepSize 的距离
            remainingStep = obj.cfg.stepSize;
            currentPoint = currentPos;
            currentIdx = idx;
            
            % 如果当前点不在基线的点上，先移动到最近的基线点
            if minDist > 1e-6 && currentIdx < size(baseline, 1)
                % 计算从当前点到基线点的距离
                toBaselinePoint = baseline(currentIdx, :) - currentPoint;
                distToBaseline = norm(toBaselinePoint);
                
                if distToBaseline > 0
                    if distToBaseline >= remainingStep
                        % 如果到基线点的距离已经超过步长，直接前进 stepSize
                        dir = toBaselinePoint / distToBaseline;
                        nextPos = currentPoint + dir * remainingStep;
                        return;
                    else
                        % 先移动到基线点
                        currentPoint = baseline(currentIdx, :);
                        remainingStep = remainingStep - distToBaseline;
                    end
                end
            end
            
            % 沿着基线段前进，直到累计前进了 stepSize 的距离
            while remainingStep > 1e-6 && currentIdx < size(baseline, 1)
                p1 = baseline(currentIdx, :);
                p2 = baseline(currentIdx + 1, :);
                seg = p2 - p1;
                segLen = norm(seg);
                
                if segLen < 1e-9
                    currentIdx = currentIdx + 1;
                    continue;
                end
                
                if segLen >= remainingStep
                    % 当前段足够长，直接前进剩余步长
                    dir = seg / segLen;
                    nextPos = currentPoint + dir * remainingStep;
                    return;
                else
                    % 当前段不够长，移动到下一段的起点，继续前进
                    currentPoint = p2;
                    remainingStep = remainingStep - segLen;
                    currentIdx = currentIdx + 1;
                end
            end
            
            % 如果已经到达基线终点，返回终点
            if currentIdx >= size(baseline, 1)
                nextPos = baseline(end, :);
            else
                nextPos = currentPoint;
            end
        end

        function dir = updateDirection(~, currentPos, baseline)
            % 根据基线更新当前方向

            if size(baseline,1) < 2
                dir = [1,0,0];
                return;
            end

            dists = vecnorm(baseline - currentPos, 2, 2);
            [~, idx] = min(dists);
            if idx >= size(baseline,1)
                idx = size(baseline,1)-1;
            end

            p1 = baseline(idx,:);
            p2 = baseline(idx+1,:);
            v = p2 - p1;
            if norm(v) < 1e-9
                dir = [1,0,0];
            else
                dir = v / norm(v);
            end
        end

        function appendPathSegment(obj, p1, p2)
            % 记录一小段轨迹
            if isempty(obj.state.pathSegments)
                obj.state.pathSegments = { [p1; p2] };
            else
                obj.state.pathSegments{end+1} = [p1; p2];
            end
        end
        
        function sector = generateSectorVisualization(obj, P0, d0, cfg)
            % 生成扇区可视化数据（用于绘制完整的探测扇区）
            % 返回结构体包含：center, leftBoundary, rightBoundary, arcPoints, centerLine
            
            L = cfg.lookAheadDistance;
            fovH = cfg.fovH;
            
            % 航迹坐标系（与scanSector中相同）
            e_x = d0(:)';
            if norm(e_x) < 1e-9
                e_x = [1,0,0];
            else
                e_x = e_x / norm(e_x);
            end
            up_world = [0,0,1];
            e_z = up_world - dot(up_world, e_x) * e_x;
            if norm(e_z) < 1e-6
                e_z = [0,0,1];
            else
                e_z = e_z / norm(e_z);
            end
            e_y = cross(e_z, e_x);
            
            % 中心方向（phi = 0）
            centerDir_xy = e_x(1:2);
            if norm(centerDir_xy) < 1e-9
                centerDir_xy = [1, 0];
            else
                centerDir_xy = centerDir_xy / norm(centerDir_xy);
            end
            
            % 左右边界方向
            rot_left = [cos(fovH), -sin(fovH); sin(fovH), cos(fovH)];
            rot_right = [cos(-fovH), -sin(-fovH); sin(-fovH), cos(-fovH)];
            leftDir_xy = (rot_left * centerDir_xy(:))';
            rightDir_xy = (rot_right * centerDir_xy(:))';
            
            % 中心点（当前点）
            sector.center = P0(1:2);
            
            % 左右边界点（在前视距离处）
            sector.leftBoundary = P0(1:2) + leftDir_xy * L;
            sector.rightBoundary = P0(1:2) + rightDir_xy * L;
            
            % 中心线（从当前点到前视距离的中心方向）
            sector.centerLine = [P0(1:2); P0(1:2) + centerDir_xy * L];
            
            % 弧线点（从前视距离处连接左右边界的圆弧）
            % 生成从右边界到左边界的角度序列
            numArcPoints = 50;  % 弧线采样点数
            phi_arc = linspace(-fovH, fovH, numArcPoints);
            arcPoints = zeros(numArcPoints, 2);
            for i = 1:numArcPoints
                phi = phi_arc(i);
                r_body = [cos(phi), sin(phi), 0];
                r_world = r_body(1)*e_x + r_body(2)*e_y;
                r_world_xy = r_world(1:2);
                if norm(r_world_xy) < 1e-9
                    r_world_xy = centerDir_xy;
                else
                    r_world_xy = r_world_xy / norm(r_world_xy);
                end
                arcPoints(i, :) = P0(1:2) + r_world_xy * L;
            end
            sector.arcPoints = arcPoints;
        end

        function [nextPos, newBaseline] = avoidObstacle(obj, P0, d0, hits, collisionInfo, oldBaseline, ~)
            % 避障逻辑：按照文档第6节"控制点选择"的方法实现
            % 1. 找到碰撞区域的左右边界射线和边界命中点
            % 2. 计算禁飞区外法线方向
            % 3. 沿外法线方向外推安全距离得到控制点
            
            nextPos = [];
            newBaseline = [];
            
            % 找到碰撞的禁飞区
            zoneId = collisionInfo.zoneId;
            hitRayIdx = collisionInfo.hitRayIndex;
            
            % 找到对应的禁飞区
            zone = [];
            for i = 1:numel(obj.zones)
                if obj.zones(i).id == zoneId
                    zone = obj.zones(i);
                    break;
                end
            end
            
            if isempty(zone)
                return;  % 无法找到禁飞区
            end
            
            % 步骤1：找到该禁飞区命中的所有射线索引
            numRays = numel(hits);
            zoneHitIndices = [];
            for k = 1:numRays
                if hits(k).hasHit && hits(k).zoneId == zoneId
                    zoneHitIndices = [zoneHitIndices, k];
                end
            end
            
            if isempty(zoneHitIndices)
                return;  % 无法找到碰撞区域
            end
            
            % 步骤2：找到命中区间的左右边界射线 k_L 和 k_R
            % 从碰撞射线向左右扫，找到命中 → 无命中的转折点
            leftBoundIdx = min(zoneHitIndices);
            rightBoundIdx = max(zoneHitIndices);
            
            % 向左搜索边界（找到第一个命中的射线）
            k_L = leftBoundIdx;
            for k = leftBoundIdx-1:-1:1
                if hits(k).hasHit && hits(k).zoneId == zoneId
                    k_L = k;
                else
                    break;
                end
            end
            
            % 向右搜索边界（找到最后一个命中的射线）
            k_R = rightBoundIdx;
            for k = rightBoundIdx+1:numRays
                if hits(k).hasHit && hits(k).zoneId == zoneId
                    k_R = k;
                else
                    break;
                end
            end
            
            % 步骤3：获取边界命中点 H_L 和 H_R
            H_L = hits(k_L).hitPoint;
            H_R = hits(k_R).hitPoint;
            
            % 步骤4：计算禁飞区外法线方向 n_L, n_R（仅在 XY 平面）
            n_L = obj.computeOutwardNormal(H_L(1:2), zone.vertices);
            n_R = obj.computeOutwardNormal(H_R(1:2), zone.vertices);
            
            % 步骤5：控制点外推（水平安全距离）
            safetyDist = obj.cfg.safetyDistanceXY;
            P_control_left_xy  = H_L(1:2) + n_L * safetyDist;
            P_control_right_xy = H_R(1:2) + n_R * safetyDist;
            
            % Z 坐标：保持当前高度
            P_control_left  = [P_control_left_xy,  P0(3)];
            P_control_right = [P_control_right_xy, P0(3)];
            
            % 步骤6：选择控制点（优先选择角度较小的方向，或选择距离目标更近的）
            goalPos = obj.state.goalPos;
            dist_left  = norm(P_control_left  - goalPos);
            dist_right = norm(P_control_right - goalPos);
            
            if dist_left < dist_right
                selectedControlPoint = P_control_left;
            else
                selectedControlPoint = P_control_right;
            end
            
            % 起点位置和方向约束
            startPos = P0;
            startDir = d0 / max(1e-9, norm(d0));
            
            % 控制点位置和方向约束
            controlPos = selectedControlPoint;
            controlDir = (goalPos - selectedControlPoint) / max(1e-9, norm(goalPos - selectedControlPoint));
            
            % 终点位置和方向约束
            endPos = goalPos;
            endDir = obj.state.goalDir / max(1e-9, norm(obj.state.goalDir));
            
            % 构建控制点序列和方向约束序列
            controlPoints = [startPos; controlPos; endPos];
            controlDirs = [startDir; controlDir; endDir];
            
            % 使用样条曲线生成方法生成基线
            % 注意：controlPoints 的第一行是起点位置，最后一行是终点位置
            % controlDirs 的第一行是起点方向约束，最后一行是终点方向约束
            newBaseline = obj.generateBaselineFromControlPoints(controlPoints, controlDirs);
            
            % 调试：检查生成的基线
            if obj.verbose && ~isempty(newBaseline) && size(newBaseline, 1) > 1
                seg1_len = norm(controlPoints(2, :) - controlPoints(1, :));
                seg2_len = norm(controlPoints(3, :) - controlPoints(2, :));
                baseline_len = sum(vecnorm(diff(newBaseline, 1, 1), 2, 2));
                fprintf('[DEBUG-AVOID] 控制点: P0=[%.1f,%.1f,%.1f], P_control=[%.1f,%.1f,%.1f], P_goal=[%.1f,%.1f,%.1f]\n', ...
                    startPos(1), startPos(2), startPos(3), controlPos(1), controlPos(2), controlPos(3), ...
                    endPos(1), endPos(2), endPos(3));
                fprintf('[DEBUG-AVOID] 方向: startDir=[%.3f,%.3f,%.3f], controlDir=[%.3f,%.3f,%.3f], endDir=[%.3f,%.3f,%.3f]\n', ...
                    startDir(1), startDir(2), startDir(3), controlDir(1), controlDir(2), controlDir(3), endDir(1), endDir(2), endDir(3));
                fprintf('[DEBUG-AVOID] 段长度: seg1=%.1f, seg2=%.1f, 基线总长=%.1f, 基线点数=%d\n', ...
                    seg1_len, seg2_len, baseline_len, size(newBaseline, 1));
            end
            
            % 计算下一步位置：沿新基线前进一步
            % 使用 advanceAlongBaseline 方法确保步长为 stepSize
            if size(newBaseline, 1) < 2
                nextPos = P0;
                return;
            end
            
            % 确保新基线的第一个点就是当前点 P0（避免步长计算错误）
            % 如果基线的第一个点与 P0 距离较远，将 P0 插入到基线开头
            if size(newBaseline, 1) >= 1
                distToFirst = norm(newBaseline(1, :) - P0);
                if distToFirst > 1e-3  % 如果第一个点与 P0 距离超过 1mm，插入 P0
                    newBaseline = [P0; newBaseline];
                else
                    % 如果距离很近，直接使用 P0 替换第一个点
                    newBaseline(1, :) = P0;
                end
            end
            
            % 使用 advanceAlongBaseline 方法沿新基线前进一步
            nextPos = obj.advanceAlongBaseline(P0, newBaseline);
        end
        
        function dist = pointToPolygonDistance(obj, point_xy, vertices)
            % 计算点到多边形的最短距离（点到边的距离）
            % point_xy: [1×2] 点坐标（XY平面）
            % vertices: [N×2] 多边形顶点
            % dist: 点到多边形的最短距离
            
            dist = inf;
            numV = size(vertices, 1);
            if numV < 3
                return;
            end
            
            % 计算点到每条边的最短距离
            for i = 1:numV
                v1 = vertices(i, 1:2);
                v2 = vertices(mod(i, numV) + 1, 1:2);
                
                % 计算点到线段的距离
                edgeVec = v2 - v1;
                edgeLen = norm(edgeVec);
                if edgeLen < 1e-9
                    % 边退化为点，计算点到点的距离
                    dist = min(dist, norm(point_xy - v1));
                    continue;
                end
                
                % 计算点在边上的投影参数
                toPoint = point_xy - v1;
                t = dot(toPoint, edgeVec) / (edgeLen * edgeLen);
                t = max(0, min(1, t));  % 限制在线段上
                
                % 计算投影点
                projPoint = v1 + t * edgeVec;
                
                % 计算点到投影点的距离
                distToEdge = norm(point_xy - projPoint);
                dist = min(dist, distToEdge);
            end
        end
        
        function n = computeOutwardNormal(obj, hitPoint_xy, vertices)
            % 计算命中点处的禁飞区外法线方向（XY平面）
            % hitPoint_xy: [1×2] 命中点（在禁飞区边界上）
            % vertices: [N×2] 禁飞区多边形顶点
            % n: [1×2] 单位外法线向量
            
            numV = size(vertices, 1);
            if numV < 3
                n = [1, 0];  % 默认方向
                return;
            end
            
            % 找到命中点所在的多边形边（距离最近的边）
            minDist = inf;
            closestEdgeIdx = 1;
            closestPointOnEdge = vertices(1, :);
            
            for i = 1:numV
                v1 = vertices(i, :);
                v2 = vertices(mod(i, numV) + 1, :);
                
                % 计算点到线段的最近点
                edgeVec = v2 - v1;
                edgeLen = norm(edgeVec);
                if edgeLen < 1e-9
                    continue;
                end
                
                t = dot(hitPoint_xy - v1, edgeVec) / (edgeLen * edgeLen);
                t = max(0, min(1, t));  % 限制在 [0, 1]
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
            normal1 = [-edgeVec(2), edgeVec(1)] / edgeLen;  % 逆时针旋转90度
            normal2 = [edgeVec(2), -edgeVec(1)] / edgeLen;  % 顺时针旋转90度
            
            % 使用多边形中心点判断哪个法向量指向外部
            center_xy = mean(vertices, 1);
            toCenter = center_xy - closestPointOnEdge;
            toCenter_norm = toCenter / max(1e-9, norm(toCenter));
            
            % 计算两个法向量与指向中心方向的点积
            % 如果点积为负，说明法向量指向远离中心的方向（外部）
            dot1 = dot(normal1, toCenter_norm);
            dot2 = dot(normal2, toCenter_norm);
            
            % 选择点积更小的法向量（指向外部，远离中心）
            if dot1 < dot2
                n = normal1;
            else
                n = normal2;
            end
            
            % 验证：如果法向量指向外部，点积应该为负
            % 如果点积为正，说明法向量指向内部，需要反向
            if dot(n, toCenter_norm) > 0
                n = -n;
            end
        end
        
        function baseline = generateBaselineFromControlPoints(obj, controlPoints, controlDirs)
            % 使用分段三次样条 + SLERP方向控制方法生成基线
            % controlPoints: [N×3] 控制点位置
            % controlDirs: [N×3] 控制点方向（单位向量）
            % baseline: [M×3] 生成的基线轨迹点
            
            numNodes = size(controlPoints, 1);
            if numNodes < 2
                baseline = controlPoints;
                return;
            end
            
            % 归一化方向向量
            for i = 1:numNodes
                controlDirs(i, :) = controlDirs(i, :) / max(1e-9, norm(controlDirs(i, :)));
            end
            
            % 计算参数化（弦长参数化）
            numSegments = numNodes - 1;
            segmentLengths = zeros(numSegments, 1);
            for i = 1:numSegments
                segmentLengths(i) = norm(controlPoints(i+1, :) - controlPoints(i, :));
            end
            totalLength = sum(segmentLengths);
            if totalLength < 1e-9
                baseline = repmat(controlPoints(1, :), obj.cfg.numCurvePoints, 1);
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
            N = obj.cfg.numCurvePoints;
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
                    dir0_vec = controlDirs(segIdx, :);
                    dir1_vec = controlDirs(segIdx + 1, :);
                    dir_interp = obj.slerp(dir0_vec, dir1_vec, tau);
                    
                    % 计算切向量长度（使用3D段长度）
                    % 根据文档，切向量长度应该等于段长度，以确保方向约束的正确应用
                    p0_3d = controlPoints(segIdx, :);
                    p1_3d = controlPoints(segIdx + 1, :);
                    seg_length_3d = norm(p1_3d - p0_3d);
                    % 切向量长度 = 段长度，这样在端点处切向量方向 = 方向约束，切向量大小 = 段长度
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
            
            % 确保起点和终点位置精确
            baseline(1,:) = controlPoints(1,:);
            baseline(end,:) = controlPoints(end,:);
            
            % 确保高度在允许范围内
            baseline(:,3) = max(obj.cfg.minAltitude, min(obj.cfg.maxAltitude, baseline(:,3)));
        end
        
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


