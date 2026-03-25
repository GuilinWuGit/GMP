classdef GMPCollisionDetector < handle
    % GMPCollisionDetector - GMP碰撞检测器模块
    %
    % 功能：
    %   - 在引导形态上逐步向前检测与障碍物的碰撞
    %   - 基于LiDAR扇区扫描方法，检测路径与禁飞区的碰撞
    %   - 返回碰撞点和控制点信息，供重构策略使用
    %
    % 设计思想：
    %   - 使用统一几何内核：所有禁飞区统一为「二维足迹多边形 + 高度区间」的 3D 棱柱
    %   - 使用 LiDAR 扇区扫描：当前点为原点，在前视扇区内发射多条射线，获得局部障碍轮廓
    
    properties
        % 配置参数
        cfg
        
        % 原始障碍物数据（保留类型信息）
        obstacles      % struct 数组，包含原始障碍物信息（type, center, size, radius等）
        
        % 统一格式的禁飞区列表（polygon_prism）
        zones          % struct 数组，字段：vertices [N×2], zMin, zMax, id, type, radius
        
        % 可视化数据（用于实时显示）
        lastSector     % struct，包含扇区可视化数据
        lastHits       % struct数组，包含扇区扫描结果
        
        % 工作空间网格系统（用于快速碰撞检测）
        voxelGrid      % struct，包含网格参数和占用信息
        useVoxelGrid logical = true  % 是否使用网格系统
        
        % 调试标志
        verbose logical = false
    end
    
    methods
        function obj = GMPCollisionDetector(varargin)
            % 构造函数（Name-Value 形式）
            %
            % 支持的 Name-Value：
            %   'obstacles'        : 禁飞区（长方体格式，与GMPPlanner.demoObstacles一致）
            %   'lookAheadDistance': 前视距离 L (m)
            %   'fovH'             : 水平视场半角（rad）
            %   'fovV'             : 垂直视场半角（rad，3D锥体）
            %   'numRadial'         : 径向层数（用于discretizeCone）
            %   'numAngularH'       : 水平方向角度采样数（用于scanSector和discretizeCone）
            %   'numAngularV'       : 垂直方向角度采样数（用于scanSector和discretizeCone）
            %   'safetyDistanceXY' : 水平安全距离 (m)
            %   'safetyDistanceZ'  : 垂直安全距离 (m)
            %   'workspaceBounds'  : 工作空间边界 [xMin, xMax, yMin, yMax, zMin, zMax] 或 [xMin, xMax; yMin, yMax; zMin, zMax]
            %   'voxelSize'        : 网格单元大小 (m)，默认自动计算
            %   'useVoxelGrid'     : 是否使用网格系统，默认 true
            %   'verbose'           : 是否输出调试信息
            
            % 默认配置
            cfg = struct();
            cfg.lookAheadDistance  = 30000;  % 30 km
            cfg.fovH               = deg2rad(40);  % ±40° 水平视场半角
            cfg.fovV               = deg2rad(30);  % ±30° 垂直视场半角（3D锥体）
            cfg.safetyDistanceXY   = 3000;   % 3 km
            cfg.safetyDistanceZ    = 500;    % 500 m
            % 锥体离散化采样密度参数（统一用于scanSector和discretizeCone）
            cfg.numRadial          = 10;     % 径向层数（从顶点到前视距离）
            cfg.numAngularH        = 20;     % 水平方向角度采样数（用于scanSector和discretizeCone）
            cfg.numAngularV        = 10;     % 垂直方向角度采样数（用于scanSector和discretizeCone）
            
            obstacles_raw = {};
            workspaceBounds = [];  % 工作空间边界
            voxelSize = [];  % 网格单元大小（空表示自动计算）
            useVoxelGrid_flag = true;  % 是否使用网格系统
            
            for i = 1:2:length(varargin)
                key = lower(varargin{i});
                value = varargin{i+1};
                switch key
                    case 'obstacles'
                        obstacles_raw = value;
                    case 'lookaheaddistance'
                        cfg.lookAheadDistance = value;
                    case 'fovh'
                        cfg.fovH = value;
                    case 'fovv'
                        cfg.fovV = value;
                    case 'numradial'
                        cfg.numRadial = value;
                    case 'numangularh'
                        cfg.numAngularH = value;
                    case 'numangularv'
                        cfg.numAngularV = value;
                    case 'safetydistancexy'
                        cfg.safetyDistanceXY = value;
                    case 'safetydistancez'
                        cfg.safetyDistanceZ = value;
                    case 'workspacebounds'
                        workspaceBounds = value;
                    case 'voxelsize'
                        voxelSize = value;
                    case 'usevoxelgrid'
                        useVoxelGrid_flag = value;
                    case 'verbose'
                        obj.verbose = value;
                end
            end
            
            obj.cfg = cfg;
            obj.obstacles = obstacles_raw;  % 保存原始障碍物数据
            obj.zones = obj.convertObstaclesToPolygonPrism(obstacles_raw);
            obj.useVoxelGrid = useVoxelGrid_flag;
            
            % 初始化网格系统
            if obj.useVoxelGrid
                obj.voxelGrid = obj.initializeVoxelGrid(workspaceBounds, voxelSize);
            end
        end
        
        function [hasCollision, collisionInfo] = detectCollision(obj, path, currentPos, currentDir)
            % detectCollision - 两阶段碰撞检测（按照论文3.4节）
            %
            % 输入：
            %   path       : [N×3] 当前引导形态路径点序列（G_current）
            %   currentPos : [1×3] 当前点位置 P0
            %   currentDir : [1×3] 当前速度方向（单位向量）d0
            %
            % 输出：
            %   hasCollision : 逻辑值，是否发生碰撞
            %   collisionInfo: 结构体，包含：
            %                   - hitPoint: [1×3] 碰撞点位置 P_hit
            %                   - zoneId: 碰撞障碍物ID
            %                   - pathDirAtHit: [1×3] 路径在碰撞点处的切向量
            %                   - surfaceOverlapVoxels: 碰撞障碍物在FOV内的体素（用于轮廓生成）
            %
            % 两阶段逻辑（论文3.4节）：
            %   Stage 1: 提取虚拟视场（FOV）内的引导路径段 G_FOV
            %   Stage 2: 测试 G_FOV 与障碍物的几何相交
            
            hasCollision = false;
            collisionInfo = struct('hitPoint', [], 'zoneId', [], 'pathDirAtHit', [], ...
                                   'surfaceOverlapVoxels', [], 'overlapVoxels', [], ...
                                   'contourPoints', []);
            
            if isempty(path) || size(path, 1) < 2
                return;
            end
            
            % ========== Stage 1: 提取虚拟视场（FOV）内的引导路径段 ==========
            % 论文公式(14): G_FOV = {p ∈ G_current | p ∈ F(P0, d0, L, αH, αV)}
            pathSegmentInFOV = obj.extractPathSegmentInFOV(path, currentPos, currentDir, ...
                obj.cfg.lookAheadDistance, obj.cfg.fovH, obj.cfg.fovV);
            
            if isempty(pathSegmentInFOV) || size(pathSegmentInFOV, 1) < 2
                % FOV内没有足够的路径段，无法进行碰撞检测
                return;
            end
            
            % 关键修复：对 FOV 内路径段做线段加密，降低小障碍物（尤其球体）漏检概率
            % 说明：原始路径点间距较大时，线段可能“跨过”小球体而不触发交点检测
            maxCollisionStep = 5.0;  % 单位：m，可按需调小以提高精度
            pathSegmentInFOV = obj.densifyPathForCollision(pathSegmentInFOV, maxCollisionStep);
            
            % ========== Stage 2: 测试路径段与障碍物的几何相交 ==========
            % 论文公式(15-16): 检测 [p_i, p_{i+1}] ⊂ G_FOV 与障碍物 o_j 的相交
            [hasCollision, hitPoint, hitZoneId, pathDirAtHit] = ...
                obj.testSegmentObstacleIntersection(pathSegmentInFOV, currentPos);
            
            if ~hasCollision
                % 无碰撞，直接返回
                return;
            end
            
            % ========== 碰撞后处理：生成轮廓线所需的体素信息 ==========
            collisionInfo.hitPoint = hitPoint;
            collisionInfo.zoneId = hitZoneId;
            collisionInfo.pathDirAtHit = pathDirAtHit;

            % hitZoneId 来自 zone.id（见 testSegmentObstacleIntersection），不一定是 zones 数组下标
            ziHit = obj.findZoneIndexById_(hitZoneId);

            % 仅使用解析法：规则棱柱障碍物与 FOV 的几何相交轮廓
            if ~isempty(ziHit)
                zoneHit = obj.zones(ziHit);
                contourAnalytic = obj.computeAnalyticContourPoints(hitPoint, pathDirAtHit, zoneHit);
                if ~isempty(contourAnalytic) && size(contourAnalytic,1) >= 3
                    collisionInfo.contourPoints = contourAnalytic;
                    if obj.verbose
                        fprintf('[GMPCollisionDetector] Analytic contour points: %d\n', size(contourAnalytic,1));
                    end
                else
                    collisionInfo.contourPoints = [];
                    if obj.verbose
                        fprintf('[GMPCollisionDetector] Analytic contour extraction returned insufficient points.\n');
                    end
                end
            end
            
            % 为轮廓线生成提取碰撞障碍物在FOV内的体素
            % 这部分保留体素网格逻辑，因为它是为3.5节的控制点选择服务的
            if obj.useVoxelGrid && ~isempty(obj.voxelGrid)
                % 获取FOV内所有体素（使用旧方法，但仅用于轮廓生成）
                [~, coneInfo] = obj.detectConeObstacleOverlap(currentPos, currentDir);
                
                if isfield(coneInfo, 'surfaceOverlapVoxels') && ~isempty(coneInfo.surfaceOverlapVoxels)
                    % 过滤：只保留属于碰撞障碍物的体素
                    allVoxels = coneInfo.surfaceOverlapVoxels;
                    collidingObstacleVoxels = [];
                    
                    % 找到 hitZoneId（zone.id）对应的 zone / 原始 obstacle（Step1 常无 obs.id 字段，勿访问 obs.id）
                    collidingZone = [];
                    collidingObstacle = [];
                    if ~isempty(ziHit)
                        collidingZone = obj.zones(ziHit);
                        if ziHit <= numel(obj.obstacles)
                            if iscell(obj.obstacles)
                                collidingObstacle = obj.obstacles{ziHit};
                            else
                                collidingObstacle = obj.obstacles(ziHit);
                            end
                        end
                    end
                    
                    % 体素网格参数
                    vs = obj.voxelGrid.voxelSize;
                    x0 = obj.voxelGrid.xMin;
                    y0 = obj.voxelGrid.yMin;
                    z0 = obj.voxelGrid.zMin;
                    
                    for v_idx = 1:size(allVoxels, 1)
                        voxelIdx = allVoxels(v_idx, :);
                        % 计算体素中心坐标
                        voxelCenter = [x0 + (voxelIdx(1) - 0.5) * vs, ...
                                      y0 + (voxelIdx(2) - 0.5) * vs, ...
                                      z0 + (voxelIdx(3) - 0.5) * vs];
                        
                        % 根据障碍物类型判断体素是否属于碰撞障碍物
                        if ~isempty(collidingObstacle) && isfield(collidingObstacle, 'type') && ...
                                strcmpi(collidingObstacle.type, 'sphere')
                            % 球形障碍物：检查体素中心是否在球体内
                            if norm(voxelCenter - collidingObstacle.center) <= collidingObstacle.radius + vs/2
                                collidingObstacleVoxels = [collidingObstacleVoxels; voxelIdx]; %#ok<AGROW>
                            end
                        elseif ~isempty(collidingZone)
                            % 长方体障碍物：检查体素中心是否在棱柱内
                            zone = collidingZone;
                            if obj.isPointInPolygon2D(voxelCenter(1:2), zone.vertices) && ...
                               voxelCenter(3) >= zone.zMin && voxelCenter(3) <= zone.zMax
                                collidingObstacleVoxels = [collidingObstacleVoxels; voxelIdx]; %#ok<AGROW>
                            end
                        end
                    end
                    
                    collisionInfo.surfaceOverlapVoxels = collidingObstacleVoxels;
                end

                % 同步过滤 overlapVoxels（供表面体素过稀时回退）
                if isfield(coneInfo, 'overlapVoxels') && ~isempty(coneInfo.overlapVoxels)
                    allVoxels = coneInfo.overlapVoxels;
                    collidingOverlapVoxels = [];
                    if isempty(ziHit)
                        collidingZone = [];
                    else
                        collidingZone = obj.zones(ziHit);
                    end
                    vs = obj.voxelGrid.voxelSize;
                    x0 = obj.voxelGrid.xMin;
                    y0 = obj.voxelGrid.yMin;
                    z0 = obj.voxelGrid.zMin;
                    for v_idx = 1:size(allVoxels, 1)
                        voxelIdx = allVoxels(v_idx, :);
                        voxelCenter = [x0 + (voxelIdx(1) - 0.5) * vs, ...
                                      y0 + (voxelIdx(2) - 0.5) * vs, ...
                                      z0 + (voxelIdx(3) - 0.5) * vs];
                        if ~isempty(collidingZone) && ...
                                obj.isPointInPolygon2D(voxelCenter(1:2), collidingZone.vertices) && ...
                                voxelCenter(3) >= collidingZone.zMin && voxelCenter(3) <= collidingZone.zMax
                            collidingOverlapVoxels = [collidingOverlapVoxels; voxelIdx]; %#ok<AGROW>
                        end
                    end
                    collisionInfo.overlapVoxels = collidingOverlapVoxels;
                end

                % 生成“相交轮廓点”供重构候选点选择（优先使用）
                voxelsForContour = [];
                if ~isempty(collisionInfo.surfaceOverlapVoxels)
                    voxelsForContour = collisionInfo.surfaceOverlapVoxels;
                end
                if size(voxelsForContour, 1) < 8 && ~isempty(collisionInfo.overlapVoxels)
                    voxelsForContour = collisionInfo.overlapVoxels;
                end
                % 注意：按要求不再使用体素投影回退生成轮廓，轮廓仅来自解析法
            end
        end
        
        function pathSegmentInFOV = extractPathSegmentInFOV(obj, path, P0, d0, L, alphaH, alphaV)
            % extractPathSegmentInFOV - Stage 1: 提取虚拟视场（FOV）内的引导路径段
            %
            % 论文3.4节，公式(14)：G_FOV = {p ∈ G_current | p ∈ F(P0, d0, L, αH, αV)}
            %
            % 输入：
            %   path   : [N×3] 当前引导形态路径 G_current
            %   P0     : [1×3] 当前位置（FOV顶点）
            %   d0     : [1×3] 当前速度方向（FOV轴向，单位向量）
            %   L      : 标量，前视距离
            %   alphaH : 标量，水平半角（弧度）
            %   alphaV : 标量，垂直半角（弧度）
            %
            % 输出：
            %   pathSegmentInFOV : [M×3] FOV内的路径段（M ≤ N）
            
            pathSegmentInFOV = [];
            
            if isempty(path) || size(path, 1) < 1
                return;
            end
            
            % 确保 d0 是单位向量
            if norm(d0) < 1e-9
                return;
            end
            d0 = d0(:)' / norm(d0);
            
            % 构造FOV局部坐标系
            % e1 = d0 (轴向), e2 = 水平正交向量, e3 = 垂直正交向量
            up_ref = [0, 0, 1];
            if abs(dot(d0, up_ref)) > 0.9
                up_ref = [0, 1, 0];
            end
            e2 = cross(d0, up_ref);
            e2 = e2 / norm(e2);
            e3 = cross(e2, d0);
            e3 = e3 / norm(e3);
            
            % 遍历路径点，筛选FOV内的点
            for i = 1:size(path, 1)
                point = path(i, :);
                vec = point - P0;
                dist = norm(vec);
                
                % 检查距离约束
                if dist > L
                    continue;  % 超出前视距离
                end
                
                if dist < 1e-6
                    % 当前点本身，直接加入
                    pathSegmentInFOV = [pathSegmentInFOV; point]; %#ok<AGROW>
                    continue;
                end
                
                % 归一化方向向量
                vec_norm = vec / dist;
                
                % 计算在局部坐标系中的投影
                % x_local = 轴向分量, y_local = 水平分量, z_local = 垂直分量
                x_local = dot(vec, d0);
                y_local = dot(vec, e2);
                z_local = dot(vec, e3);
                
                % 计算水平和垂直偏角
                % θH = atan2(y_local, x_local), θV = atan2(z_local, x_local)
                thetaH = atan2(y_local, x_local);
                thetaV = atan2(z_local, x_local);
                
                % 检查角度约束
                if abs(thetaH) <= alphaH && abs(thetaV) <= alphaV
                    pathSegmentInFOV = [pathSegmentInFOV; point]; %#ok<AGROW>
                end
            end
        end
        
        function [hasCollision, hitPoint, hitZoneId, pathDirAtHit] = testSegmentObstacleIntersection(obj, pathSegment, P0)
            % testSegmentObstacleIntersection - Stage 2: 测试路径段与障碍物的几何相交
            %
            % 论文3.4节，公式(15-16)：
            %   Collision ⇔ ∃[p_i, p_{i+1}] ⊂ G_FOV, ∃o_j ∈ O : [p_i, p_{i+1}] ∩ o_j ≠ ∅
            %   P_hit = argmin_{p ∈ ∪([p_i, p_{i+1}] ∩ o_j)} ||p - P0||
            %
            % 输入：
            %   pathSegment : [M×3] FOV内的路径段 G_FOV
            %   P0          : [1×3] 当前位置（用于选择最近碰撞点）
            %
            % 输出：
            %   hasCollision  : 逻辑值，是否检测到碰撞
            %   hitPoint      : [1×3] 碰撞点 P_hit（最近的相交点）
            %   hitZoneId     : 碰撞障碍物的ID
            %   pathDirAtHit  : [1×3] 路径在碰撞点处的切向量
            
            hasCollision = false;
            hitPoint = [];
            hitZoneId = [];
            pathDirAtHit = [];
            
            if isempty(pathSegment) || size(pathSegment, 1) < 2
                return;
            end
            
            bestHitPoint = [];
            bestZoneId = [];
            bestSegmentIdx = [];
            minDist = inf;
            
            % 遍历路径段中的每个线段 [p_i, p_{i+1}]
            for i = 1:size(pathSegment, 1)-1
                p1 = pathSegment(i, :);
                p2 = pathSegment(i+1, :);
                
                % 遍历所有障碍物 o_j ∈ O
                for j = 1:numel(obj.zones)
                    zone = obj.zones(j);
                    
                    % 检测线段与障碍物的几何相交
                    % 根据障碍物类型调用不同的相交算法
                    [hasIntersect, intersectPoint] = obj.lineSegmentPrismIntersection3D(p1, p2, zone);
                    
                    if hasIntersect && ~isempty(intersectPoint)
                        % 计算交点到当前位置的距离
                        dist = norm(intersectPoint - P0);
                        
                        % 选择最近的碰撞点（论文公式16）
                        if dist < minDist && dist > 1e-6
                            minDist = dist;
                            bestHitPoint = intersectPoint;
                            bestZoneId = zone.id;
                            bestSegmentIdx = i;
                        end
                    end
                end
                
                % 早期终止优化：一旦找到碰撞，可以停止后续搜索
                % （因为路径段是按顺序的，第一个碰撞必然是最近的）
                if ~isempty(bestHitPoint)
                    break;
                end
            end
            
            if ~isempty(bestHitPoint)
                hasCollision = true;
                hitPoint = bestHitPoint;
                hitZoneId = bestZoneId;
                
                % 计算路径在碰撞点处的切向量
                % 使用碰撞发生的线段的方向作为切向量
                if ~isempty(bestSegmentIdx) && bestSegmentIdx >= 1 && bestSegmentIdx < size(pathSegment, 1)
                    segmentDir = pathSegment(bestSegmentIdx+1, :) - pathSegment(bestSegmentIdx, :);
                    if norm(segmentDir) > 1e-6
                        pathDirAtHit = segmentDir / norm(segmentDir);
                    else
                        % Fallback: 使用相邻线段
                        if bestSegmentIdx > 1
                            segmentDir = pathSegment(bestSegmentIdx, :) - pathSegment(bestSegmentIdx-1, :);
                            if norm(segmentDir) > 1e-6
                                pathDirAtHit = segmentDir / norm(segmentDir);
                            end
                        end
                    end
                end
            end
        end
        
        function obstacles = getObstacles(obj)
            % getObstacles - 获取当前禁飞区列表（长方体格式）
            obstacles = obj.convertPolygonPrismToObstacles(obj.zones);
        end
        
        function setObstacles(obj, obstacles)
            % setObstacles - 设置禁飞区列表（长方体格式）
            obj.zones = obj.convertObstaclesToPolygonPrism(obstacles);
        end
        
        function [contourPoints2D, contourPoints3D] = projectOverlapToViewPlane(obj, overlapVoxels, P0, d0, voxelGrid)
            % projectOverlapToViewPlane - 将重叠区域投影到从P0出发的视觉投影平面
            %
            % 输入：
            %   overlapVoxels: [N×3] 重叠区域的网格索引 [i, j, k]
            %   P0: [1×3] 投影中心点（锥体顶点）
            %   d0: [1×3] 投影平面法向量（锥体轴向方向）
            %   voxelGrid: 网格结构体
            %
            % 输出：
            %   contourPoints2D: [M×2] 投影平面上的轮廓点（2D坐标）
            %   contourPoints3D: [M×3] 轮廓点在3D空间中的位置（用于可视化）
            
            contourPoints2D = [];
            contourPoints3D = [];
            
            if isempty(overlapVoxels) || isempty(voxelGrid)
                return;
            end
            
            % 构建投影平面坐标系
            % 法向量：d0（归一化）
            n = d0(:)';
            if norm(n) < 1e-9
                error('[GMPCollisionDetector/projectOverlapToViewPlane] Invalid projection plane normal d0: norm=%.6e. d0 must be a valid non-zero vector.', norm(n));
            end
            n = n / norm(n);

            % 将重叠网格索引转换为3D点
            vs = voxelGrid.voxelSize;
            x0 = voxelGrid.xMin;
            y0 = voxelGrid.yMin;
            z0 = voxelGrid.zMin;
            
            overlapPoints3D_all = [x0 + (overlapVoxels(:,1) - 0.5) * vs, ...
                                   y0 + (overlapVoxels(:,2) - 0.5) * vs, ...
                                   z0 + (overlapVoxels(:,3) - 0.5) * vs];
            
            if isempty(overlapPoints3D_all)
                return;
            end

            % 关键稳健性修复：
            % 仅保留“靠近投影平面”的体素，避免把厚度方向点整体压扁造成轮廓失真。
            planeDist = abs((overlapPoints3D_all - P0) * n');
            planeBand = max(1.2 * vs, 1.0);  % 平面带宽（米）
            nearMask = planeDist <= planeBand;
            overlapPoints3D = overlapPoints3D_all(nearMask, :);
            if size(overlapPoints3D, 1) < 6
                % 若带宽筛选后点太少，回退到全部点，避免轮廓为空
                overlapPoints3D = overlapPoints3D_all;
                if obj.verbose
                    fprintf('    [projectOverlapToViewPlane] Plane-band filtering too strict (kept=%d), fallback to all points (%d)\n', ...
                        sum(nearMask), size(overlapPoints3D_all, 1));
                end
            elseif obj.verbose
                fprintf('    [projectOverlapToViewPlane] Plane-band filtering: kept %d / %d points (band=%.2f m)\n', ...
                    size(overlapPoints3D, 1), size(overlapPoints3D_all, 1), planeBand);
            end
            
            % 构建平面内的两个正交基向量
            % 选择世界坐标系的上方向作为参考
            up_world = [0, 0, 1];
            e_x = up_world - dot(up_world, n) * n;
            if norm(e_x) < 1e-6
                % 如果n与up_world平行，选择另一个方向
                e_x = [1, 0, 0] - dot([1, 0, 0], n) * n;
            end
            if norm(e_x) < 1e-6
                e_x = [0, 1, 0] - dot([0, 1, 0], n) * n;
            end
            e_x = e_x / norm(e_x);
            e_y = cross(n, e_x);
            e_y = e_y / norm(e_y);
            
            % 将3D点投影到平面上
            % 对于每个点，计算从P0到该点的向量，然后投影到平面上
            % 排除距离P0太近的点（避免轮廓包含P0本身）
            % 使用较小的阈值：0.5个体素大小，确保不会过度过滤
            minDistFromP0 = vs * 0.5;  % 最小距离阈值（0.5个体素大小）
            projectedPoints2D = [];
            projectedPoints3D = [];
            
            if obj.verbose
                fprintf('    [projectOverlapToViewPlane] Processing %d overlap voxels (voxelSize=%.1f m, minDist=%.1f m)\n', ...
                    size(overlapPoints3D, 1), vs, minDistFromP0);
            end
            
            for i = 1:size(overlapPoints3D, 1)
                point3D = overlapPoints3D(i, :);
                % 从P0到点的向量
                v = point3D - P0;
                
                % 计算点到P0的距离（在3D空间中）
                dist3D = norm(v);
                
                % 如果点太接近P0，跳过（避免轮廓包含P0）
                if dist3D < minDistFromP0
                    if obj.verbose
                        fprintf('      → Voxel %d skipped: too close to P0 (dist=%.1f m < %.1f m)\n', i, dist3D, minDistFromP0);
                    end
                    continue;
                end
                
                % 投影到平面上（去除法向量分量）
                v_proj = v - dot(v, n) * n;
                
                % 在平面坐标系中的2D坐标
                x_2d = dot(v_proj, e_x);
                y_2d = dot(v_proj, e_y);
                
                % 投影点在3D空间中的位置（在平面上）
                point3D_proj = P0 + x_2d * e_x + y_2d * e_y;
                
                projectedPoints2D = [projectedPoints2D; x_2d, y_2d]; %#ok<AGROW>
                projectedPoints3D = [projectedPoints3D; point3D_proj]; %#ok<AGROW>
            end
            
            if obj.verbose
                fprintf('    [projectOverlapToViewPlane] After filtering: %d projected points\n', ...
                    size(projectedPoints2D, 1));
            end
            
            % 提取轮廓边缘点（优先非凸边界，回退到凸包）
            if size(projectedPoints2D, 1) >= 3
                try
                    % 去除重复/近重复投影点，避免边界算法不稳定
                    [proj2D_u, ia] = unique(round(projectedPoints2D, 6), 'rows', 'stable');
                    proj3D_u = projectedPoints3D(ia, :);
                    
                    if size(proj2D_u, 1) < 3
                        contourPoints2D = proj2D_u;
                        contourPoints3D = proj3D_u;
                        return;
                    end
                    
                    % 1) 优先提取“非凸边界”（更接近 FOV∩障碍物 的实际轮廓）
                    % shrinkFactor 取 0.85，兼顾细节与鲁棒性
                    useBoundary = true;
                    K = [];
                    try
                        K = boundary(proj2D_u(:,1), proj2D_u(:,2), 0.85);
                    catch
                        useBoundary = false;
                    end
                    
                    % 2) 如果 boundary 不可用或失败，回退到凸包
                    if ~useBoundary || isempty(K) || numel(K) < 4
                        K = convhull(proj2D_u(:,1), proj2D_u(:,2));
                    end
                    
                    % K 按顺序且闭合（首尾重复）；保存为闭合轮廓
                    contourPoints2D = proj2D_u(K, :);
                    contourPoints3D = proj3D_u(K, :);
                catch
                    % 如果凸包失败，使用边界框
                    xMin = min(projectedPoints2D(:,1));
                    xMax = max(projectedPoints2D(:,1));
                    yMin = min(projectedPoints2D(:,2));
                    yMax = max(projectedPoints2D(:,2));
                    
                    contourPoints2D = [
                        xMin, yMin;
                        xMax, yMin;
                        xMax, yMax;
                        xMin, yMax;
                        xMin, yMin  % 封闭
                    ];
                    
                    % 对应的3D点
                    contourPoints3D = zeros(size(contourPoints2D, 1), 3);
                    for i = 1:size(contourPoints2D, 1)
                        contourPoints3D(i, :) = P0 + contourPoints2D(i, 1) * e_x + ...
                                                contourPoints2D(i, 2) * e_y;
                    end
                end
            elseif size(projectedPoints2D, 1) == 2
                % 只有两个点，直接连接
                contourPoints2D = [projectedPoints2D; projectedPoints2D(1, :)];
                contourPoints3D = [projectedPoints3D; projectedPoints3D(1, :)];
            elseif size(projectedPoints2D, 1) == 1
                % 只有一个点，无法形成轮廓
                contourPoints2D = projectedPoints2D;
                contourPoints3D = projectedPoints3D;
            end
        end

        function contourPoints3D = computeAnalyticContourPoints(obj, P0, d0, zone)
            % computeAnalyticContourPoints - 解析法生成棱柱障碍物与FOV相交轮廓点
            %
            % 思路：
            % 1) 构造障碍棱柱的全部边段
            % 2) 对每条边段做“线段-截头金字塔FOV”解析裁剪，收集交界点
            % 3) 补充FOV远端截面的角点（若落在棱柱内）
            % 4) 将交界点投影到重构平面并提取有序边界
            
            contourPoints3D = [];
            if isempty(zone) || ~isfield(zone, 'vertices') || size(zone.vertices,1) < 3
                return;
            end
            if norm(d0) < 1e-9
                return;
            end

            % FOV参数
            L = obj.cfg.lookAheadDistance;
            tanH = tan(obj.cfg.fovH);
            tanV = tan(obj.cfg.fovV);
            if L <= 0 || tanH <= 0 || tanV <= 0
                return;
            end

            % 构造局部坐标系
            e_x = d0(:)' / norm(d0);
            up = [0, 0, 1];
            e_z = up - dot(up, e_x) * e_x;
            if norm(e_z) < 1e-9
                e_z = [1, 0, 0] - dot([1, 0, 0], e_x) * e_x;
            end
            if norm(e_z) < 1e-9
                e_z = [0, 1, 0] - dot([0, 1, 0], e_x) * e_x;
            end
            e_z = e_z / norm(e_z);
            e_y = cross(e_z, e_x);
            e_y = e_y / norm(e_y);

            % 棱柱顶点与边
            verts2 = zone.vertices;
            nv = size(verts2, 1);
            Vb = [verts2, repmat(zone.zMin, nv, 1)];
            Vt = [verts2, repmat(zone.zMax, nv, 1)];
            prismVerts = [Vb; Vt];

            edges = zeros(0, 2);
            % bottom / top
            for i = 1:nv
                j = mod(i, nv) + 1;
                edges(end+1, :) = [i, j]; %#ok<AGROW>
                edges(end+1, :) = [i+nv, j+nv]; %#ok<AGROW>
                edges(end+1, :) = [i, i+nv]; %#ok<AGROW>
            end

            pts = zeros(0, 3);
            % 1) 棱柱边段与FOV解析裁剪
            for ei = 1:size(edges,1)
                A = prismVerts(edges(ei,1), :);
                B = prismVerts(edges(ei,2), :);
                [ok, Pclip0, Pclip1] = obj.clipSegmentByFOV(A, B, P0, e_x, e_y, e_z, L, tanH, tanV);
                if ok
                    pts(end+1, :) = Pclip0; %#ok<AGROW>
                    pts(end+1, :) = Pclip1; %#ok<AGROW>
                end
            end

            % 2) 棱柱顶点在FOV内
            for i = 1:size(prismVerts,1)
                if obj.isPointInFOV(prismVerts(i,:), P0, e_x, e_y, e_z, L, tanH, tanV)
                    pts(end+1, :) = prismVerts(i,:); %#ok<AGROW>
                end
            end

            % 3) FOV远端角点在棱柱内
            cornerDirs = [ ...
                e_x + tanH*e_y + tanV*e_z; ...
                e_x - tanH*e_y + tanV*e_z; ...
                e_x - tanH*e_y - tanV*e_z; ...
                e_x + tanH*e_y - tanV*e_z];
            for i = 1:4
                c = P0 + L * cornerDirs(i,:) / norm(cornerDirs(i,:));
                if obj.isPointInPolygon2D(c(1:2), zone.vertices) && c(3) >= zone.zMin && c(3) <= zone.zMax
                    pts(end+1, :) = c; %#ok<AGROW>
                end
            end

            if size(pts,1) < 3
                contourPoints3D = pts;
                return;
            end

            % 去重并投影提取有序轮廓
            pts = unique(round(pts, 6), 'rows', 'stable');
            [contour2D, contourPoints3D] = obj.projectPointsToViewPlane(pts, P0, d0); %#ok<ASGLU>
        end

        function [ok, Pclip0, Pclip1] = clipSegmentByFOV(obj, A, B, P0, e_x, e_y, e_z, L, tanH, tanV)
            % 线段在局部FOV不等式中的参数裁剪（解析）
            ok = false;
            Pclip0 = [];
            Pclip1 = [];

            a = [dot(A-P0, e_x), dot(A-P0, e_y), dot(A-P0, e_z)];
            b = [dot(B-P0, e_x), dot(B-P0, e_y), dot(B-P0, e_z)];
            d = b - a;

            % 不等式 n·p <= c
            N = [ ...
                -1, 0, 0; ...
                 1, 0, 0; ...
                -tanH, 1, 0; ...
                -tanH,-1, 0; ...
                -tanV, 0, 1; ...
                -tanV, 0,-1];
            C = [0; L; 0; 0; 0; 0];

            t0 = 0; t1 = 1;
            for i = 1:size(N,1)
                p = dot(N(i,:), a) - C(i);
                q = dot(N(i,:), d);
                if abs(q) < 1e-12
                    if p > 0
                        return;
                    end
                elseif q > 0
                    t1 = min(t1, -p/q);
                else
                    t0 = max(t0, -p/q);
                end
                if t0 > t1
                    return;
                end
            end

            aC = a + t0*d;
            bC = a + t1*d;
            Pclip0 = P0 + aC(1)*e_x + aC(2)*e_y + aC(3)*e_z;
            Pclip1 = P0 + bC(1)*e_x + bC(2)*e_y + bC(3)*e_z;
            ok = true;
        end

        function inside = isPointInFOV(obj, P, P0, e_x, e_y, e_z, L, tanH, tanV)
            rel = P - P0;
            x = dot(rel, e_x);
            y = dot(rel, e_y);
            z = dot(rel, e_z);
            inside = (x >= -1e-9) && (x <= L + 1e-9) && ...
                     (abs(y) <= x*tanH + 1e-9) && ...
                     (abs(z) <= x*tanV + 1e-9);
        end

        function [contourPoints2D, contourPoints3D] = projectPointsToViewPlane(obj, points3D, P0, d0)
            % 将3D点投影到 view plane，并提取有序边界
            contourPoints2D = [];
            contourPoints3D = [];
            if isempty(points3D) || size(points3D,1) < 3
                contourPoints3D = points3D;
                return;
            end

            n = d0(:)' / max(norm(d0), 1e-9);
            up = [0, 0, 1];
            e_x = up - dot(up, n) * n;
            if norm(e_x) < 1e-9
                e_x = [1, 0, 0] - dot([1, 0, 0], n) * n;
            end
            if norm(e_x) < 1e-9
                e_x = [0, 1, 0] - dot([0, 1, 0], n) * n;
            end
            e_x = e_x / norm(e_x);
            e_y = cross(n, e_x);
            e_y = e_y / norm(e_y);

            rel = points3D - P0;
            proj2D = [rel*e_x', rel*e_y'];
            proj3D = P0 + proj2D(:,1)*e_x + proj2D(:,2)*e_y;

            [proj2D_u, ia] = unique(round(proj2D, 6), 'rows', 'stable');
            proj3D_u = proj3D(ia, :);
            if size(proj2D_u,1) < 3
                contourPoints2D = proj2D_u;
                contourPoints3D = proj3D_u;
                return;
            end

            K = [];
            try
                K = boundary(proj2D_u(:,1), proj2D_u(:,2), 0.85);
            catch
            end
            if isempty(K) || numel(K) < 4
                K = convhull(proj2D_u(:,1), proj2D_u(:,2));
            end
            contourPoints2D = proj2D_u(K, :);
            contourPoints3D = proj3D_u(K, :);
        end
        
        function pathDense = densifyPathForCollision(obj, path, maxStep)
            % densifyPathForCollision - 碰撞检测前的路径线段加密
            %
            % 输入：
            %   path: [N×3] 原始路径点
            %   maxStep: 相邻检测点最大间距（米）
            %
            % 输出：
            %   pathDense: [M×3] 加密后的路径点（M>=N）
            
            pathDense = path;
            if nargin < 3 || isempty(maxStep) || maxStep <= 0
                maxStep = 5.0;
            end
            if isempty(path) || size(path, 1) < 2
                return;
            end
            
            pts = path(1, :);
            for i = 1:size(path, 1)-1
                p0 = path(i, :);
                p1 = path(i+1, :);
                seg = p1 - p0;
                segLen = norm(seg);
                if segLen < 1e-9
                    continue;
                end
                
                nSub = max(1, ceil(segLen / maxStep));
                for k = 1:nSub
                    t = k / nSub;
                    pts(end+1, :) = p0 + t * seg; %#ok<AGROW>
                end
            end
            pathDense = pts;
        end
    end
    
    methods
        function zones = convertObstaclesToPolygonPrism(obj, obstacles_raw)
            % 将长方体格式的禁飞区转换为 polygon_prism 格式
            
            zones = struct('vertices', {}, 'zMin', {}, 'zMax', {}, 'id', {}, 'type', {}, 'radius', {});
            if isempty(obstacles_raw)
                return;
            end
            if ~iscell(obstacles_raw) && ~isstruct(obstacles_raw)
                return;
            end
            
            % 如果是结构体数组，转换为cell数组
            if isstruct(obstacles_raw) && numel(obstacles_raw) > 0
                obstacles_cell = cell(1, numel(obstacles_raw));
                for i = 1:numel(obstacles_raw)
                    obstacles_cell{i} = obstacles_raw(i);
                end
                obstacles_raw = obstacles_cell;
            end
            
            idCounter = 0;
            for i = 1:numel(obstacles_raw)
                obs = obstacles_raw{i};
                if isempty(obs) || ~isfield(obs, 'center')
                    continue;
                end
                
                % 使用障碍物的 id 字段（若存在且非空），否则使用 idCounter
                if isfield(obs, 'id') && ~isempty(obs.id)
                    zone.id = obs.id;
                else
                    idCounter = idCounter + 1;
                    zone.id = idCounter;
                end
                c = obs.center(:)';
                
                % 根据障碍物类型处理（type 缺失或为空 [] 时按几何字段推断，避免 switch 对非标量表达式报错）
                obsType = [];
                if isfield(obs, 'type')
                    obsType = obs.type;
                end
                if isempty(obsType)
                    if isfield(obs, 'size')
                        sz0 = obs.size;
                        if isnumeric(sz0) && numel(sz0) >= 3 && all(isfinite(sz0(:)))
                            obsType = 'box';
                        elseif isfield(obs, 'radius') && isfield(obs, 'height')
                            obsType = 'cone';
                        elseif isfield(obs, 'radius')
                            obsType = 'sphere';
                        else
                            continue;
                        end
                    elseif isfield(obs, 'radius') && isfield(obs, 'height')
                        obsType = 'cone';
                    elseif isfield(obs, 'radius')
                        obsType = 'sphere';
                    else
                        continue;
                    end
                end
                if isstring(obsType) && isscalar(obsType)
                    obsType = char(obsType);
                elseif ~ischar(obsType)
                    continue;
                end

                switch lower(obsType)
                    case 'box'
                        % 长方体：由中心 + size 生成矩形
                        if ~isfield(obs, 'size')
                            continue;
                        end
                        sz = obs.size(:)';
                        if length(sz) < 3
                            continue;  % size 必须至少是 [x, y, z]
                        end
                        
                        half = sz(1:2) / 2;
                        corners = [
                            -half(1), -half(2);
                             half(1), -half(2);
                             half(1),  half(2);
                            -half(1),  half(2)
                        ];
                        verts = corners + c(1:2);
                        zone.vertices = verts;
                        zone.zMin = c(3) - sz(3)/2;
                        zone.zMax = c(3) + sz(3)/2;
                        zone.type = 'box';     % 保存类型信息（长方体）
                        zone.radius = [];      % 长方体没有半径，设为空
                        
                    case 'sphere'
                        % 球体：保存类型和半径信息，用于精确碰撞检测
                        if ~isfield(obs, 'radius')
                            continue;
                        end
                        r = obs.radius;
                        vertices_xy = [
                            c(1) - r, c(2) - r;
                            c(1) + r, c(2) - r;
                            c(1) + r, c(2) + r;
                            c(1) - r, c(2) + r
                        ];
                        zone.vertices = vertices_xy;
                        zone.zMin = c(3) - r;
                        zone.zMax = c(3) + r;
                        zone.type = 'sphere';  % 保存类型信息（球体）
                        zone.radius = r;       % 保存半径信息
                        
                    case 'cone'
                        % 圆锥体：转换为包围盒（包含整个圆锥）
                        if ~isfield(obs, 'radius') || ~isfield(obs, 'height')
                            continue;
                        end
                        r = obs.radius;
                        h = obs.height;
                        
                        % 计算底面中心
                        if isfield(obs, 'direction')
                            dir = obs.direction(:)';
                            if length(dir) < 3
                                dir = [0, 0, -1];  % 默认向下
                            end
                            dir = dir / norm(dir);  % 归一化
                        else
                            dir = [0, 0, -1];  % 默认向下
                        end
                        baseCenter = c + dir * h;
                        
                        % 简化为圆形底面的包围盒
                        vertices_xy = [
                            baseCenter(1) - r, baseCenter(2) - r;
                            baseCenter(1) + r, baseCenter(2) - r;
                            baseCenter(1) + r, baseCenter(2) + r;
                            baseCenter(1) - r, baseCenter(2) + r
                        ];
                        zone.vertices = vertices_xy;
                        % z范围包含顶点和底面
                        z_coords = [c(3), baseCenter(3)];
                        zone.zMin = min(z_coords) - r;
                        zone.zMax = max(z_coords) + r;
                        zone.type = 'cone';    % 保存类型信息（圆锥）
                        zone.radius = r;       % 保存底面半径
                        
                    otherwise
                        % 未知类型，跳过
                        continue;
                end
                
                zones(end+1) = zone; %#ok<AGROW>
            end
        end
        
        function obstacles = convertPolygonPrismToObstacles(obj, zones)
            % 将 polygon_prism 格式转换为长方体格式（近似）
            obstacles = struct('center', {}, 'size', {});
            
            for i = 1:numel(zones)
                z = zones(i);
                if isempty(z.vertices) || size(z.vertices, 1) < 3
                    continue;
                end
                
                % 计算边界框
                xMin = min(z.vertices(:, 1));
                xMax = max(z.vertices(:, 1));
                yMin = min(z.vertices(:, 2));
                yMax = max(z.vertices(:, 2));
                
                center = [(xMin + xMax)/2, (yMin + yMax)/2, (z.zMin + z.zMax)/2];
                size_ = [xMax - xMin, yMax - yMin, z.zMax - z.zMin];
                
                obstacles(end+1).center = center;
                obstacles(end).size = size_;
            end
        end
        
        function hits = scanSector(obj, P0, d0)
            % LiDAR 3D锥体扫描（水平和垂直方向）
            % 使用统一的采样密度参数
            
            numRaysH = obj.cfg.numAngularH;  % 统一使用numAngularH
            numRaysV = obj.cfg.numAngularV;  % 统一使用numAngularV
            fovH     = obj.cfg.fovH;
            fovV     = obj.cfg.fovV;
            L        = obj.cfg.lookAheadDistance;
            
            % 航迹坐标系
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
            
            phi_list = linspace(-fovH, fovH, numRaysH);
            theta_list = linspace(-fovV, fovV, numRaysV);
            
            totalRays = numRaysH * numRaysV;
            hits(totalRays) = struct('phi', [], 'theta', [], 'dirWorld', [], ...
                                    'hasHit', false, 'sHit', inf, ...
                                    'hitPoint', [], 'zoneId', []);
            
            idx = 0;
            for j = 1:numRaysV
                theta = theta_list(j);
                for k = 1:numRaysH
                    phi = phi_list(k);
                    idx = idx + 1;
                    
                    % 3D锥体方向：在航迹坐标系中
                    % r_body = [cos(theta)*cos(phi), cos(theta)*sin(phi), sin(theta)]
                    r_body = [cos(theta)*cos(phi), cos(theta)*sin(phi), sin(theta)];
                    % 机体系 -> 世界系
                    r_world = r_body(1)*e_x + r_body(2)*e_y + r_body(3)*e_z;
                    if norm(r_world) < 1e-9
                        r_world = e_x;
                    else
                        r_world = r_world / norm(r_world);
                    end
                    
                    [hit, sHit, hitPoint, zoneId] = obj.rayIntersectZones(P0, r_world, L);
                    
                    hits(idx).phi      = phi;
                    hits(idx).theta    = theta;
                    hits(idx).dirWorld = r_world;
                    hits(idx).hasHit   = hit;
                    hits(idx).sHit     = sHit;
                    hits(idx).hitPoint = hitPoint;
                    hits(idx).zoneId   = zoneId;
                end
            end
        end
        
        function [hit, sHit_best, hitPoint_best, zoneId_best] = rayIntersectZones(obj, P0, r, L)
            % 对所有禁飞区计算射线最近命中
            
            hit = false;
            sHit_best = inf;
            hitPoint_best = [];
            zoneId_best = [];
            
            if isempty(obj.zones)
                return;
            end
            
            P0_xy = P0(1:2);
            r_xy  = r(1:2);
            
            for i = 1:numel(obj.zones)
                z = obj.zones(i);
                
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
        
        function [hasCollision, info] = detectConeObstacleOverlap(obj, P0, d0)
            % 检测探测锥体与障碍物的空间重叠（基于点阵列重叠检测）
            %
            % 输入：
            %   P0: [1×3] 锥体顶点位置
            %   d0: [1×3] 锥体轴向方向（单位向量）
            %
            % 输出：
            %   hasCollision: 是否发生碰撞（重叠）
            %   info: 碰撞信息
            
            hasCollision = false;
            info = struct('hitPoint', [], 'zoneId', [], 'hitRayIndex', [], ...
                         'overlapPoints', [], 'conePoints', [], ...
                         'coneVoxels', [], 'overlapVoxels', [], ...
                         'surfaceOverlapVoxels', []);  % 添加表面重叠网格索引
            
            % 使用网格系统进行快速碰撞检测
            if ~obj.useVoxelGrid || isempty(obj.voxelGrid)
                error('Voxel grid must be initialized. Please set workspaceBounds and useVoxelGrid=true.');
            end
            
            % 标记锥体占用的网格
            coneVoxels = obj.markVoxelsForCone(P0, d0);
            info.coneVoxels = coneVoxels;  % 保存锥体网格索引用于可视化
            
            % 将网格索引转换为点阵列（用于向后兼容和可视化）
            if ~isempty(coneVoxels)
                conePoints = obj.voxelToPoint(coneVoxels(:, 1), coneVoxels(:, 2), coneVoxels(:, 3));
                info.conePoints = conePoints;  % 保存锥体点阵列（从网格转换）
            else
                info.conePoints = [];
            end
            
            if isempty(obj.zones)
                return;  % 没有障碍物，直接返回（但coneVoxels和conePoints已经保存）
            end
            
            bestHitPoint = [];
            bestZoneId = [];
            minDist = inf;
            allOverlapVoxels = [];
            allSurfaceOverlapVoxels = [];  % 表面重叠体素（用于生成轮廓线）
            
            for i = 1:numel(obj.zones)
                zone = obj.zones(i);
                obstacleVoxels = obj.markVoxelsForObstacle(zone);
                
                % 提取障碍物的表面体素（位于障碍物表面上的体素）
                surfaceVoxels = obj.extractSurfaceVoxels(obstacleVoxels);
                
                % 检测锥体与整个障碍物的重叠（用于hitPoint计算）
                [hasOverlap, overlapVoxels] = obj.detectVoxelOverlap(coneVoxels, obstacleVoxels);
                
                % 检测锥体与障碍物表面的重叠（用于轮廓线生成）
                [hasSurfaceOverlap, surfaceOverlapVoxels] = obj.detectVoxelOverlap(coneVoxels, surfaceVoxels);
                
                if hasOverlap
                    hasCollision = true;
                    allOverlapVoxels = [allOverlapVoxels; overlapVoxels]; %#ok<AGROW>
                    
                    % 将重叠网格转换为3D点（用于hitPoint）
                    if isempty(bestHitPoint)
                        overlapPoints_3d = obj.voxelToPoint(overlapVoxels(:, 1), ...
                            overlapVoxels(:, 2), overlapVoxels(:, 3));
                        for j = 1:size(overlapPoints_3d, 1)
                            dist = norm(overlapPoints_3d(j, :) - P0);
                            if dist < minDist
                                minDist = dist;
                                bestHitPoint = overlapPoints_3d(j, :);
                                bestZoneId = zone.id;
                            end
                        end
                    end
                end
                
                % 收集表面重叠体素（用于轮廓线生成）
                if hasSurfaceOverlap
                    allSurfaceOverlapVoxels = [allSurfaceOverlapVoxels; surfaceOverlapVoxels]; %#ok<AGROW>
                end
            end
            
            % 将重叠网格转换为3D点阵列（用于可视化）
            if hasCollision && ~isempty(allOverlapVoxels)
                % 去重
                allOverlapVoxels = unique(allOverlapVoxels, 'rows', 'stable');
                allOverlapPoints = obj.voxelToPoint(allOverlapVoxels(:, 1), ...
                    allOverlapVoxels(:, 2), allOverlapVoxels(:, 3));
            else
                allOverlapPoints = [];
            end
            
            % 处理表面重叠体素（用于轮廓线生成）
            if ~isempty(allSurfaceOverlapVoxels)
                allSurfaceOverlapVoxels = unique(allSurfaceOverlapVoxels, 'rows', 'stable');
            end
            
            if hasCollision
                info.hitPoint = bestHitPoint;
                info.zoneId = bestZoneId;
                info.overlapPoints = allOverlapPoints;  % 返回所有重叠点（从网格转换）
                info.overlapVoxels = allOverlapVoxels;  % 返回所有重叠网格索引（整个重叠体）
                info.surfaceOverlapVoxels = allSurfaceOverlapVoxels;  % 返回表面重叠网格索引（用于轮廓线）
            end
        end
        
        function points = discretizeCone(obj, P0, d0)
            % 将探测锥体离散化为点阵列
            %
            % 输入：
            %   P0: [1×3] 锥体顶点
            %   d0: [1×3] 锥体轴向方向
            %
            % 输出：
            %   points: [N×3] 锥体内的点阵列
            
            L = obj.cfg.lookAheadDistance;
            fovH = obj.cfg.fovH;
            fovV = obj.cfg.fovV;
            
            % 离散化参数（从配置中读取，可在构造时设置）
            % 注意：过高的采样密度会导致大量voxel，影响性能和可视化
            numRadial = obj.cfg.numRadial;      % 径向层数（从顶点到前视距离）
            numAngularH = obj.cfg.numAngularH;  % 水平方向角度采样数
            numAngularV = obj.cfg.numAngularV;  % 垂直方向角度采样数
            
            % 调试输出（仅在verbose模式下）
            if obj.verbose
                fprintf('    discretizeCone: numRadial=%d, numAngularH=%d, numAngularV=%d\n', ...
                    numRadial, numAngularH, numAngularV);
            end
            
            % 构建航迹坐标系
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
            
            points = [];
            
            % 沿径向分层采样
            for r = 1:numRadial
                s = (r / numRadial) * L;  % 从顶点到前视距离的距离
                
                % 计算该层的半径（锥体截面半径）
                radius = s * tan(fovH);  % 水平半径
                height_range = s * tan(fovV);  % 垂直范围
                
                % 在该层内采样点
                for aH = 1:numAngularH
                    phi = -fovH + (aH - 1) / (numAngularH - 1) * (2 * fovH);
                    if numAngularH == 1
                        phi = 0;
                    end
                    
                    for aV = 1:numAngularV
                        theta = -fovV + (aV - 1) / (numAngularV - 1) * (2 * fovV);
                        if numAngularV == 1
                            theta = 0;
                        end
                        
                        % 在航迹坐标系中的方向
                        r_body = [cos(theta)*cos(phi), cos(theta)*sin(phi), sin(theta)];
                        r_world = r_body(1)*e_x + r_body(2)*e_y + r_body(3)*e_z;
                        r_world = r_world / norm(r_world);
                        
                        % 计算点位置
                        point = P0 + s * r_world;
                        points = [points; point]; %#ok<AGROW>
                    end
                end
            end
            
            % 添加顶点
            points = [P0; points];
        end
        
        function points = discretizeObstacle(obj, zone)
            % 将障碍物（3D棱柱）离散化为点阵列
            %
            % 输入：
            %   zone: 障碍物结构体（包含 vertices [N×2], zMin, zMax）
            %
            % 输出：
            %   points: [M×3] 障碍物内的点阵列
            
            vertices_2d = zone.vertices;
            zMin = zone.zMin;
            zMax = zone.zMax;
            
            % 计算2D多边形的边界框
            xMin = min(vertices_2d(:, 1));
            xMax = max(vertices_2d(:, 1));
            yMin = min(vertices_2d(:, 2));
            yMax = max(vertices_2d(:, 2));
            
            % 离散化参数（增加密度以获得更密集的重叠空间点）
            numX = 20;  % x方向采样数
            numY = 20;  % y方向采样数
            numZ = 20;  % z方向采样数
            
            points = [];
            
            % 在边界框内均匀采样
            xVals = linspace(xMin, xMax, numX);
            yVals = linspace(yMin, yMax, numY);
            zVals = linspace(zMin, zMax, numZ);
            
            for i = 1:numX
                for j = 1:numY
                    for k = 1:numZ
                        point_2d = [xVals(i), yVals(j)];
                        point_3d = [point_2d, zVals(k)];
                        
                        % 检查点是否在多边形内（2D投影）
                        if obj.isPointInPolygon2D(point_2d, vertices_2d)
                            points = [points; point_3d]; %#ok<AGROW>
                        end
                    end
                end
            end
        end
        
        function [hasOverlap, overlapPoints] = detectPointArrayOverlap(obj, points1, points2, threshold)
            % 检测两个点阵列是否有重叠
            %
            % 输入：
            %   points1: [N×3] 第一个点阵列
            %   points2: [M×3] 第二个点阵列
            %   threshold: 重叠阈值（米），两点距离小于此值认为重叠
            %
            % 输出：
            %   hasOverlap: 是否重叠
            %   overlapPoints: [K×3] 所有重叠点（重叠空间内的点）
            
            hasOverlap = false;
            overlapPoints = [];
            
            if isempty(points1) || isempty(points2)
                return;
            end
            
            % 对每个点对计算距离，收集所有重叠点
            for i = 1:size(points1, 1)
                for j = 1:size(points2, 1)
                    dist = norm(points1(i, :) - points2(j, :));
                    if dist < threshold
                        hasOverlap = true;
                        % 取两个点的中点作为重叠点
                        overlapPoint = (points1(i, :) + points2(j, :)) / 2;
                        overlapPoints = [overlapPoints; overlapPoint]; %#ok<AGROW>
                    end
                end
            end
            
            % 去重（如果多个点对产生相同的重叠点）
            if ~isempty(overlapPoints)
                overlapPoints = unique(overlapPoints, 'rows', 'stable');
            end
        end
        
        function [inCone, dist] = isPointInCone(obj, point, P0, e_x, e_y, e_z, L, fovH, fovV)
            % 判断点是否在探测锥体内
            %
            % 输入：
            %   point: [1×3] 待检测的点
            %   P0: [1×3] 锥体顶点
            %   e_x, e_y, e_z: 航迹坐标系基向量
            %   L: 前视距离
            %   fovH: 水平视场半角
            %   fovV: 垂直视场半角
            %
            % 输出：
            %   inCone: 是否在锥体内
            %   dist: 从P0到点的距离
            
            inCone = false;
            dist = inf;
            
            % 计算从P0到点的向量
            v = point - P0;
            dist = norm(v);
            
            if dist < 1e-9
                inCone = true;  % 点在顶点处
                return;
            end
            
            if dist > L
                return;  % 超出前视距离
            end
            
            % 将向量转换到航迹坐标系
            v_body = [dot(v, e_x), dot(v, e_y), dot(v, e_z)];
            
            % 计算在航迹坐标系中的角度
            % 水平角 phi: atan2(y, x)
            % 垂直角 theta: asin(z / r)，其中 r = norm([x, y, z])
            r_xy = norm(v_body(1:2));
            r_total = norm(v_body);
            
            if r_total < 1e-9
                inCone = true;
                return;
            end
            
            phi = atan2(v_body(2), v_body(1));  % 水平角
            theta = asin(v_body(3) / r_total);   % 垂直角
            
            % 检查角度是否在视场范围内
            if abs(phi) <= fovH && abs(theta) <= fovV
                inCone = true;
            end
        end
        
        function [hasCollision, info] = detectCollisionFromPath(obj, P0, path, hits, sector)
            % 检测路径段与禁飞区的碰撞（不依赖扇区扫描结果，直接检测所有障碍物）
            
            hasCollision = false;
            info = struct('hitPoint', [], 'zoneId', [], 'hitRayIndex', []);
            
            if isempty(obj.zones) || size(path, 1) < 2
                return;
            end
            
            % 直接检测路径段与所有禁飞区的碰撞（不依赖扇区扫描结果）
            % 这样可以确保即使障碍物不在扇区范围内也能检测到
            detectedZoneIds = 1:numel(obj.zones);  % 检测所有障碍物
            
            % 步骤2：检测路径与禁飞区的碰撞
            % 找到当前点在路径上的位置
            dists = vecnorm(path - P0, 2, 2);
            [~, idx] = min(dists);
            if idx >= size(path, 1)
                idx = size(path, 1) - 1;
            end
            
            % 计算路径方向（从当前点沿路径前进的方向）
            p1 = path(idx, :);
            p2 = path(min(idx+1, size(path, 1)), :);
            pathDir = p2 - p1;
            pathLen = norm(pathDir);
            if pathLen < 1e-9
                return;
            end
            pathDir = pathDir / pathLen;
            
            % 路径段：从当前点沿路径方向前进前视距离
            L = obj.cfg.lookAheadDistance;
            P0_xy = P0(1:2);
            pathDir_xy = pathDir(1:2);
            if norm(pathDir_xy) < 1e-9
                pathDir_xy = [1, 0];
            else
                pathDir_xy = pathDir_xy / norm(pathDir_xy);
            end
            P_end_xy = P0_xy + pathDir_xy * L;
            
            % 步骤3：对于每个被"看到"的禁飞区，检测路径段是否与它碰撞（3D检测）
            bestHitPoint = [];
            bestZoneId = [];
            minDist = inf;
            
            for zoneId = detectedZoneIds
                % 找到对应的禁飞区
                zone = [];
                for i = 1:numel(obj.zones)
                    if obj.zones(i).id == zoneId
                        zone = obj.zones(i);
                        break;
                    end
                end
                
                if isempty(zone)
                    continue;
                end
                
                % 检测路径段与禁飞区的3D相交
                % 从当前点沿路径方向，检查路径段是否与3D棱柱相交
                % 路径段：从P0沿pathDir前进L距离
                pathDir_3d = pathDir;
                P_end_3d = P0 + pathDir_3d * L;
                
                % 内联3D线段与3D棱柱的相交检测
                hasIntersect = false;
                hitPoint_3d = [];
                
                % 线段方向
                dir = P_end_3d - P0;
                dirLen = norm(dir);
                if dirLen > 1e-9
                    dir = dir / dirLen;
                    
                    % 检查高度范围：计算线段与zMin和zMax平面的交点
                    if abs(dir(3)) > 1e-9
                        t_zmin = (zone.zMin - P0(3)) / dir(3);
                        t_zmax = (zone.zMax - P0(3)) / dir(3);
                        t_z_low = max(0, min(1, min(t_zmin, t_zmax)));
                        t_z_high = max(0, min(1, max(t_zmin, t_zmax)));
                        
                        if t_z_low <= t_z_high
                            % 在高度范围内，检测xy平面的投影是否与多边形相交
                            % 检查多个z层（起点、终点、zMin、zMax）
                            zCandidates = [P0(3) + t_z_low * dir(3), ...
                                          P0(3) + t_z_high * dir(3)];
                            if abs(zCandidates(2) - zCandidates(1)) < 1e-6
                                zCandidates = zCandidates(1);
                            end
                            
                            for z = zCandidates
                                % 计算线段在z高度处的点
                                t = (z - P0(3)) / dir(3);
                                if t >= 0 && t <= 1
                                    p_3d = P0 + t * dir * dirLen;
                                    p_3d(3) = z;
                                    
                                    % 检查xy投影是否在多边形内
                                    p_xy = p_3d(1:2);
                                    if obj.isPointInPolygon2D(p_xy, zone.vertices)
                                        % 找到交点
                                        hasIntersect = true;
                                        hitPoint_3d = p_3d;
                                        break;
                                    end
                                    
                                    % 也检查线段与多边形边界的交点
                                    pts_xy = obj.lineSegmentPolygonIntersection2D(...
                                        P0(1:2), P_end_3d(1:2), zone.vertices);
                                    if ~isempty(pts_xy)
                                        % 找到最近的交点
                                        for j = 1:size(pts_xy, 1)
                                            pt_xy = pts_xy(j, :);
                                            % 计算对应的z坐标
                                            v_xy = pt_xy - P0(1:2);
                                            dir_xy = dir(1:2);
                                            if norm(dir_xy) > 1e-9
                                                t_xy = dot(v_xy, dir_xy) / (norm(dir_xy)^2 * dirLen);
                                                t_xy = max(0, min(1, t_xy));
                                                pt_z = P0(3) + t_xy * dir(3) * dirLen;
                                                if pt_z >= zone.zMin && pt_z <= zone.zMax
                                                    pt_3d = [pt_xy, pt_z];
                                                    hasIntersect = true;
                                                    if isempty(hitPoint_3d) || norm(pt_3d - P0) < norm(hitPoint_3d - P0)
                                                        hitPoint_3d = pt_3d;
                                                    end
                                                end
                                            end
                                        end
                                    end
                                end
                            end
                        end
                    else
                        % 水平线段，检查z是否在范围内
                        if P0(3) >= zone.zMin && P0(3) <= zone.zMax
                            % 检查xy投影是否与多边形相交
                            pts_xy = obj.lineSegmentPolygonIntersection2D(...
                                P0(1:2), P_end_3d(1:2), zone.vertices);
                            if ~isempty(pts_xy)
                                % 使用第一个交点
                                hitPoint_3d = [pts_xy(1, :), P0(3)];
                                hasIntersect = true;
                            end
                        end
                    end
                end
                
                if hasIntersect && ~isempty(hitPoint_3d)
                    dist = norm(hitPoint_3d - P0);
                    if dist < minDist && dist > 1e-6
                        % 检查交点是否在探测扇区内
                        if obj.isPointInSector(hitPoint_3d, sector)
                            minDist = dist;
                            bestHitPoint = hitPoint_3d;
                            bestZoneId = zoneId;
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
        
        function inSector = isPointInSector(obj, point, sector)
            % 检查点是否在探测扇区内
            
            inSector = false;
            
            if isempty(sector) || isempty(point)
                return;
            end
            
            P0_xy = sector.center;
            point_xy = point(1:2);
            
            % 检查距离：点必须在探测距离内
            dist_to_center = norm(point_xy - P0_xy);
            if dist_to_center > obj.cfg.lookAheadDistance
                return;
            end
            
            % 检查角度：点必须在扇区角度范围内
            dir_to_point_xy = point_xy - P0_xy;
            if norm(dir_to_point_xy) < 1e-9
                inSector = true;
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
            
            halfAngle = obj.cfg.fovH;
            inSector = (angle <= halfAngle);
        end
        
        function controlPoints = computeControlPoints(obj, hits, collisionInfo)
            % 计算控制点候选（左右边界点）
            
            controlPoints = struct('left', [], 'right', []);
            
            zoneId = collisionInfo.zoneId;
            if isempty(zoneId)
                return;
            end
            
            % 找到该禁飞区命中的所有射线索引
            numRays = numel(hits);
            zoneHitIndices = [];
            for k = 1:numRays
                if hits(k).hasHit && hits(k).zoneId == zoneId
                    zoneHitIndices = [zoneHitIndices, k];
                end
            end
            
            if isempty(zoneHitIndices)
                return;
            end
            
            % 找到命中区间的左右边界射线
            leftBoundIdx = min(zoneHitIndices);
            rightBoundIdx = max(zoneHitIndices);
            
            % 向左搜索边界
            k_L = leftBoundIdx;
            for k = leftBoundIdx-1:-1:1
                if hits(k).hasHit && hits(k).zoneId == zoneId
                    k_L = k;
                else
                    break;
                end
            end
            
            % 向右搜索边界
            k_R = rightBoundIdx;
            for k = rightBoundIdx+1:numRays
                if hits(k).hasHit && hits(k).zoneId == zoneId
                    k_R = k;
                else
                    break;
                end
            end
            
            % 获取边界命中点
            if k_L <= numel(hits) && hits(k_L).hasHit
                controlPoints.left = hits(k_L).hitPoint;
            end
            if k_R <= numel(hits) && hits(k_R).hasHit
                controlPoints.right = hits(k_R).hitPoint;
            end
        end
        
        function sector = generateSectorVisualization(obj, P0, d0)
            % 生成扇区可视化数据
            
            L = obj.cfg.lookAheadDistance;
            fovH = obj.cfg.fovH;
            
            % 航迹坐标系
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
            
            sector.center = P0(1:2);
            sector.leftBoundary = P0(1:2) + leftDir_xy * L;
            sector.rightBoundary = P0(1:2) + rightDir_xy * L;
            sector.centerLine = [P0(1:2); P0(1:2) + centerDir_xy * L];
        end
        
        function pts = lineSegmentPolygonIntersection2D(obj, p1, p2, vertices)
            % 计算二维线段与多边形的所有交点
            
            pts = [];
            numV = size(vertices,1);
            if numV < 3
                return;
            end
            
            p1 = p1(1:2);
            p2 = p2(1:2);
            
            for i = 1:numV
                q1 = vertices(i, 1:2);
                q2 = vertices(mod(i,numV)+1, 1:2);
                ip = obj.segmentSegmentIntersection2D(p1, p2, q1, q2);
                if ~isempty(ip)
                    isDup = false;
                    dupThreshold = 0.1;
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
        
        function [hasIntersect, hitPoint] = lineSegmentPrismIntersection3D(obj, P0, P1, zone)
            % 检测3D线段与3D棱柱（多边形+高度区间）或球体的相交
            %
            % 输入：
            %   P0, P1: [1×3] 线段的两个端点
            %   zone: 结构体，包含 vertices [N×2], zMin, zMax
            %         如果是球体：还包含 type='sphere', radius
            %
            % 输出：
            %   hasIntersect: 是否相交
            %   hitPoint: [1×3] 最近的交点（如果有）
            
            hasIntersect = false;
            hitPoint = [];
            
            if isempty(zone) || (isempty(zone.vertices) && ~isfield(zone, 'type'))
                return;
            end
            
            % 检查是否为球形障碍物
            if isfield(zone, 'type') && strcmp(zone.type, 'sphere')
                % 球形障碍物：使用线段-球体相交检测
                [hasIntersect, hitPoint] = obj.lineSegmentSphereIntersection(P0, P1, zone);
                return;
            end
            
            % 以下是原来的棱柱相交检测逻辑（仅用于长方体障碍物）
            if isempty(zone.vertices) || size(zone.vertices, 1) < 3
                return;
            end
            
            % 线段参数化：P(t) = P0 + t*(P1-P0), t ∈ [0,1]
            dir = P1 - P0;
            dirLen = norm(dir);
            if dirLen < 1e-9
                % 线段退化为点，检查点是否在棱柱内
                if P0(3) >= zone.zMin && P0(3) <= zone.zMax
                    if obj.isPointInPolygon2D(P0(1:2), zone.vertices)
                        hasIntersect = true;
                        hitPoint = P0;
                    end
                end
                return;
            end
            
            % 方法：检测线段的XY投影与多边形边界的所有交点，然后验证Z坐标
            polygon = zone.vertices;  % [N×2] XY平面上的多边形顶点
            numEdges = size(polygon, 1);
            
            % 收集所有候选交点
            candidates = [];
            
            % 1. 检测线段XY投影与多边形每条边的交点
            p0_xy = P0(1:2);
            p1_xy = P1(1:2);
            
            for i = 1:numEdges
                j = mod(i, numEdges) + 1;  % 下一个顶点
                q0_xy = polygon(i, :);
                q1_xy = polygon(j, :);
                
                % 计算两个2D线段的交点
                ip_xy = obj.segmentSegmentIntersection2D(p0_xy, p1_xy, q0_xy, q1_xy);
                
                if ~isempty(ip_xy)
                    % 找到2D交点，计算对应的3D点
                    % 参数t：交点在线段P0P1上的位置
                    if norm(p1_xy - p0_xy) > 1e-9
                        t = norm(ip_xy - p0_xy) / norm(p1_xy - p0_xy);
                        % 验证方向一致性
                        dir_xy = p1_xy - p0_xy;
                        dir_to_ip = ip_xy - p0_xy;
                        if dot(dir_xy, dir_to_ip) < 0
                            continue;  % 方向相反，不是有效交点
                        end
                        t = max(0, min(1, t));
                    else
                        t = 0;
                    end
                    
                    % 计算3D交点
                    pt_3d = P0 + t * dir;
                    
                    % 检查Z坐标是否在棱柱范围内
                    if pt_3d(3) >= zone.zMin && pt_3d(3) <= zone.zMax
                        candidates = [candidates; pt_3d, t]; %#ok<AGROW>
                    end
                end
            end
            
            % 2. 检查线段端点是否在棱柱内（完全包含的情况）
            % 检查P0
            if obj.isPointInPolygon2D(P0(1:2), zone.vertices) && P0(3) >= zone.zMin && P0(3) <= zone.zMax
                candidates = [candidates; P0, 0]; %#ok<AGROW>
            end
            
            % 检查P1
            if obj.isPointInPolygon2D(P1(1:2), zone.vertices) && P1(3) >= zone.zMin && P1(3) <= zone.zMax
                candidates = [candidates; P1, 1]; %#ok<AGROW>
            end
            
            % 3. 检查线段是否穿过棱柱的上下面
            %    如果线段与zMin或zMax平面相交，且交点在多边形内
            dir_z = dir(3);
            if abs(dir_z) > 1e-9
                % 与zMin平面的交点
                t_zmin = (zone.zMin - P0(3)) / dir_z;
                if t_zmin >= 0 && t_zmin <= 1
                    pt_zmin = P0 + t_zmin * dir;
                    if obj.isPointInPolygon2D(pt_zmin(1:2), zone.vertices)
                        candidates = [candidates; pt_zmin, t_zmin]; %#ok<AGROW>
                    end
                end
                
                % 与zMax平面的交点
                t_zmax = (zone.zMax - P0(3)) / dir_z;
                if t_zmax >= 0 && t_zmax <= 1
                    pt_zmax = P0 + t_zmax * dir;
                    if obj.isPointInPolygon2D(pt_zmax(1:2), zone.vertices)
                        candidates = [candidates; pt_zmax, t_zmax]; %#ok<AGROW>
                    end
                end
            end
            
            % 4. 从所有候选点中选择距离P0最近的点
            if ~isempty(candidates)
                % candidates: [N×4], 每行为 [x, y, z, t]
                % 选择t最小的点（最接近P0）
                [~, minIdx] = min(candidates(:, 4));
                bestHit = candidates(minIdx, 1:3);
                
                % 验证：确保交点不是P0本身（避免自相交）
                if norm(bestHit - P0) > 1e-6
                    hasIntersect = true;
                    hitPoint = bestHit;
                end
            end
        end
        
        function [hasIntersect, hitPoint] = lineSegmentSphereIntersection(obj, P0, P1, zone)
            % 检测3D线段与球体的相交
            %
            % 输入：
            %   P0, P1: [1×3] 线段的两个端点
            %   zone: 结构体，包含 type='sphere', id, radius
            %
            % 输出：
            %   hasIntersect: 是否相交
            %   hitPoint: [1×3] 最近的交点（如果有）
            %
            % 算法：标准的线段-球体相交检测
            %   线段参数化：P(t) = P0 + t*(P1-P0), t ∈ [0,1]
            %   球体方程：||P - C||^2 = r^2
            %   代入得到关于t的二次方程，求解t
            
            hasIntersect = false;
            hitPoint = [];
            
            if ~isfield(zone, 'radius') || zone.radius <= 0
                error('Invalid sphere zone: missing or invalid radius');
            end
            
            if ~isfield(zone, 'id') || isempty(zone.id)
                error('Invalid sphere zone: missing or invalid id');
            end
            
            % zone.id 为逻辑编号，与 obstacles 下标一致当且仅当转换无跳过；统一按 id 查 zones 下标再取 obstacle
            obsIdx = obj.findZoneIndexById_(zone.id);
            if isempty(obsIdx) || obsIdx > numel(obj.obstacles)
                error('Invalid sphere zone: cannot map zone id to obstacle index');
            end
            obstacle = obj.obstacles(obsIdx);
            if ~isfield(obstacle, 'center') || numel(obstacle.center) ~= 3
                error('Sphere obstacle %d: missing or invalid center', zone.id);
            end
            
            sphereCenter = obstacle.center;
            radius = zone.radius;
            
            % 线段参数化
            dir = P1 - P0;
            dirLen = norm(dir);
            if dirLen < 1e-9
                % 线段退化为点，检查点是否在球内
                if norm(P0 - sphereCenter) <= radius
                    hasIntersect = true;
                    hitPoint = P0;
                end
                return;
            end
            
            % 标准线段-球体相交算法
            % 设线段为 P(t) = P0 + t*d, 其中 d = P1 - P0, t ∈ [0,1]
            % 球体方程：||P(t) - C||^2 = r^2
            % 展开得到：||P0 - C + t*d||^2 = r^2
            % 即：||P0 - C||^2 + 2*t*dot(d, P0-C) + t^2*||d||^2 = r^2
            % 整理为二次方程：a*t^2 + b*t + c = 0
            
            oc = P0 - sphereCenter;  % O到C的向量
            
            a = dot(dir, dir);
            b = 2 * dot(dir, oc);
            c = dot(oc, oc) - radius^2;
            
            discriminant = b^2 - 4*a*c;
            
            if discriminant < 0
                % 无交点
                return;
            end
            
            % 计算两个交点的参数t
            sqrtDisc = sqrt(discriminant);
            t1 = (-b - sqrtDisc) / (2*a);
            t2 = (-b + sqrtDisc) / (2*a);
            
            % 选择在线段范围内[0,1]且最接近P0的交点
            validT = [];
            if t1 >= 0 && t1 <= 1
                validT = [validT; t1];
            end
            if t2 >= 0 && t2 <= 1
                validT = [validT; t2];
            end
            
            if isempty(validT)
                % 交点不在线段范围内
                return;
            end
            
            % 选择最小的t（最接近P0的交点）
            t_hit = min(validT);
            hitPoint = P0 + t_hit * dir;
            
            % 验证：确保交点不是P0本身（避免自相交）
            if norm(hitPoint - P0) > 1e-6
                hasIntersect = true;
            else
                hasIntersect = false;
                hitPoint = [];
            end
        end
        
        function inside = isPointInPolygon2D(obj, point, vertices)
            % 判断点是否在多边形内（射线法）
            
            inside = false;
            if isempty(vertices) || size(vertices, 1) < 3
                return;
            end
            
            point = point(1:2);
            x = point(1);
            y = point(2);
            
            numV = size(vertices, 1);
            j = numV;
            
            for i = 1:numV
                xi = vertices(i, 1);
                yi = vertices(i, 2);
                xj = vertices(j, 1);
                yj = vertices(j, 2);
                
                if ((yi > y) ~= (yj > y)) && (x < (xj - xi) * (y - yi) / (yj - yi) + xi)
                    inside = ~inside;
                end
                j = i;
            end
        end
        
        function ip = segmentSegmentIntersection2D(obj, p1, p2, q1, q2)
            % 二维线段相交（标准算法）
            
            ip = [];
            
            p1 = p1(1:2);
            p2 = p2(1:2);
            q1 = q1(1:2);
            q2 = q2(1:2);
            
            d1 = p2 - p1;
            d2 = q2 - q1;
            d3 = q1 - p1;
            
            denom = d1(2)*d2(1) - d1(1)*d2(2);
            
            if abs(denom) < 1e-10
                return;
            end
            
            t1 = (d3(2)*d2(1) - d3(1)*d2(2)) / denom;
            t2 = (d1(1)*d3(2) - d1(2)*d3(1)) / denom;
            
            tolerance = 1e-3;
            if t1 >= -tolerance && t1 <= 1 + tolerance && t2 >= -tolerance && t2 <= 1 + tolerance
                t1_clamped = max(0, min(1, t1));
                t2_clamped = max(0, min(1, t2));
                
                ip1 = p1 + t1_clamped * d1;
                ip2 = q1 + t2_clamped * d2;
                
                dist_between = norm(ip1 - ip2);
                if dist_between < 1e-3
                    ip = (ip1 + ip2) / 2;
                end
            end
        end
        
        function grid = initializeVoxelGrid(obj, workspaceBounds, voxelSize)
            % 初始化工作空间网格系统
            %
            % 输入：
            %   workspaceBounds: [xMin, xMax, yMin, yMax, zMin, zMax] 或 [xMin, xMax; yMin, yMax; zMin, zMax]
            %   voxelSize: 网格单元大小 (m)，如果为空则自动计算
            %
            % 输出：
            %   grid: 网格结构体
            
            % 如果没有提供工作空间边界，使用默认值或从障碍物推断
            if isempty(workspaceBounds)
                % 从障碍物推断工作空间
                if ~isempty(obj.zones)
                    allX = [];
                    allY = [];
                    allZ = [];
                    for i = 1:numel(obj.zones)
                        allX = [allX; obj.zones(i).vertices(:, 1)];
                        allY = [allY; obj.zones(i).vertices(:, 2)];
                        allZ = [allZ; obj.zones(i).zMin; obj.zones(i).zMax];
                    end
                    xMin = min(allX) - 100;
                    xMax = max(allX) + 100;
                    yMin = min(allY) - 100;
                    yMax = max(allY) + 100;
                    zMin = min(allZ) - 100;
                    zMax = max(allZ) + 100;
                else
                    % 默认工作空间
                    xMin = 0; xMax = 1000;
                    yMin = 0; yMax = 1000;
                    zMin = 0; zMax = 1000;
                end
            else
                % 解析工作空间边界
                if size(workspaceBounds, 1) == 3 && size(workspaceBounds, 2) == 2
                    xMin = workspaceBounds(1, 1); xMax = workspaceBounds(1, 2);
                    yMin = workspaceBounds(2, 1); yMax = workspaceBounds(2, 2);
                    zMin = workspaceBounds(3, 1); zMax = workspaceBounds(3, 2);
                elseif numel(workspaceBounds) == 6
                    xMin = workspaceBounds(1); xMax = workspaceBounds(2);
                    yMin = workspaceBounds(3); yMax = workspaceBounds(4);
                    zMin = workspaceBounds(5); zMax = workspaceBounds(6);
                else
                    error('Invalid workspaceBounds format');
                end
            end
            
            % 如果没有提供网格大小，自动计算（基于前视距离和视场角）
            if isempty(voxelSize)
                % 根据前视距离和视场角估算合适的网格大小
                L = obj.cfg.lookAheadDistance;
                fovH = obj.cfg.fovH;
                % 估算锥体最大截面半径
                maxRadius = L * tan(fovH);
                % 网格大小设为最大半径的1/20，但不超过10米
                voxelSize = min(maxRadius / 20, 10.0);
                % 也不小于1米
                voxelSize = max(voxelSize, 1.0);
            end
            
            % 计算网格尺寸
            gridSizeX = ceil((xMax - xMin) / voxelSize);
            gridSizeY = ceil((yMax - yMin) / voxelSize);
            gridSizeZ = ceil((zMax - zMin) / voxelSize);
            
            % 检查网格数量，如果太大则给出警告并自动调整
            totalVoxels = gridSizeX * gridSizeY * gridSizeZ;
            maxVoxels = 100e6;  % 最多1亿个网格单元（约800MB内存，如果每个网格8字节）
            if totalVoxels > maxVoxels
                % 自动调整网格大小
                scaleFactor = (totalVoxels / maxVoxels)^(1/3);
                voxelSize = voxelSize * scaleFactor;
                if obj.verbose
                    warning('Grid size too large (%d voxels). Auto-adjusting voxelSize to %.2f m', ...
                        totalVoxels, voxelSize);
                end
                % 重新计算网格尺寸
                gridSizeX = ceil((xMax - xMin) / voxelSize);
                gridSizeY = ceil((yMax - yMin) / voxelSize);
                gridSizeZ = ceil((zMax - zMin) / voxelSize);
            end
            
            % 调整边界以匹配网格
            xMax = xMin + gridSizeX * voxelSize;
            yMax = yMin + gridSizeY * voxelSize;
            zMax = zMin + gridSizeZ * voxelSize;
            
            grid = struct();
            grid.xMin = xMin; grid.xMax = xMax;
            grid.yMin = yMin; grid.yMax = yMax;
            grid.zMin = zMin; grid.zMax = zMax;
            grid.voxelSize = voxelSize;
            grid.sizeX = gridSizeX;
            grid.sizeY = gridSizeY;
            grid.sizeZ = gridSizeZ;
            % 注意：我们不存储完整的occupied数组，只使用稀疏表示（网格索引列表）
        end
        
        function [i, j, k] = pointToVoxel(obj, point)
            % 将3D点转换为网格索引
            %
            % 输入：
            %   point: [1×3] 或 [N×3] 3D点
            %
            % 输出：
            %   i, j, k: 网格索引（从1开始）
            
            if isempty(obj.voxelGrid)
                error('Voxel grid not initialized');
            end
            
            g = obj.voxelGrid;
            
            % 计算索引
            i = floor((point(:, 1) - g.xMin) / g.voxelSize) + 1;
            j = floor((point(:, 2) - g.yMin) / g.voxelSize) + 1;
            k = floor((point(:, 3) - g.zMin) / g.voxelSize) + 1;
            
            % 限制在有效范围内
            i = max(1, min(g.sizeX, i));
            j = max(1, min(g.sizeY, j));
            k = max(1, min(g.sizeZ, k));
        end
        
        function point = voxelToPoint(obj, i, j, k)
            % 将网格索引转换为3D点（网格中心）
            %
            % 输入：
            %   i, j, k: 网格索引（从1开始）
            %
            % 输出：
            %   point: [1×3] 或 [N×3] 网格中心点
            
            if isempty(obj.voxelGrid)
                error('Voxel grid not initialized');
            end
            
            g = obj.voxelGrid;
            
            point = [
                g.xMin + (i - 0.5) * g.voxelSize, ...
                g.yMin + (j - 0.5) * g.voxelSize, ...
                g.zMin + (k - 0.5) * g.voxelSize
            ];
        end
        
        function occupiedVoxels = markVoxelsForCone(obj, P0, d0)
            % 标记探测锥体占用的网格单元
            %
            % 输入：
            %   P0: [1×3] 锥体顶点
            %   d0: [1×3] 锥体轴向方向
            %
            % 输出：
            %   occupiedVoxels: [N×3] 被占用的网格索引 [i, j, k]
            
            if ~obj.useVoxelGrid || isempty(obj.voxelGrid)
                occupiedVoxels = [];
                return;
            end
            
            % 将锥体离散化为点阵列
            conePoints = obj.discretizeCone(P0, d0);
            
            % 将所有点转换为网格索引
            [i, j, k] = obj.pointToVoxel(conePoints);
            
            % 去重，获取唯一的网格索引
            occupiedVoxels = unique([i(:), j(:), k(:)], 'rows', 'stable');
        end
        
        function occupiedVoxels = markVoxelsForObstacle(obj, zone)
            % 标记障碍物占用的网格单元
            %
            % 输入：
            %   zone: 障碍物结构体
            %
            % 输出：
            %   occupiedVoxels: [N×3] 被占用的网格索引 [i, j, k]
            
            if ~obj.useVoxelGrid || isempty(obj.voxelGrid)
                occupiedVoxels = [];
                return;
            end
            
            % 将障碍物离散化为点阵列
            obstaclePoints = obj.discretizeObstacle(zone);
            
            % 将所有点转换为网格索引
            [i, j, k] = obj.pointToVoxel(obstaclePoints);
            
            % 去重，获取唯一的网格索引
            occupiedVoxels = unique([i(:), j(:), k(:)], 'rows', 'stable');
        end
        
        function [hasOverlap, overlapVoxels] = detectVoxelOverlap(obj, voxels1, voxels2)
            % 检测两个网格集合的重叠
            %
            % 输入：
            %   voxels1: [N×3] 第一个网格索引集合
            %   voxels2: [M×3] 第二个网格索引集合
            %
            % 输出：
            %   hasOverlap: 是否重叠
            %   overlapVoxels: [K×3] 重叠的网格索引
            
            hasOverlap = false;
            overlapVoxels = [];
            
            if isempty(voxels1) || isempty(voxels2)
                return;
            end
            
            % 将网格索引转换为线性索引以便快速比较
            % 使用字符串或数字编码来比较
            % 简单方法：转换为字符串键
            keys1 = cell(size(voxels1, 1), 1);
            for i = 1:size(voxels1, 1)
                keys1{i} = sprintf('%d,%d,%d', voxels1(i, 1), voxels1(i, 2), voxels1(i, 3));
            end
            
            keys2 = cell(size(voxels2, 1), 1);
            for i = 1:size(voxels2, 1)
                keys2{i} = sprintf('%d,%d,%d', voxels2(i, 1), voxels2(i, 2), voxels2(i, 3));
            end
            
            % 找到交集
            [commonKeys, idx1, ~] = intersect(keys1, keys2, 'stable');
            
            if ~isempty(commonKeys)
                hasOverlap = true;
                overlapVoxels = voxels1(idx1, :);
            end
        end
        
        function surfaceVoxels = extractSurfaceVoxels(obj, obstacleVoxels)
            % 提取障碍物的表面体素（位于障碍物表面上的体素）
            %
            % 输入：
            %   obstacleVoxels: [N×3] 障碍物占用的网格索引 [i, j, k]
            %
            % 输出：
            %   surfaceVoxels: [M×3] 表面体素索引 [i, j, k]，M <= N
            %
            % 算法：
            %   对于每个障碍物体素，检查它的6个邻居（上下左右前后）
            %   如果至少有一个邻居不在障碍物内部，那么这个体素就是表面体素
            
            surfaceVoxels = [];
            
            if isempty(obstacleVoxels)
                return;
            end
            
            % 将障碍物体素转换为字符串键集合，用于快速查找
            obstacleKeys = containers.Map('KeyType', 'char', 'ValueType', 'logical');
            for i = 1:size(obstacleVoxels, 1)
                key = sprintf('%d,%d,%d', obstacleVoxels(i, 1), obstacleVoxels(i, 2), obstacleVoxels(i, 3));
                obstacleKeys(key) = true;
            end
            
            % 6个邻居方向的偏移量（6邻域）
            neighbors = [
                1,  0,  0;  % +x
                -1,  0,  0;  % -x
                0,  1,  0;  % +y
                0, -1,  0;  % -y
                0,  0,  1;  % +z
                0,  0, -1   % -z
            ];
            
            % 检查每个障碍物体素是否是表面体素
            for i = 1:size(obstacleVoxels, 1)
                voxel = obstacleVoxels(i, :);
                isSurface = false;
                
                % 检查6个邻居
                for j = 1:size(neighbors, 1)
                    neighborVoxel = voxel + neighbors(j, :);
                    neighborKey = sprintf('%d,%d,%d', neighborVoxel(1), neighborVoxel(2), neighborVoxel(3));
                    
                    % 如果邻居不在障碍物内部，则当前体素是表面体素
                    if ~isKey(obstacleKeys, neighborKey)
                        isSurface = true;
                        break;
                    end
                end
                
                if isSurface
                    surfaceVoxels = [surfaceVoxels; voxel]; %#ok<AGROW>
                end
            end
            
            % 去重（虽然理论上不应该有重复，但为了安全）
            if ~isempty(surfaceVoxels)
                surfaceVoxels = unique(surfaceVoxels, 'rows', 'stable');
            end
        end

        function idx = findZoneIndexById_(obj, zoneId)
            % 在 obj.zones 中查找 zone.id == zoneId 的下标（hitZoneId 为 id 而非数组下标时使用）
            idx = [];
            if isempty(zoneId) || isempty(obj.zones)
                return;
            end
            for j = 1:numel(obj.zones)
                z = obj.zones(j);
                if isfield(z, 'id') && isequal(z.id, zoneId)
                    idx = j;
                    return;
                end
            end
        end
    end
end

