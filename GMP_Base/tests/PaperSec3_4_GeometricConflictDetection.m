% Show_Steps_3_4 - Demonstration of Section 3.4 Geometric Conflict Detection
%
% 本脚本对应论文 3.4 小节 "Geometric Conflict Detection along the Guided Morphology"，
% 生成以下四个可视化图：
% - Figure 1: 虚拟视场（Virtual FOV）的几何定义
% - Figure 2: 引导形态无碰撞的情况（Stage 1+2: No collision）
% - Figure 3: 有碰撞，虚拟视场与方形障碍物的原始轮廓（Collision: FOV + Path segment + Obstacle）
% - Figure 4: 障碍物轮廓投影到垂直于路径在 P_hit 处的平面上（Contour projection）

clear; clc; close all;

%% ================= 用户可调参数（集中设置） =================
% 可视化窗口大小（固定，不从3.3加载）
figureWidth  = 900;
figureHeight = 700;

% Virtual FOV 参数（与论文 3.4 节一致，固定，不从3.3加载）
L_fov      = 500;             % Look-ahead distance L (m)
alpha_H    = 15 * pi/180;     % 水平半角 α_H (rad)
alpha_V    = 15 * pi/180;     % 垂直半角 α_V (rad)

% 锥体离散化采样密度参数（固定，不从3.3加载）
numRadial   = 20;             % 径向层数
numAngularH = 20;             % 水平方向角度采样数
numAngularV = 20;             % 垂直方向角度采样数

% 体素网格参数（用于轮廓生成，固定，不从3.3加载）
voxelSize = 2.0;              % 体素大小 (m) - 减小以提高轮廓检测精度和分辨率

% % 以下参数优先从3.3加载，如果加载失败才使用默认值（作为回退）
% % 默认值仅在没有PaperSec3_3_TimeParameterizedTrajectory.mat时使用
% workspaceX_default = [0, 2000];
% workspaceY_default = [0, 2000];
% workspaceZ_default = [0, 2000];
% startPos_default = [100, 800, 200];   % 起始位置 (m)
% goalPos_default  = [900, 200, 600];   % 目标位置 (m)
% startVel_default = [60, -60,  10];    % 起点速度 [vx, vy, vz] (m/s)
% goalVel_default  = [60, -60, -10];    % 终点速度 [vx, vy, vz] (m/s)
% L_ref_default = 2000;                 % 默认归一化参考长度

%% =========================================================

%% 路径与规划器初始化
thisFile = mfilename('fullpath');
[thisDir, ~, ~] = fileparts(thisFile);
projRoot = fileparts(thisDir);
srcDir   = fullfile(projRoot, 'src');
addpath(srcDir);

% 创建 GMP 规划器
planner = GMPPlanner();

%% 加载或生成引导形态 G_ideal
fprintf('=== Show_Steps_3_4: Section 3.4 Visualization Demo ===\n');
fprintf('\n[Step 1] Loading or generating kinodynamically feasible guided morphology G_ideal ...\n');

% 初始化变量（确保在外部作用域中可用）
path_ideal = [];
obstacleBox_from_3_3 = [];
L_ref = [];
workspaceX = [];
workspaceY = [];
workspaceZ = [];
startPos = [];
goalPos = [];
startVel = [];
goalVel = [];

% 首先尝试从 Show_Steps_3_3.m 保存的结果中加载轨迹
result_3_3_file = fullfile(thisDir, 'PaperSec3_3_TimeParameterizedTrajectory.mat');
if exist(result_3_3_file, 'file')
    fprintf('  ✓ Found PaperSec3_3_TimeParameterizedTrajectory.mat, loading selected trajectory from Show_Steps_3_3.m ...\n');
    try
        loaded = load(result_3_3_file, 'result_3_3');
        if isfield(loaded, 'result_3_3') && isfield(loaded.result_3_3, 'path_ideal')
            path_ideal = loaded.result_3_3.path_ideal;
            fprintf('  ✓ Loaded path_ideal: %d points\n', size(path_ideal, 1));
            
            % 如果保存了起点和终点状态，使用它们（优先使用3.3的值）
            if isfield(loaded.result_3_3, 'xStart') && isfield(loaded.result_3_3, 'xGoal')
                xStart = loaded.result_3_3.xStart;
                xGoal  = loaded.result_3_3.xGoal;
                fprintf('  ✓ Loaded xStart and xGoal from result_3_3\n');
                
                % 同步更新 startPos / startVel / goalPos / goalVel，确保可视化一致
                startPos = xStart(1:3);
                startVel = xStart(4:6);
                goalPos  = xGoal(1:3);
                goalVel  = xGoal(4:6);
                fprintf('  ✓ Updated startPos/goalPos and startVel/goalVel from xStart/xGoal\n');
            elseif isfield(loaded.result_3_3, 'startPos') && isfield(loaded.result_3_3, 'goalPos') && ...
                   isfield(loaded.result_3_3, 'startVel') && isfield(loaded.result_3_3, 'goalVel')
                % 如果只有分离的startPos/goalPos/startVel/goalVel，使用它们
                startPos = loaded.result_3_3.startPos;
                startVel = loaded.result_3_3.startVel;
                goalPos  = loaded.result_3_3.goalPos;
                goalVel  = loaded.result_3_3.goalVel;
                xStart = [startPos, startVel];
                xGoal  = [goalPos,  goalVel];
                fprintf('  ✓ Loaded startPos/goalPos/startVel/goalVel from result_3_3\n');
            else
                % 如果 result_3_3 中没有状态信息，则回退到默认值
                startPos = startPos_default;
                startVel = startVel_default;
                goalPos  = goalPos_default;
                goalVel  = goalVel_default;
                xStart = [startPos, startVel];
                xGoal  = [goalPos,  goalVel];
                fprintf('  ⚠ Using default start/goal states (not found in result_3_3)\n');
            end
            
            % 如果保存了障碍物配置，使用它（否则后续会重新设置）
            if isfield(loaded.result_3_3, 'obstacleBox')
                obstacleBox_from_3_3 = loaded.result_3_3.obstacleBox;
                fprintf('  ✓ Loaded obstacleBox from result_3_3 (will use later if needed)\n');
            end
            
            % 如果保存了工作空间和归一化参数，使用它们（优先使用3.3的值）
            if isfield(loaded.result_3_3, 'workspaceX') && isfield(loaded.result_3_3, 'workspaceY') && ...
               isfield(loaded.result_3_3, 'workspaceZ') && isfield(loaded.result_3_3, 'L_ref')
                workspaceX = loaded.result_3_3.workspaceX;
                workspaceY = loaded.result_3_3.workspaceY;
                workspaceZ = loaded.result_3_3.workspaceZ;
                L_ref = loaded.result_3_3.L_ref;
                fprintf('  ✓ Loaded workspace and L_ref from result_3_3: workspace=[%.0f,%.0f]x[%.0f,%.0f]x[%.0f,%.0f], L_ref=%.0f\n', ...
                    workspaceX(1), workspaceX(2), workspaceY(1), workspaceY(2), workspaceZ(1), workspaceZ(2), L_ref);
            else
                % 如果3.3中没有，使用默认值
                workspaceX = workspaceX_default;
                workspaceY = workspaceY_default;
                workspaceZ = workspaceZ_default;
                L_ref = L_ref_default;
                fprintf('  ⚠ Workspace and L_ref not found in result_3_3, using default values\n');
            end
            
            % 验证加载的路径
            if isempty(path_ideal) || size(path_ideal,1) < 2
                error('加载的 path_ideal 无效，将重新生成');
            end
            fprintf('  ✓ Successfully loaded trajectory from Show_Steps_3_3.m\n');
        else
            error('result_3_3 结构体中缺少 path_ideal 字段，将重新生成');
        end
    catch ME
        warning('加载 PaperSec3_3_TimeParameterizedTrajectory.mat 失败: %s\n将使用默认值并重新生成路径...', ME.message);
        % 使用默认值
        path_ideal = [];
        obstacleBox_from_3_3 = [];
        workspaceX = workspaceX_default;
        workspaceY = workspaceY_default;
        workspaceZ = workspaceZ_default;
        L_ref = L_ref_default;
        startPos = startPos_default;
        startVel = startVel_default;
        goalPos  = goalPos_default;
        goalVel  = goalVel_default;
    end
else
    fprintf('  ⚠ PaperSec3_3_TimeParameterizedTrajectory.mat not found, will use default values and generate new path\n');
    fprintf('    提示：建议先运行 Show_Steps_3_3.m 以生成并保存最优轨迹\n');
    path_ideal = [];
    workspaceX = workspaceX_default;
    workspaceY = workspaceY_default;
    workspaceZ = workspaceZ_default;
    L_ref = L_ref_default;
    startPos = startPos_default;
    startVel = startVel_default;
    goalPos  = goalPos_default;
    goalVel  = goalVel_default;
end

% 确保所有必需变量都已设置（双重保险）
if isempty(L_ref)
    L_ref = L_ref_default;
    fprintf('  ⚠ L_ref was empty, using default L_ref = %.0f\n', L_ref);
end
if isempty(workspaceX) || isempty(workspaceY) || isempty(workspaceZ)
    workspaceX = workspaceX_default;
    workspaceY = workspaceY_default;
    workspaceZ = workspaceZ_default;
    fprintf('  ⚠ Workspace was empty, using default workspace\n');
end
if isempty(startPos) || isempty(goalPos)
    startPos = startPos_default;
    startVel = startVel_default;
    goalPos  = goalPos_default;
    goalVel  = goalVel_default;
    fprintf('  ⚠ Start/goal was empty, using default start/goal\n');
end

% 如果没有成功加载，则生成新的路径
if isempty(path_ideal)
    fprintf('  Generating new guided morphology G_ideal ...\n');
    
    % 确保xStart和xGoal已设置
    if ~exist('xStart', 'var') || isempty(xStart)
    xStart = [startPos, startVel];
    end
    if ~exist('xGoal', 'var') || isempty(xGoal)
    xGoal  = [goalPos,  goalVel];
    end
    
    [path_ideal, info] = planner.planSingleShot(xStart, xGoal);
    
    if isempty(path_ideal) || size(path_ideal,1) < 2
        error('无法生成有效的 G_ideal，请检查起止状态设置。');
    end
    
    fprintf('  Path points: %d, length factor: %.3f, feasible: %d\n', ...
        size(path_ideal,1), info.lengthFactor, info.isFeasible);
    
    % 对路径进行插值，生成更密集的路径点（1000个点）
    fprintf('  Interpolating path to 1000 points...\n');
    N_original = size(path_ideal, 1);
    fprintf('  Original path size: [%d, %d]\n', size(path_ideal, 1), size(path_ideal, 2));
    if N_original >= 2
        % 计算原始路径的弧长
        s_original = zeros(N_original, 1);
        for i = 2:N_original
            s_original(i) = s_original(i-1) + norm(path_ideal(i,:) - path_ideal(i-1,:));
        end
        totalLen_original = s_original(end);
        
        % 生成1000个均匀分布的弧长采样点
        N_interp = 1000;
        s_interp = linspace(0, totalLen_original, N_interp)';  % 确保是列向量
        
        % 对x, y, z分别进行样条插值
        x_interp = interp1(s_original, path_ideal(:,1), s_interp, 'spline');
        y_interp = interp1(s_original, path_ideal(:,2), s_interp, 'spline');
        z_interp = interp1(s_original, path_ideal(:,3), s_interp, 'spline');
        
        % 确保是列向量并组合成 [N×3] 矩阵
        path_ideal = [x_interp(:), y_interp(:), z_interp(:)];
        
        fprintf('  Interpolated path: %d points (original: %d points)\n', ...
            size(path_ideal,1), N_original);
        fprintf('  Interpolated path size: [%d, %d]\n', size(path_ideal, 1), size(path_ideal, 2));
        
        % 验证插值结果
        if size(path_ideal, 1) < 2 || size(path_ideal, 2) ~= 3
            error('路径插值失败：size(path_ideal) = [%d, %d]', size(path_ideal, 1), size(path_ideal, 2));
        end
    else
        error('路径点数太少，无法进行插值');
    end
end

%% 计算路径切向方向
fprintf('\n[Step 2] Calculating path tangent directions ...\n');

N_path = size(path_ideal,1);
fprintf('  N_path = %d, path_ideal size: [%d, %d]\n', N_path, size(path_ideal, 1), size(path_ideal, 2));

if N_path < 2
    error('路径点数太少: N_path = %d', N_path);
end

tanVec = zeros(N_path,3);
for i = 1:N_path
    if i == 1
        v = path_ideal(2,:) - path_ideal(1,:);
    elseif i == N_path
        v = path_ideal(N_path,:) - path_ideal(N_path-1,:);
    else
        v = 0.5*(path_ideal(i+1,:) - path_ideal(i-1,:));
    end
    if norm(v) < 1e-6
        tanVec(i,:) = [1,0,0];
    else
        tanVec(i,:) = v / norm(v);
    end
end

%% 设置障碍物（确保轨迹穿过障碍物）
fprintf('\n[Step 3] Setting up obstacle ...\n');

% 优先使用从 result_3_3 加载的障碍物配置
if exist('obstacleBox_from_3_3', 'var') && ~isempty(obstacleBox_from_3_3)
    fprintf('  ✓ Using obstacle configuration from result_3_3\n');
    obstacleCenter = obstacleBox_from_3_3.center;
    obstacleSize   = obstacleBox_from_3_3.size;
    obstacle = struct('center', obstacleCenter, 'size', obstacleSize, 'type', 'box', 'id', 1);
    fprintf('  Obstacle center: [%.1f, %.1f, %.1f] (from result_3_3)\n', ...
        obstacleCenter(1), obstacleCenter(2), obstacleCenter(3));
    fprintf('  Obstacle size: [%.1f, %.1f, %.1f] (from result_3_3)\n', ...
        obstacleSize(1), obstacleSize(2), obstacleSize(3));
else
    % 如果没有加载的障碍物配置，在路径中点附近设置障碍物
    fprintf('  ⚠ obstacleBox not found in result_3_3, generating new obstacle\n');
    midIdx = round(N_path * 0.4);  % 40% 处设置障碍物
    obstacleCenter = path_ideal(midIdx, :);
    obstacleSize   = [120, 120, 150];  % [x, y, z] 尺寸 (m)
    
    obstacle = struct('center', obstacleCenter, 'size', obstacleSize, 'type', 'box', 'id', 1);
    
    fprintf('  Obstacle center: [%.1f, %.1f, %.1f]\n', obstacleCenter(1), obstacleCenter(2), obstacleCenter(3));
    fprintf('  Obstacle size: [%.1f, %.1f, %.1f]\n', obstacleSize(1), obstacleSize(2), obstacleSize(3));
end

%% 选择 P0 点（用于展示）
% 选择三个代表性的 P0 点：
% 1. 远离障碍物（无碰撞）
% 2. 接近障碍物但还没碰撞
% 3. 碰撞点附近

fprintf('\n[Step 4] Selecting representative P0 points ...\n');

% 计算弧长
arcLen = zeros(N_path,1);
for i = 2:N_path
    arcLen(i) = arcLen(i-1) + norm(path_ideal(i,:) - path_ideal(i-1,:));
end
totalLen = arcLen(end);

% P0_1: 起点（用于 Figure 1 和 Figure 2）
P0_idx_1 = 1;
P0_1 = path_ideal(P0_idx_1, :);
d0_1 = tanVec(P0_idx_1, :);

% P0_2: 碰撞点之前一段距离（用于 Figure 3 和 Figure 4）
% 找到与障碍物最近的路径点，然后回退更长距离以便更清楚地展示虚拟视场
distToObstacle = sqrt(sum((path_ideal - obstacleCenter).^2, 2));
[~, closestIdx] = min(distToObstacle);

% 回退 L_fov * 1.5 的距离（300米），让P0_2更远离障碍物以获得更好的视觉效果
targetArcLen = arcLen(closestIdx) - L_fov * 1.2;
if targetArcLen < 0
    targetArcLen = 0;
end
P0_idx_2 = find(arcLen >= targetArcLen, 1, 'first');
if isempty(P0_idx_2)
    P0_idx_2 = 1;
end
P0_2 = path_ideal(P0_idx_2, :);
d0_2 = tanVec(P0_idx_2, :);

fprintf('  P0_1 (no collision): index=%d, pos=[%.1f, %.1f, %.1f]\n', ...
    P0_idx_1, P0_1(1), P0_1(2), P0_1(3));
fprintf('  P0_2 (collision): index=%d, pos=[%.1f, %.1f, %.1f], dist to obstacle=%.1f m\n', ...
    P0_idx_2, P0_2(1), P0_2(2), P0_2(3), distToObstacle(P0_idx_2));

%% 创建碰撞检测器（无障碍物，用于 Figure 1 和 Figure 2）
fprintf('\n[Step 5] Creating collision detectors ...\n');

workspaceBounds = [workspaceX; workspaceY; workspaceZ];

detector_without = GMPCollisionDetector(...
    'obstacles', {}, ...
    'lookAheadDistance', L_fov, ...
    'fovH', alpha_H, ...
    'fovV', alpha_V, ...
    'numRadial', numRadial, ...
    'numAngularH', numAngularH, ...
    'numAngularV', numAngularV, ...
    'workspaceBounds', workspaceBounds, ...
    'voxelSize', voxelSize, ...
    'useVoxelGrid', true, ...
    'verbose', false);

detector_with = GMPCollisionDetector(...
    'obstacles', {obstacle}, ...
    'lookAheadDistance', L_fov, ...
    'fovH', alpha_H, ...
    'fovV', alpha_V, ...
    'numRadial', numRadial, ...
    'numAngularH', numAngularH, ...
    'numAngularV', numAngularV, ...
    'workspaceBounds', workspaceBounds, ...
    'voxelSize', voxelSize, ...
    'useVoxelGrid', true, ...
    'verbose', false);

fprintf('  Detectors created successfully\n');

%% 归一化所有坐标（与3.3节保持一致）
fprintf('\n[Step 6] Normalizing coordinates for visualization ...\n');

% 归一化工作空间范围
workspaceX_norm = workspaceX / L_ref;
workspaceY_norm = workspaceY / L_ref;
workspaceZ_norm = workspaceZ / L_ref;

% 归一化路径
path_ideal_norm = path_ideal / L_ref;

% 归一化起点和终点位置
startPos_norm = startPos / L_ref;
goalPos_norm = goalPos / L_ref;

% 归一化P0点
P0_1_norm = P0_1 / L_ref;
P0_2_norm = P0_2 / L_ref;

% 归一化障碍物
obstacle_norm = obstacle;
obstacle_norm.center = obstacle.center / L_ref;
obstacle_norm.size = obstacle.size / L_ref;

% 归一化FOV参数（L_fov需要归一化）
L_fov_norm = L_fov / L_ref;

% 归一化箭头长度（用于速度方向显示）
arrowLength_norm = 40 / L_ref;  % 与3.3节保持一致

fprintf('  ✓ Normalized workspace: [%.3f, %.3f] x [%.3f, %.3f] x [%.3f, %.3f]\n', ...
    workspaceX_norm(1), workspaceX_norm(2), workspaceY_norm(1), workspaceY_norm(2), ...
    workspaceZ_norm(1), workspaceZ_norm(2));
fprintf('  ✓ Normalized path: %d points\n', size(path_ideal_norm, 1));

%% Figure 1: 虚拟视场（Virtual FOV）的几何定义
fprintf('\n[Step 7] Generating Figure 1: Virtual FOV Definition ...\n');

[hasCollision_1, collisionInfo_1] = detector_without.detectCollision(path_ideal, P0_1, d0_1);

% 手动生成锥体体素用于可视化（使用 markVoxelsForCone 方法）
coneVoxels_1 = detector_without.markVoxelsForCone(P0_1, d0_1);

% 归一化碰撞信息（如果存在）
collisionInfo_1_norm = collisionInfo_1;
if ~isempty(collisionInfo_1.hitPoint)
    collisionInfo_1_norm.hitPoint = collisionInfo_1.hitPoint / L_ref;
end
if isfield(collisionInfo_1, 'pathSegmentInFOV') && ~isempty(collisionInfo_1.pathSegmentInFOV)
    collisionInfo_1_norm.pathSegmentInFOV = collisionInfo_1.pathSegmentInFOV / L_ref;
end

drawFigure1_FOVDefinition(P0_1_norm, d0_1, L_fov_norm, alpha_H, alpha_V, ...
    coneVoxels_1, detector_without.voxelGrid, ...
    workspaceX_norm, workspaceY_norm, workspaceZ_norm, L_ref, figureWidth, figureHeight);

%% Figure 2: 引导形态无碰撞的情况
fprintf('\n[Step 8] Generating Figure 2: No Collision Case ...\n');

% 归一化速度方向（用于箭头显示）
vStartDir = startVel;
vGoalDir = goalVel;

% 使用之前生成的锥体体素
drawFigure2_NoCollision(path_ideal_norm, startPos_norm, goalPos_norm, ...
    vStartDir, vGoalDir, arrowLength_norm, P0_1_norm, d0_1, ...
    collisionInfo_1_norm, coneVoxels_1, detector_without.voxelGrid, ...
    workspaceX_norm, workspaceY_norm, workspaceZ_norm, L_ref, figureWidth, figureHeight);

%% Figure 3: 有碰撞，虚拟视场与方形障碍物的原始轮廓
fprintf('\n[Step 9] Generating Figure 3: Collision Case (FOV + Obstacle) ...\n');

[hasCollision_2, collisionInfo_2] = detector_with.detectCollision(path_ideal, P0_2, d0_2);

% 手动生成锥体体素用于可视化（使用 markVoxelsForCone 方法）
coneVoxels_2 = detector_with.markVoxelsForCone(P0_2, d0_2);

if ~hasCollision_2
    warning('P0_2 未检测到碰撞，请调整 P0_2 的位置');
else
    fprintf('  Collision detected at [%.1f, %.1f, %.1f]\n', ...
        collisionInfo_2.hitPoint(1), collisionInfo_2.hitPoint(2), collisionInfo_2.hitPoint(3));
end

% 归一化碰撞信息
collisionInfo_2_norm = collisionInfo_2;
if ~isempty(collisionInfo_2.hitPoint)
    collisionInfo_2_norm.hitPoint = collisionInfo_2.hitPoint / L_ref;
end
if isfield(collisionInfo_2, 'pathSegmentInFOV') && ~isempty(collisionInfo_2.pathSegmentInFOV)
    collisionInfo_2_norm.pathSegmentInFOV = collisionInfo_2.pathSegmentInFOV / L_ref;
end

drawFigure3_CollisionCase(path_ideal_norm, startPos_norm, goalPos_norm, ...
    vStartDir, vGoalDir, arrowLength_norm, obstacle_norm, ...
    P0_2_norm, d0_2, collisionInfo_2_norm, coneVoxels_2, detector_with.voxelGrid, ...
    workspaceX_norm, workspaceY_norm, workspaceZ_norm, L_ref, figureWidth, figureHeight);

%% Figure 4: 障碍物轮廓投影到垂直于路径在 P_hit 处的平面上
fprintf('\n[Step 10] Generating Figure 4: Contour Projection ...\n');

% 初始化轮廓线变量（确保在作用域内）
contourPoints3D = [];
hitPoint = [];
pathDirAtHit = [];

if hasCollision_2 && ~isempty(collisionInfo_2.hitPoint)
    % 生成轮廓
    if isfield(collisionInfo_2, 'surfaceOverlapVoxels') && ...
            ~isempty(collisionInfo_2.surfaceOverlapVoxels)
        
        hitPoint = collisionInfo_2.hitPoint;
        pathDirAtHit = collisionInfo_2.pathDirAtHit;
        % 仅使用解析法：平面(过P_hit, 法向d_hit) 与 碰撞障碍棱柱 的截交轮廓
        zoneHit = detector_with.zones(collisionInfo_2.zoneId);
        contourPoints3D = computePlanePrismIntersectionContour(zoneHit, hitPoint, pathDirAtHit);
        contourPoints2D = [];
        if ~isempty(contourPoints3D)
            fprintf('  Contour source: analytic plane-prism intersection (%d points)\n', size(contourPoints3D,1));
        end
        
        if ~isempty(contourPoints3D)
            fprintf('  Contour points generated: %d points\n', size(contourPoints3D, 1));
            
            % 归一化轮廓点和碰撞点
            hitPoint_norm = hitPoint / L_ref;
            contourPoints3D_norm = contourPoints3D / L_ref;
            
            drawFigure4_ContourProjection(hitPoint_norm, pathDirAtHit, ...
                contourPoints3D_norm, collisionInfo_2.surfaceOverlapVoxels, ...
                detector_with.voxelGrid, obstacle_norm, L_fov_norm, P0_2_norm, d0_2, ...
                workspaceX_norm, workspaceY_norm, workspaceZ_norm, L_ref, figureWidth, figureHeight);
        else
            error('解析法轮廓提取失败：未生成有效 contourPoints3D。');
        end
    else
        warning('未找到表面重叠体素，无法生成 Figure 4');
    end
else
    warning('未检测到碰撞，无法生成 Figure 4');
end

%% 保存结果供3.5节使用
fprintf('\n[Step 10] Saving results for Show_Steps_3_5.m ...\n');
result_3_4 = struct();

% 保存轮廓线（图4生成的轮廓线，必须存在）
% 注意：contourPoints3D 是有序的轮廓点，按顺序连接形成封闭轮廓线
if ~isempty(contourPoints3D)
    result_3_4.contourPoints3D = contourPoints3D;  % 有序轮廓点，保持顺序
    fprintf('  ✓ Saved contourPoints3D: %d points (ordered, forming closed contour)\n', size(contourPoints3D, 1));
    fprintf('    Contour range: X[%.1f, %.1f], Y[%.1f, %.1f], Z[%.1f, %.1f]\n', ...
        min(contourPoints3D(:,1)), max(contourPoints3D(:,1)), ...
        min(contourPoints3D(:,2)), max(contourPoints3D(:,2)), ...
        min(contourPoints3D(:,3)), max(contourPoints3D(:,3)));
    
    % 验证轮廓点顺序：检查是否形成封闭轮廓（第一个点和最后一个点应该接近）
    if size(contourPoints3D, 1) >= 2
        distFirstLast = norm(contourPoints3D(1, :) - contourPoints3D(end, :));
        if distFirstLast < 1e-3
            fprintf('    ✓ Contour is closed (first and last points are identical)\n');
        else
            fprintf('    ⚠ Contour may not be closed (first-last distance: %.3f m)\n', distFirstLast);
        end
    end
else
    error('contourPoints3D is empty! Cannot save for 3.5. Please ensure Figure 4 was generated successfully.');
end

% 保存完整的碰撞信息（从collisionInfo_2中获取所有字段）
if exist('collisionInfo_2', 'var') && ~isempty(collisionInfo_2)
    % 保存碰撞点（优先使用collisionInfo_2中的，如果没有则使用局部变量hitPoint）
    if isfield(collisionInfo_2, 'hitPoint') && ~isempty(collisionInfo_2.hitPoint)
        result_3_4.hitPoint = collisionInfo_2.hitPoint;
        fprintf('  ✓ Saved hitPoint from collisionInfo_2: [%.1f, %.1f, %.1f]\n', ...
            collisionInfo_2.hitPoint(1), collisionInfo_2.hitPoint(2), collisionInfo_2.hitPoint(3));
    elseif ~isempty(hitPoint)
        result_3_4.hitPoint = hitPoint;
        fprintf('  ✓ Saved hitPoint from local variable: [%.1f, %.1f, %.1f]\n', ...
            hitPoint(1), hitPoint(2), hitPoint(3));
    else
        warning('hitPoint not available from collisionInfo_2 or Figure 4.');
    end
    
    % 保存路径方向（优先使用collisionInfo_2中的）
    if isfield(collisionInfo_2, 'pathDirAtHit') && ~isempty(collisionInfo_2.pathDirAtHit)
        result_3_4.pathDirAtHit = collisionInfo_2.pathDirAtHit;
        fprintf('  ✓ Saved pathDirAtHit from collisionInfo_2: [%.3f, %.3f, %.3f]\n', ...
            collisionInfo_2.pathDirAtHit(1), collisionInfo_2.pathDirAtHit(2), collisionInfo_2.pathDirAtHit(3));
    elseif ~isempty(pathDirAtHit)
        result_3_4.pathDirAtHit = pathDirAtHit;
        fprintf('  ✓ Saved pathDirAtHit from local variable: [%.3f, %.3f, %.3f]\n', ...
            pathDirAtHit(1), pathDirAtHit(2), pathDirAtHit(3));
    else
        warning('pathDirAtHit not available from collisionInfo_2 or Figure 4.');
    end
    
    % 保存zoneId
    if isfield(collisionInfo_2, 'zoneId') && ~isempty(collisionInfo_2.zoneId)
        result_3_4.zoneId = collisionInfo_2.zoneId;
        fprintf('  ✓ Saved zoneId: %d\n', collisionInfo_2.zoneId);
    else
        warning('zoneId not available from collisionInfo_2.');
    end
    
    % 保存FOV内的路径段（如果存在）
    if isfield(collisionInfo_2, 'pathSegmentInFOV') && ~isempty(collisionInfo_2.pathSegmentInFOV)
        result_3_4.pathSegmentInFOV = collisionInfo_2.pathSegmentInFOV;
        fprintf('  ✓ Saved pathSegmentInFOV: %d points\n', size(collisionInfo_2.pathSegmentInFOV, 1));
    end
    
    % 保存表面重叠体素（用于轮廓线生成）
    if isfield(collisionInfo_2, 'surfaceOverlapVoxels') && ~isempty(collisionInfo_2.surfaceOverlapVoxels)
        result_3_4.surfaceOverlapVoxels = collisionInfo_2.surfaceOverlapVoxels;
        fprintf('  ✓ Saved surfaceOverlapVoxels: %d voxels\n', size(collisionInfo_2.surfaceOverlapVoxels, 1));
    end
    
    % 保存重叠体素（备用）
    if isfield(collisionInfo_2, 'overlapVoxels') && ~isempty(collisionInfo_2.overlapVoxels)
        result_3_4.overlapVoxels = collisionInfo_2.overlapVoxels;
        fprintf('  ✓ Saved overlapVoxels: %d voxels\n', size(collisionInfo_2.overlapVoxels, 1));
    end
    
    % 保存完整的collisionInfo结构（作为备份）
    result_3_4.collisionInfo_full = collisionInfo_2;
    fprintf('  ✓ Saved complete collisionInfo structure as backup\n');
else
    error('collisionInfo_2 not available! Cannot save collision information for 3.5.');
end

% 保存引导形态（用于图1显示）
if exist('path_ideal', 'var') && ~isempty(path_ideal)
    result_3_4.path_ideal = path_ideal;
    fprintf('  ✓ Saved path_ideal (guided morphology): %d points\n', size(path_ideal, 1));
end

% 保存P0和d0（用于图1显示当前点和虚拟视场）
if exist('P0_2', 'var') && ~isempty(P0_2)
    result_3_4.P0_contour = P0_2;
    fprintf('  ✓ Saved P0_contour: [%.1f, %.1f, %.1f]\n', P0_2(1), P0_2(2), P0_2(3));
end
if exist('d0_2', 'var') && ~isempty(d0_2)
    result_3_4.d0_contour = d0_2;
    fprintf('  ✓ Saved d0_contour: [%.3f, %.3f, %.3f]\n', d0_2(1), d0_2(2), d0_2(3));
end

% 保存当前点的完整状态（位置+速度，供3.5节使用，避免3.5节自行计算）
if exist('P0_2', 'var') && ~isempty(P0_2) && exist('d0_2', 'var') && ~isempty(d0_2)
    % 计算当前点的速度：使用d0_2的方向和巡航速度大小
    vCruise = planner.cfg.vCruise;
    currentVel = d0_2 * vCruise;
    result_3_4.currentState = [P0_2, currentVel];
    fprintf('  ✓ Saved currentState: pos=[%.1f, %.1f, %.1f], vel=[%.1f, %.1f, %.1f] (vCruise=%.1f m/s)\n', ...
        P0_2(1), P0_2(2), P0_2(3), currentVel(1), currentVel(2), currentVel(3), vCruise);
end

% 保存起点和终点状态（供3.5节使用，确保一致性）
if exist('xStart', 'var') && ~isempty(xStart)
    result_3_4.xStart = xStart;
    fprintf('  ✓ Saved xStart: pos=[%.1f, %.1f, %.1f], vel=[%.1f, %.1f, %.1f]\n', ...
        xStart(1), xStart(2), xStart(3), xStart(4), xStart(5), xStart(6));
end
if exist('xGoal', 'var') && ~isempty(xGoal)
    result_3_4.xGoal = xGoal;
    fprintf('  ✓ Saved xGoal: pos=[%.1f, %.1f, %.1f], vel=[%.1f, %.1f, %.1f]\n', ...
        xGoal(1), xGoal(2), xGoal(3), xGoal(4), xGoal(5), xGoal(6));
end
if exist('startPos', 'var') && ~isempty(startPos)
    result_3_4.startPos = startPos;
end
if exist('goalPos', 'var') && ~isempty(goalPos)
    result_3_4.goalPos = goalPos;
end
if exist('startVel', 'var') && ~isempty(startVel)
    result_3_4.startVel = startVel;
end
if exist('goalVel', 'var') && ~isempty(goalVel)
    result_3_4.goalVel = goalVel;
end

% 保存碰撞点的完整速度（不仅仅是方向，供3.5节使用）
if exist('collisionInfo_2', 'var') && ~isempty(collisionInfo_2) ...
        && isfield(collisionInfo_2, 'hitPoint') && ~isempty(collisionInfo_2.hitPoint) ...
        && isfield(collisionInfo_2, 'pathDirAtHit') && ~isempty(collisionInfo_2.pathDirAtHit) ...
        && exist('P0_2', 'var') && ~isempty(P0_2) && exist('d0_2', 'var') && ~isempty(d0_2)
    % 碰撞点的速度：使用pathDirAtHit的方向和当前点的速度大小
    pathDir = collisionInfo_2.pathDirAtHit;
    pathDir_norm = pathDir / norm(pathDir);
    vCruise = planner.cfg.vCruise;
    hitVelocity = pathDir_norm * vCruise;
    result_3_4.hitVelocity = hitVelocity;
    fprintf('  ✓ Saved hitVelocity: [%.1f, %.1f, %.1f] (from pathDirAtHit + vCruise=%.1f m/s)\n', ...
        hitVelocity(1), hitVelocity(2), hitVelocity(3), vCruise);
end

% 保存FOV参数（用于图1显示虚拟视场）
if exist('L_fov', 'var')
    result_3_4.L_fov = L_fov;
end
if exist('alpha_H', 'var')
    result_3_4.alpha_H = alpha_H;
end
if exist('alpha_V', 'var')
    result_3_4.alpha_V = alpha_V;
end

% 保存障碍物信息（用于一致性检查）
if exist('obstacle', 'var') && ~isempty(obstacle)
    if isfield(obstacle, 'center')
        result_3_4.obstacleCenter = obstacle.center;
    end
    if isfield(obstacle, 'size')
        result_3_4.obstacleSize = obstacle.size;
        end
    end
    
saveFile_3_4 = fullfile(thisDir, 'PaperSec3_4_GeometricConflictDetectionResults.mat');
save(saveFile_3_4, 'result_3_4', '-v7.3');
fprintf('  Saved to: %s\n', saveFile_3_4);

fprintf('\n=== All figures generated successfully ===\n');

%% ================= 辅助函数 =================

function drawFigure1_FOVDefinition(P0_norm, d0, L_norm, alpha_H, alpha_V, ...
    coneVoxels, voxelGrid, workspaceX_norm, workspaceY_norm, workspaceZ_norm, L_ref, figureWidth, figureHeight)
% drawFigure1_FOVDefinition - 绘制虚拟视场（Virtual FOV）的几何定义（归一化坐标）
%
% 输入：
%   P0_norm: [1×3] 当前位置（归一化）
%   d0: [1×3] 当前方向（单位向量）
%   L_norm: Look-ahead distance（归一化）
%   alpha_H: 水平半角
%   alpha_V: 垂直半角
%   coneVoxels: [N×3] 锥体体素索引
%   workspaceX_norm, workspaceY_norm, workspaceZ_norm: 归一化工作空间范围
%   L_ref: 归一化参考长度（用于体素坐标转换）

    figure('Name', 'Figure 1: Virtual FOV Definition', ...
        'NumberTitle', 'off', 'Position', [100, 100, figureWidth, figureHeight]);
    hold on; grid on; axis equal; view(3);
    
    % 绘制 P0 点
    scatter3(P0_norm(1), P0_norm(2), P0_norm(3), 150, [0.8, 0.2, 0.8], 's', 'filled', ...
        'MarkerEdgeColor', [0.6, 0.1, 0.6], 'LineWidth', 2, ...
        'DisplayName', 'P_0 (Current Position)');
    
    % 绘制方向向量 d0
    d0_normalized = d0 / norm(d0);
    arrowLength_norm = L_norm * 0.4;
    quiver3(P0_norm(1), P0_norm(2), P0_norm(3), ...
        d0_normalized(1) * arrowLength_norm, d0_normalized(2) * arrowLength_norm, d0_normalized(3) * arrowLength_norm, ...
        'Color', 'k', 'LineWidth', 1.5, 'MaxHeadSize', 2.0, 'AutoScale', 'off', ...
        'DisplayName', '\bf{d}_0 (Velocity Direction)');
    
    % 绘制视场边线（锥体边界，使用归一化坐标）
    drawFOVBoundary(P0_norm, d0, L_norm, alpha_H, alpha_V);
    
    % 计算局部视图范围（聚焦在FOV附近，让图形看起来更大）
    % 计算FOV的四个角点来确定范围
    d0_normalized = d0 / norm(d0);
    up_world = [0, 0, 1];
    e_z = up_world - dot(up_world, d0_normalized) * d0_normalized;
    if norm(e_z) < 1e-6
        e_z = [1, 0, 0] - dot([1, 0, 0], d0_normalized) * d0_normalized;
    end
    if norm(e_z) < 1e-6
        e_z = [0, 1, 0] - dot([0, 1, 0], d0_normalized) * d0_normalized;
    end
    e_z = e_z / norm(e_z);
    e_y = cross(e_z, d0_normalized);
    e_y = e_y / norm(e_y);
    
    tan_H = tan(alpha_H);
    tan_V = tan(alpha_V);
    
    % 四个角的方向向量
    dir1 = d0_normalized + tan_H * e_y + tan_V * e_z;
    dir2 = d0_normalized - tan_H * e_y + tan_V * e_z;
    dir3 = d0_normalized - tan_H * e_y - tan_V * e_z;
    dir4 = d0_normalized + tan_H * e_y - tan_V * e_z;
    
    % 四个角点
    corner1 = P0_norm + L_norm * (dir1 / norm(dir1));
    corner2 = P0_norm + L_norm * (dir2 / norm(dir2));
    corner3 = P0_norm + L_norm * (dir3 / norm(dir3));
    corner4 = P0_norm + L_norm * (dir4 / norm(dir4));
    
    % 计算所有点的范围（P0和四个角点）
    allPoints = [P0_norm; corner1; corner2; corner3; corner4];
    margin = L_norm * 0.3;  % 添加30%的边距
    
    xMin_local = min(allPoints(:,1)) - margin;
    xMax_local = max(allPoints(:,1)) + margin;
    yMin_local = min(allPoints(:,2)) - margin;
    yMax_local = max(allPoints(:,2)) + margin;
    zMin_local = min(allPoints(:,3)) - margin;
    zMax_local = max(allPoints(:,3)) + margin;
    
    % 绘制工作空间立方体虚线框（与 Figure 2/3 风格一致）
    drawWorkspaceBounds(workspaceX_norm, workspaceY_norm, workspaceZ_norm);
    xlim(workspaceX_norm);
    ylim(workspaceY_norm);
    zlim(workspaceZ_norm);
    
    xlabel('Normalized X', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
    ylabel('Normalized Y', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
    zlabel('Normalized Z', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
    leg = legend('Location', 'eastoutside', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
    leg.AutoUpdate = 'off';
    leg.FontSize = 12;
    leg.FontName = 'Times New Roman';
    leg.FontWeight = 'normal';
    % 标题已移除
    ax = gca;
    ax.FontSize = 12;
    ax.FontName = 'Times New Roman';
    ax.FontWeight = 'normal';
end

function drawFigure2_NoCollision(path_ideal_norm, startPos_norm, goalPos_norm, ...
    vStartDir, vGoalDir, arrowLength_norm, P0_norm, d0, ...
    collisionInfo_norm, coneVoxels, voxelGrid, workspaceX_norm, workspaceY_norm, workspaceZ_norm, L_ref, figureWidth, figureHeight)
% drawFigure2_NoCollision - 绘制引导形态无碰撞的情况（归一化坐标）
% 展示虚拟视场沿引导形态推进的过程

    figure('Name', 'Figure 2: No Collision Case', ...
        'NumberTitle', 'off', 'Position', [100 + figureWidth + 20, 100, figureWidth, figureHeight]);
    hold on; grid on; axis equal; view(3);
    
    % 绘制引导形态（平滑曲线）
    plot3(path_ideal_norm(:,1), path_ideal_norm(:,2), path_ideal_norm(:,3), 'b-', 'LineWidth', 2, ...
        'DisplayName', '\it{G}_{ideal} (Guided Morphology)');
    
    % 绘制起点/终点
    plot3(startPos_norm(1), startPos_norm(2), startPos_norm(3), 'ko', 'MarkerSize', 10, ...
        'MarkerFaceColor', 'g', 'LineWidth', 1.5, 'DisplayName', 'Start');
    plot3(goalPos_norm(1), goalPos_norm(2), goalPos_norm(3), 'ko', 'MarkerSize', 10, ...
        'MarkerFaceColor', 'r', 'LineWidth', 1.5, 'DisplayName', 'Goal');
    
    % 绘制起点和终点的速度方向（使用归一化坐标）
    if norm(vStartDir) > 1e-6
        vStartDir_unit = vStartDir / norm(vStartDir);
        quiver3(startPos_norm(1), startPos_norm(2), startPos_norm(3), ...
            vStartDir_unit(1)*arrowLength_norm, vStartDir_unit(2)*arrowLength_norm, vStartDir_unit(3)*arrowLength_norm, ...
            'Color', [0, 0.6, 0], 'LineWidth', 1.5, 'MaxHeadSize', 1.5, 'AutoScale', 'off', ...
            'HandleVisibility', 'off');
    end
    
    if norm(vGoalDir) > 1e-6
        vGoalDir_unit = vGoalDir / norm(vGoalDir);
        quiver3(goalPos_norm(1), goalPos_norm(2), goalPos_norm(3), ...
            vGoalDir_unit(1)*arrowLength_norm, vGoalDir_unit(2)*arrowLength_norm, vGoalDir_unit(3)*arrowLength_norm, ...
            'Color', [0.8, 0, 0], 'LineWidth', 1.5, 'MaxHeadSize', 1.5, 'AutoScale', 'off', ...
            'HandleVisibility', 'off');
    end
            
    % 沿着路径选取多个P0点进行碰撞检测展示
    N_path = size(path_ideal_norm, 1);
    numFOVs = 5;  % 显示5个虚拟视场（不包含终点，避免超出范围）
    
    % 计算路径弧长（归一化坐标）
    arcLen = zeros(N_path, 1);
    for i = 2:N_path
        arcLen(i) = arcLen(i-1) + norm(path_ideal_norm(i,:) - path_ideal_norm(i-1,:));
    end
    totalLen = arcLen(end);
    
    % 选取P0点（从起点到80%的路径，避免终点）
    maxArcLen = totalLen * 0.8;  % 只取到路径的80%
    P0_indices = [];
    for k = 1:numFOVs
        targetLen = (k-1) / (numFOVs-1) * maxArcLen;
        idx = find(arcLen >= targetLen, 1, 'first');
        if isempty(idx)
            idx = 1;
        end
        P0_indices = [P0_indices; idx]; %#ok<AGROW>
    end
    P0_indices = unique(P0_indices);  % 去重
    
    % 计算每个P0点的切向方向
    L_fov_norm = 200 / L_ref;  % 归一化FOV距离
    alpha_H = 25 * pi/180;
    alpha_V = 20 * pi/180;
    
    fprintf('  [Figure 2] Drawing %d FOVs along the path (no collision)\n', numel(P0_indices));
    
    for k = 1:numel(P0_indices)
        idx = P0_indices(k);
        P0_k_norm = path_ideal_norm(idx, :);
        
        % 计算切向方向
        if idx == 1
            d0_k = path_ideal_norm(2,:) - path_ideal_norm(1,:);
        elseif idx == N_path
            d0_k = path_ideal_norm(N_path,:) - path_ideal_norm(N_path-1,:);
        else
            d0_k = 0.5*(path_ideal_norm(idx+1,:) - path_ideal_norm(idx-1,:));
        end
        d0_k = d0_k / norm(d0_k);
        
        % 绘制P0点
        if k == 1
            scatter3(P0_k_norm(1), P0_k_norm(2), P0_k_norm(3), 80, [0.8, 0.2, 0.8], 's', 'filled', ...
                'MarkerEdgeColor', [0.6, 0.1, 0.6], 'LineWidth', 1.5, ...
                'DisplayName', 'P_0 (Detection Points)');
        else
            scatter3(P0_k_norm(1), P0_k_norm(2), P0_k_norm(3), 80, [0.8, 0.2, 0.8], 's', 'filled', ...
                'MarkerEdgeColor', [0.6, 0.1, 0.6], 'LineWidth', 1.5, ...
                'HandleVisibility', 'off');
        end
        
        % 绘制虚拟视场边界（蓝色，透明度递减以区分前后，使用归一化坐标）
        alpha_fov = 0.15 - (k-1) * 0.02;  % 透明度递减
        if k == 1
            drawFOVBoundaryWithAlpha(P0_k_norm, d0_k, L_fov_norm, alpha_H, alpha_V, [0.0, 0.5, 1.0], alpha_fov, true);
        else
            drawFOVBoundaryWithAlpha(P0_k_norm, d0_k, L_fov_norm, alpha_H, alpha_V, [0.0, 0.5, 1.0], alpha_fov, false);
        end
    end
    
    % 绘制工作空间立方体（与 3.3 节风格一致，使用归一化坐标）
    drawWorkspaceBounds(workspaceX_norm, workspaceY_norm, workspaceZ_norm);
    xlim(workspaceX_norm); ylim(workspaceY_norm); zlim(workspaceZ_norm);
    xlabel('Normalized X', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
    ylabel('Normalized Y', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
    zlabel('Normalized Z', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
    leg = legend('Location', 'eastoutside', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
    leg.AutoUpdate = 'off';
    leg.FontSize = 12;
    leg.FontName = 'Times New Roman';
    leg.FontWeight = 'normal';
    % 标题已移除
    ax = gca;
    ax.FontSize = 12;
    ax.FontName = 'Times New Roman';
    ax.FontWeight = 'normal';
end

function drawFigure3_CollisionCase(path_ideal_norm, startPos_norm, goalPos_norm, ...
    vStartDir, vGoalDir, arrowLength_norm, obstacle_norm, ...
    P0_norm, d0, collisionInfo_norm, coneVoxels, voxelGrid, workspaceX_norm, workspaceY_norm, workspaceZ_norm, L_ref, figureWidth, figureHeight)
% drawFigure3_CollisionCase - 绘制有碰撞的情况（FOV + 路径段 + 障碍物，归一化坐标）

    figure('Name', 'Figure 3: Collision Case (FOV + Obstacle)', ...
        'NumberTitle', 'off', 'Position', [100 + 2*(figureWidth + 20), 100, figureWidth, figureHeight]);
    hold on; grid on; axis equal; view(3);
    
    % 绘制引导形态
    plot3(path_ideal_norm(:,1), path_ideal_norm(:,2), path_ideal_norm(:,3), 'b-', 'LineWidth', 2, ...
        'DisplayName', '\it{G}_{ideal}');
    
    % 绘制起点/终点
    plot3(startPos_norm(1), startPos_norm(2), startPos_norm(3), 'ko', 'MarkerSize', 10, ...
        'MarkerFaceColor', 'g', 'LineWidth', 1.5, 'DisplayName', 'Start');
    plot3(goalPos_norm(1), goalPos_norm(2), goalPos_norm(3), 'ko', 'MarkerSize', 10, ...
        'MarkerFaceColor', 'r', 'LineWidth', 1.5, 'DisplayName', 'Goal');
    
    % 绘制起点和终点的速度方向（使用归一化坐标）
    if norm(vStartDir) > 1e-6
        vStartDir_unit = vStartDir / norm(vStartDir);
        quiver3(startPos_norm(1), startPos_norm(2), startPos_norm(3), ...
            vStartDir_unit(1)*arrowLength_norm, vStartDir_unit(2)*arrowLength_norm, vStartDir_unit(3)*arrowLength_norm, ...
            'Color', [0, 0.6, 0], 'LineWidth', 1.5, 'MaxHeadSize', 1.5, 'AutoScale', 'off', ...
            'HandleVisibility', 'off');
    end
    
    if norm(vGoalDir) > 1e-6
        vGoalDir_unit = vGoalDir / norm(vGoalDir);
        quiver3(goalPos_norm(1), goalPos_norm(2), goalPos_norm(3), ...
            vGoalDir_unit(1)*arrowLength_norm, vGoalDir_unit(2)*arrowLength_norm, vGoalDir_unit(3)*arrowLength_norm, ...
            'Color', [0.8, 0, 0], 'LineWidth', 1.5, 'MaxHeadSize', 1.5, 'AutoScale', 'off', ...
            'HandleVisibility', 'off');
    end
            
    % 绘制障碍物（归一化坐标）
    drawBox3D(obstacle_norm.center, obstacle_norm.size, [0.9, 0.4, 0.4], 0.4);
    
    % 绘制 P0 点
    scatter3(P0_norm(1), P0_norm(2), P0_norm(3), 120, [0.8, 0.2, 0.8], 's', 'filled', ...
        'MarkerEdgeColor', [0.6, 0.1, 0.6], 'LineWidth', 2, ...
        'DisplayName', 'P_0');
    
    % 绘制虚拟视场边界（使用归一化坐标）
    L_fov_norm = 200 / L_ref;  % 归一化FOV距离
    alpha_H = 25 * pi/180;
    alpha_V = 20 * pi/180;
    drawFOVBoundaryCollision(P0_norm, d0, L_fov_norm, alpha_H, alpha_V);
    
    % 提取并高亮 FOV 内的路径段（绿色加粗，归一化坐标）
    if isfield(collisionInfo_norm, 'pathSegmentInFOV') && ~isempty(collisionInfo_norm.pathSegmentInFOV)
        pathSegInFOV_norm = collisionInfo_norm.pathSegmentInFOV;
        plot3(pathSegInFOV_norm(:,1), pathSegInFOV_norm(:,2), pathSegInFOV_norm(:,3), ...
            'g-', 'LineWidth', 2.5, 'DisplayName', '\it{G}_{FOV}');
    end
    
    % 绘制碰撞点（归一化坐标）
    if ~isempty(collisionInfo_norm.hitPoint)
        scatter3(collisionInfo_norm.hitPoint(1), collisionInfo_norm.hitPoint(2), collisionInfo_norm.hitPoint(3), ...
            150, [1.0, 0.0, 0.0], 'p', 'filled', ...
            'MarkerEdgeColor', [0.6, 0.0, 0.0], 'LineWidth', 2, ...
            'DisplayName', 'P_{hit}');
    end
    
    % 绘制工作空间立方体（与 3.3 节风格一致，归一化坐标）
    drawWorkspaceBounds(workspaceX_norm, workspaceY_norm, workspaceZ_norm);
    xlim(workspaceX_norm); ylim(workspaceY_norm); zlim(workspaceZ_norm);
    xlabel('Normalized X', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
    ylabel('Normalized Y', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
    zlabel('Normalized Z', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
    leg = legend('Location', 'eastoutside', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
    leg.AutoUpdate = 'off';
    leg.FontSize = 12;
    leg.FontName = 'Times New Roman';
    leg.FontWeight = 'normal';
    % 标题已移除
    ax = gca;
    ax.FontSize = 12;
    ax.FontName = 'Times New Roman';
    ax.FontWeight = 'normal';
end

function drawFigure4_ContourProjection(hitPoint_norm, pathDirAtHit, contourPoints3D_norm, ...
    surfaceOverlapVoxels, voxelGrid, obstacle_norm, L_fov_norm, P0_norm, d0, ...
    workspaceX_norm, workspaceY_norm, workspaceZ_norm, L_ref, figureWidth, figureHeight)
% drawFigure4_ContourProjection - 绘制障碍物轮廓投影（归一化坐标）
% 新增：可视化虚拟视场和障碍物相交的原始轮廓

    figure('Name', 'Figure 4: Contour Projection', ...
        'NumberTitle', 'off', 'Position', [100 + 3*(figureWidth + 20), 100, figureWidth, figureHeight]);
    hold on; grid on; axis equal; view(3);
    
    % 绘制障碍物（半透明，原始轮廓，归一化坐标）
    drawBox3D(obstacle_norm.center, obstacle_norm.size, [0.9, 0.4, 0.4], 0.3);
    
    % 绘制障碍物的边框（原始轮廓，加粗显示，归一化坐标）
    drawBox3DEdges(obstacle_norm.center, obstacle_norm.size, [0.8, 0.2, 0.2], 2.0);
    
    % 绘制虚拟视场（半透明蓝色，归一化坐标）
    alpha_H = 25 * pi/180;
    alpha_V = 20 * pi/180;
    drawFOVBoundaryWithAlpha(P0_norm, d0, L_fov_norm, alpha_H, alpha_V, [0.0, 0.5, 1.0], 0.12, true);
    
    % 绘制 P0 点（当前点）
    scatter3(P0_norm(1), P0_norm(2), P0_norm(3), 120, [0.8, 0.2, 0.8], 's', 'filled', ...
        'MarkerEdgeColor', [0.6, 0.1, 0.6], 'LineWidth', 2, ...
        'DisplayName', 'P_0');
    
    % 绘制碰撞点
    scatter3(hitPoint_norm(1), hitPoint_norm(2), hitPoint_norm(3), 150, [1.0, 0.0, 0.0], 'p', 'filled', ...
        'MarkerEdgeColor', [0.6, 0.0, 0.0], 'LineWidth', 2, ...
        'DisplayName', 'P_{hit}');
    
    % 绘制路径方向向量（归一化坐标）
    arrowLength_norm = L_fov_norm * 0.2;
    n = pathDirAtHit / norm(pathDirAtHit);
    quiver3(hitPoint_norm(1), hitPoint_norm(2), hitPoint_norm(3), ...
        n(1) * arrowLength_norm, n(2) * arrowLength_norm, n(3) * arrowLength_norm, ...
        'Color', 'k', 'LineWidth', 1.5, 'MaxHeadSize', 1.5, 'AutoScale', 'off', ...
        'DisplayName', 'Path Direction');
    
    % 绘制投影平面（半透明平面，归一化坐标）
    % 构建平面坐标系
    up_world = [0, 0, 1];
    e_x = up_world - dot(up_world, n) * n;
    if norm(e_x) < 1e-6
        e_x = [1, 0, 0] - dot([1, 0, 0], n) * n;
    end
    if norm(e_x) < 1e-6
        e_x = [0, 1, 0] - dot([0, 1, 0], n) * n;
    end
    e_x = e_x / norm(e_x);
    e_y = cross(n, e_x);
    e_y = e_y / norm(e_y);
    
    % 计算投影平面的范围（归一化坐标）
    if ~isempty(contourPoints3D_norm)
        % 将轮廓点投影到2D平面坐标系
        contour2D = zeros(size(contourPoints3D_norm, 1), 2);
        for i = 1:size(contourPoints3D_norm, 1)
            rel = contourPoints3D_norm(i, :) - hitPoint_norm;
            contour2D(i, 1) = dot(rel, e_x);
            contour2D(i, 2) = dot(rel, e_y);
        end
        
        xRange = [min(contour2D(:,1)), max(contour2D(:,1))];
        yRange = [min(contour2D(:,2)), max(contour2D(:,2))];
        margin = max(diff(xRange), diff(yRange)) * 0.3;
        if margin < 0.02  % 归一化后的margin阈值（相当于20m/L_ref）
            margin = 0.05;  % 归一化后的默认margin（相当于50m/L_ref）
        end
        
        xRange = xRange + [-margin, margin];
        yRange = yRange + [-margin, margin];
        
        % 创建平面网格
        xPlane = linspace(xRange(1), xRange(2), 15);
        yPlane = linspace(yRange(1), yRange(2), 15);
        [X, Y] = meshgrid(xPlane, yPlane);
        
        % 将2D网格转换为3D点（归一化坐标）
        planePts = zeros([size(X), 3]);
        for i = 1:size(X, 1)
            for j = 1:size(X, 2)
                point3D = hitPoint_norm + X(i,j) * e_x + Y(i,j) * e_y;
                planePts(i, j, :) = point3D;
            end
        end
        
        % 绘制半透明平面
        surf(planePts(:,:,1), planePts(:,:,2), planePts(:,:,3), ...
            'FaceColor', [0.8, 0.8, 0.9], 'FaceAlpha', 0.3, ...
            'EdgeColor', 'none', 'HandleVisibility', 'off');
    end
    
    % 绘制轮廓线（3D空间中的位置，归一化坐标）
    if ~isempty(contourPoints3D_norm) && size(contourPoints3D_norm, 1) >= 2
        % 确保轮廓线是封闭的
        if norm(contourPoints3D_norm(1,:) - contourPoints3D_norm(end,:)) > 1e-6
            contourPoints3D_norm = [contourPoints3D_norm; contourPoints3D_norm(1, :)];
        end
        
        % 绘制轮廓线
        plot3(contourPoints3D_norm(:,1), contourPoints3D_norm(:,2), contourPoints3D_norm(:,3), ...
            '-', 'Color', [1.0, 0.5, 0.0], 'LineWidth', 2.5, ...
            'DisplayName', '\it{C}_{contour}');
        
        % 绘制轮廓点
        scatter3(contourPoints3D_norm(1:end-1,1), contourPoints3D_norm(1:end-1,2), ...
            contourPoints3D_norm(1:end-1,3), 60, [1.0, 0.5, 0.0], 'filled', ...
            'MarkerEdgeColor', [0.8, 0.3, 0.0], 'LineWidth', 1.5, ...
            'DisplayName', 'Contour Points');
    end
    
    % 计算局部视图范围（聚焦在障碍物、轮廓和FOV附近，让图形看起来更大）
    % 收集所有关键点：障碍物顶点、轮廓点、P0、hitPoint、FOV角点
    allPoints_local = [];
    
    % 障碍物顶点
    obs_center = obstacle_norm.center;
    obs_size = obstacle_norm.size;
    obs_vertices = [
        obs_center(1) - obs_size(1)/2, obs_center(2) - obs_size(2)/2, obs_center(3) - obs_size(3)/2;
        obs_center(1) + obs_size(1)/2, obs_center(2) - obs_size(2)/2, obs_center(3) - obs_size(3)/2;
        obs_center(1) + obs_size(1)/2, obs_center(2) + obs_size(2)/2, obs_center(3) - obs_size(3)/2;
        obs_center(1) - obs_size(1)/2, obs_center(2) + obs_size(2)/2, obs_center(3) - obs_size(3)/2;
        obs_center(1) - obs_size(1)/2, obs_center(2) - obs_size(2)/2, obs_center(3) + obs_size(3)/2;
        obs_center(1) + obs_size(1)/2, obs_center(2) - obs_size(2)/2, obs_center(3) + obs_size(3)/2;
        obs_center(1) + obs_size(1)/2, obs_center(2) + obs_size(2)/2, obs_center(3) + obs_size(3)/2;
        obs_center(1) - obs_size(1)/2, obs_center(2) + obs_size(2)/2, obs_center(3) + obs_size(3)/2;
    ];
    allPoints_local = [allPoints_local; obs_vertices];
    
    % 轮廓点
    if ~isempty(contourPoints3D_norm)
        allPoints_local = [allPoints_local; contourPoints3D_norm];
    end
    
    % P0和hitPoint
    allPoints_local = [allPoints_local; P0_norm; hitPoint_norm];
    
    % FOV的四个角点
    d0_normalized = d0 / norm(d0);
    up_world = [0, 0, 1];
    e_z = up_world - dot(up_world, d0_normalized) * d0_normalized;
    if norm(e_z) < 1e-6
        e_z = [1, 0, 0] - dot([1, 0, 0], d0_normalized) * d0_normalized;
    end
    if norm(e_z) < 1e-6
        e_z = [0, 1, 0] - dot([0, 1, 0], d0_normalized) * d0_normalized;
    end
    e_z = e_z / norm(e_z);
    e_y = cross(e_z, d0_normalized);
    e_y = e_y / norm(e_y);
    
    tan_H = tan(alpha_H);
    tan_V = tan(alpha_V);
    
    dir1 = d0_normalized + tan_H * e_y + tan_V * e_z;
    dir2 = d0_normalized - tan_H * e_y + tan_V * e_z;
    dir3 = d0_normalized - tan_H * e_y - tan_V * e_z;
    dir4 = d0_normalized + tan_H * e_y - tan_V * e_z;
    
    fov_corner1 = P0_norm + L_fov_norm * (dir1 / norm(dir1));
    fov_corner2 = P0_norm + L_fov_norm * (dir2 / norm(dir2));
    fov_corner3 = P0_norm + L_fov_norm * (dir3 / norm(dir3));
    fov_corner4 = P0_norm + L_fov_norm * (dir4 / norm(dir4));
    allPoints_local = [allPoints_local; fov_corner1; fov_corner2; fov_corner3; fov_corner4];
    
    % 计算范围并添加边距
    margin = L_fov_norm * 0.2;  % 20%的边距
    
    xMin_local = min(allPoints_local(:,1)) - margin;
    xMax_local = max(allPoints_local(:,1)) + margin;
    yMin_local = min(allPoints_local(:,2)) - margin;
    yMax_local = max(allPoints_local(:,2)) + margin;
    zMin_local = min(allPoints_local(:,3)) - margin;
    zMax_local = max(allPoints_local(:,3)) + margin;
    
    % 绘制工作空间立方体虚线框（与 Figure 2/3 风格一致）
    drawWorkspaceBounds(workspaceX_norm, workspaceY_norm, workspaceZ_norm);
    xlim(workspaceX_norm);
    ylim(workspaceY_norm);
    zlim(workspaceZ_norm);
    
    xlabel('Normalized X', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
    ylabel('Normalized Y', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
    zlabel('Normalized Z', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
    leg = legend('Location', 'eastoutside', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
    leg.AutoUpdate = 'off';
    leg.FontSize = 12;
    leg.FontName = 'Times New Roman';
    leg.FontWeight = 'normal';
    % 标题已移除
    ax = gca;
    ax.FontSize = 12;
    ax.FontName = 'Times New Roman';
    ax.FontWeight = 'normal';
end

function drawBox3D(center, sizeVec, faceColor, faceAlpha)
% drawBox3D - 绘制长方体

    cx = center(1); cy = center(2); cz = center(3);
    lx = sizeVec(1); ly = sizeVec(2); lz = sizeVec(3);

    % 八个顶点
    x = [cx - lx/2, cx + lx/2];
    y = [cy - ly/2, cy + ly/2];
    z = [cz - lz/2, cz + lz/2];

    [X, Y, Z] = ndgrid(x, y, z);
    pts = [X(:), Y(:), Z(:)];

    % 每个面由 4 个顶点构成
    faces = [1 3 7 5; 2 4 8 6; 1 2 6 5; 3 4 8 7; 1 2 4 3; 5 6 8 7];

    patch('Vertices', pts, 'Faces', faces, ...
        'FaceColor', faceColor, 'FaceAlpha', faceAlpha, ...
        'EdgeColor', [0.6 0.2 0.2], 'LineWidth', 1.5, ...
        'DisplayName', 'Obstacle');
end

function drawVoxelGridBlocks(voxelIndices, voxelGrid, color, alpha, varargin)
% drawVoxelGridBlocks - 绘制体素网格块

    if isempty(voxelIndices) || isempty(voxelGrid)
        return;
    end
    
    vs = voxelGrid.voxelSize;
    x0 = voxelGrid.xMin;
    y0 = voxelGrid.yMin;
    z0 = voxelGrid.zMin;
    
    % 解析varargin参数
    displayName = '';
    handleVisibility = 'off';
    for i = 1:2:length(varargin)
        if strcmpi(varargin{i}, 'DisplayName')
            displayName = varargin{i+1};
            handleVisibility = 'on';
        end
    end
    
    % 将所有体素索引转换为3D坐标（体素中心点）
    centers = [x0 + (voxelIndices(:,1) - 0.5) * vs, ...
               y0 + (voxelIndices(:,2) - 0.5) * vs, ...
               z0 + (voxelIndices(:,3) - 0.5) * vs];
    
    % 使用scatter3绘制
    markerSize = min(8, min(100, vs * 50));
    
    if ~isempty(displayName)
        scatter3(centers(:,1), centers(:,2), centers(:,3), markerSize, ...
            color, 'filled', ...
            'MarkerFaceAlpha', alpha, ...
            'MarkerEdgeColor', color*0.7, ...
            'LineWidth', 0.5, ...
            'DisplayName', displayName, ...
            'HandleVisibility', handleVisibility);
    else
        scatter3(centers(:,1), centers(:,2), centers(:,3), markerSize, ...
            color, 'filled', ...
            'MarkerFaceAlpha', alpha, ...
            'MarkerEdgeColor', color*0.7, ...
            'LineWidth', 0.5, ...
            'HandleVisibility', 'off');
    end
end

function drawFOVBoundary(P0, d0, L, alpha_H, alpha_V)
% drawFOVBoundary - 绘制视场边界线（球面矩形）
%
% 输入：
%   P0: [1×3] 视场顶点
%   d0: [1×3] 视场轴向方向
%   L: Look-ahead distance
%   alpha_H: 水平半角 (rad)
%   alpha_V: 垂直半角 (rad)
%
% 注意：边界面是球面的一部分！
%       边界面上每一点满足 ||Q - P0|| = L

    % 调试输出（L现在是归一化值）
    % fprintf('    [drawFOVBoundary] L_norm=%.4f, alpha_H=%.1f°, alpha_V=%.1f°\n', ...
    %     L, alpha_H*180/pi, alpha_V*180/pi);

    % 构建局部坐标系
    e_x = d0(:)' / norm(d0);  % 轴向（前向）
    
    % 构建垂直于e_x的两个正交基向量
    up_world = [0, 0, 1];
    e_z = up_world - dot(up_world, e_x) * e_x;
    if norm(e_z) < 1e-6
        e_z = [1, 0, 0] - dot([1, 0, 0], e_x) * e_x;
    end
    if norm(e_z) < 1e-6
        e_z = [0, 1, 0] - dot([0, 1, 0], e_x) * e_x;
    end
    e_z = e_z / norm(e_z);
    e_y = cross(e_z, e_x);
    e_y = e_y / norm(e_y);
    
    tan_H = tan(alpha_H);
    tan_V = tan(alpha_V);
    
    % 四个角的方向向量
    dir1 = e_x + tan_H * e_y + tan_V * e_z;   % 右上 (+H, +V)
    dir2 = e_x - tan_H * e_y + tan_V * e_z;   % 左上 (-H, +V)
    dir3 = e_x - tan_H * e_y - tan_V * e_z;   % 左下 (-H, -V)
    dir4 = e_x + tan_H * e_y - tan_V * e_z;   % 右下 (+H, -V)
    
    % 归一化并乘以L，得到四个角点
    corner1 = P0 + L * (dir1 / norm(dir1));
    corner2 = P0 + L * (dir2 / norm(dir2));
    corner3 = P0 + L * (dir3 / norm(dir3));
    corner4 = P0 + L * (dir4 / norm(dir4));
    
    edgeColor = [0.0, 0.5, 1.0];  % 亮蓝色
    lineWidth = 2.0;  % 与3.3节保持一致
    
    % 先绘制半透明球冠表面
    drawSphericalCap(P0, e_x, e_y, e_z, L, alpha_H, alpha_V, edgeColor);
    
    % 绘制四个侧面（从P0到球面弧线的三角形面）
    drawSideFaces(P0, corner1, corner2, corner3, corner4, L, edgeColor);
    
    % 绘制四条球面弧线（连接四个角点）
    % 上边：corner1 -> corner2 (固定 θ_V = +α_V)
    arc_top = drawSphericalArc(P0, corner1, corner2, L, 30);
    plot3(arc_top(:,1), arc_top(:,2), arc_top(:,3), ...
        '-', 'Color', edgeColor, 'LineWidth', lineWidth, 'DisplayName', 'FOV Boundary');
    
    % 左边：corner2 -> corner3 (固定 θ_H = -α_H)
    arc_left = drawSphericalArc(P0, corner2, corner3, L, 30);
    plot3(arc_left(:,1), arc_left(:,2), arc_left(:,3), ...
        '-', 'Color', edgeColor, 'LineWidth', lineWidth, 'HandleVisibility', 'off');
    
    % 下边：corner3 -> corner4 (固定 θ_V = -α_V)
    arc_bottom = drawSphericalArc(P0, corner3, corner4, L, 30);
    plot3(arc_bottom(:,1), arc_bottom(:,2), arc_bottom(:,3), ...
        '-', 'Color', edgeColor, 'LineWidth', lineWidth, 'HandleVisibility', 'off');
    
    % 右边：corner4 -> corner1 (固定 θ_H = +α_H)
    arc_right = drawSphericalArc(P0, corner4, corner1, L, 30);
    plot3(arc_right(:,1), arc_right(:,2), arc_right(:,3), ...
        '-', 'Color', edgeColor, 'LineWidth', lineWidth, 'HandleVisibility', 'off');
    
    % 绘制从P0到四个角点的棱线（长度都是L）
    plot3([P0(1), corner1(1)], [P0(2), corner1(2)], [P0(3), corner1(3)], ...
        '-', 'Color', edgeColor, 'LineWidth', 2.0, 'HandleVisibility', 'off');
    plot3([P0(1), corner2(1)], [P0(2), corner2(2)], [P0(3), corner2(3)], ...
        '-', 'Color', edgeColor, 'LineWidth', 2.0, 'HandleVisibility', 'off');
    plot3([P0(1), corner3(1)], [P0(2), corner3(2)], [P0(3), corner3(3)], ...
        '-', 'Color', edgeColor, 'LineWidth', 2.0, 'HandleVisibility', 'off');
    plot3([P0(1), corner4(1)], [P0(2), corner4(2)], [P0(3), corner4(3)], ...
        '-', 'Color', edgeColor, 'LineWidth', 2.0, 'HandleVisibility', 'off');
end

function arcPoints = drawSphericalArc(center, p1, p2, radius, numPoints)
% drawSphericalArc - 在球面上绘制连接两点的弧线
%
% 输入：
%   center: [1×3] 球心
%   p1, p2: [1×3] 弧的两个端点（在球面上）
%   radius: 球半径
%   numPoints: 弧线采样点数
%
% 输出：
%   arcPoints: [numPoints×3] 弧线上的点

    % 将端点转换为相对于球心的向量
    v1 = (p1 - center) / norm(p1 - center);
    v2 = (p2 - center) / norm(p2 - center);
    
    % 计算两向量之间的夹角
    cosTheta = dot(v1, v2);
    cosTheta = max(-1, min(1, cosTheta));  % 防止数值误差
    theta = acos(cosTheta);
    
    % 使用球面线性插值 (Slerp)
    arcPoints = zeros(numPoints, 3);
    t = linspace(0, 1, numPoints);
    
    for i = 1:numPoints
        if theta < 1e-6
            % 两点非常接近，直接线性插值
            v = (1 - t(i)) * v1 + t(i) * v2;
        else
            % Slerp公式
            v = (sin((1-t(i))*theta) / sin(theta)) * v1 + (sin(t(i)*theta) / sin(theta)) * v2;
        end
        % 归一化并乘以半径
        v = v / norm(v);
        arcPoints(i, :) = center + radius * v;
    end
end

function drawSphericalCap(P0, e_x, e_y, e_z, L, alpha_H, alpha_V, edgeColor)
% drawSphericalCap - 绘制球冠表面（半透明填充）
%
% 输入：
%   P0: [1×3] 球心
%   e_x, e_y, e_z: 局部坐标系的三个基向量
%   L: 球半径
%   alpha_H, alpha_V: 水平和垂直半角
%   edgeColor: 边界颜色

    % 生成球冠表面的网格点
    numH = 20;  % 水平方向采样数
    numV = 20;  % 垂直方向采样数
    
    % 角度范围
    theta_H = linspace(-alpha_H, alpha_H, numH);
    theta_V = linspace(-alpha_V, alpha_V, numV);
    
    % 创建网格
    [TH, TV] = meshgrid(theta_H, theta_V);
    
    % 计算球面上的点
    X = zeros(size(TH));
    Y = zeros(size(TH));
    Z = zeros(size(TH));
    
    for i = 1:numel(TH)
        % 方向向量
        dir = e_x + tan(TH(i)) * e_y + tan(TV(i)) * e_z;
        dir = dir / norm(dir);
        
        % 球面点
        pt = P0 + L * dir;
        X(i) = pt(1);
        Y(i) = pt(2);
        Z(i) = pt(3);
    end
    
    % 绘制半透明球冠表面
    surf(X, Y, Z, 'FaceColor', edgeColor, 'FaceAlpha', 0.15, ...
        'EdgeColor', 'none', 'HandleVisibility', 'off');
end

function drawSideFaces(P0, corner1, corner2, corner3, corner4, L, edgeColor)
% drawSideFaces - 绘制四个侧面（从P0到球面弧线）
%
% 输入：
%   P0: [1×3] 锥体顶点
%   corner1-4: [1×3] 四个角点
%   L: 球半径
%   edgeColor: 边界颜色

    % 上侧面：P0 -> corner1 -> arc_top -> corner2 -> P0
    arc_top = drawSphericalArc(P0, corner1, corner2, L, 15);
    fill3([P0(1); arc_top(:,1); P0(1)], ...
          [P0(2); arc_top(:,2); P0(2)], ...
          [P0(3); arc_top(:,3); P0(3)], ...
          edgeColor, 'FaceAlpha', 0.1, 'EdgeColor', 'none', 'HandleVisibility', 'off');
    
    % 左侧面：P0 -> corner2 -> arc_left -> corner3 -> P0
    arc_left = drawSphericalArc(P0, corner2, corner3, L, 15);
    fill3([P0(1); arc_left(:,1); P0(1)], ...
          [P0(2); arc_left(:,2); P0(2)], ...
          [P0(3); arc_left(:,3); P0(3)], ...
          edgeColor, 'FaceAlpha', 0.1, 'EdgeColor', 'none', 'HandleVisibility', 'off');
    
    % 下侧面：P0 -> corner3 -> arc_bottom -> corner4 -> P0
    arc_bottom = drawSphericalArc(P0, corner3, corner4, L, 15);
    fill3([P0(1); arc_bottom(:,1); P0(1)], ...
          [P0(2); arc_bottom(:,2); P0(2)], ...
          [P0(3); arc_bottom(:,3); P0(3)], ...
          edgeColor, 'FaceAlpha', 0.1, 'EdgeColor', 'none', 'HandleVisibility', 'off');
    
    % 右侧面：P0 -> corner4 -> arc_right -> corner1 -> P0
    arc_right = drawSphericalArc(P0, corner4, corner1, L, 15);
    fill3([P0(1); arc_right(:,1); P0(1)], ...
          [P0(2); arc_right(:,2); P0(2)], ...
          [P0(3); arc_right(:,3); P0(3)], ...
          edgeColor, 'FaceAlpha', 0.1, 'EdgeColor', 'none', 'HandleVisibility', 'off');
end

function drawFOVBoundaryCollision(P0, d0, L, alpha_H, alpha_V)
% drawFOVBoundaryCollision - 绘制视场边界线（红色，表示碰撞）
%
% 输入：
%   P0: [1×3] 视场顶点
%   d0: [1×3] 视场轴向方向
%   L: Look-ahead distance
%   alpha_H: 水平半角 (rad)
%   alpha_V: 垂直半角 (rad)

    % 构建局部坐标系
    e_x = d0(:)' / norm(d0);  % 轴向（前向）
    
    % 构建垂直于e_x的两个正交基向量
    up_world = [0, 0, 1];
    e_z = up_world - dot(up_world, e_x) * e_x;
    if norm(e_z) < 1e-6
        e_z = [1, 0, 0] - dot([1, 0, 0], e_x) * e_x;
    end
    if norm(e_z) < 1e-6
        e_z = [0, 1, 0] - dot([0, 1, 0], e_x) * e_x;
    end
    e_z = e_z / norm(e_z);
    e_y = cross(e_z, e_x);
    e_y = e_y / norm(e_y);
    
    tan_H = tan(alpha_H);
    tan_V = tan(alpha_V);
    
    % 四个角的方向向量
    dir1 = e_x + tan_H * e_y + tan_V * e_z;   % 右上 (+H, +V)
    dir2 = e_x - tan_H * e_y + tan_V * e_z;   % 左上 (-H, +V)
    dir3 = e_x - tan_H * e_y - tan_V * e_z;   % 左下 (-H, -V)
    dir4 = e_x + tan_H * e_y - tan_V * e_z;   % 右下 (+H, -V)
    
    % 归一化并乘以L，得到四个角点
    corner1 = P0 + L * (dir1 / norm(dir1));
    corner2 = P0 + L * (dir2 / norm(dir2));
    corner3 = P0 + L * (dir3 / norm(dir3));
    corner4 = P0 + L * (dir4 / norm(dir4));
    
    edgeColor = [0.0, 0.5, 1.0];  % 亮蓝色（与图1、图2保持一致）
    lineWidth = 2.0;  % 与3.3节保持一致
    
    % 先绘制半透明球冠表面
    drawSphericalCapColor(P0, e_x, e_y, e_z, L, alpha_H, alpha_V, edgeColor);
    
    % 绘制四个侧面
    drawSideFacesColor(P0, corner1, corner2, corner3, corner4, L, edgeColor);
    
    % 绘制四条球面弧线
    arc_top = drawSphericalArc(P0, corner1, corner2, L, 30);
    plot3(arc_top(:,1), arc_top(:,2), arc_top(:,3), ...
        '-', 'Color', edgeColor, 'LineWidth', lineWidth, 'DisplayName', 'Virtual FOV');
    
    arc_left = drawSphericalArc(P0, corner2, corner3, L, 30);
    plot3(arc_left(:,1), arc_left(:,2), arc_left(:,3), ...
        '-', 'Color', edgeColor, 'LineWidth', lineWidth, 'HandleVisibility', 'off');
    
    arc_bottom = drawSphericalArc(P0, corner3, corner4, L, 30);
    plot3(arc_bottom(:,1), arc_bottom(:,2), arc_bottom(:,3), ...
        '-', 'Color', edgeColor, 'LineWidth', lineWidth, 'HandleVisibility', 'off');
    
    arc_right = drawSphericalArc(P0, corner4, corner1, L, 30);
    plot3(arc_right(:,1), arc_right(:,2), arc_right(:,3), ...
        '-', 'Color', edgeColor, 'LineWidth', lineWidth, 'HandleVisibility', 'off');
    
    % 绘制从P0到四个角点的棱线（归一化坐标，线宽与3.3节一致）
    plot3([P0(1), corner1(1)], [P0(2), corner1(2)], [P0(3), corner1(3)], ...
        '-', 'Color', edgeColor, 'LineWidth', 1.5, 'HandleVisibility', 'off');
    plot3([P0(1), corner2(1)], [P0(2), corner2(2)], [P0(3), corner2(3)], ...
        '-', 'Color', edgeColor, 'LineWidth', 1.5, 'HandleVisibility', 'off');
    plot3([P0(1), corner3(1)], [P0(2), corner3(2)], [P0(3), corner3(3)], ...
        '-', 'Color', edgeColor, 'LineWidth', 1.5, 'HandleVisibility', 'off');
    plot3([P0(1), corner4(1)], [P0(2), corner4(2)], [P0(3), corner4(3)], ...
        '-', 'Color', edgeColor, 'LineWidth', 1.5, 'HandleVisibility', 'off');
end

function drawSphericalCapColor(P0, e_x, e_y, e_z, L, alpha_H, alpha_V, color)
% drawSphericalCapColor - 绘制指定颜色的球冠表面
    numH = 20;
    numV = 20;
    theta_H = linspace(-alpha_H, alpha_H, numH);
    theta_V = linspace(-alpha_V, alpha_V, numV);
    [TH, TV] = meshgrid(theta_H, theta_V);
    X = zeros(size(TH));
    Y = zeros(size(TH));
    Z = zeros(size(TH));
    for i = 1:numel(TH)
        dir = e_x + tan(TH(i)) * e_y + tan(TV(i)) * e_z;
        dir = dir / norm(dir);
        pt = P0 + L * dir;
        X(i) = pt(1);
        Y(i) = pt(2);
        Z(i) = pt(3);
    end
    surf(X, Y, Z, 'FaceColor', color, 'FaceAlpha', 0.12, ...
        'EdgeColor', 'none', 'HandleVisibility', 'off');
end

function drawSideFacesColor(P0, corner1, corner2, corner3, corner4, L, color)
% drawSideFacesColor - 绘制指定颜色的侧面
    arc_top = drawSphericalArc(P0, corner1, corner2, L, 15);
    fill3([P0(1); arc_top(:,1); P0(1)], [P0(2); arc_top(:,2); P0(2)], [P0(3); arc_top(:,3); P0(3)], ...
          color, 'FaceAlpha', 0.08, 'EdgeColor', 'none', 'HandleVisibility', 'off');
    
    arc_left = drawSphericalArc(P0, corner2, corner3, L, 15);
    fill3([P0(1); arc_left(:,1); P0(1)], [P0(2); arc_left(:,2); P0(2)], [P0(3); arc_left(:,3); P0(3)], ...
          color, 'FaceAlpha', 0.08, 'EdgeColor', 'none', 'HandleVisibility', 'off');
    
    arc_bottom = drawSphericalArc(P0, corner3, corner4, L, 15);
    fill3([P0(1); arc_bottom(:,1); P0(1)], [P0(2); arc_bottom(:,2); P0(2)], [P0(3); arc_bottom(:,3); P0(3)], ...
          color, 'FaceAlpha', 0.08, 'EdgeColor', 'none', 'HandleVisibility', 'off');
    
    arc_right = drawSphericalArc(P0, corner4, corner1, L, 15);
    fill3([P0(1); arc_right(:,1); P0(1)], [P0(2); arc_right(:,2); P0(2)], [P0(3); arc_right(:,3); P0(3)], ...
          color, 'FaceAlpha', 0.08, 'EdgeColor', 'none', 'HandleVisibility', 'off');
end

function drawFOVBoundaryWithAlpha(P0, d0, L, alpha_H, alpha_V, color, alpha, showLegend)
% drawFOVBoundaryWithAlpha - 绘制指定透明度的视场边界
%
% 输入：
%   P0: [1×3] 视场顶点
%   d0: [1×3] 视场轴向方向
%   L: Look-ahead distance
%   alpha_H: 水平半角 (rad)
%   alpha_V: 垂直半角 (rad)
%   color: 边界颜色
%   alpha: 透明度（0-1）
%   showLegend: 是否显示图例

    % 构建局部坐标系
    e_x = d0(:)' / norm(d0);
    up_world = [0, 0, 1];
    e_z = up_world - dot(up_world, e_x) * e_x;
    if norm(e_z) < 1e-6
        e_z = [1, 0, 0] - dot([1, 0, 0], e_x) * e_x;
    end
    if norm(e_z) < 1e-6
        e_z = [0, 1, 0] - dot([0, 1, 0], e_x) * e_x;
    end
    e_z = e_z / norm(e_z);
    e_y = cross(e_z, e_x);
    e_y = e_y / norm(e_y);
    
    tan_H = tan(alpha_H);
    tan_V = tan(alpha_V);
    
    % 四个角点
    dir1 = e_x + tan_H * e_y + tan_V * e_z;
    dir2 = e_x - tan_H * e_y + tan_V * e_z;
    dir3 = e_x - tan_H * e_y - tan_V * e_z;
    dir4 = e_x + tan_H * e_y - tan_V * e_z;
    
    corner1 = P0 + L * (dir1 / norm(dir1));
    corner2 = P0 + L * (dir2 / norm(dir2));
    corner3 = P0 + L * (dir3 / norm(dir3));
    corner4 = P0 + L * (dir4 / norm(dir4));
    
    lineWidth = 2.0;
    
    % 绘制球冠和侧面
    drawSphericalCapWithAlpha(P0, e_x, e_y, e_z, L, alpha_H, alpha_V, color, alpha);
    drawSideFacesWithAlpha(P0, corner1, corner2, corner3, corner4, L, color, alpha * 0.6);
    
    % 绘制四条球面弧线
    arc_top = drawSphericalArc(P0, corner1, corner2, L, 20);
    if showLegend
        plot3(arc_top(:,1), arc_top(:,2), arc_top(:,3), ...
            '-', 'Color', color, 'LineWidth', lineWidth, 'DisplayName', 'Virtual FOV');
    else
        plot3(arc_top(:,1), arc_top(:,2), arc_top(:,3), ...
            '-', 'Color', color, 'LineWidth', lineWidth, 'HandleVisibility', 'off');
    end
    
    arc_left = drawSphericalArc(P0, corner2, corner3, L, 20);
    plot3(arc_left(:,1), arc_left(:,2), arc_left(:,3), ...
        '-', 'Color', color, 'LineWidth', lineWidth, 'HandleVisibility', 'off');
    
    arc_bottom = drawSphericalArc(P0, corner3, corner4, L, 20);
    plot3(arc_bottom(:,1), arc_bottom(:,2), arc_bottom(:,3), ...
        '-', 'Color', color, 'LineWidth', lineWidth, 'HandleVisibility', 'off');
    
    arc_right = drawSphericalArc(P0, corner4, corner1, L, 20);
    plot3(arc_right(:,1), arc_right(:,2), arc_right(:,3), ...
        '-', 'Color', color, 'LineWidth', lineWidth, 'HandleVisibility', 'off');
    
    % 绘制棱线（更细）
    plot3([P0(1), corner1(1)], [P0(2), corner1(2)], [P0(3), corner1(3)], ...
        '-', 'Color', color, 'LineWidth', 1.0, 'HandleVisibility', 'off');
    plot3([P0(1), corner2(1)], [P0(2), corner2(2)], [P0(3), corner2(3)], ...
        '-', 'Color', color, 'LineWidth', 1.0, 'HandleVisibility', 'off');
    plot3([P0(1), corner3(1)], [P0(2), corner3(2)], [P0(3), corner3(3)], ...
        '-', 'Color', color, 'LineWidth', 1.0, 'HandleVisibility', 'off');
    plot3([P0(1), corner4(1)], [P0(2), corner4(2)], [P0(3), corner4(3)], ...
        '-', 'Color', color, 'LineWidth', 1.0, 'HandleVisibility', 'off');
end

function drawSphericalCapWithAlpha(P0, e_x, e_y, e_z, L, alpha_H, alpha_V, color, alpha)
% drawSphericalCapWithAlpha - 绘制指定透明度的球冠
    numH = 15;
    numV = 15;
    theta_H = linspace(-alpha_H, alpha_H, numH);
    theta_V = linspace(-alpha_V, alpha_V, numV);
    [TH, TV] = meshgrid(theta_H, theta_V);
    X = zeros(size(TH));
    Y = zeros(size(TH));
    Z = zeros(size(TH));
    for i = 1:numel(TH)
        dir = e_x + tan(TH(i)) * e_y + tan(TV(i)) * e_z;
        dir = dir / norm(dir);
        pt = P0 + L * dir;
        X(i) = pt(1);
        Y(i) = pt(2);
        Z(i) = pt(3);
    end
    surf(X, Y, Z, 'FaceColor', color, 'FaceAlpha', alpha, ...
        'EdgeColor', 'none', 'HandleVisibility', 'off');
end

function drawSideFacesWithAlpha(P0, corner1, corner2, corner3, corner4, L, color, alpha)
% drawSideFacesWithAlpha - 绘制指定透明度的侧面
    arc_top = drawSphericalArc(P0, corner1, corner2, L, 10);
    fill3([P0(1); arc_top(:,1); P0(1)], [P0(2); arc_top(:,2); P0(2)], [P0(3); arc_top(:,3); P0(3)], ...
          color, 'FaceAlpha', alpha, 'EdgeColor', 'none', 'HandleVisibility', 'off');
    
    arc_left = drawSphericalArc(P0, corner2, corner3, L, 10);
    fill3([P0(1); arc_left(:,1); P0(1)], [P0(2); arc_left(:,2); P0(2)], [P0(3); arc_left(:,3); P0(3)], ...
          color, 'FaceAlpha', alpha, 'EdgeColor', 'none', 'HandleVisibility', 'off');
    
    arc_bottom = drawSphericalArc(P0, corner3, corner4, L, 10);
    fill3([P0(1); arc_bottom(:,1); P0(1)], [P0(2); arc_bottom(:,2); P0(2)], [P0(3); arc_bottom(:,3); P0(3)], ...
          color, 'FaceAlpha', alpha, 'EdgeColor', 'none', 'HandleVisibility', 'off');
    
    arc_right = drawSphericalArc(P0, corner4, corner1, L, 10);
    fill3([P0(1); arc_right(:,1); P0(1)], [P0(2); arc_right(:,2); P0(2)], [P0(3); arc_right(:,3); P0(3)], ...
          color, 'FaceAlpha', alpha, 'EdgeColor', 'none', 'HandleVisibility', 'off');
end

function drawBox3DEdges(center, sizeVec, color, lineWidth)
% drawBox3DEdges - 绘制长方体的12条边线（原始轮廓）
%
% 输入：
%   center: [1×3] 长方体中心
%   sizeVec: [1×3] 长方体尺寸 [x, y, z]
%   color: [1×3] RGB颜色
%   lineWidth: 线宽

    c = center(:)';
    sz = sizeVec(:)';
    
    % 计算8个顶点
    dx = sz(1)/2; dy = sz(2)/2; dz = sz(3)/2;
    vertices = [
        c(1)-dx, c(2)-dy, c(3)-dz;  % 1: 左下后
        c(1)+dx, c(2)-dy, c(3)-dz;  % 2: 右下后
        c(1)+dx, c(2)+dy, c(3)-dz;  % 3: 右上后
        c(1)-dx, c(2)+dy, c(3)-dz;  % 4: 左上后
        c(1)-dx, c(2)-dy, c(3)+dz;  % 5: 左下前
        c(1)+dx, c(2)-dy, c(3)+dz;  % 6: 右下前
        c(1)+dx, c(2)+dy, c(3)+dz;  % 7: 右上前
        c(1)-dx, c(2)+dy, c(3)+dz;  % 8: 左上前
    ];
    
    % 定义12条边（顶点索引对）
    edges = [
        % 底面（z=zMin）
        1, 2; 2, 3; 3, 4; 4, 1;
        % 顶面（z=zMax）
        5, 6; 6, 7; 7, 8; 8, 5;
        % 竖直边
        1, 5; 2, 6; 3, 7; 4, 8;
    ];
    
    % 绘制每条边
    for i = 1:size(edges, 1)
        v1 = vertices(edges(i, 1), :);
        v2 = vertices(edges(i, 2), :);
        if i == 1
            plot3([v1(1), v2(1)], [v1(2), v2(2)], [v1(3), v2(3)], ...
                '-', 'Color', color, 'LineWidth', lineWidth, ...
                'DisplayName', 'Obstacle Original Contour');
        else
            plot3([v1(1), v2(1)], [v1(2), v2(2)], [v1(3), v2(3)], ...
                '-', 'Color', color, 'LineWidth', lineWidth, ...
                'HandleVisibility', 'off');
        end
    end
end

% 辅助函数：绘制工作空间边界（与 Show_Steps_3_3.m 保持一致风格）
function drawWorkspaceBounds(xRange, yRange, zRange)
    % 计算工作空间立方体的8个顶点
    vertices_ws = [
        xRange(1), yRange(1), zRange(1);
        xRange(2), yRange(1), zRange(1);
        xRange(2), yRange(2), zRange(1);
        xRange(1), yRange(2), zRange(1);
        xRange(1), yRange(1), zRange(2);
        xRange(2), yRange(1), zRange(2);
        xRange(2), yRange(2), zRange(2);
        xRange(1), yRange(2), zRange(2);
    ];
    
    % 定义立方体的12条边
    edges_ws = [
        1, 2; 2, 3; 3, 4; 4, 1;  % 底面4条边
        5, 6; 6, 7; 7, 8; 8, 5;  % 顶面4条边
        1, 5; 2, 6; 3, 7; 4, 8;  % 垂直4条边
    ];
    
    % 绘制所有边（虚线）
    for ii = 1:size(edges_ws, 1)
        plot3([vertices_ws(edges_ws(ii,1),1), vertices_ws(edges_ws(ii,2),1)], ...
              [vertices_ws(edges_ws(ii,1),2), vertices_ws(edges_ws(ii,2),2)], ...
              [vertices_ws(edges_ws(ii,1),3), vertices_ws(edges_ws(ii,2),3)], ...
              '--', 'Color', [0.6, 0.6, 0.6], 'LineWidth', 0.8, 'HandleVisibility', 'off');
    end
end

function contour3D = computePlanePrismIntersectionContour(zone, P0, d0)
% 解析法：计算平面(点P0, 法向d0)与polygon_prism障碍的截交轮廓（有序闭合）
    contour3D = [];
    if isempty(zone) || ~isfield(zone, 'vertices') || size(zone.vertices,1) < 3
        return;
    end
    n = d0(:)';
    if norm(n) < 1e-9
        return;
    end
    n = n / norm(n);
    verts2 = zone.vertices;
    nv = size(verts2, 1);
    Vb = [verts2, repmat(zone.zMin, nv, 1)];
    Vt = [verts2, repmat(zone.zMax, nv, 1)];
    V = [Vb; Vt];

    % 枚举棱柱12条边
    edges = zeros(0,2);
    for i = 1:nv
        j = mod(i, nv) + 1;
        edges(end+1,:) = [i, j]; %#ok<AGROW>
        edges(end+1,:) = [i+nv, j+nv]; %#ok<AGROW>
        edges(end+1,:) = [i, i+nv]; %#ok<AGROW>
    end

    pts = zeros(0,3);
    for k = 1:size(edges,1)
        A = V(edges(k,1),:);
        B = V(edges(k,2),:);
        AB = B - A;
        den = dot(n, AB);
        num = dot(n, (P0 - A));
        if abs(den) < 1e-12
            % 边近似平行于平面，若整条边在平面上则收集端点
            if abs(num) < 1e-8
                pts(end+1,:) = A; %#ok<AGROW>
                pts(end+1,:) = B; %#ok<AGROW>
            end
            continue;
        end
        t = num / den;
        if t >= -1e-9 && t <= 1+1e-9
            t = max(0, min(1, t));
            P = A + t * AB;
            pts(end+1,:) = P; %#ok<AGROW>
        end
    end

    if size(pts,1) < 3
        contour3D = unique(round(pts, 8), 'rows', 'stable');
        return;
    end

    pts = unique(round(pts, 8), 'rows', 'stable');
    if size(pts,1) < 3
        contour3D = pts;
        return;
    end

    % 在截平面内排序（极角排序）
    up = [0,0,1];
    e1 = up - dot(up,n)*n;
    if norm(e1) < 1e-9
        e1 = [1,0,0] - dot([1,0,0],n)*n;
    end
    if norm(e1) < 1e-9
        e1 = [0,1,0] - dot([0,1,0],n)*n;
    end
    e1 = e1 / norm(e1);
    e2 = cross(n, e1); e2 = e2 / norm(e2);
    ctr = mean(pts, 1);
    rel = pts - ctr;
    x = rel * e1';
    y = rel * e2';
    ang = atan2(y, x);
    [~, ord] = sort(ang);
    contour3D = pts(ord, :);
    contour3D(end+1,:) = contour3D(1,:); % 闭合
end
