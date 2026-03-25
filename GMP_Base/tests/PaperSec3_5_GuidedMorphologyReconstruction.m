% Show_Steps_3_5 - Demonstration of Section 3.5 Guided Morphology Reconstruction
%
% 本脚本对应论文 3.5 小节 "Guided Morphology Reconstruction"，
% 基于第 3.4 节检测到的几何冲突，使用 GMPReconstructionStrategy 重构引导形态，
% 避开障碍物并生成新的可行路径。
%
% 说明：
% - 本脚本从 Show_Steps_3_3.m 的结果加载初始轨迹
% - 设置障碍物/禁飞区，使用 GMPCollisionDetector 检测碰撞
% - 使用 GMPReconstructionStrategy 重构路径
% - 可视化重构前后的对比

clear; clc; close all;

%% ================= 用户可调参数（仅与3.5演示相关） =================
% 可视化窗口大小
figureWidth  = 900;
figureHeight = 700;

% 锥体离散化采样密度参数（如果后续需要重新在3.5中绘制FOV，可复用）
numRadial   = 30;              % 径向层数
numAngularH = 30;              % 水平方向角度采样数
numAngularV = 30;              % 垂直方向角度采样数

% 轨迹采样步长（从起点开始，按此步长沿路径采样 P0 点）
% 注意：此参数仅用于3.5节的碰撞检测，与3.4/3.6的采样步长独立
sampleStepForP0 = 100.0;       % m

% 重构策略参数（与约束集合正交，仅为几何安全距离）
safetyDistanceXY = 50;         % 水平安全距离 (m)

%% =========================================================

%% 路径与规划器初始化（从 Section 3.2 的统一参数中读取约束设置）
thisFile = mfilename('fullpath');
[thisDir, ~, ~] = fileparts(thisFile);
projRoot = fileparts(thisDir);
srcDir   = fullfile(projRoot, 'src');
addpath(srcDir);

% 加载 3.2 节的初始化结果，获取与 3.3 一致的约束集合和规划器参数
initFile = fullfile(thisDir, 'PaperSec3_2_Initialization.mat');
if ~exist(initFile, 'file')
    error('PaperSec3_2_Initialization.mat 未找到，请先运行 PaperSec3_2_Initialization.m 完成统一初始化。');
end
load(initFile, 'init');
if ~isfield(init, 'section3_3')
    error('init.section3_3 缺失，请检查 PaperSec3_2_Initialization.m 是否已更新并重新运行。');
end
params3_3 = init.section3_3;

% 使用与 3.3 完全一致的工作空间和规划器约束
workspaceX = params3_3.workspaceX;
workspaceY = params3_3.workspaceY;
workspaceZ = params3_3.workspaceZ;

planner = GMPPlanner( ...
    'vCruise',      params3_3.planner_vCruise, ...
    'vMin',         params3_3.planner_vMin, ...
    'vMax',         params3_3.planner_vMax, ...
    'nYMax',        params3_3.planner_nYMax, ...
    'nZMax',        params3_3.planner_nZMax, ...
    'maxClimbRate', params3_3.planner_maxClimbRate, ...
    'stepSize',     params3_3.planner_stepSize);

% Stage 3 约束参数（与 PaperSec3_3_GuidedMorphologyConstruction.m 完全一致，从 params3_3 读取）
% 速度约束：在航迹坐标系下对三个速度分量分别给出限制
v_f_min_stage3 = params3_3.v_f_min_stage3;           % 前向（切向）速度下限 v_{x_f,min} (m/s)
v_f_max_stage3 = params3_3.v_f_max_stage3;           % 前向（切向）速度上限 v_{x_f,max} (m/s)
v_h_max_stage3 = params3_3.v_h_max_stage3;           % 水平面速度幅值上限 v_{y_f,max} (m/s)
v_v_min_stage3 = params3_3.v_v_min_stage3;           % 垂直速度下限 v_{z_f,min} (m/s)（允许一定下滑）
v_v_max_stage3 = params3_3.v_v_max_stage3;           % 垂直速度上限 v_{z_f,max} (m/s)（爬升率上限）

% 加速度约束：在航迹坐标系下对三个加速度分量分别给出限制
a_f_max_stage3 = params3_3.a_f_max_stage3;           % 前向（切向）加速度上限 a_{x_f,max} (m/s^2)
a_h_max_stage3 = params3_3.a_h_max_stage3;           % 水平面加速度上限 a_{y_f,max} (m/s^2)
a_v_max_stage3 = params3_3.a_v_max_stage3;           % 垂直向加速度上限 a_{z_f,max} (m/s^2)

% Stage 3 端点位置/速度容差（endpointOK 判定用）
posTol_stage3   = params3_3.posTol_stage3;          % 端点位置容差 (m)
velTol_stage3   = params3_3.velTol_stage3;          % 端点速度容差 (m/s)

fprintf('=== Show_Steps_3_5: Guided Morphology Reconstruction Demo ===\n');
fprintf('  Stage 3 constraints (aligned with PaperSec3_3_GuidedMorphologyConstruction.m):\n');
fprintf('    Velocity: v_f \\in [%.1f, %.1f] m/s, |v_h| \\le %.1f m/s, v_v \\in [%.1f, %.1f] m/s\n', ...
    v_f_min_stage3, v_f_max_stage3, v_h_max_stage3, v_v_min_stage3, v_v_max_stage3);
fprintf('    Acceleration: |a_f| \\le %.2f m/s^2, |a_h| \\le %.2f m/s^2, |a_v| \\le %.2f m/s^2\n', ...
    a_f_max_stage3, a_h_max_stage3, a_v_max_stage3);
fprintf('    Endpoint tolerance: posTol=%.1f m, velTol=%.1f m/s\n', posTol_stage3, velTol_stage3);

%% 加载起点和终点状态（优先从3.4节加载，确保一致性）
fprintf('\n[Step 1] Loading start/goal states (prefer 3.4, fallback to 3.3) ...\n');

% 先尝试从3.4节加载（如果3.4节保存了这些信息）
saveFile_3_4_preview = fullfile(thisDir, 'PaperSec3_4_GeometricConflictDetectionResults.mat');
if exist(saveFile_3_4_preview, 'file')
    load(saveFile_3_4_preview, 'result_3_4');
    if isfield(result_3_4, 'xStart') && ~isempty(result_3_4.xStart) ...
            && isfield(result_3_4, 'xGoal') && ~isempty(result_3_4.xGoal)
        xStart = result_3_4.xStart;
        xGoal = result_3_4.xGoal;
        startPos = result_3_4.startPos;
        goalPos = result_3_4.goalPos;
        startVel = result_3_4.startVel;
        goalVel = result_3_4.goalVel;
        fprintf('  ✓ Loaded start/goal states from 3.4 (ensures consistency)\n');
        fprintf('    Start: [%.1f, %.1f, %.1f], Goal: [%.1f, %.1f, %.1f]\n', ...
            startPos, goalPos);
    else
        % 如果3.4节没有保存，从3.3节加载
        saveFile = fullfile(thisDir, 'PaperSec3_3_TimeParameterizedTrajectory.mat');
        if exist(saveFile, 'file')
            load(saveFile, 'result_3_3');
            xStart = result_3_3.xStart;
            xGoal = result_3_3.xGoal;
            startPos = result_3_3.startPos;
            goalPos = result_3_3.goalPos;
            startVel = result_3_3.startVel;
            goalVel = result_3_3.goalVel;
            fprintf('  ⚠ Loaded start/goal states from 3.3 (3.4 did not save them)\n');
        else
            error('Neither 3.4 nor 3.3 saved start/goal states. Please run Show_Steps_3_4.m or Show_Steps_3_3.m first.');
        end
    end
else
    % 如果3.4节文件不存在，从3.3节加载
    saveFile = fullfile(thisDir, 'PaperSec3_3_TimeParameterizedTrajectory.mat');
    if exist(saveFile, 'file')
        load(saveFile, 'result_3_3');
        xStart = result_3_3.xStart;
        xGoal = result_3_3.xGoal;
        startPos = result_3_3.startPos;
        goalPos = result_3_3.goalPos;
        startVel = result_3_3.startVel;
        goalVel = result_3_3.goalVel;
        fprintf('  ⚠ Loaded start/goal states from 3.3 (3.4 file not found)\n');
    else
        error('Neither 3.4 nor 3.3 files found. Please run Show_Steps_3_4.m or Show_Steps_3_3.m first.');
    end
end

%% 障碍物信息将在Step 2从3.4节加载（确保与3.4节完全一致）
% 注意：障碍物信息必须从3.4节加载，不能从3.3节或自己计算
% 这部分代码在Step 2加载3.4节数据后执行

%% 从3.4节加载所有信息（不重新计算）
fprintf('\n[Step 2] Loading all information from 3.4 (no recomputation) ...\n');
% 所有信息都从3.4节加载，不重新计算任何东西

% 从 PaperSec3_4_GeometricConflictDetectionResults.mat 加载 3.4 节已经计算好的所有数据
saveFile_3_4 = fullfile(thisDir, 'PaperSec3_4_GeometricConflictDetectionResults.mat');
if ~exist(saveFile_3_4, 'file')
    error('PaperSec3_4_GeometricConflictDetectionResults.mat not found. Please run Show_Steps_3_4.m first to generate the data.');
end

load(saveFile_3_4, 'result_3_4');
fprintf('  ✓ Loaded result_3_4 from: %s\n', saveFile_3_4);

% 加载碰撞信息（从3.4节，必须包含所有必需字段）
firstCollisionInfo = struct();
if isfield(result_3_4, 'hitPoint') && ~isempty(result_3_4.hitPoint)
    firstCollisionInfo.hitPoint = result_3_4.hitPoint;
    fprintf('  ✓ Loaded hitPoint from 3.4: [%.1f, %.1f, %.1f]\n', ...
        result_3_4.hitPoint(1), result_3_4.hitPoint(2), result_3_4.hitPoint(3));
else
    error('hitPoint not found in result_3_4. Please ensure Show_Steps_3_4.m saved hitPoint.');
end
if isfield(result_3_4, 'pathDirAtHit') && ~isempty(result_3_4.pathDirAtHit)
    firstCollisionInfo.pathDirAtHit = result_3_4.pathDirAtHit;
    fprintf('  ✓ Loaded pathDirAtHit from 3.4\n');
else
    error('pathDirAtHit not found in result_3_4. Please ensure Show_Steps_3_4.m saved pathDirAtHit.');
end
if isfield(result_3_4, 'hitVelocity') && ~isempty(result_3_4.hitVelocity)
    firstCollisionInfo.hitVelocity = result_3_4.hitVelocity;
    fprintf('  ✓ Loaded hitVelocity from 3.4: [%.1f, %.1f, %.1f]\n', ...
        result_3_4.hitVelocity(1), result_3_4.hitVelocity(2), result_3_4.hitVelocity(3));
else
    fprintf('  ⚠ hitVelocity not found in result_3_4, will compute from pathDirAtHit + currentState if needed\n');
end
if isfield(result_3_4, 'zoneId') && ~isempty(result_3_4.zoneId)
    firstCollisionInfo.zoneId = result_3_4.zoneId;
    fprintf('  ✓ Loaded zoneId from 3.4: %d\n', result_3_4.zoneId);
else
    % 如果zoneId不存在，使用默认值（假设只有一个障碍物，id=1）
    firstCollisionInfo.zoneId = 1;
    fprintf('  ⚠ zoneId not found in result_3_4, using default: %d\n', firstCollisionInfo.zoneId);
end

% firstCollisionIdx 将在加载 path_initial 和 currentState 后计算

% 加载障碍物信息（从3.4节加载，确保完全一致，必须在Step 3之前）
if isfield(result_3_4, 'obstacleCenter') && ~isempty(result_3_4.obstacleCenter)
    obstacleCenter = result_3_4.obstacleCenter;
    fprintf('  ✓ Loaded obstacleCenter from 3.4: [%.1f, %.1f, %.1f]\n', ...
        obstacleCenter(1), obstacleCenter(2), obstacleCenter(3));
else
    error('obstacleCenter not found in result_3_4. Please ensure Show_Steps_3_4.m saved obstacleCenter.');
end
if isfield(result_3_4, 'obstacleSize') && ~isempty(result_3_4.obstacleSize)
    obstacleSize = result_3_4.obstacleSize;
    fprintf('  ✓ Loaded obstacleSize from 3.4: [%.1f, %.1f, %.1f]\n', ...
        obstacleSize(1), obstacleSize(2), obstacleSize(3));
else
    error('obstacleSize not found in result_3_4. Please ensure Show_Steps_3_4.m saved obstacleSize.');
end

%% 构建障碍物结构（在创建重构策略之前）
fprintf('\n[Step 3] Building obstacle structure from 3.4 data ...\n');
% 障碍物信息已在Step 2中从3.4节加载，现在构建所需的结构

% 构建障碍物结构（用于可视化）
obstacles_raw = struct('center', obstacleCenter, 'size', obstacleSize, 'type', 'box', 'id', 1);

% 为 GMPReconstructionStrategy 构造 polygon_prism 格式的禁飞区
halfXY = obstacleSize(1:2) / 2;
zMin_obstacle = obstacleCenter(3) - obstacleSize(3)/2;
zMax_obstacle = obstacleCenter(3) + obstacleSize(3)/2;

vertices_xy = [ ...
    obstacleCenter(1) - halfXY(1), obstacleCenter(2) - halfXY(2);
    obstacleCenter(1) + halfXY(1), obstacleCenter(2) - halfXY(2);
    obstacleCenter(1) + halfXY(1), obstacleCenter(2) + halfXY(2);
    obstacleCenter(1) - halfXY(1), obstacleCenter(2) + halfXY(2)];

obstacle_zones = struct('vertices', {}, 'zMin', {}, 'zMax', {}, 'id', {});
zone1 = struct();
zone1.vertices = vertices_xy;
zone1.zMin = zMin_obstacle;
zone1.zMax = zMax_obstacle;
zone1.id = 1;
obstacle_zones = [obstacle_zones, zone1];
fprintf('  ✓ Built obstacle_zones from 3.4 obstacle information\n');

%% 创建重构策略
fprintf('\n[Step 4] Creating reconstruction strategy ...\n');
reconstructionStrategy = GMPReconstructionStrategy(...
    'zones', obstacle_zones, ...
    'safetyDistanceXY', safetyDistanceXY, ...
    'envBounds', [workspaceX(1), workspaceY(1), workspaceZ(1); ...
                  workspaceX(2), workspaceY(2), workspaceZ(2)], ...
    'verbose', true);

fprintf('  Reconstruction strategy created\n');

%% 获取轮廓线和其他数据（从 3.4 节保存的结果加载，不重新计算）
contourPoints3D = [];
P0_contour = [];
d0_contour = [];
path_initial = [];
L_fov = [];
alpha_H = [];
alpha_V = [];

% 直接使用3.4节保存的轮廓线（不重新计算）
% 注意：contourPoints3D 必须是有序的轮廓点，按顺序连接形成封闭轮廓线
if isfield(result_3_4, 'contourPoints3D') && ~isempty(result_3_4.contourPoints3D)
    contourPoints3D = result_3_4.contourPoints3D;  % 有序轮廓点，保持顺序
    fprintf('  ✓ Loaded contour from 3.4: %d points (ordered, directly used, no recomputation)\n', size(contourPoints3D, 1));
    fprintf('    Contour range: X[%.1f, %.1f], Y[%.1f, %.1f], Z[%.1f, %.1f]\n', ...
        min(contourPoints3D(:,1)), max(contourPoints3D(:,1)), ...
        min(contourPoints3D(:,2)), max(contourPoints3D(:,2)), ...
        min(contourPoints3D(:,3)), max(contourPoints3D(:,3)));
    
    % 验证轮廓点顺序：检查是否形成封闭轮廓
    if size(contourPoints3D, 1) >= 2
        distFirstLast = norm(contourPoints3D(1, :) - contourPoints3D(end, :));
        if distFirstLast < 1e-3
            fprintf('    ✓ Contour is closed (first and last points are identical)\n');
        else
            fprintf('    ⚠ Contour may not be closed (first-last distance: %.3f m), will be closed in resampling\n', distFirstLast);
        end
    end
else
    error('contourPoints3D not found in PaperSec3_4_GeometricConflictDetectionResults.mat. Please ensure Show_Steps_3_4.m saved the contour.');
end

% 加载碰撞点信息（用于图1的投影平面）
if isfield(result_3_4, 'hitPoint') && ~isempty(result_3_4.hitPoint)
    hitPoint_3_4 = result_3_4.hitPoint;
end
if isfield(result_3_4, 'pathDirAtHit') && ~isempty(result_3_4.pathDirAtHit)
    pathDirAtHit_3_4 = result_3_4.pathDirAtHit;
end

if isfield(result_3_4, 'P0_contour')
    P0_contour = result_3_4.P0_contour;
end
if isfield(result_3_4, 'd0_contour')
    d0_contour = result_3_4.d0_contour;
end

% 加载引导形态和FOV参数（用于图1显示，全部从3.4节加载）
if isfield(result_3_4, 'path_ideal') && ~isempty(result_3_4.path_ideal)
    path_initial = result_3_4.path_ideal;  % 使用3.4节的引导路径
    fprintf('  ✓ Loaded path_initial (path_ideal) from 3.4: %d points\n', size(path_initial, 1));
else
    error('path_ideal not found in result_3_4. Please ensure Show_Steps_3_4.m saved path_ideal.');
end

% 加载FOV参数（全部从3.4节加载）
if isfield(result_3_4, 'L_fov')
    L_fov = result_3_4.L_fov;
    fprintf('  ✓ Loaded L_fov from 3.4: %.1f m\n', L_fov);
else
    error('L_fov not found in result_3_4. Please ensure Show_Steps_3_4.m saved L_fov.');
end
if isfield(result_3_4, 'alpha_H')
    alpha_H = result_3_4.alpha_H;
    fprintf('  ✓ Loaded alpha_H from 3.4: %.2f deg\n', alpha_H * 180/pi);
else
    error('alpha_H not found in result_3_4. Please ensure Show_Steps_3_4.m saved alpha_H.');
end
if isfield(result_3_4, 'alpha_V')
    alpha_V = result_3_4.alpha_V;
    fprintf('  ✓ Loaded alpha_V from 3.4: %.2f deg\n', alpha_V * 180/pi);
else
    error('alpha_V not found in result_3_4. Please ensure Show_Steps_3_4.m saved alpha_V.');
end

% 加载归一化参数（从3.3或3.4节加载，优先使用3.3节的值）
L_ref = 2000;
if isfield(result_3_4, 'L_ref') && ~isempty(result_3_4.L_ref)
    L_ref = result_3_4.L_ref;
    fprintf('  ✓ Loaded L_ref from 3.4: %.0f m\n', L_ref);
else
    % 尝试从3.3节加载
    saveFile_3_3 = fullfile(thisDir, 'PaperSec3_3_TimeParameterizedTrajectory.mat');
    if exist(saveFile_3_3, 'file')
        try
            load(saveFile_3_3, 'result_3_3');
            if isfield(result_3_3, 'L_ref') && ~isempty(result_3_3.L_ref)
                L_ref = result_3_3.L_ref;
                fprintf('  ✓ Loaded L_ref from 3.3: %.0f m\n', L_ref);
            end
        catch
        end
    end
    if isempty(L_ref)
        L_ref = 2000;  % 默认值
        fprintf('  ⚠ L_ref not found, using default: %.0f m\n', L_ref);
    end
end

% 加载工作空间范围（从3.3或3.4节加载，优先使用3.3节的值）
if isfield(result_3_4, 'workspaceX') && isfield(result_3_4, 'workspaceY') && isfield(result_3_4, 'workspaceZ')
    workspaceX = result_3_4.workspaceX;
    workspaceY = result_3_4.workspaceY;
    workspaceZ = result_3_4.workspaceZ;
    fprintf('  ✓ Loaded workspace from 3.4: X[%.0f,%.0f], Y[%.0f,%.0f], Z[%.0f,%.0f]\n', ...
        workspaceX(1), workspaceX(2), workspaceY(1), workspaceY(2), workspaceZ(1), workspaceZ(2));
else
    % 尝试从3.3节加载
    saveFile_3_3 = fullfile(thisDir, 'PaperSec3_3_TimeParameterizedTrajectory.mat');
    if exist(saveFile_3_3, 'file')
        try
            load(saveFile_3_3, 'result_3_3');
            if isfield(result_3_3, 'workspaceX') && isfield(result_3_3, 'workspaceY') && isfield(result_3_3, 'workspaceZ')
                workspaceX = result_3_3.workspaceX;
                workspaceY = result_3_3.workspaceY;
                workspaceZ = result_3_3.workspaceZ;
                fprintf('  ✓ Loaded workspace from 3.3: X[%.0f,%.0f], Y[%.0f,%.0f], Z[%.0f,%.0f]\n', ...
                    workspaceX(1), workspaceX(2), workspaceY(1), workspaceY(2), workspaceZ(1), workspaceZ(2));
            end
        catch
        end
    end
    if isempty(workspaceX) || isempty(workspaceY) || isempty(workspaceZ)
        workspaceX = [0, 2000];  % 默认值
        workspaceY = [0, 2000];
        workspaceZ = [0, 2000];
        fprintf('  ⚠ Workspace not found, using default: X[%.0f,%.0f], Y[%.0f,%.0f], Z[%.0f,%.0f]\n', ...
            workspaceX(1), workspaceX(2), workspaceY(1), workspaceY(2), workspaceZ(1), workspaceZ(2));
    end
end

%% 重构路径
fprintf('\n[Step 5] Reconstructing path to avoid obstacles ...\n');

% 在原始轮廓线的边线上均匀采样100个点作为候选控制点
contourResampled = [];
if ~isempty(contourPoints3D) && size(contourPoints3D, 1) >= 2
    fprintf('  Original contour from 3.4: %d points\n', size(contourPoints3D, 1));
    numResample = 100;  % 在边线上均匀采样100个候选控制点
    contourResampled = resampleContour(contourPoints3D, numResample);
    fprintf('  ✓ Sampled on contour edges: %d original points → %d candidate control points (uniform arc-length on edges)\n', ...
        size(contourPoints3D, 1), size(contourResampled, 1));
    if size(contourResampled, 1) ~= numResample
        warning('Sampling did not produce exactly %d points! Got %d points instead.', ...
            numResample, size(contourResampled, 1));
    end
else
    fprintf('  ✗ Warning: No original contour points available for sampling\n');
    fprintf('    Please ensure Show_Steps_3_4.m has been run and saved contourPoints3D.\n');
end

% 确定当前状态（从3.4节加载，不重新计算）
% 优先使用3.4节保存的完整currentState，如果没有则使用P0_contour和d0_contour计算
if isfield(result_3_4, 'currentState') && ~isempty(result_3_4.currentState)
    currentState = result_3_4.currentState;
    fprintf('  ✓ Using currentState from 3.4 (complete state, no computation needed)\n');
    fprintf('    currentState: pos=[%.1f, %.1f, %.1f], vel=[%.1f, %.1f, %.1f]\n', ...
        currentState(1), currentState(2), currentState(3), currentState(4), currentState(5), currentState(6));
elseif ~isempty(P0_contour) && ~isempty(d0_contour)
    % 如果3.4节没有保存完整currentState，使用P0_contour和d0_contour计算（不推荐，但作为回退）
    currentState = [P0_contour, d0_contour * planner.cfg.vCruise];
    fprintf('  ⚠ Using computed currentState from 3.4 (P0_contour + d0_contour * vCruise)\n');
    fprintf('    Please ensure Show_Steps_3_4.m saves currentState for consistency.\n');
else
    % 如果3.4节没有保存任何信息，使用xStart作为最后回退
    currentState = xStart;
    fprintf('  ⚠ Using xStart as currentState (no currentState/P0_contour/d0_contour found in 3.4)\n');
end

% 计算 firstCollisionIdx：找到 currentState 在 path_initial 中的位置
% 这是回溯的起点，用于3.6节的全局优化
if exist('path_initial', 'var') && ~isempty(path_initial) && exist('currentState', 'var') && ~isempty(currentState)
    currentPos = currentState(1:3);
    % 计算每个路径点到当前点的距离
    dists = vecnorm(path_initial - currentPos, 2, 2);
    [~, firstCollisionIdx] = min(dists);
    fprintf('  ✓ Computed firstCollisionIdx: %d (closest point to currentState in path_initial)\n', firstCollisionIdx);
    fprintf('    Current state position: [%.1f, %.1f, %.1f]\n', currentPos(1), currentPos(2), currentPos(3));
    fprintf('    Closest path point: [%.1f, %.1f, %.1f] (index %d)\n', ...
        path_initial(firstCollisionIdx, 1), path_initial(firstCollisionIdx, 2), path_initial(firstCollisionIdx, 3), firstCollisionIdx);
else
    firstCollisionIdx = 1;  % 如果数据未加载，使用默认值
    fprintf('  ⚠ Cannot compute firstCollisionIdx (path_initial or currentState not loaded), using default: 1\n');
end

% 调用重构方法（带调试信息，便于失败时也能可视化）
% 传递重采样后的轮廓点和当前路径给重构策略
[path_reconstructed, success, debugInfo] = reconstructionStrategy.reconstructMorphology(...
    firstCollisionInfo, currentState, xGoal, planner, ...
    'contourPoints3D', contourResampled, ...  % 使用重采样后的轮廓点
    'currentPath', path_initial);

% 将重采样后的轮廓点保存到 debugInfo 中，供图2使用
if ~exist('debugInfo', 'var') || isempty(debugInfo)
    debugInfo = struct();
end
debugInfo.controlPointCandidates = contourResampled;  % 重采样后的轮廓点作为候选点
debugInfo.contourOriginal = contourPoints3D;  % 保存原始轮廓点
debugInfo.contourResampled = contourResampled;  % 保存重采样后的轮廓点

if ~success || isempty(path_reconstructed)
    if exist('debugInfo', 'var') && isfield(debugInfo, 'failureStage')
        fprintf('  Reconstruction failed (stage: %s).\n', debugInfo.failureStage);
    else
        fprintf('  Reconstruction failed.\n');
    end
else
    fprintf('  Reconstruction successful: %d points\n', size(path_reconstructed, 1));
end

%% 可视化：按照流程图分为4步
fprintf('\n[Step 6] Visualizing reconstruction process (4 steps) ...\n');

% 计算 segment 0（从起点到 currentState 的路径段）
segment0 = [];
if ~isempty(firstCollisionIdx) && firstCollisionIdx > 1
    % 找到 currentState 在初始路径中的位置
    currentPos = currentState(1:3);
    dists = vecnorm(path_initial - currentPos, 2, 2);
    [~, idx_current] = min(dists);
    if idx_current > 1
        segment0 = path_initial(1:idx_current, :);
    end
else
    segment0 = path_initial(1:1, :);  % 只有起点
end

%% Step 1: Inputs Visualization
fprintf('  [Figure 1] Visualizing contour extraction & resampling...\n');
try
    % 使用3.4节的结果（不重新计算）
    collisionInfo_for_fig1 = firstCollisionInfo;
    
    % 传递原始轮廓线和重采样后的轮廓点，以及引导线、当前点、虚拟视场参数（全部从3.4节加载）
    drawReconstructionStep1_Inputs(path_initial, startPos, goalPos, obstacle_zones, ...
        collisionInfo_for_fig1, currentState, xGoal, contourPoints3D, contourResampled, ...
        P0_contour, d0_contour, L_fov, alpha_H, alpha_V, ...
        workspaceX, workspaceY, workspaceZ, figureWidth, figureHeight);
    fprintf('    ✓ Figure 1 created successfully\n');
catch ME
    fprintf('    ✗ Figure 1 failed: %s\n', ME.message);
end

%% Step 2: Deformation Control Point Selection Visualization
fprintf('  [Figure 2] Visualizing deformation control point construction...\n');
try
    drawReconstructionStep2_ControlPoint(path_initial, startPos, goalPos, obstacle_zones, ...
        firstCollisionInfo, currentState, xGoal, debugInfo, ...
        workspaceX, workspaceY, workspaceZ, figureWidth, figureHeight);
    fprintf('    ✓ Figure 2 created successfully\n');
catch ME
    fprintf('    ✗ Figure 2 failed: %s\n', ME.message);
end

%% Step 3: Two-Segment Reconstruction Visualization
fprintf('  [Figure 3] Visualizing two-segment morphology generation...\n');
try
    drawReconstructionStep3_TwoSegments(path_initial, startPos, goalPos, obstacle_zones, ...
        firstCollisionInfo, xStart, currentState, xGoal, debugInfo, ...
        workspaceX, workspaceY, workspaceZ, figureWidth, figureHeight);
    fprintf('    ✓ Figure 3 created successfully\n');
catch ME
    fprintf('    ✗ Figure 3 failed: %s\n', ME.message);
end

%% Step 4: Path Merging Visualization
fprintf('  [Figure 4] Visualizing morphology concatenation & final result...\n');
% 调试：检查debugInfo中是否有path1和path2
if ~isempty(debugInfo)
    fprintf('    [DEBUG] debugInfo fields: %s\n', strjoin(fieldnames(debugInfo), ', '));
    if isfield(debugInfo, 'path1')
        fprintf('    [DEBUG] debugInfo.path1 exists, size: %s\n', mat2str(size(debugInfo.path1)));
    else
        fprintf('    [DEBUG] debugInfo.path1 does NOT exist\n');
    end
    if isfield(debugInfo, 'path2')
        fprintf('    [DEBUG] debugInfo.path2 exists, size: %s\n', mat2str(size(debugInfo.path2)));
    else
        fprintf('    [DEBUG] debugInfo.path2 does NOT exist\n');
    end
else
    fprintf('    [DEBUG] debugInfo is empty\n');
end
try
    drawReconstructionStep4_MergePaths(path_initial, startPos, goalPos, obstacle_zones, ...
        firstCollisionInfo, xStart, currentState, xGoal, segment0, debugInfo, path_reconstructed, success, ...
        workspaceX, workspaceY, workspaceZ, figureWidth, figureHeight);
    fprintf('    ✓ Figure 4 created successfully\n');
catch ME
    fprintf('    ✗ Figure 4 failed: %s\n', ME.message);
end

fprintf('  All visualizations completed.\n');

%% 保存结果供 3.6 节使用
fprintf('\n[Step 7] Saving results for Show_Steps_3_6.m ...\n');
result_3_5 = struct();
result_3_5.path_initial = path_initial;
result_3_5.currentState = currentState;
result_3_5.firstCollisionIdx = firstCollisionIdx;
result_3_5.firstCollisionInfo = firstCollisionInfo;
% P0_list和d0_list不再需要（所有数据从3.4节加载）
result_3_5.P0_contour = P0_contour;  % 使用3.4节保存的P0_contour
result_3_5.d0_contour = d0_contour;  % 使用3.4节保存的d0_contour
result_3_5.contourPoints3D = contourPoints3D;
result_3_5.contourResampled = contourResampled;  % 保存重采样后的轮廓点
result_3_5.xStart = xStart;
result_3_5.xGoal = xGoal;
result_3_5.startPos = startPos;
result_3_5.goalPos = goalPos;
result_3_5.startVel = startVel;
result_3_5.goalVel = goalVel;

% 保存3.5节最终使用的控制点（从debugInfo中获取，必须包含position和direction）
if exist('debugInfo', 'var') && isfield(debugInfo, 'finalControlPoint') && ~isempty(debugInfo.finalControlPoint)
    finalControlPoint_temp = debugInfo.finalControlPoint;
    
    % 验证finalControlPoint格式
    if ~isstruct(finalControlPoint_temp) || ~isfield(finalControlPoint_temp, 'position')
        error(['debugInfo.finalControlPoint must be a struct with "position" field. ' ...
               'Reconstruction strategy may have returned invalid format.']);
    end
    
    if ~isfield(finalControlPoint_temp, 'direction') || isempty(finalControlPoint_temp.direction)
        error(['debugInfo.finalControlPoint must have a valid "direction" field. ' ...
               'Reconstruction strategy may have failed to compute direction.']);
    end
    
    result_3_5.finalControlPoint = finalControlPoint_temp;
    fprintf('  ✓ Saved final control point from 3.5 reconstruction:\n');
    fprintf('    Position: [%.1f, %.1f, %.1f]\n', ...
        finalControlPoint_temp.position(1), finalControlPoint_temp.position(2), ...
        finalControlPoint_temp.position(3));
    fprintf('    Direction: [%.3f, %.3f, %.3f]\n', ...
        finalControlPoint_temp.direction(1), finalControlPoint_temp.direction(2), ...
        finalControlPoint_temp.direction(3));
else
    error(['debugInfo.finalControlPoint not found. ' ...
           'Reconstruction must complete successfully and save finalControlPoint for 3.6 to use.']);
end

% 保存选中的轮廓点（未加安全距离，供3.6节使用）
if exist('debugInfo', 'var') && isfield(debugInfo, 'selectedControlPoint') && ~isempty(debugInfo.selectedControlPoint)
    result_3_5.selectedControlPoint = debugInfo.selectedControlPoint;
    fprintf('  Saved selected contour point (before safety distance) from 3.5 reconstruction\n');
end

% 保存重构策略参数（供3.6节使用）
result_3_5.safetyDistanceXY = safetyDistanceXY;
fprintf('  Saved safetyDistanceXY: %.1f m\n', safetyDistanceXY);

% 保存规划器配置（供3.6节使用，用于生成不同回溯深度的路径）
result_3_5.plannerConfig = planner.cfg;
fprintf('  ✓ Saved planner configuration\n');

% 保存重构策略配置（供3.6节使用）
result_3_5.reconstructionConfig = reconstructionStrategy.cfg;
result_3_5.reconstructionZones = reconstructionStrategy.zones;
result_3_5.reconstructionEnvBounds = reconstructionStrategy.envBounds;
fprintf('  ✓ Saved reconstruction strategy configuration\n');

% 保存scaleT（如果3.3节有保存，加载它；否则为[]，表示使用默认方法）
result_3_5.scaleT = [];
saveFile_3_3 = fullfile(thisDir, 'PaperSec3_3_TimeParameterizedTrajectory.mat');
if exist(saveFile_3_3, 'file')
    try
        load(saveFile_3_3, 'result_3_3');
        if isfield(result_3_3, 'optimalScaleT') && ~isempty(result_3_3.optimalScaleT)
            result_3_5.scaleT = result_3_3.optimalScaleT;
            fprintf('  ✓ Loaded scaleT from Section 3.3: %.3f\n', result_3_5.scaleT);
        else
            fprintf('  ⚠ scaleT not found in Section 3.3, will use default method\n');
        end
    catch
        fprintf('  ⚠ Failed to load scaleT from Section 3.3, will use default method\n');
    end
else
    fprintf('  ⚠ Section 3.3 result not found, will use default method (no scaleT)\n');
end

% 保存debugInfo中的path1和path2信息（供3.6节参考）
if exist('debugInfo', 'var') && ~isempty(debugInfo)
    if isfield(debugInfo, 'path1') && ~isempty(debugInfo.path1)
        result_3_5.referencePath1 = debugInfo.path1;  % 作为参考，展示path1的格式
    end
    if isfield(debugInfo, 'path2') && ~isempty(debugInfo.path2)
        result_3_5.referencePath2 = debugInfo.path2;  % 作为参考，展示path2的格式
    end
    if isfield(debugInfo, 'info1') && ~isempty(debugInfo.info1)
        result_3_5.referenceInfo1 = debugInfo.info1;  % 包含时间信息，用于选择函数计算
    end
    if isfield(debugInfo, 'info2') && ~isempty(debugInfo.info2)
        result_3_5.referenceInfo2 = debugInfo.info2;  % 包含时间信息，用于选择函数计算
    end
    fprintf('  ✓ Saved reference path segments (path1, path2) and their info for 3.6\n');
end

saveFile_3_5 = fullfile(thisDir, 'PaperSec3_5_GuidedMorphologyReconstructionResults.mat');
save(saveFile_3_5, 'result_3_5', '-v7.3');
fprintf('  Saved to: %s\n', saveFile_3_5);

fprintf('\nDemo finished: Morphology reconstruction demonstration completed.\n');

%% ================= 辅助函数 =================

function drawReconstructionStep1_Inputs(path_initial, startPos, goalPos, obstacle_zones, ...
    collisionInfo, currentState, goalState, contourPoints3D, contourResampled, ...
    P0_current, d0_current, L_fov, alpha_H, alpha_V, ...
    workspaceX, workspaceY, workspaceZ, figureWidth, figureHeight)
% 图1：轮廓线提取与重采样
% 显示：引导形态、碰撞点、当前点、虚拟视场、投影平面、轮廓线和重采样点
% 所有数据都从3.4节加载，不重新计算

    figure('Name', '3.5 Figure 1: Contour Extraction & Resampling (Local View)', ...
        'NumberTitle', 'off', 'Position', [100, 100, figureWidth, figureHeight]);
    hold on; grid on; axis equal; view(3);
    
    % 绘制障碍物（半透明，用于显示轮廓线的上下文）
    if ~isempty(obstacle_zones)
        drawObstacles(obstacle_zones, 0.25);  % 使用较低的透明度，不遮挡轮廓线
    end
    
    % 绘制初始引导形态（虚线，颜色[0.4, 0.6, 0.9]）
    if ~isempty(path_initial) && size(path_initial, 1) >= 2
        plot3(path_initial(:,1), path_initial(:,2), path_initial(:,3), ...
            'LineStyle', '--', 'LineWidth', 2.0, 'Color', [0.4, 0.6, 0.9], ...
            'DisplayName', '\it{G}_{ideal} (Initial Guided Morphology)');
    end
    
    % 绘制当前点（P0）
    if ~isempty(P0_current)
        scatter3(P0_current(1), P0_current(2), P0_current(3), 150, [0.8, 0.2, 0.8], 'filled', ...
            'Marker', 's', 'MarkerEdgeColor', [0.6, 0.1, 0.6],  ...
            'DisplayName', 'P_0 (Current Position)');
    end
    
    % 绘制虚拟视场（FOV，使用与3.4节完全相同的函数和参数）
    if ~isempty(P0_current) && ~isempty(d0_current) && ~isempty(L_fov) && ~isempty(alpha_H) && ~isempty(alpha_V)
        % 使用与3.4节图4相同的参数：蓝色[0.0, 0.5, 1.0]，透明度0.12，显示图例
        drawFOVBoundaryWithAlpha_3_5(P0_current, d0_current, L_fov, alpha_H, alpha_V, ...
            [0.0, 0.5, 1.0], 0.12, true);
    end
    
    % 获取碰撞点和路径方向（用于绘制投影平面）
    hitPoint = [];
    pathDirAtHit = [];
    if ~isempty(collisionInfo) && isfield(collisionInfo, 'hitPoint') ...
            && ~isempty(collisionInfo.hitPoint)
        hitPoint = collisionInfo.hitPoint;
        
        if isfield(collisionInfo, 'pathDirAtHit') && ~isempty(collisionInfo.pathDirAtHit)
            pathDirAtHit = collisionInfo.pathDirAtHit;
        end
    end
    
    % 绘制碰撞点（位置）
    if ~isempty(hitPoint)
        scatter3(hitPoint(1), hitPoint(2), hitPoint(3), 200, [1.0, 0.0, 0.0], 'filled', ...
            'Marker', 'p', 'MarkerEdgeColor', [0.6, 0.0, 0.0],  ...
            'DisplayName', 'P_{hit} (Collision Point)');
    end
    
    % 绘制碰撞点的速度方向（pathDirAtHit就是碰撞点处的速度方向）
    if ~isempty(hitPoint) && ~isempty(pathDirAtHit)
        arrowLength = 30;  % 增加箭头长度，使其更明显
        n = pathDirAtHit / norm(pathDirAtHit);
        quiver3(hitPoint(1), hitPoint(2), hitPoint(3), ...
            n(1) * arrowLength, n(2) * arrowLength, n(3) * arrowLength, ...
            'Color', [1.0, 0.0, 0.0],  'MaxHeadSize', 2.0, 'AutoScale', 'off', ...
            'DisplayName', 'Velocity Direction at P_{hit}');
    end
    
    % 绘制投影平面（半透明平面，垂直于路径方向）
    if ~isempty(hitPoint) && ~isempty(pathDirAtHit) && ~isempty(contourResampled)
        drawProjectionPlane(hitPoint, pathDirAtHit, 150);
    end
    
    % 绘制原始轮廓线（如果存在，用细线显示）
    if ~isempty(contourPoints3D) && size(contourPoints3D, 1) >= 2
        contourOriginalClosed = contourPoints3D;
        if norm(contourPoints3D(1,:) - contourPoints3D(end,:)) > 1e-6
            contourOriginalClosed = [contourPoints3D; contourPoints3D(1, :)];
        end
        % 绘制原始轮廓线（细线，灰色，不在图例中显示）
        plot3(contourOriginalClosed(:,1), contourOriginalClosed(:,2), contourOriginalClosed(:,3), ...
            '--', 'Color', [0.6, 0.6, 0.6], ...
            'HandleVisibility', 'off');
        
        % 绘制原始轮廓点（小灰点）
        scatter3(contourPoints3D(:,1), contourPoints3D(:,2), contourPoints3D(:,3), ...
            40, [0.6, 0.6, 0.6], 'filled', ...
            'Marker', 'o', 'MarkerEdgeColor', [0.4, 0.4, 0.4],  ...
            'HandleVisibility', 'off');
    end
    
    % 绘制重采样后的轮廓线（使用重采样后的100个点）
    if ~isempty(contourResampled) && size(contourResampled, 1) >= 2
        % 确保轮廓线是封闭的
        contourClosed = contourResampled;
        if norm(contourResampled(1,:) - contourResampled(end,:)) > 1e-6
            contourClosed = [contourResampled; contourResampled(1, :)];
        end
        
        % 绘制重采样后的轮廓线（橙色粗线，突出显示）
        plot3(contourClosed(:,1), contourClosed(:,2), contourClosed(:,3), ...
            '-', 'Color', [1.0, 0.5, 0.0], 'LineWidth', 4, ...
            'DisplayName', sprintf('Resampled Contour (%d points)', size(contourResampled, 1)));
        
        % 绘制均匀采样的100个轮廓点（橙色大圆点，突出显示）
        scatter3(contourResampled(:,1), contourResampled(:,2), contourResampled(:,3), ...
            150, [1.0, 0.5, 0.0], 'filled', ...
            'Marker', 'o', 'MarkerEdgeColor', [0.8, 0.3, 0.0],  ...
            'DisplayName', sprintf('Resampled Points (%d points)', size(contourResampled, 1)));
    end
    
    % 设置局部视图范围（聚焦在轮廓线区域，突出显示重采样过程）
    if ~isempty(contourResampled) && ~isempty(hitPoint)
        % 收集所有需要显示的点（轮廓点、碰撞点、当前点）
        allPoints = [contourResampled; hitPoint];
        if ~isempty(P0_current)
            allPoints = [allPoints; P0_current];
        end
        if ~isempty(contourPoints3D)
            allPoints = [allPoints; contourPoints3D];
        end
        
        % 计算边界框
        xMin = min(allPoints(:,1));
        xMax = max(allPoints(:,1));
        yMin = min(allPoints(:,2));
        yMax = max(allPoints(:,2));
        zMin = min(allPoints(:,3));
        zMax = max(allPoints(:,3));
        
        % 计算范围大小
        xRange = xMax - xMin;
        yRange = yMax - yMin;
        zRange = zMax - zMin;
        
        % 添加适当的边距（基于范围大小的比例，确保局部视图清晰）
        marginFactor = 0.15;  % 15%的边距
        xMargin = max(xRange * marginFactor, 30);  % 至少30米
        yMargin = max(yRange * marginFactor, 30);
        zMargin = max(zRange * marginFactor, 30);
        
        xMin_local = xMin - xMargin;
        xMax_local = xMax + xMargin;
        yMin_local = yMin - yMargin;
        yMax_local = yMax + yMargin;
        zMin_local = zMin - zMargin;
        zMax_local = zMax + zMargin;
        
        xlim([xMin_local, xMax_local]);
        ylim([yMin_local, yMax_local]);
        zlim([zMin_local, zMax_local]);
        
        fprintf('    Local view range: X[%.1f, %.1f], Y[%.1f, %.1f], Z[%.1f, %.1f]\n', ...
            xMin_local, xMax_local, yMin_local, yMax_local, zMin_local, zMax_local);
    else
        % 如果没有轮廓数据，使用默认范围
        setAxisLabelsAndLimits(workspaceX, workspaceY, workspaceZ);
    end
    
    xlabel('x (m)'); ylabel('y (m)'); zlabel('z (m)');
    legend('Location', 'best', 'FontSize', 10);
    if ~isempty(contourResampled) && ~isempty(contourPoints3D)
        title(sprintf('Figure 1: Contour Extraction & Resampling (Local View)\nOriginal: %d points → Resampled: %d points on edges', ...
            size(contourPoints3D, 1), size(contourResampled, 1)));
    else
        title('Figure 1: Contour Extraction & Resampling (Local View)');
    end
end

function drawReconstructionStep2_ControlPoint(path_initial, startPos, goalPos, obstacle_zones, ...
    collisionInfo, currentState, goalState, debugInfo, ...
    workspaceX, workspaceY, workspaceZ, figureWidth, figureHeight)
% 图2：控制点构造
% 详细展示控制点构造的全过程——选点策略 + 安全偏移 + 方向继承

    figure('Name', '3.5 Figure 2: Deformation Control Point Construction', ...
        'NumberTitle', 'off', 'Position', [100 + figureWidth + 20, 100, figureWidth, figureHeight]);
    hold on; grid on; axis equal; view(3);
    
    % 绘制障碍物（半透明）
    drawObstacles(obstacle_zones, 0.3);
    
    % 绘制重构平面（投影平面，改名为重构平面）
    hitPoint = [];
    pathDir = [];
    if ~isempty(collisionInfo) && isfield(collisionInfo, 'hitPoint') ...
            && isfield(collisionInfo, 'pathDirAtHit')
        hitPoint = collisionInfo.hitPoint;
        pathDir = collisionInfo.pathDirAtHit;
        drawProjectionPlane(hitPoint, pathDir, 150);
        % 注意：drawProjectionPlane内部会设置DisplayName，我们需要确保它显示为"重构平面"
    end
    
    % 绘制碰撞点（位置，与图1完全一致：红色五角星）
    if ~isempty(hitPoint)
        scatter3(hitPoint(1), hitPoint(2), hitPoint(3), 200, [1.0, 0.0, 0.0], 'filled', ...
            'Marker', 'p', 'MarkerEdgeColor', [0.6, 0.0, 0.0],  ...
            'DisplayName', 'P_{hit} (Collision Point)');
    end
    
    % 绘制碰撞点的速度方向（pathDirAtHit就是碰撞点处的速度方向，与图1保持一致）
    if ~isempty(hitPoint) && ~isempty(pathDir)
        arrowLength = 30;  % 与图1一致
        n = pathDir / norm(pathDir);
        quiver3(hitPoint(1), hitPoint(2), hitPoint(3), ...
            n(1) * arrowLength, n(2) * arrowLength, n(3) * arrowLength, ...
            'Color', [1.0, 0.0, 0.0], 'LineWidth', 2.0, 'MaxHeadSize', 2.0, 'AutoScale', 'off', ...
            'DisplayName', 'Velocity Direction at P_{hit}');
    end
    
    % 绘制重采样轮廓点（橙色小圆点，作为候选点，与图1一致）
    if isfield(debugInfo, 'controlPointCandidates') ...
            && ~isempty(debugInfo.controlPointCandidates)
        cps = debugInfo.controlPointCandidates;
        scatter3(cps(:,1), cps(:,2), cps(:,3), 60, [1.0, 0.5, 0.0], 'filled', ...
            'Marker', 'o', 'MarkerEdgeColor', [0.8, 0.3, 0.0],  ...
            'DisplayName', 'Candidate Deformation Control Points');
        
        % 绘制轮廓封闭曲线（橙色细线）
        if size(cps, 1) >= 2
            cpsClosed = [cps; cps(1, :)];
            plot3(cpsClosed(:,1), cpsClosed(:,2), cpsClosed(:,3), ...
                '-', 'Color', [1.0, 0.5, 0.0], ...
                'HandleVisibility', 'off');
        end
    end
    
    % 绘制当前引导路径段（蓝色实线）
    % 绘制初始引导形态（虚线，颜色[0.4, 0.6, 0.9]，与图1一致）
    plot3(path_initial(:,1), path_initial(:,2), path_initial(:,3), ...
        'LineStyle', '--', 'LineWidth', 2.0, 'Color', [0.4, 0.6, 0.9], ...
        'DisplayName', '\it{G}_{ideal} (Initial Guided Morphology)');
    
    % 绘制从轮廓点到路径的距离连线（展示选择策略，使用浅绿色）
    if isfield(debugInfo, 'controlPointCandidates') ...
            && ~isempty(debugInfo.controlPointCandidates)
        cps = debugInfo.controlPointCandidates;
        for i = 1:min(size(cps, 1), 10)  % 限制显示数量
            cp = cps(i, :);
            dists = vecnorm(path_initial - cp, 2, 2);
            [~, closestIdx] = min(dists);
            closestPathPoint = path_initial(closestIdx, :);
            plot3([cp(1), closestPathPoint(1)], ...
                  [cp(2), closestPathPoint(2)], ...
                  [cp(3), closestPathPoint(3)], ...
                  ':', 'Color', [0.6, 0.9, 0.6], 'LineWidth', 1.0, 'HandleVisibility', 'off');
        end
    end
    
    % 绘制选中的轮廓点（绿色空心圆，与橙色候选点区分）
    if isfield(debugInfo, 'selectedControlPoint') ...
            && ~isempty(debugInfo.selectedControlPoint)
        cp_selected = debugInfo.selectedControlPoint;
        scatter3(cp_selected(1), cp_selected(2), cp_selected(3), 180, [0.0, 0.8, 0.0], ...
            'Marker', 'o', 'MarkerEdgeColor', [0.0, 0.6, 0.0], 'MarkerFaceColor', 'none', ...
            'DisplayName', 'Selected Point (Closest to Path)');
        
        % 绘制选中点到路径的最短距离线（绿色粗线强调，不在图例中显示）
        dists = vecnorm(path_initial - cp_selected, 2, 2);
        [~, closestIdx] = min(dists);
        closestPathPoint = path_initial(closestIdx, :);
        plot3([cp_selected(1), closestPathPoint(1)], ...
              [cp_selected(2), closestPathPoint(2)], ...
              [cp_selected(3), closestPathPoint(3)], ...
              '-', 'Color', [0.0, 0.8, 0.0], 'LineWidth', 1.0, 'HandleVisibility', 'off');
    end
    
    % 绘制最终变形控制点（绿色实心圆）及其速度方向
    % 变形控制点应该在重构平面内
    % 变形控制点速度必须与碰撞点速度一致（包括大小和方向）
    cp_final_projected = [];
    cp_final_velocity = [];  % 控制点速度（与碰撞点速度一致）
    if isfield(debugInfo, 'finalControlPoint') ...
            && ~isempty(debugInfo.finalControlPoint)
        if isstruct(debugInfo.finalControlPoint) && isfield(debugInfo.finalControlPoint, 'position')
            cp_final = debugInfo.finalControlPoint.position;
        else
            cp_final = debugInfo.finalControlPoint;
        end
        
        % 确保变形控制点在重构平面内（如果不在，投影到平面）
        if ~isempty(collisionInfo) && isfield(collisionInfo, 'hitPoint') ...
                && isfield(collisionInfo, 'pathDirAtHit')
            hitPoint = collisionInfo.hitPoint;
            pathDir = collisionInfo.pathDirAtHit;
            pathDir_norm = pathDir / norm(pathDir);
            
            % 将控制点投影到重构平面
            vec_to_cp = cp_final - hitPoint;
            dist_along_normal = dot(vec_to_cp, pathDir_norm);
            cp_final_projected = cp_final - dist_along_normal * pathDir_norm;
            
            % 使用投影后的位置
            cp_final = cp_final_projected;
            
            % 计算碰撞点的速度：使用pathDirAtHit的方向和当前状态的速度大小
            % 如果currentState有速度，使用其模长；否则使用巡航速度
            if ~isempty(currentState) && length(currentState) >= 6
                hitVelMag = norm(currentState(4:6));  % 碰撞点速度大小（从当前状态获取）
                if hitVelMag < 1e-6
                    % 如果当前速度为0，使用巡航速度（需要从planner获取，这里使用默认值）
                    hitVelMag = 60.0;  % 默认巡航速度，如果planner不可用
                end
            else
                hitVelMag = 60.0;  % 默认巡航速度
            end
            
            % 控制点速度 = 碰撞点速度（方向为pathDirAtHit，大小为hitVelMag）
            cp_final_velocity = pathDir_norm * hitVelMag;
        else
            cp_final_projected = cp_final;
            % 如果没有碰撞信息，无法确定速度，设为空
            cp_final_velocity = [];
        end
        
        % 绘制变形控制点（绿色实心圆）
        if ~isempty(cp_final_projected)
            scatter3(cp_final_projected(1), cp_final_projected(2), cp_final_projected(3), 200, [0.0, 0.8, 0.0], ...
                'filled', 'Marker', 'o', ...
                'MarkerEdgeColor', [0.0, 0.6, 0.0], ...
                'DisplayName', 'P_{deform} (Deformation Control Point)');
            
            % 绘制变形控制点速度箭头（绿色箭头，与碰撞点速度一致）
            if ~isempty(cp_final_velocity) && norm(cp_final_velocity) > 1e-6
                arrowLength = 30;  % 箭头显示长度（固定，用于可视化）
                vel_norm = cp_final_velocity / norm(cp_final_velocity);
                quiver3(cp_final_projected(1), cp_final_projected(2), cp_final_projected(3), ...
                    vel_norm(1) * arrowLength, vel_norm(2) * arrowLength, vel_norm(3) * arrowLength, ...
                    'Color', [0.0, 0.8, 0.0], 'LineWidth', 2.0, 'MaxHeadSize', 1.5, 'AutoScale', 'off', ...
                    'DisplayName', 'v_{deform} (Deformation Control Velocity, = v_{hit})');
            end
        end
    end
    
    % 绘制偏移距离线（doff，从选中点到最终变形控制点P_deform，绿色虚线）
    if isfield(debugInfo, 'selectedControlPoint') ...
            && ~isempty(debugInfo.selectedControlPoint) ...
            && ~isempty(cp_final_projected)
        cp_selected = debugInfo.selectedControlPoint;
        
        % 直接连接选中点和变形控制点P_deform（绿色虚线）
        plot3([cp_selected(1), cp_final_projected(1)], ...
              [cp_selected(2), cp_final_projected(2)], ...
              [cp_selected(3), cp_final_projected(3)], ...
              '--', 'Color', [0.0, 0.8, 0.0], ...
              'DisplayName', 'd_{off} (Offset Distance)');
    end
    
    % 绘制当前点（P0，与图1保持一致：紫色方块）
    scatter3(currentState(1), currentState(2), currentState(3), 150, [0.8, 0.2, 0.8], 'filled', ...
        'Marker', 's', 'MarkerEdgeColor', [0.6, 0.1, 0.6],  ...
        'DisplayName', 'P_0 (Current Position)');
    
    % 绘制当前点的速度方向（紫色箭头，与P0颜色一致）
    currentVel = currentState(4:6);
    if norm(currentVel) > 1e-6
        currentVel_normalized = currentVel / norm(currentVel);
        arrowLength = 30;
        quiver3(currentState(1), currentState(2), currentState(3), ...
            currentVel_normalized(1) * arrowLength, ...
            currentVel_normalized(2) * arrowLength, ...
            currentVel_normalized(3) * arrowLength, ...
            'Color', [0.8, 0.2, 0.8], 'LineWidth', 3.0, 'MaxHeadSize', 1.5, 'AutoScale', 'off', ...
            'DisplayName', 'v_0 (Current Velocity)');
    end
    
    % 设置局部视图范围（聚焦在控制点创建过程）
    allPoints = [];
    
    % 收集所有相关点
    if ~isempty(currentState)
        allPoints = [allPoints; currentState(1:3)];
    end
    if ~isempty(hitPoint)
        allPoints = [allPoints; hitPoint];
    end
    if isfield(debugInfo, 'controlPointCandidates') && ~isempty(debugInfo.controlPointCandidates)
        allPoints = [allPoints; debugInfo.controlPointCandidates];
    end
    if isfield(debugInfo, 'selectedControlPoint') && ~isempty(debugInfo.selectedControlPoint)
        allPoints = [allPoints; debugInfo.selectedControlPoint];
    end
    if isfield(debugInfo, 'finalControlPoint') && ~isempty(debugInfo.finalControlPoint)
        if isstruct(debugInfo.finalControlPoint) && isfield(debugInfo.finalControlPoint, 'position')
            allPoints = [allPoints; debugInfo.finalControlPoint.position];
        else
            allPoints = [allPoints; debugInfo.finalControlPoint];
        end
    end
    
    if ~isempty(allPoints)
        % 计算边界框
        xMin = min(allPoints(:,1));
        xMax = max(allPoints(:,1));
        yMin = min(allPoints(:,2));
        yMax = max(allPoints(:,2));
        zMin = min(allPoints(:,3));
        zMax = max(allPoints(:,3));
        
        % 计算范围大小
        xRange = xMax - xMin;
        yRange = yMax - yMin;
        zRange = zMax - zMin;
        
        % 添加适当的边距（基于范围大小的比例，确保局部视图清晰）
        marginFactor = 0.2;  % 20%的边距
        xMargin = max(xRange * marginFactor, 40);  % 至少40米
        yMargin = max(yRange * marginFactor, 40);
        zMargin = max(zRange * marginFactor, 40);
        
        xMin_local = xMin - xMargin;
        xMax_local = xMax + xMargin;
        yMin_local = yMin - yMargin;
        yMax_local = yMax + yMargin;
        zMin_local = zMin - zMargin;
        zMax_local = zMax + zMargin;
        
        xlim([xMin_local, xMax_local]);
        ylim([yMin_local, yMax_local]);
        zlim([zMin_local, zMax_local]);
        
        fprintf('    Local view range: X[%.1f, %.1f], Y[%.1f, %.1f], Z[%.1f, %.1f]\n', ...
            xMin_local, xMax_local, yMin_local, yMax_local, zMin_local, zMax_local);
    else
        % 如果没有相关点，使用默认范围
        setAxisLabelsAndLimits(workspaceX, workspaceY, workspaceZ);
    end
    
    xlabel('x (m)'); ylabel('y (m)'); zlabel('z (m)');
    legend('Location', 'best', 'FontSize', 9);
    title('Figure 2: Deformation Control Point Construction (Local View)');
end

function drawReconstructionStep3_TwoSegments(path_initial, startPos, goalPos, obstacle_zones, ...
    collisionInfo, startState, currentState, goalState, debugInfo, ...
    workspaceX, workspaceY, workspaceZ, figureWidth, figureHeight)
% 图3：两段引导形态生成
% 清晰区分两段轨迹，展示它们如何通过控制点连接
% 展示起点、当前点、碰撞点、控制点、终点的位置和速度
% 
% 数据来源（全部使用传入参数，不自行计算）：
%   - path_initial: 初始引导形态（从3.4节加载）
%   - startPos, startState: 起点位置和状态（从3.3节加载）
%   - goalPos, goalState: 终点位置和状态（从3.3节加载）
%   - currentState: 当前点状态（从3.4节的P0_contour和d0_contour计算）
%   - collisionInfo: 碰撞信息（从3.4节加载，包含hitPoint和pathDirAtHit）
%   - obstacle_zones: 障碍物（从3.4节加载）
%   - debugInfo: 重构调试信息（包含finalControlPoint, path1, path2）

    % 确保 debugInfo 存在
    if nargin < 9 || isempty(debugInfo)
        debugInfo = struct();
    end

    % 调试输出：检查传入的数据
    fprintf('    [DEBUG] Figure 3 data check:\n');
    fprintf('      collisionInfo: %s\n', mat2str(~isempty(collisionInfo)));
    if ~isempty(collisionInfo)
        fprintf('        hitPoint: %s\n', mat2str(isfield(collisionInfo, 'hitPoint') && ~isempty(collisionInfo.hitPoint)));
        if isfield(collisionInfo, 'hitPoint') && ~isempty(collisionInfo.hitPoint)
            fprintf('        hitPoint value: [%.1f, %.1f, %.1f]\n', collisionInfo.hitPoint(1), collisionInfo.hitPoint(2), collisionInfo.hitPoint(3));
        end
        fprintf('        hitVelocity: %s\n', mat2str(isfield(collisionInfo, 'hitVelocity') && ~isempty(collisionInfo.hitVelocity)));
    end
    fprintf('      debugInfo: %s\n', mat2str(~isempty(debugInfo)));
    if ~isempty(debugInfo)
        fprintf('        finalControlPoint: %s\n', mat2str(isfield(debugInfo, 'finalControlPoint') && ~isempty(debugInfo.finalControlPoint)));
        if isfield(debugInfo, 'finalControlPoint') && ~isempty(debugInfo.finalControlPoint)
            if isstruct(debugInfo.finalControlPoint) && isfield(debugInfo.finalControlPoint, 'position')
                fprintf('        finalControlPoint.position: [%.1f, %.1f, %.1f]\n', debugInfo.finalControlPoint.position(1), debugInfo.finalControlPoint.position(2), debugInfo.finalControlPoint.position(3));
            elseif isnumeric(debugInfo.finalControlPoint)
                fprintf('        finalControlPoint: [%.1f, %.1f, %.1f]\n', debugInfo.finalControlPoint(1), debugInfo.finalControlPoint(2), debugInfo.finalControlPoint(3));
            end
        end
    end
    fprintf('      goalPos: %s\n', mat2str(~isempty(goalPos)));
    if ~isempty(goalPos)
        fprintf('        goalPos value: [%.1f, %.1f, %.1f]\n', goalPos(1), goalPos(2), goalPos(3));
    end
    fprintf('      goalState: %s\n', mat2str(~isempty(goalState)));
    if ~isempty(goalState) && length(goalState) >= 6
        fprintf('        goalState: pos=[%.1f, %.1f, %.1f], vel=[%.1f, %.1f, %.1f]\n', ...
            goalState(1), goalState(2), goalState(3), goalState(4), goalState(5), goalState(6));
    end

    figure('Name', '3.5 Figure 3: Two-Segment Morphology Generation', ...
        'NumberTitle', 'off', 'Position', [100 + 2*(figureWidth+20), 100, figureWidth, figureHeight]);
    hold on; grid on; axis equal; view(3);
    
    arrowLength = 30;  % 速度箭头显示长度
    
    % 先绘制背景元素（障碍物、路径等），最后绘制关键点，确保关键点不被遮挡
    % 绘制障碍物（半透明）
    drawObstacles(obstacle_zones, 0.3);
    
    % 绘制初始引导形态（虚线，颜色[0.4, 0.6, 0.9]，与图1一致）
    plot3(path_initial(:,1), path_initial(:,2), path_initial(:,3), ...
        'LineStyle', '--', 'LineWidth', 2.0, 'Color', [0.4, 0.6, 0.9], ...
        'DisplayName', '\it{G}_{ideal} (Initial Guided Morphology)');
    
    % 绘制起点（绿色圆）及其速度方向（使用传入的startState）
    scatter3(startPos(1), startPos(2), startPos(3), 150, [0.0, 0.8, 0.0], 'filled', ...
        'Marker', 'o', 'MarkerEdgeColor', [0.0, 0.6, 0.0],  ...
        'DisplayName', 'P_{start} (Start Position)');
    if ~isempty(startState) && length(startState) >= 6
        startVel = startState(4:6);
        if norm(startVel) > 1e-6
            startVel_norm = startVel / norm(startVel);
            quiver3(startPos(1), startPos(2), startPos(3), ...
                startVel_norm(1) * arrowLength, startVel_norm(2) * arrowLength, startVel_norm(3) * arrowLength, ...
                'Color', [0.0, 0.8, 0.0],  'MaxHeadSize', 1.5, 'AutoScale', 'off', ...
                'DisplayName', 'v_{start} (Start Velocity)');
        end
    end
    
    % 绘制当前点（P0，紫色方块，与图2一致）及其速度方向（使用传入的currentState）
    if ~isempty(currentState) && length(currentState) >= 6
        currentPos = currentState(1:3);
        currentVel = currentState(4:6);
        
        % 绘制当前点位置（紫色方块，与图2一致）
        scatter3(currentPos(1), currentPos(2), currentPos(3), 150, [0.8, 0.2, 0.8], 'filled', ...
            'Marker', 's', 'MarkerEdgeColor', [0.6, 0.1, 0.6],  ...
            'DisplayName', 'P_0 (Current Position)');
        
        % 绘制当前点速度方向（紫色箭头，与图2一致）
        if norm(currentVel) > 1e-6
            currentVel_norm = currentVel / norm(currentVel);
            quiver3(currentPos(1), currentPos(2), currentPos(3), ...
                currentVel_norm(1) * arrowLength, currentVel_norm(2) * arrowLength, currentVel_norm(3) * arrowLength, ...
                'Color', [0.8, 0.2, 0.8],  'MaxHeadSize', 1.5, 'AutoScale', 'off', ...
                'DisplayName', 'v_0 (Current Velocity)');
        end
    end
    
    % 绘制碰撞点（红色五角星，与图2一致）及其速度方向
    % 所有数据都从传入的collisionInfo获取，不自行生成
    hitPoint = [];
    hitVelocity = [];
    if ~isempty(collisionInfo) && isfield(collisionInfo, 'hitPoint') && ~isempty(collisionInfo.hitPoint)
        hitPoint = collisionInfo.hitPoint(:)';  % 使用传入的碰撞点位置
        if length(hitPoint) >= 3
            % 绘制碰撞点位置（红色五角星，与图2一致）
            scatter3(hitPoint(1), hitPoint(2), hitPoint(3), 200, [1.0, 0.0, 0.0], ...
                'filled', 'Marker', 'p', ...
                'MarkerEdgeColor', [0.6, 0.0, 0.0], ...
                'DisplayName', 'P_{hit} (Collision Point)');
            fprintf('      ✓ Drew hitPoint at [%.1f, %.1f, %.1f]\n', hitPoint(1), hitPoint(2), hitPoint(3));
            
            % 使用传入的hitVelocity（从3.4节保存，不自行计算）
            if isfield(collisionInfo, 'hitVelocity') && ~isempty(collisionInfo.hitVelocity)
                hitVelocity = collisionInfo.hitVelocity(:)';  % 使用3.4节保存的完整速度
                fprintf('      ✓ Using hitVelocity from 3.4: [%.1f, %.1f, %.1f]\n', hitVelocity(1), hitVelocity(2), hitVelocity(3));
            elseif isfield(collisionInfo, 'pathDirAtHit') && ~isempty(collisionInfo.pathDirAtHit) ...
                    && ~isempty(currentState) && length(currentState) >= 6
                % 如果3.4节没有保存hitVelocity，使用pathDirAtHit和currentState计算（不推荐，但作为回退）
                pathDir = collisionInfo.pathDirAtHit(:)';
                if norm(pathDir) > 1e-6
                    pathDir_norm = pathDir / norm(pathDir);
                    hitVelMag = norm(currentState(4:6));
                    if hitVelMag > 1e-6
                        hitVelocity = pathDir_norm * hitVelMag;
                        fprintf('      ⚠ Computed hitVelocity from pathDirAtHit + currentState: [%.1f, %.1f, %.1f]\n', hitVelocity(1), hitVelocity(2), hitVelocity(3));
                    end
                end
            else
                fprintf('      ✗ Cannot compute hitVelocity: missing pathDirAtHit or currentState\n');
            end
            
            % 绘制碰撞点速度方向箭头（红色箭头）
            if ~isempty(hitVelocity) && norm(hitVelocity) > 1e-6
                hitVel_norm = hitVelocity / norm(hitVelocity);
                quiver3(hitPoint(1), hitPoint(2), hitPoint(3), ...
                    hitVel_norm(1) * arrowLength, hitVel_norm(2) * arrowLength, hitVel_norm(3) * arrowLength, ...
                    'Color', [1.0, 0.0, 0.0],  'MaxHeadSize', 1.5, 'AutoScale', 'off', ...
                    'DisplayName', 'v_{hit} (Collision Velocity)');
                fprintf('      ✓ Drew hitVelocity arrow\n');
            else
                fprintf('      ✗ Cannot draw hitVelocity arrow: hitVelocity is empty or zero\n');
            end
        else
            fprintf('      ✗ hitPoint length < 3: %d\n', length(hitPoint));
        end
    else
        fprintf('      ✗ collisionInfo is empty or missing hitPoint\n');
    end
    
    % 绘制最终变形控制点（绿色五角星）及其速度方向（使用传入的debugInfo，速度与碰撞点速度一致）
    cp_final = [];
    if ~isempty(debugInfo) && isfield(debugInfo, 'finalControlPoint') ...
            && ~isempty(debugInfo.finalControlPoint)
        if isstruct(debugInfo.finalControlPoint) && isfield(debugInfo.finalControlPoint, 'position')
            cp_final = debugInfo.finalControlPoint.position(:)';  % 确保是行向量
            fprintf('      ✓ Extracted control point from struct.position: [%.1f, %.1f, %.1f]\n', cp_final(1), cp_final(2), cp_final(3));
        elseif isnumeric(debugInfo.finalControlPoint) && length(debugInfo.finalControlPoint) >= 3
            cp_final = debugInfo.finalControlPoint(:)';  % 确保是行向量
            fprintf('      ✓ Extracted control point from numeric: [%.1f, %.1f, %.1f]\n', cp_final(1), cp_final(2), cp_final(3));
        else
            fprintf('      ✗ finalControlPoint format not recognized\n');
        end
    else
        fprintf('      ✗ debugInfo is empty or missing finalControlPoint\n');
    end
    
    % 绘制控制点（如果存在）
    if ~isempty(cp_final) && length(cp_final) >= 3
        scatter3(cp_final(1), cp_final(2), cp_final(3), 200, [0.0, 0.8, 0.0], ...
            'filled', 'Marker', 'p', ...
            'MarkerEdgeColor', [0.0, 0.6, 0.0], ...
            'DisplayName', 'P_{ctrl} (Control Point)');
        fprintf('      ✓ Drew control point at [%.1f, %.1f, %.1f]\n', cp_final(1), cp_final(2), cp_final(3));
        
        % 控制点速度 = 碰撞点速度（与图2一致）
        if ~isempty(hitVelocity) && norm(hitVelocity) > 1e-6
            cp_vel_norm = hitVelocity / norm(hitVelocity);
            quiver3(cp_final(1), cp_final(2), cp_final(3), ...
                cp_vel_norm(1) * arrowLength, cp_vel_norm(2) * arrowLength, cp_vel_norm(3) * arrowLength, ...
                'Color', [0.0, 0.8, 0.0],  'MaxHeadSize', 1.5, 'AutoScale', 'off', ...
                'DisplayName', 'v_{ctrl} (Control Velocity, = v_{hit})');
            fprintf('      ✓ Drew control point velocity arrow\n');
        else
            fprintf('      ✗ Cannot draw control point velocity: hitVelocity is empty or zero\n');
        end
    else
        fprintf('      ✗ Cannot draw control point: cp_final is empty or length < 3\n');
    end
    
    % 绘制终点（红色圆）及其速度方向（使用传入的goalState）
    if ~isempty(goalPos) && (isnumeric(goalPos) || isvector(goalPos)) && length(goalPos) >= 3
        scatter3(goalPos(1), goalPos(2), goalPos(3), 150, [0.8, 0.0, 0.0], 'filled', ...
            'Marker', 'o', 'MarkerEdgeColor', [0.6, 0.0, 0.0],  ...
            'DisplayName', 'P_{goal} (Goal Position)');
        fprintf('      ✓ Drew goal position at [%.1f, %.1f, %.1f]\n', goalPos(1), goalPos(2), goalPos(3));
        
        if ~isempty(goalState) && length(goalState) >= 6
            goalVel = goalState(4:6);
            if norm(goalVel) > 1e-6
                goalVel_norm = goalVel / norm(goalVel);
                quiver3(goalPos(1), goalPos(2), goalPos(3), ...
                    goalVel_norm(1) * arrowLength, goalVel_norm(2) * arrowLength, goalVel_norm(3) * arrowLength, ...
                    'Color', [0.8, 0.0, 0.0],  'MaxHeadSize', 1.5, 'AutoScale', 'off', ...
                    'DisplayName', 'v_{goal} (Goal Velocity)');
                fprintf('      ✓ Drew goal velocity arrow: [%.1f, %.1f, %.1f]\n', goalVel(1), goalVel(2), goalVel(3));
            else
                fprintf('      ✗ Cannot draw goal velocity: goalVel is zero\n');
            end
        else
            fprintf('      ✗ Cannot draw goal velocity: goalState is empty or length < 6\n');
        end
    else
        fprintf('      ✗ Cannot draw goal position: goalPos is empty or length < 3\n');
    end
    
    % 注意：G1和G2两段引导形态在图4中显示，图3只显示关键点
    
    % 最后重新绘制关键点，确保它们不被遮挡（使用更大的标记和更明显的颜色）
    % 重新绘制碰撞点（确保在最上层）
    if exist('hitPoint', 'var') && ~isempty(hitPoint) && length(hitPoint) >= 3
        scatter3(hitPoint(1), hitPoint(2), hitPoint(3), 300, [1.0, 0.0, 0.0], ...
            'filled', 'Marker', 'p', ...
            'MarkerEdgeColor', [0.8, 0.0, 0.0], ...
            'HandleVisibility', 'off');  % 不重复显示在图例中
        fprintf('      ✓ Re-drew hitPoint (top layer) at [%.1f, %.1f, %.1f]\n', hitPoint(1), hitPoint(2), hitPoint(3));
    end
    
    % 重新绘制控制点（确保在最上层）
    % 如果cp_final不存在，从debugInfo重新提取
    if ~exist('cp_final', 'var') || isempty(cp_final)
        if ~isempty(debugInfo) && isfield(debugInfo, 'finalControlPoint') ...
                && ~isempty(debugInfo.finalControlPoint)
            if isstruct(debugInfo.finalControlPoint) && isfield(debugInfo.finalControlPoint, 'position')
                cp_final = debugInfo.finalControlPoint.position(:)';
            elseif isnumeric(debugInfo.finalControlPoint) && length(debugInfo.finalControlPoint) >= 3
                cp_final = debugInfo.finalControlPoint(:)';
            end
        end
    end
    
    if exist('cp_final', 'var') && ~isempty(cp_final) && length(cp_final) >= 3
        scatter3(cp_final(1), cp_final(2), cp_final(3), 300, [0.0, 0.8, 0.0], ...
            'filled', 'Marker', 'p', ...
            'MarkerEdgeColor', [0.0, 0.6, 0.0], ...
            'HandleVisibility', 'off');  % 不重复显示在图例中
        fprintf('      ✓ Re-drew control point (top layer) at [%.1f, %.1f, %.1f]\n', cp_final(1), cp_final(2), cp_final(3));
    else
        fprintf('      ✗ Cannot re-draw control point: cp_final is empty or invalid\n');
    end
    
    % 重新绘制终点（确保在最上层）
    if ~isempty(goalPos) && (isnumeric(goalPos) || isvector(goalPos)) && length(goalPos) >= 3
        scatter3(goalPos(1), goalPos(2), goalPos(3), 250, [0.8, 0.0, 0.0], 'filled', ...
            'Marker', 'o', 'MarkerEdgeColor', [0.6, 0.0, 0.0],  ...
            'HandleVisibility', 'off');  % 不重复显示在图例中
        fprintf('      ✓ Re-drew goal position (top layer) at [%.1f, %.1f, %.1f]\n', goalPos(1), goalPos(2), goalPos(3));
    end
    
    setAxisLabelsAndLimits(workspaceX, workspaceY, workspaceZ);
    legend('Location', 'best', 'FontSize', 9);
    title('Step 3: Key Points for Morphology Reconstruction');
end

function drawReconstructionStep4_MergePaths(path_initial, startPos, goalPos, obstacle_zones, ...
    collisionInfo, startState, currentState, goalState, segment0, debugInfo, path_reconstructed, success, ...
    workspaceX, workspaceY, workspaceZ, figureWidth, figureHeight)
% 图4：形态合并与完整绕行路径
% 对比原始路径和重构路径，突出collision-free bypass的效果
% 
% 数据来源（全部使用传入参数，不自行生成）：
%   - path_initial: 初始引导形态（从3.4节加载）
%   - startPos, startState: 起点位置和状态（从3.3节加载）
%   - goalPos, goalState: 终点位置和状态（从3.3节加载）
%   - currentState: 当前点状态（从3.4节的P0_contour和d0_contour计算）
%   - collisionInfo: 碰撞信息（从3.4节加载，包含hitPoint和pathDirAtHit）
%   - obstacle_zones: 障碍物（从3.4节加载）
%   - debugInfo: 重构调试信息（包含finalControlPoint）
%   - path_reconstructed: 重构后的路径（从reconstructMorphology生成）

    % 确保 debugInfo 存在
    if nargin < 10 || isempty(debugInfo)
        debugInfo = struct();
    end
    if nargin < 12 || isempty(success)
        success = false;
    end

    figure('Name', '3.5 Figure 4: Morphology Concatenation & Final Result', ...
        'NumberTitle', 'off', 'Position', [100 + 3*(figureWidth+20), 100, figureWidth, figureHeight]);
    hold on; grid on; axis equal; view(3);
    
    % 绘制障碍物（半透明）
    drawObstacles(obstacle_zones, 0.3);
    
    % 绘制初始引导形态（虚线，颜色[0.4, 0.6, 0.9]，与图1一致）
    plot3(path_initial(:,1), path_initial(:,2), path_initial(:,3), ...
        'LineStyle', '--', 'LineWidth', 2.0, 'Color', [0.4, 0.6, 0.9], ...
        'DisplayName', '\it{G}_{ideal} (Initial Guided Morphology)');
    
    arrowLength = 50;  % 速度箭头显示长度
    
    % 绘制起点（绿色圆）及其速度方向（使用传入的startState）
    if ~isempty(startPos) && length(startPos) >= 3
        scatter3(startPos(1), startPos(2), startPos(3), 150, [0.0, 0.8, 0.0], 'filled', ...
            'Marker', 'o', 'MarkerEdgeColor', [0.0, 0.6, 0.0],  ...
            'DisplayName', 'P_{start} (Start Position)');
        
        if ~isempty(startState) && length(startState) >= 6
            startVel = startState(4:6);
            if norm(startVel) > 1e-6
                startVel_norm = startVel / norm(startVel);
                quiver3(startPos(1), startPos(2), startPos(3), ...
                    startVel_norm(1) * arrowLength, startVel_norm(2) * arrowLength, startVel_norm(3) * arrowLength, ...
                    'Color', [0.0, 0.8, 0.0], 'LineWidth', 2.0, 'MaxHeadSize', 1.5, 'AutoScale', 'off', ...
                    'DisplayName', 'v_{start} (Start Velocity)');
            end
        end
    end
    
    % 绘制当前点（P0，紫色方块，与图2一致）及其速度方向（使用传入的currentState）
    if ~isempty(currentState) && length(currentState) >= 6
        currentPos = currentState(1:3);
        currentVel = currentState(4:6);
        
        scatter3(currentPos(1), currentPos(2), currentPos(3), 150, [0.8, 0.2, 0.8], 'filled', ...
            'Marker', 's', 'MarkerEdgeColor', [0.6, 0.1, 0.6],  ...
            'DisplayName', 'P_0 (Current Position)');
        
        if norm(currentVel) > 1e-6
            currentVel_norm = currentVel / norm(currentVel);
            quiver3(currentPos(1), currentPos(2), currentPos(3), ...
                currentVel_norm(1) * arrowLength, currentVel_norm(2) * arrowLength, currentVel_norm(3) * arrowLength, ...
                'Color', [0.8, 0.2, 0.8], 'LineWidth', 2.0, 'MaxHeadSize', 1.5, 'AutoScale', 'off', ...
                'DisplayName', 'v_0 (Current Velocity)');
        end
    end
    
    % 绘制碰撞点（红色五角星，与图2一致）及其速度方向（使用传入的collisionInfo）
    hitPoint = [];
    hitVelocity = [];
    if ~isempty(collisionInfo) && isfield(collisionInfo, 'hitPoint') && ~isempty(collisionInfo.hitPoint)
        hitPoint = collisionInfo.hitPoint(:)';
        if length(hitPoint) >= 3
            scatter3(hitPoint(1), hitPoint(2), hitPoint(3), 200, [1.0, 0.0, 0.0], 'filled', ...
                'Marker', 'p', 'MarkerEdgeColor', [0.6, 0.0, 0.0], ...
                'DisplayName', 'P_{hit} (Collision Point)');
            
            % 使用传入的hitVelocity（从3.4节保存，不自行计算）
            if isfield(collisionInfo, 'hitVelocity') && ~isempty(collisionInfo.hitVelocity)
                hitVelocity = collisionInfo.hitVelocity(:)';  % 使用3.4节保存的完整速度
            elseif isfield(collisionInfo, 'pathDirAtHit') && ~isempty(collisionInfo.pathDirAtHit) ...
                    && ~isempty(currentState) && length(currentState) >= 6
                % 如果3.4节没有保存hitVelocity，使用pathDirAtHit和currentState计算（不推荐，但作为回退）
                pathDir = collisionInfo.pathDirAtHit(:)';
                if norm(pathDir) > 1e-6
                    pathDir_norm = pathDir / norm(pathDir);
                    hitVelMag = norm(currentState(4:6));
                    if hitVelMag > 1e-6
                        hitVelocity = pathDir_norm * hitVelMag;
                    end
                end
            end
            
            % 绘制碰撞点速度方向箭头（红色箭头）
            if ~isempty(hitVelocity) && norm(hitVelocity) > 1e-6
                hitVel_norm = hitVelocity / norm(hitVelocity);
                quiver3(hitPoint(1), hitPoint(2), hitPoint(3), ...
                    hitVel_norm(1) * arrowLength, hitVel_norm(2) * arrowLength, hitVel_norm(3) * arrowLength, ...
                    'Color', [1.0, 0.0, 0.0], 'LineWidth', 2.0, 'MaxHeadSize', 1.5, 'AutoScale', 'off', ...
                    'DisplayName', 'v_{hit} (Collision Velocity)');
            end
        end
    end
    
    % 绘制变形控制点（绿色五角星）及其速度方向（使用传入的debugInfo，速度与碰撞点速度一致）
    cp_final = [];
    if ~isempty(debugInfo) && isfield(debugInfo, 'finalControlPoint') ...
            && ~isempty(debugInfo.finalControlPoint)
        if isstruct(debugInfo.finalControlPoint) && isfield(debugInfo.finalControlPoint, 'position')
            cp_final = debugInfo.finalControlPoint.position(:)';
        elseif isnumeric(debugInfo.finalControlPoint) && length(debugInfo.finalControlPoint) >= 3
            cp_final = debugInfo.finalControlPoint(:)';
        end
    end
    
    if ~isempty(cp_final) && length(cp_final) >= 3
        scatter3(cp_final(1), cp_final(2), cp_final(3), 200, [0.0, 0.8, 0.0], ...
            'filled', 'Marker', 'p', ...
            'MarkerEdgeColor', [0.0, 0.6, 0.0], ...
            'DisplayName', 'P_{ctrl} (Control Point)');
        
        % 控制点速度 = 碰撞点速度（与图2一致）
        if ~isempty(hitVelocity) && norm(hitVelocity) > 1e-6
            cp_vel_norm = hitVelocity / norm(hitVelocity);
            quiver3(cp_final(1), cp_final(2), cp_final(3), ...
                cp_vel_norm(1) * arrowLength, cp_vel_norm(2) * arrowLength, cp_vel_norm(3) * arrowLength, ...
                'Color', [0.0, 0.8, 0.0], 'LineWidth', 2.0, 'MaxHeadSize', 1.5, 'AutoScale', 'off', ...
                'DisplayName', 'v_{ctrl} (Control Velocity, = v_{hit})');
        end
    end
    
    % 绘制终点（红色圆）及其速度方向（使用传入的goalState）
    % 确保goalPos是行向量
    if ~isempty(goalPos)
        goalPos = goalPos(:)';  % 转换为行向量
    end
    if ~isempty(goalPos) && length(goalPos) >= 3
        try
            scatter3(goalPos(1), goalPos(2), goalPos(3), 150, [0.8, 0.0, 0.0], 'filled', ...
                'Marker', 'o', 'MarkerEdgeColor', [0.6, 0.0, 0.0],  ...
                'DisplayName', 'P_{goal} (Goal Position)');
            
            if ~isempty(goalState) && length(goalState) >= 6
                goalVel = goalState(4:6);
                if norm(goalVel) > 1e-6
                    goalVel_norm = goalVel / norm(goalVel);
                    quiver3(goalPos(1), goalPos(2), goalPos(3), ...
                        goalVel_norm(1) * arrowLength, goalVel_norm(2) * arrowLength, goalVel_norm(3) * arrowLength, ...
                        'Color', [0.8, 0.0, 0.0], 'LineWidth', 2.0, 'MaxHeadSize', 1.5, 'AutoScale', 'off', ...
                        'DisplayName', 'v_{goal} (Goal Velocity)');
                end
            end
        catch ME
            fprintf('      ✗ Error drawing goal point: %s\n', ME.message);
        end
    end
    
    % 提取当前点和目标点的位置（用于fallback绘制）
    currentPos_for_G1 = [];
    goalPos_for_G2 = [];
    if ~isempty(currentState) && length(currentState) >= 6
        currentPos_for_G1 = currentState(1:3);
        if iscolumn(currentPos_for_G1)
            currentPos_for_G1 = currentPos_for_G1';  % 转换为行向量
        end
    end
    if ~isempty(goalState) && length(goalState) >= 6
        goalPos_for_G2 = goalState(1:3);
        if iscolumn(goalPos_for_G2)
            goalPos_for_G2 = goalPos_for_G2';  % 转换为行向量
        end
    elseif ~isempty(goalPos) && length(goalPos) >= 3
        goalPos_for_G2 = goalPos(:)';
    end
    
    % 绘制 Segment 1: Current State → Deformation Control Point（青色粗实线）
    % 注意：即使规划失败，path1也会被保留在debugInfo中，这里总是显示它
    fprintf('      [DEBUG] Checking for path1 in debugInfo...\n');
    if ~isempty(debugInfo)
        fprintf('        debugInfo is not empty\n');
        if isfield(debugInfo, 'path1')
            fprintf('        debugInfo.path1 exists, size: %s\n', mat2str(size(debugInfo.path1)));
            if ~isempty(debugInfo.path1)
                fprintf('        debugInfo.path1 is not empty, first point: [%.2f, %.2f, %.2f]\n', ...
                    debugInfo.path1(1,1), debugInfo.path1(1,2), debugInfo.path1(1,3));
            else
                fprintf('        debugInfo.path1 is empty\n');
            end
        else
            fprintf('        debugInfo.path1 does not exist\n');
        end
    else
        fprintf('        debugInfo is empty\n');
    end
    
    hasPath1 = isfield(debugInfo, 'path1') && ~isempty(debugInfo.path1);
    if hasPath1
        try
            % 检查第一段是否可行（即使不可行也显示，但用虚线表示）
            isFeasible1 = isfield(debugInfo, 'info1') && ~isempty(debugInfo.info1) ...
                && isfield(debugInfo.info1, 'isFeasible') && debugInfo.info1.isFeasible;
            if isFeasible1
                plot3(debugInfo.path1(:,1), debugInfo.path1(:,2), debugInfo.path1(:,3), ...
                    'Color', [0.0, 0.8, 0.8], 'LineWidth', 4.0, ...
                    'DisplayName', '\it{G}_1: P_0 → P_{deform}');
            else
                % 即使不可行，也显示路径（用虚线表示）
                plot3(debugInfo.path1(:,1), debugInfo.path1(:,2), debugInfo.path1(:,3), ...
                    '--', 'Color', [0.0, 0.8, 0.8], 'LineWidth', 3.0, ...
                    'DisplayName', '\it{G}_1: P_0 → P_{deform} (Infeasible)');
            end
            fprintf('      ✓ Drew G1 (Segment 1): %d points (feasible=%d)\n', ...
                size(debugInfo.path1, 1), isFeasible1);
        catch ME
            fprintf('      ✗ Error drawing G1: %s\n', ME.message);
            fprintf('        Error location: %s\n', ME.stack(1).name);
            fprintf('        Error line: %d\n', ME.stack(1).line);
        end
    else
        % 如果没有 path1，至少显示一条从当前点到变形控制点的直线（虚线）
        if ~isempty(cp_final) && length(cp_final) >= 3 && ~isempty(currentPos_for_G1) && length(currentPos_for_G1) >= 3
            plot3([currentPos_for_G1(1), cp_final(1)], ...
                  [currentPos_for_G1(2), cp_final(2)], ...
                  [currentPos_for_G1(3), cp_final(3)], ...
                  '--', 'Color', [0.0, 0.8, 0.8], 'LineWidth', 3.0, ...
                  'DisplayName', '\it{G}_1: P_0 → P_{deform} (Not Available)');
            fprintf('      ⚠ Drew G1 as dashed line (path1 not available): from [%.1f, %.1f, %.1f] to [%.1f, %.1f, %.1f]\n', ...
                currentPos_for_G1(1), currentPos_for_G1(2), currentPos_for_G1(3), cp_final(1), cp_final(2), cp_final(3));
        else
            fprintf('      ✗ Cannot draw G1: missing currentPos or cp_final\n');
            if isempty(currentPos_for_G1)
                fprintf('        currentPos_for_G1 is empty\n');
            end
            if isempty(cp_final)
                fprintf('        cp_final is empty\n');
            end
        end
    end
    
    % 绘制 Segment 2: Deformation Control Point → Goal State（品红色粗实线）
    % 注意：即使规划失败，path2也会被保留在debugInfo中，这里总是显示它
    fprintf('      [DEBUG] Checking for path2 in debugInfo...\n');
    if ~isempty(debugInfo)
        if isfield(debugInfo, 'path2')
            fprintf('        debugInfo.path2 exists, size: %s\n', mat2str(size(debugInfo.path2)));
            if ~isempty(debugInfo.path2)
                fprintf('        debugInfo.path2 is not empty, first point: [%.2f, %.2f, %.2f]\n', ...
                    debugInfo.path2(1,1), debugInfo.path2(1,2), debugInfo.path2(1,3));
            else
                fprintf('        debugInfo.path2 is empty\n');
            end
        else
            fprintf('        debugInfo.path2 does not exist\n');
        end
    end
    
    hasPath2 = isfield(debugInfo, 'path2') && ~isempty(debugInfo.path2);
    if hasPath2
        try
            % 检查第二段是否可行（即使不可行也显示，但用虚线表示）
            isFeasible2 = isfield(debugInfo, 'info2') && ~isempty(debugInfo.info2) ...
                && isfield(debugInfo.info2, 'isFeasible') && debugInfo.info2.isFeasible;
            if isFeasible2
                plot3(debugInfo.path2(:,1), debugInfo.path2(:,2), debugInfo.path2(:,3), ...
                    'Color', [0.8, 0.0, 0.8], 'LineWidth', 4.0, ...
                    'DisplayName', '\it{G}_2: P_{deform} → P_{goal}');
            else
                % 即使不可行，也显示路径（用虚线表示）
                plot3(debugInfo.path2(:,1), debugInfo.path2(:,2), debugInfo.path2(:,3), ...
                    '--', 'Color', [0.8, 0.0, 0.8], 'LineWidth', 3.0, ...
                    'DisplayName', '\it{G}_2: P_{deform} → P_{goal} (Infeasible)');
            end
            fprintf('      ✓ Drew G2 (Segment 2): %d points (feasible=%d)\n', ...
                size(debugInfo.path2, 1), isFeasible2);
        catch ME
            fprintf('      ✗ Error drawing G2: %s\n', ME.message);
            fprintf('        Error location: %s\n', ME.stack(1).name);
            fprintf('        Error line: %d\n', ME.stack(1).line);
        end
    else
        % 如果没有 path2，至少显示一条从变形控制点到目标点的直线（虚线）
        if ~isempty(cp_final) && length(cp_final) >= 3 && ~isempty(goalPos_for_G2) && length(goalPos_for_G2) >= 3
            plot3([cp_final(1), goalPos_for_G2(1)], ...
                  [cp_final(2), goalPos_for_G2(2)], ...
                  [cp_final(3), goalPos_for_G2(3)], ...
                  '--', 'Color', [0.8, 0.0, 0.8], 'LineWidth', 3.0, ...
                  'DisplayName', '\it{G}_2: P_{deform} → P_{goal} (Not Available)');
            fprintf('      ⚠ Drew G2 as dashed line (path2 not available): from [%.1f, %.1f, %.1f] to [%.1f, %.1f, %.1f]\n', ...
                cp_final(1), cp_final(2), cp_final(3), goalPos_for_G2(1), goalPos_for_G2(2), goalPos_for_G2(3));
        else
            fprintf('      ✗ Cannot draw G2: missing cp_final or goalPos\n');
            if isempty(cp_final)
                fprintf('        cp_final is empty\n');
            end
            if isempty(goalPos_for_G2)
                fprintf('        goalPos_for_G2 is empty\n');
            end
        end
    end
    
    % 绘制重构后的引导形态（新生成的引导形态，突出显示）
    % 优先使用 path_reconstructed，如果不存在则从 G1 和 G2 组合
    fprintf('      [DEBUG] Drawing new guided morphology...\n');
    fprintf('        success = %d, path_reconstructed empty = %d\n', success, isempty(path_reconstructed));
    if success && ~isempty(path_reconstructed)
        % 成功重构：绘制完整的新引导形态（深蓝色粗实线，最突出）
        fprintf('        ✓ Drawing path_reconstructed: %d points\n', size(path_reconstructed, 1));
        plot3(path_reconstructed(:,1), path_reconstructed(:,2), path_reconstructed(:,3), ...
            '-', 'Color', [0.0, 0.2, 0.8], 'LineWidth', 5.0, ...
            'DisplayName', '\it{G}_{new} (New Guided Morphology)');
        
        % 添加路径流向箭头（使方向更清晰）
        if size(path_reconstructed, 1) >= 10
            % 在路径的几个关键点添加方向箭头
            arrowIndices = round(linspace(1, size(path_reconstructed, 1) - 1, 5));
            for idx = arrowIndices
                p1 = path_reconstructed(idx, :);
                p2 = path_reconstructed(idx + 1, :);
                dir = p2 - p1;
                if norm(dir) > 1e-6
                    dir = dir / norm(dir) * 25;  % 箭头长度稍大
                    quiver3(p1(1), p1(2), p1(3), dir(1), dir(2), dir(3), ...
                        'Color', [0.0, 0.2, 0.8], 'LineWidth', 2.5, 'MaxHeadSize', 2.5, ...
                        'AutoScale', 'off', 'HandleVisibility', 'off');
                end
            end
        end
        fprintf('      ✓ Drew new guided morphology (path_reconstructed): %d points\n', size(path_reconstructed, 1));
    elseif ~isempty(debugInfo) && isfield(debugInfo, 'path1') && ~isempty(debugInfo.path1) ...
            && isfield(debugInfo, 'path2') && ~isempty(debugInfo.path2)
        % 重构失败但G1和G2存在：组合显示新引导形态（即使失败也显示部分结果）
        fprintf('        ⚠ Using G1+G2 to form new guided morphology (path_reconstructed not available)\n');
        path1 = debugInfo.path1;
        path2 = debugInfo.path2;
        
        % 合并G1和G2形成新引导形态
        path_new_combined = [];
        if ~isempty(path1)
            path_new_combined = path1;
        end
        if ~isempty(path2)
            if ~isempty(path_new_combined)
                % 去除重复点
                if norm(path_new_combined(end, :) - path2(1, :)) < 1e-6
                    path_new_combined = path_new_combined(1:end-1, :);
                end
                path_new_combined = [path_new_combined; path2];
            else
                path_new_combined = path2;
            end
        end
        
        % 绘制组合后的新引导形态（用稍细的线表示部分结果）
        if ~isempty(path_new_combined) && size(path_new_combined, 1) >= 2
            plot3(path_new_combined(:,1), path_new_combined(:,2), path_new_combined(:,3), ...
                '-', 'Color', [0.0, 0.4, 0.9], 'LineWidth', 4.5, ...
                'DisplayName', '\it{G}_{new} (New Guided Morphology, Partial)');
            fprintf('      ✓ Drew new guided morphology (combined from G1+G2): %d points\n', size(path_new_combined, 1));
        end
    else
        fprintf('      ⚠ Cannot draw new guided morphology: path_reconstructed is empty and G1/G2 not available\n');
    end
    
    setAxisLabelsAndLimits(workspaceX, workspaceY, workspaceZ);
    % 创建图例并设置属性（使用更安全的方式）
    leg = legend('Location', 'best');
    if ~isempty(leg)
        leg.FontSize = 9;
    end
    if success
        title('Step 4: Final Collision-Free Bypass Trajectory');
    else
        title('Step 4: Reconstruction Failed (Partial Result)');
    end
end

function drawObstacles(obstacle_zones, alpha)
% 绘制障碍物的辅助函数（支持半透明度）
    if nargin < 2
        alpha = 1.0;  % 默认不透明
    end
    
    for i = 1:numel(obstacle_zones)
        zone = obstacle_zones(i);
        vertices_xy = zone.vertices;
        zMin = zone.zMin;
        zMax = zone.zMax;
        
        % 计算中心和尺寸
        xMin = min(vertices_xy(:,1));
        xMax = max(vertices_xy(:,1));
        yMin = min(vertices_xy(:,2));
        yMax = max(vertices_xy(:,2));
        center = [(xMin + xMax)/2, (yMin + yMax)/2, (zMin + zMax)/2];
        sizeVec = [xMax - xMin, yMax - yMin, zMax - zMin];
        
        % 使用 drawBox3D 绘制半透明障碍物体
        drawBox3D(center, sizeVec, [0.9, 0.4, 0.4], alpha);
        
        % 绘制边框线（深红色）
        vertices_bottom = [vertices_xy, repmat(zMin, size(vertices_xy,1), 1)];
        vertices_bottom = [vertices_bottom; vertices_bottom(1, :)];
        plot3(vertices_bottom(:,1), vertices_bottom(:,2), vertices_bottom(:,3), ...
            'Color', [0.8, 0.2, 0.2], 'LineWidth', 2, 'HandleVisibility', 'off');
        
        vertices_top = [vertices_xy, repmat(zMax, size(vertices_xy,1), 1)];
        vertices_top = [vertices_top; vertices_top(1, :)];
        plot3(vertices_top(:,1), vertices_top(:,2), vertices_top(:,3), ...
            'Color', [0.8, 0.2, 0.2], 'LineWidth', 2, 'HandleVisibility', 'off');
        
        for j = 1:size(vertices_xy, 1)
            plot3([vertices_bottom(j,1), vertices_top(j,1)], ...
                  [vertices_bottom(j,2), vertices_top(j,2)], ...
                  [vertices_bottom(j,3), vertices_top(j,3)], ...
                  'Color', [0.8, 0.2, 0.2],  'HandleVisibility', 'off');
        end
    end
end

function drawBox3D(center, sizeVec, color, alpha)
% 绘制半透明3D长方体
    c = center(:)';
    sz = sizeVec(:)';
    
    dx = sz(1)/2; dy = sz(2)/2; dz = sz(3)/2;
    vertices = [
        c(1)-dx, c(2)-dy, c(3)-dz;
        c(1)+dx, c(2)-dy, c(3)-dz;
        c(1)+dx, c(2)+dy, c(3)-dz;
        c(1)-dx, c(2)+dy, c(3)-dz;
        c(1)-dx, c(2)-dy, c(3)+dz;
        c(1)+dx, c(2)-dy, c(3)+dz;
        c(1)+dx, c(2)+dy, c(3)+dz;
        c(1)-dx, c(2)+dy, c(3)+dz;
    ];
    
    faces = [
        1 2 6 5; 2 3 7 6; 3 4 8 7;
        4 1 5 8; 1 2 3 4; 5 6 7 8;
    ];
    
    patch('Vertices', vertices, 'Faces', faces, ...
        'FaceColor', color, 'FaceAlpha', alpha, ...
        'EdgeColor', 'none', 'HandleVisibility', 'off');
end

function drawProjectionPlane(hitPoint, pathDir, planeSize)
% 绘制投影平面（半透明灰色，垂直于路径方向）
    n = pathDir(:)' / norm(pathDir);
    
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
    
    % 生成平面网格
    halfSize = planeSize / 2;
    xPlane = linspace(-halfSize, halfSize, 10);
    yPlane = linspace(-halfSize, halfSize, 10);
    [X, Y] = meshgrid(xPlane, yPlane);
    
    % 转换到3D空间
    planePts = zeros([size(X), 3]);
    for i = 1:size(X, 1)
        for j = 1:size(X, 2)
            point3D = hitPoint + X(i,j) * e_x + Y(i,j) * e_y;
            planePts(i, j, :) = point3D;
        end
    end
    
    % 绘制半透明平面（重构平面）
    % 注意：surf不支持DisplayName，我们需要用其他方式显示图例
    % 使用一个不可见的点来代表平面在图例中
    planeColor = [0.6, 0.6, 0.8];  % 深一点的蓝灰色
    surf(planePts(:,:,1), planePts(:,:,2), planePts(:,:,3), ...
        'FaceColor', planeColor, 'FaceAlpha', 0.3, ...
        'EdgeColor', 'none', 'HandleVisibility', 'off');
    
    % 绘制一个不可见的点来代表平面在图例中（使用与平面相同的颜色）
    scatter3(hitPoint(1), hitPoint(2), hitPoint(3), 1, planeColor, ...
        'filled', 'Marker', 's', 'MarkerFaceAlpha', 0.3, ...
        'DisplayName', 'Reconstruction Plane');
end

function contourResampled = resampleContour(contourPoints, numSamples)
% 在轮廓线的边线上进行均匀弧长重采样
% 
% 输入：
%   contourPoints - 原始轮廓点（有序的，按顺序连接形成轮廓线，可以是开放或封闭的）
%                   注意：轮廓点必须有序，相邻点之间形成边线
%   numSamples - 采样点数
% 
% 输出：
%   contourResampled - 在边线上均匀采样的numSamples个点（有序的，按轮廓线顺序）
%
% 方法：遍历轮廓线的每条边（相邻点之间的线段），在每条边上均匀采样
    if size(contourPoints, 1) < 2
        contourResampled = contourPoints;
        return;
    end
    
    % 去除重复点（保持顺序）：遍历轮廓点，只保留与前一个点距离大于阈值的点
    contourPoints_cleaned = contourPoints(1, :);  % 保留第一个点
    for i = 2:size(contourPoints, 1)
        dist = norm(contourPoints(i, :) - contourPoints_cleaned(end, :));
        if dist > 1e-6  % 如果距离大于阈值，保留这个点
            contourPoints_cleaned = [contourPoints_cleaned; contourPoints(i, :)];
        end
    end
    contourPoints = contourPoints_cleaned;
    
    if size(contourPoints, 1) < 2
        contourResampled = contourPoints;
        return;
    end
    
    % 确保轮廓线是封闭的（如果最后一个点不等于第一个点，添加第一个点）
    isClosed = norm(contourPoints(1, :) - contourPoints(end, :)) < 1e-6;
    if ~isClosed
        contourPoints = [contourPoints; contourPoints(1, :)];
    end
    
    % 计算每条边的长度（在轮廓线的边线上）
    numEdges = size(contourPoints, 1) - 1;
    edgeLengths = zeros(numEdges, 1);
    for i = 1:numEdges
        edgeLengths(i) = norm(contourPoints(i+1, :) - contourPoints(i, :));
    end
    
    % 计算总长度
    totalLen = sum(edgeLengths);
    
    % 检查总长度是否有效
    if totalLen < 1e-6
        contourResampled = contourPoints(1:end-1, :);  % 移除重复的最后一个点
        return;
    end
    
    % 计算累积弧长（每个顶点的累积距离）
    cumLen = [0; cumsum(edgeLengths)];
    
    % 在整条轮廓线上均匀采样（基于弧长，从0到totalLen）
    sampleArcLen = linspace(0, totalLen, numSamples)';
    
    % 对每个采样点，找到它所在的边，然后在该边上线性插值
    contourResampled = zeros(numSamples, 3);
    
    for s = 1:numSamples
        targetLen = sampleArcLen(s);
        
        % 处理边界情况：如果目标长度等于总长度，使用第一个点（封闭轮廓）
        if targetLen >= totalLen - 1e-10
            contourResampled(s, :) = contourPoints(1, :);
            continue;
        end
        
        % 找到目标长度所在的边
        edgeIdx = 1;
        for i = 1:numEdges
            if targetLen >= cumLen(i) - 1e-10 && targetLen < cumLen(i+1) + 1e-10
                edgeIdx = i;
                break;
            end
        end
        
        % 在该边上进行线性插值（确保点在边线上）
        edgeStart = contourPoints(edgeIdx, :);
        edgeEnd = contourPoints(edgeIdx + 1, :);
        edgeLen = edgeLengths(edgeIdx);
        
        % 计算在该边上的相对位置（0到1之间）
        localLen = targetLen - cumLen(edgeIdx);
        t = localLen / edgeLen;
        t = max(0, min(1, t));  % 确保t在[0,1]范围内
        
        % 线性插值得到采样点（这个点就在边线上）
        contourResampled(s, :) = edgeStart + t * (edgeEnd - edgeStart);
    end
end

function setAxisLabelsAndLimits(workspaceX, workspaceY, workspaceZ)
% 设置坐标轴标签和范围的辅助函数
    xlim(workspaceX);
    ylim(workspaceY);
    zlim(workspaceZ);
    xlabel('X (m)');
    ylabel('Y (m)');
    zlabel('Z (m)');
end

function drawFOVBoundaryWithAlpha_3_5(P0, d0, L, alpha_H, alpha_V, color, alpha, showLegend)
% drawFOVBoundaryWithAlpha_3_5 - 绘制指定透明度的视场边界（与3.4节完全一致）
% 这个函数完全复制了3.4节中drawFOVBoundaryWithAlpha的实现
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

    % 构建局部坐标系（与3.4节完全一致）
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
    
    % 绘制球冠和侧面（使用与3.4节完全相同的函数）
    drawSphericalCapWithAlpha_3_5(P0, e_x, e_y, e_z, L, alpha_H, alpha_V, color, alpha);
    drawSideFacesWithAlpha_3_5(P0, corner1, corner2, corner3, corner4, L, color, alpha * 0.6);
    
    % 绘制四条球面弧线
    arc_top = drawSphericalArc_3_5(P0, corner1, corner2, L, 20);
    if showLegend
        plot3(arc_top(:,1), arc_top(:,2), arc_top(:,3), ...
            '-', 'Color', color, 'LineWidth', lineWidth, 'DisplayName', 'Virtual FOV');
    else
        plot3(arc_top(:,1), arc_top(:,2), arc_top(:,3), ...
            '-', 'Color', color, 'LineWidth', lineWidth, 'HandleVisibility', 'off');
    end
    
    arc_left = drawSphericalArc_3_5(P0, corner2, corner3, L, 20);
    plot3(arc_left(:,1), arc_left(:,2), arc_left(:,3), ...
        '-', 'Color', color, 'LineWidth', lineWidth, 'HandleVisibility', 'off');
    
    arc_bottom = drawSphericalArc_3_5(P0, corner3, corner4, L, 20);
    plot3(arc_bottom(:,1), arc_bottom(:,2), arc_bottom(:,3), ...
        '-', 'Color', color, 'LineWidth', lineWidth, 'HandleVisibility', 'off');
    
    arc_right = drawSphericalArc_3_5(P0, corner4, corner1, L, 20);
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

function drawSphericalCapWithAlpha_3_5(P0, e_x, e_y, e_z, L, alpha_H, alpha_V, color, alpha)
% drawSphericalCapWithAlpha_3_5 - 绘制指定透明度的球冠（与3.4节完全一致）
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

function drawSideFacesWithAlpha_3_5(P0, corner1, corner2, corner3, corner4, L, color, alpha)
% drawSideFacesWithAlpha_3_5 - 绘制指定透明度的侧面（与3.4节完全一致）
    arc_top = drawSphericalArc_3_5(P0, corner1, corner2, L, 10);
    fill3([P0(1); arc_top(:,1); P0(1)], [P0(2); arc_top(:,2); P0(2)], [P0(3); arc_top(:,3); P0(3)], ...
          color, 'FaceAlpha', alpha, 'EdgeColor', 'none', 'HandleVisibility', 'off');
    
    arc_left = drawSphericalArc_3_5(P0, corner2, corner3, L, 10);
    fill3([P0(1); arc_left(:,1); P0(1)], [P0(2); arc_left(:,2); P0(2)], [P0(3); arc_left(:,3); P0(3)], ...
          color, 'FaceAlpha', alpha, 'EdgeColor', 'none', 'HandleVisibility', 'off');
    
    arc_bottom = drawSphericalArc_3_5(P0, corner3, corner4, L, 10);
    fill3([P0(1); arc_bottom(:,1); P0(1)], [P0(2); arc_bottom(:,2); P0(2)], [P0(3); arc_bottom(:,3); P0(3)], ...
          color, 'FaceAlpha', alpha, 'EdgeColor', 'none', 'HandleVisibility', 'off');
    
    arc_right = drawSphericalArc_3_5(P0, corner4, corner1, L, 10);
    fill3([P0(1); arc_right(:,1); P0(1)], [P0(2); arc_right(:,2); P0(2)], [P0(3); arc_right(:,3); P0(3)], ...
          color, 'FaceAlpha', alpha, 'EdgeColor', 'none', 'HandleVisibility', 'off');
end

function arcPoints = drawSphericalArc_3_5(center, p1, p2, radius, numPoints)
% drawSphericalArc_3_5 - 在球面上绘制连接两点的弧线（与3.4节完全一致）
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
