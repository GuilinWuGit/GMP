% Show_Steps_3_6 - Demonstration of Section 3.6 Global Iterative Refinement and Path Selection
%
% 功能：可视化3.6节全局迭代优化和路径选择过程
%
% 4张图的规划：
%
% 图1：参数说明与固定/可变参数
%   - 展示影响重构的四个关键参数：
%     * 控制点 P_ctrl（固定，从3.5节获得）
%     * 尺度因子 T_scale（固定，从3.3节获得）
%     * 回溯深度 k（可变，k = 0, 1, 2, ..., k_max）
%     * 目标状态 ξ_goal（固定）
%   - 用不同颜色/标记区分固定参数和可变参数
%   - 显示初始引导形态、碰撞点、控制点位置
%   - 标注哪些参数固定，哪些参数可变
%
% 图2：不同回溯深度的候选路径族
%   - 展示多个候选路径（例如 k = 0, 1, 2, 3, 4, 5）
%   - 每个路径用不同颜色，清晰标注：
%     * Segment 0: 从起点到 ξ_k（已遍历部分，如果 k > 0）
%     * Segment 1: 从 ξ_k 到 P_ctrl（随 k 变化）
%     * Segment 2: 从 P_ctrl 到 ξ_goal（对所有 k 相同）
%   - 突出显示 Segment 2 对所有 k 都相同（因为控制点和目标状态固定）
%   - 显示每个路径的起点状态 ξ_k 位置
%   - 显示初始引导形态（虚线）作为参考
%
% 图3：选择函数计算与比较
%   - 表格或柱状图展示每个候选路径的选择函数值
%   - 显示三个组成部分：
%     * S_M(ξ_k): 机动性裕度项
%     * S_E(ξ_k): 能量成本项
%     * S_T(ξ_k): 时间成本项
%   - 显示加权后的总选择函数值：
%     S(ξ_k) = λ_M * S_M + λ_E * S_E + λ_T * S_T
%   - 标注最优路径 k*（最小 S(ξ_k)）
%   - 可选：显示权重配置（λ_M, λ_E, λ_T）
%
% 图4：最终选择的路径与对比
%   - 展示最终选择的路径 k*（高亮显示，粗实线）
%   - 其他候选路径用半透明/浅色显示作为对比
%   - 显示该路径的选择函数值及其组成部分
%   - 标注该路径的关键特征：
%     * 总长度
%     * 总时间
%     * 能量消耗
%     * 机动性裕度
%   - 显示关键状态点（起点、ξ_k*, 控制点、终点）及其速度方向
%   - 显示初始引导形态（虚线）作为参考

clear; close all; clc;

% 添加 src 目录到路径（用于访问 manualTimeParameterize 等辅助函数）
thisFile = mfilename('fullpath');
[thisDir, ~, ~] = fileparts(thisFile);
projRoot = fileparts(thisDir);
srcDir = fullfile(projRoot, 'src');
addpath(srcDir);

fprintf('========================================\n');
fprintf('Section 3.6: Global Iterative Refinement and Path Selection\n');
fprintf('========================================\n\n');

%% ================= 步骤1：加载3.5节的结果 =================
fprintf('[Step 1] Loading results from Section 3.5...\n');

thisDir = fileparts(mfilename('fullpath'));
saveFile_3_5 = fullfile(thisDir, 'PaperSec3_5_GuidedMorphologyReconstructionResults.mat');

if ~exist(saveFile_3_5, 'file')
    error('Cannot find PaperSec3_5_GuidedMorphologyReconstructionResults.mat. Please run Show_Steps_3_5.m first.');
end

load(saveFile_3_5, 'result_3_5');

% 提取关键数据
path_initial = result_3_5.path_initial;
currentState = result_3_5.currentState;
firstCollisionIdx = result_3_5.firstCollisionIdx;
firstCollisionInfo = result_3_5.firstCollisionInfo;
finalControlPoint = result_3_5.finalControlPoint;  % 包含 position 和 direction
selectedControlPoint = result_3_5.selectedControlPoint;
xStart = result_3_5.xStart;
xGoal = result_3_5.xGoal;
startPos = result_3_5.startPos;
goalPos = result_3_5.goalPos;
startVel = result_3_5.startVel;
goalVel = result_3_5.goalVel;
safetyDistanceXY = result_3_5.safetyDistanceXY;

% 从3.3节加载时间参数化轨迹（包含完整状态：位置+速度）
saveFile_3_3 = fullfile(thisDir, 'PaperSec3_3_TimeParameterizedTrajectory.mat');
trajectory_initial = [];
if exist(saveFile_3_3, 'file')
    load(saveFile_3_3, 'result_3_3');
    if isfield(result_3_3, 'trajectory') && ~isempty(result_3_3.trajectory)
        trajectory_initial = result_3_3.trajectory;
        fprintf('  ✓ Loaded time-parameterized trajectory from Section 3.3\n');
        fprintf('    Trajectory points: %d\n', size(trajectory_initial.p, 1));
        if isfield(trajectory_initial, 'v_vec') && size(trajectory_initial.v_vec, 1) > 0
            fprintf('    Trajectory contains velocity information (v_vec)\n');
        else
            fprintf('    ⚠ Trajectory does not contain v_vec, will reconstruct from path tangents\n');
        end
    else
        fprintf('  ⚠ Trajectory not found in Section 3.3, will reconstruct states from path tangents\n');
    end
else
    fprintf('  ⚠ Section 3.3 result file not found, will reconstruct states from path tangents\n');
end

fprintf('  ✓ Loaded data from Section 3.5\n');
fprintf('    Initial path: %d waypoints\n', size(path_initial, 1));
fprintf('    Collision index: %d\n', firstCollisionIdx);
fprintf('    Current state position: [%.1f, %.1f, %.1f]\n', ...
    currentState(1), currentState(2), currentState(3));
fprintf('    Control point position: [%.1f, %.1f, %.1f]\n', ...
    finalControlPoint.position(1), finalControlPoint.position(2), finalControlPoint.position(3));

%% ================= 步骤2：从 PaperSec3_2_Initialization.m 加载统一参数 =================
fprintf('\n[Step 2] Loading unified parameters from PaperSec3_2_Initialization.m...\n');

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

% 使用与 3.3 完全一致的参数
fprintf('  ✓ Loaded params3_3 from PaperSec3_2_Initialization.m\n');

%% ================= 步骤3：设置工作空间和障碍物 =================
fprintf('\n[Step 3] Setting up workspace and obstacles...\n');

% 从3.4节加载障碍物信息
saveFile_3_4 = fullfile(thisDir, 'PaperSec3_4_GeometricConflictDetectionResults.mat');
if exist(saveFile_3_4, 'file')
    load(saveFile_3_4, 'result_3_4');
    if isfield(result_3_4, 'obstacleCenter') && isfield(result_3_4, 'obstacleSize')
        obstacleCenter = result_3_4.obstacleCenter;
        obstacleSize = result_3_4.obstacleSize;
        obstacle_zones = struct('center', obstacleCenter, 'size', obstacleSize, 'type', 'box', 'id', 1);
        fprintf('  ✓ Loaded obstacle from Section 3.4\n');
    else
        % 使用默认障碍物
        obstacle_zones = struct('center', [500, 500, 400], 'size', [200, 200, 200], 'type', 'box', 'id', 1);
        fprintf('  ⚠ Using default obstacle\n');
    end
else
    % 使用默认障碍物
    obstacle_zones = struct('center', [500, 500, 400], 'size', [200, 200, 200], 'type', 'box', 'id', 1);
    fprintf('  ⚠ Using default obstacle\n');
end

% 工作空间范围（从 params3_3 读取，与 PaperSec3_3_GuidedMorphologyConstruction.m 保持一致）
workspaceX = params3_3.workspaceX;
workspaceY = params3_3.workspaceY;
workspaceZ = params3_3.workspaceZ;
fprintf('  ✓ Workspace: X[%.0f,%.0f], Y[%.0f,%.0f], Z[%.0f,%.0f]\n', ...
    workspaceX(1), workspaceX(2), workspaceY(1), workspaceY(2), workspaceZ(1), workspaceZ(2));

%% ================= 步骤3：设置回溯深度范围 =================
fprintf('\n[Step 3] Setting backtrack depth range...\n');

% 前进步长（每一步移动的距离）
forwardStep = 50.0;  % 米

% 计算路径的累积弧长
pathLengths = zeros(size(path_initial, 1), 1);
for i = 2:size(path_initial, 1)
    pathLengths(i) = pathLengths(i-1) + norm(path_initial(i, :) - path_initial(i-1, :));
end
totalPathLength = pathLengths(end);
fprintf('  Forward step: %.1f m\n', forwardStep);
fprintf('  Total path length: %.1f m\n', totalPathLength);

% 找到当前点（k=0）在路径上的弧长位置
currentPos = currentState(1:3);
dists = vecnorm(path_initial - currentPos, 2, 2);
[~, currentPathIdx] = min(dists);
currentArcLength = pathLengths(currentPathIdx);
fprintf('  Current point (k=0) at path index %d, arc length: %.1f m\n', currentPathIdx, currentArcLength);

% 最大回溯深度（按弧长计算，从当前点往前回溯的最大距离）
maxBacktrackDistance = min(500.0, currentArcLength);  % 最多回溯500米，或到路径起点
k_max_visual = floor(maxBacktrackDistance / forwardStep);  % 可视化时显示的最大回溯深度（按步数）
backtrackDepths = 0:k_max_visual;  % k=0, 1, 2, ..., k_max_visual

fprintf('  Max backtrack distance: %.1f m\n', maxBacktrackDistance);
fprintf('  Backtrack depths for visualization: k = %s (each k represents %.1f m backtrack)\n', ...
    mat2str(backtrackDepths), forwardStep);
fprintf('  Total candidate paths to generate: %d\n', length(backtrackDepths));

%% ================= 步骤4：生成不同回溯深度的候选路径 =================
fprintf('\n[Step 4] Generating candidate paths for different backtrack depths...\n');

% 创建规划器（使用 params3_3 的配置，与 PaperSec3_3_GuidedMorphologyConstruction.m 完全一致）
planner = GMPPlanner( ...
    'vCruise',      params3_3.planner_vCruise, ...
    'vMin',         params3_3.planner_vMin, ...
    'vMax',         params3_3.planner_vMax, ...
    'nYMax',        params3_3.planner_nYMax, ...
    'nZMax',        params3_3.planner_nZMax, ...
    'maxClimbRate', params3_3.planner_maxClimbRate, ...
    'stepSize',     params3_3.planner_stepSize);
fprintf('  ✓ Created planner with params3_3 configuration (aligned with PaperSec3_3_GuidedMorphologyConstruction.m)\n');
fprintf('    Planner parameters: vMin=%.1f, vMax=%.1f, vCruise=%.1f, nYMax=%.1f, nZMax=%.1f, maxClimbRate=%.1f, stepSize=%.1f\n', ...
    planner.cfg.vMin, planner.cfg.vMax, planner.cfg.vCruise, planner.cfg.nYMax, planner.cfg.nZMax, planner.cfg.maxClimbRate, planner.cfg.stepSize);
fprintf('    Computed vzMax = min(g*nZMax, maxClimbRate) = min(%.2f, %.1f) = %.2f m/s\n', ...
    9.81 * planner.cfg.nZMax, planner.cfg.maxClimbRate, planner.cfg.vzMax);

reconstructionStrategy = GMPReconstructionStrategy();
if isfield(result_3_5, 'reconstructionConfig') && ~isempty(result_3_5.reconstructionConfig)
    reconstructionStrategy.cfg = result_3_5.reconstructionConfig;
    fprintf('  ✓ Loaded reconstruction strategy configuration from 3.5\n');
else
    fprintf('  ⚠ reconstructionConfig not found in 3.5, using default configuration\n');
end

if isfield(result_3_5, 'reconstructionZones') && ~isempty(result_3_5.reconstructionZones)
    reconstructionStrategy.setZones(result_3_5.reconstructionZones);
else
    % 使用从3.4节加载的障碍物
    if exist('obstacle_zones', 'var')
        if isstruct(obstacle_zones)
            reconstructionStrategy.setZones(obstacle_zones);
        elseif iscell(obstacle_zones)
            reconstructionStrategy.setZones(obstacle_zones{1});
        end
    end
    fprintf('  ⚠ Using obstacle zones from 3.4\n');
end

if isfield(result_3_5, 'reconstructionEnvBounds') && ~isempty(result_3_5.reconstructionEnvBounds)
    reconstructionStrategy.envBounds = result_3_5.reconstructionEnvBounds;
else
    % envBounds格式：[2×3] [xMin, yMin, zMin; xMax, yMax, zMax]
    reconstructionStrategy.envBounds = [workspaceX(1), workspaceY(1), workspaceZ(1); ...
        workspaceX(2), workspaceY(2), workspaceZ(2)];
    fprintf('  ⚠ Using workspace bounds as environment bounds\n');
end

% 提取控制点和尺度因子
controlPoint = result_3_5.finalControlPoint;
if isfield(result_3_5, 'scaleT')
    scaleT = result_3_5.scaleT;  % 可能为空，表示使用默认方法
else
    scaleT = [];  % 使用默认方法
    fprintf('  ⚠ scaleT not found in 3.5, will use default method\n');
end

% 构建路径上每个点的完整状态（位置+速度）
% 必须使用时间参数化轨迹中的完整状态，如果为空或不存在，程序终止
N_path = size(path_initial, 1);
pathStates = cell(N_path, 1);  % 存储每个点的完整状态 [1×6]: [pos, vel]

% 验证时间参数化轨迹是否可用
if isempty(trajectory_initial)
    error(['时间参数化轨迹为空！请确保 PaperSec3_3_GuidedMorphologyConstruction.m 已运行并保存了 trajectory。\n' ...
           '回溯时需要使用已飞过轨迹上每个点的完整状态（位置+速度），不能从路径切向量和巡航速度构造。']);
end

if ~isfield(trajectory_initial, 'p')
    error(['时间参数化轨迹缺少位置信息 (p)！请检查 PaperSec3_3_GuidedMorphologyConstruction.m 是否正确保存了 trajectory。']);
end

if size(trajectory_initial.p, 1) ~= N_path
    error(['时间参数化轨迹的点数 (%d) 与路径点数 (%d) 不匹配！\n' ...
           '请确保 PaperSec3_3_GuidedMorphologyConstruction.m 保存的 trajectory 与 path_initial 对应。'], ...
          size(trajectory_initial.p, 1), N_path);
end

if ~isfield(trajectory_initial, 'v_vec')
    error(['时间参数化轨迹缺少速度信息 (v_vec)！请检查 PaperSec3_3_GuidedMorphologyConstruction.m 是否正确保存了 trajectory。']);
end

if size(trajectory_initial.v_vec, 1) ~= N_path
    error(['时间参数化轨迹的速度点数 (%d) 与路径点数 (%d) 不匹配！\n' ...
           '请确保 PaperSec3_3_GuidedMorphologyConstruction.m 保存的 trajectory 与 path_initial 对应。'], ...
          size(trajectory_initial.v_vec, 1), N_path);
end

% 使用时间参数化轨迹中的完整状态
fprintf('  ✓ Using complete states from time-parameterized trajectory\n');
fprintf('    Trajectory points: %d, Path points: %d\n', size(trajectory_initial.p, 1), N_path);
for i = 1:N_path
    pos_i = trajectory_initial.p(i, :);
    vel_i = trajectory_initial.v_vec(i, :);
    pathStates{i} = [pos_i, vel_i];
end
fprintf('    ✓ Constructed %d path states (each with position + velocity)\n', N_path);

% scaleT候选集合（从 params3_3 读取，与 PaperSec3_3_GuidedMorphologyConstruction.m 完全一致）
scaleFactors = params3_3.scaleFactors;
fprintf('  ✓ scaleFactors: %s\n', mat2str(scaleFactors));

% 候选路径和选择函数值
candidatePaths = cell(length(backtrackDepths), 1);
candidateSegments = cell(length(backtrackDepths), 1);  % 保存Segment 0, 1, 2
candidateStates = cell(length(backtrackDepths), 1);  % 保存每个k对应的起点状态ξ_k
candidateScaleT = nan(length(backtrackDepths), 1);  % 保存每个k对应的最优scaleT
selectionFunctionValues = zeros(length(backtrackDepths), 1);
selectionComponents = struct('S_M', zeros(length(backtrackDepths), 1), ...
    'S_E', zeros(length(backtrackDepths), 1), ...
    'S_T', zeros(length(backtrackDepths), 1));
% 约束满足率（用于图3的上子图）
constraintSatisfactionRates = nan(length(backtrackDepths), 1);
% 保存每个k的最优scaleT对应的可行性分析结果（用于详细输出）
bestFeasibilityAnalysis = cell(length(backtrackDepths), 1);

% 保存 k=0 时所有 scaleT 的时间参数化轨迹及其有效性掩码（用于额外可视化）
timeParamTrajectories_k0 = {};
validScaleT_mask_k0 = [];

% Stage 3 约束阈值（从 params3_3 读取，与 PaperSec3_3_GuidedMorphologyConstruction.m 完全一致）
% 速度约束：在航迹坐标系下对三个速度分量分别给出限制
v_f_min_stage3 = params3_3.v_f_min_stage3;
v_f_max_stage3 = params3_3.v_f_max_stage3;
v_h_max_stage3 = params3_3.v_h_max_stage3;
v_v_min_stage3 = params3_3.v_v_min_stage3;
v_v_max_stage3 = params3_3.v_v_max_stage3;

% 加速度约束：在航迹坐标系下对三个加速度分量分别给出限制
a_f_max_stage3 = params3_3.a_f_max_stage3;
a_h_max_stage3 = params3_3.a_h_max_stage3;
a_v_max_stage3 = params3_3.a_v_max_stage3;

% Stage 3 端点位置/速度容差（从 params3_3 读取）
posTol_stage3   = params3_3.posTol_stage3;
velTol_stage3   = params3_3.velTol_stage3;

% 选择函数权重（从 params3_3 读取，与 PaperSec3_3_GuidedMorphologyConstruction.m 完全一致）
lambda_M = params3_3.lambda_M;
lambda_E = params3_3.lambda_E;
lambda_T = params3_3.lambda_T;

fprintf('  ✓ Stage 3 constraints (aligned with PaperSec3_3_GuidedMorphologyConstruction.m):\n');
fprintf('    Velocity: v_f \\in [%.1f, %.1f] m/s, |v_h| \\le %.1f m/s, v_v \\in [%.1f, %.1f] m/s\n', ...
    v_f_min_stage3, v_f_max_stage3, v_h_max_stage3, v_v_min_stage3, v_v_max_stage3);
fprintf('    Acceleration: |a_f| \\le %.2f m/s^2, |a_h| \\le %.2f m/s^2, |a_v| \\le %.2f m/s^2\n', ...
    a_f_max_stage3, a_h_max_stage3, a_v_max_stage3);
fprintf('    Endpoint tolerance: posTol=%.1f m, velTol=%.1f m/s\n', posTol_stage3, velTol_stage3);
fprintf('    Selection function weights: lambda_M=%.2f, lambda_E=%.2f, lambda_T=%.2f\n', ...
    lambda_M, lambda_E, lambda_T);

% 对于每个回溯深度k，遍历所有scaleT候选，执行与3.3节相同的构造和选择流程
for idx = 1:length(backtrackDepths)
    k = backtrackDepths(idx);

    fprintf('    Processing k = %d (backtrack %.1f m from current point)...\n', k, k * forwardStep);

    % 1. 找到对应的起点状态ξ_k（按弧长回溯）
    % 使用路径上每个点的完整状态（位置+速度），而不是从切向量和巡航速度构造
    if k == 0
        % k=0: 使用碰撞点处的状态（currentState）
        xi_k = currentState;
        pathIdx = currentPathIdx;
    else
        % k>0: 从当前点往回回溯 k * forwardStep 米（按弧长）
        targetArcLength = currentArcLength - k * forwardStep;
        if targetArcLength < 0
            fprintf('      ⚠ Target arc length (%.1f m) < 0, skipping...\n', targetArcLength);
            candidatePaths{idx} = [];
            candidateSegments{idx} = struct('segment0', [], 'segment1', [], 'segment2', []);
            candidateStates{idx} = [];
            continue;
        end

        % 找到路径上最接近目标弧长的点
        [~, pathIdx] = min(abs(pathLengths - targetArcLength));
        if pathIdx < 1
            pathIdx = 1;
        elseif pathIdx > size(path_initial, 1)
            pathIdx = size(path_initial, 1);
        end

        % 使用路径上该点的完整状态（位置+速度）
        if ~isempty(pathStates{pathIdx})
            xi_k = pathStates{pathIdx};
        else
            % 回退：如果状态不存在，从位置和切向量构造
            pos_k = path_initial(pathIdx, :);
            if pathIdx == 1
                dir_k = (path_initial(2, :) - path_initial(1, :)) / norm(path_initial(2, :) - path_initial(1, :));
            elseif pathIdx == size(path_initial, 1)
                dir_k = (path_initial(pathIdx, :) - path_initial(pathIdx-1, :)) / norm(path_initial(pathIdx, :) - path_initial(pathIdx-1, :));
            else
                dir_k = (path_initial(pathIdx+1, :) - path_initial(pathIdx-1, :)) / norm(path_initial(pathIdx+1, :) - path_initial(pathIdx-1, :));
            end
            vel_k = dir_k * planner.cfg.vCruise;
            xi_k = [pos_k, vel_k];
        end

        fprintf('      -> Backtrack to arc length %.1f m (path index %d)\n', targetArcLength, pathIdx);
        fprintf('        State: pos=[%.1f, %.1f, %.1f], vel=[%.2f, %.2f, %.2f] (mag=%.2f m/s)\n', ...
            xi_k(1), xi_k(2), xi_k(3), xi_k(4), xi_k(5), xi_k(6), norm(xi_k(4:6)));
    end
    candidateStates{idx} = xi_k;

    % 2. 对当前k，遍历所有scaleT候选，执行与3.3节相同的构造和选择流程
    % 构造控制状态（位置+速度）
    % 控制点速度：方向使用 controlPoint.direction，大小使用当前速度的模长（与GMPReconstructionStrategy.m保持一致）
    currentVelMag = norm(xi_k(4:6));
    if currentVelMag < 1e-6
        currentVelMag = planner.cfg.vCruise;  % 如果当前速度为0，使用巡航速度
    end
    controlVel = controlPoint.direction * currentVelMag;
    controlState = [controlPoint.position, controlVel];

    % 使用contourResampled如果存在，否则使用contourPoints3D
    contourPoints_for_reconstruction = [];
    if isfield(result_3_5, 'contourResampled') && ~isempty(result_3_5.contourResampled)
        contourPoints_for_reconstruction = result_3_5.contourResampled;
    elseif isfield(result_3_5, 'contourPoints3D') && ~isempty(result_3_5.contourPoints3D)
        contourPoints_for_reconstruction = result_3_5.contourPoints3D;
    end

    % 为当前k存储所有scaleT候选的结果
    scaleT_candidates = scaleFactors;
    nScaleT = length(scaleT_candidates);
    timeParamTrajectories_k = cell(nScaleT, 1);
    feasibilityAnalysis_k = cell(nScaleT, 1);
    M_raw_k = nan(nScaleT, 1);
    E_raw_k = nan(nScaleT, 1);
    T_raw_k = nan(nScaleT, 1);

    % 遍历所有scaleT候选
    fprintf('      [scaleT loop] Processing %d scaleT candidates for k=%d...\n', nScaleT, k);
    for s = 1:nScaleT
        scaleT_s = scaleT_candidates(s);
        fprintf('        [%d/%d] scaleT=%.2f: ', s, nScaleT, scaleT_s);

        % 2.1 使用当前scaleT重构形态
        varargin_cell = {'currentPath', path_initial, ...
            'finalControlPoint', controlPoint, ...
            'contourPlaneP0', firstCollisionInfo.hitPoint, ...
            'contourPlaneD0', firstCollisionInfo.pathDirAtHit, ...
            'scaleT', scaleT_s};
        if ~isempty(contourPoints_for_reconstruction)
            varargin_cell{end+1} = 'contourPoints3D';
            varargin_cell{end+1} = contourPoints_for_reconstruction;
        end

        [path_reconstructed, success, debugInfo] = reconstructionStrategy.reconstructMorphology(...
            firstCollisionInfo, xi_k, xGoal, planner, varargin_cell{:});

        if ~success || isempty(path_reconstructed)
            fprintf('✗ Reconstruction failed\n');
            continue;  % 跳过失败的scaleT候选
        end
        fprintf('✓ Reconstruction OK (%d points), ', size(path_reconstructed, 1));

        % 2.2 连接 Segment 0 + Segment 1 + Segment 2 形成完整候选路径
        segment0 = [];
        if k > 0 && pathIdx > 1
            segment0 = path_initial(1:pathIdx, :);
        elseif k == 0
            % k=0时，Segment 0为空（从起点直接开始重构）
            segment0 = path_initial(1:1, :);  % 至少包含起点
        end

        segment1 = debugInfo.path1;
        segment2 = debugInfo.path2;

        % 合并路径（去除重复点）
        if ~isempty(segment0) && ~isempty(segment1)
            if norm(segment0(end, :) - segment1(1, :)) < 1e-6
                segment0 = segment0(1:end-1, :);  % 去除重复点
            end
        end
        if ~isempty(segment1) && ~isempty(segment2)
            if norm(segment1(end, :) - segment2(1, :)) < 1e-6
                segment1 = segment1(1:end-1, :);  % 去除重复点
            end
        end

        fullPath = [];
        if ~isempty(segment0)
            fullPath = segment0;
        end
        if ~isempty(segment1)
            if isempty(fullPath)
                fullPath = segment1;
            else
                fullPath = [fullPath; segment1];
            end
        end
        if ~isempty(segment2)
            if isempty(fullPath)
                fullPath = segment2;
            else
                fullPath = [fullPath; segment2];
            end
        end

        candidatePaths{idx} = fullPath;
        candidateSegments{idx} = struct('segment0', segment0, 'segment1', segment1, 'segment2', segment2);

        % 检查路径是否有效
        if isempty(fullPath) || size(fullPath, 1) < 2
            fprintf('✗ Invalid fullPath (empty or <2 points)\n');
            continue;
        end
        fprintf('fullPath OK (%d points), ', size(fullPath, 1));
        
        % 保存 fullPath 的实际起点和终点（用于端点约束检查）
        fullPath_start = fullPath(1, :);   % fullPath 的实际起点
        fullPath_end = fullPath(end, :);   % fullPath 的实际终点

        % 4. 计算选择函数值（基于路径几何信息和时间参数化）
        if ~isempty(fullPath) && size(fullPath, 1) >= 2
            % 计算路径长度
            pathLength = sum(vecnorm(diff(fullPath, 1, 1), 2, 2));

            % 计算总时间：优先使用debugInfo中的duration，否则计算生成
            T_total = 0;
            T_segment0 = 0;
            T_segment1 = 0;
            T_segment2 = 0;

            % Segment 0的时间（从起点到回溯点）
            if ~isempty(segment0) && size(segment0, 1) >= 2
                path0Length = sum(vecnorm(diff(segment0, 1, 1), 2, 2));
                T_segment0 = path0Length / planner.cfg.vCruise;
            end

            % Segment 1的时间
            if isfield(debugInfo, 'info1') && ~isempty(debugInfo.info1) && ...
                    isfield(debugInfo.info1, 'duration') && ~isempty(debugInfo.info1.duration)
                T_segment1 = debugInfo.info1.duration;
            elseif isfield(debugInfo, 'path1') && ~isempty(debugInfo.path1) && size(debugInfo.path1, 1) >= 2
                % 如果没有info1，计算生成
                try
                    % 使用与 Section_3_3 相同的 manualTimeParameterize 计算 Segment 1 的时间
                    traj1 = manualTimeParameterize(debugInfo.path1, xi_k, controlState);
                    if ~isempty(traj1) && isfield(traj1, 'T')
                        T_segment1 = traj1.T;
                    else
                        % 如果时间参数化失败，使用路径长度估算
                        path1Length = sum(vecnorm(diff(debugInfo.path1, 1, 1), 2, 2));
                        T_segment1 = path1Length / planner.cfg.vCruise;
                    end
                catch
                    % 如果出错，使用路径长度估算
                    path1Length = sum(vecnorm(diff(debugInfo.path1, 1, 1), 2, 2));
                    T_segment1 = path1Length / planner.cfg.vCruise;
                end
            else
                % 如果没有path1，使用Segment 1的路径长度估算
                if ~isempty(segment1) && size(segment1, 1) >= 2
                    path1Length = sum(vecnorm(diff(segment1, 1, 1), 2, 2));
                    T_segment1 = path1Length / planner.cfg.vCruise;
                end
            end

            % Segment 2的时间
            if isfield(debugInfo, 'info2') && ~isempty(debugInfo.info2) && ...
                    isfield(debugInfo.info2, 'duration') && ~isempty(debugInfo.info2.duration)
                T_segment2 = debugInfo.info2.duration;
            elseif isfield(debugInfo, 'path2') && ~isempty(debugInfo.path2) && size(debugInfo.path2, 1) >= 2
                % 如果没有info2，计算生成
                try
                    % 使用与 Section_3_3 相同的 manualTimeParameterize 计算 Segment 2 的时间
                    traj2 = manualTimeParameterize(debugInfo.path2, controlState, xGoal);
                    if ~isempty(traj2) && isfield(traj2, 'T')
                        T_segment2 = traj2.T;
                    else
                        % 如果时间参数化失败，使用路径长度估算
                        path2Length = sum(vecnorm(diff(debugInfo.path2, 1, 1), 2, 2));
                        T_segment2 = path2Length / planner.cfg.vCruise;
                    end
                catch
                    % 如果出错，使用路径长度估算
                    path2Length = sum(vecnorm(diff(debugInfo.path2, 1, 1), 2, 2));
                    T_segment2 = path2Length / planner.cfg.vCruise;
                end
            else
                % 如果没有path2，使用Segment 2的路径长度估算
                if ~isempty(segment2) && size(segment2, 1) >= 2
                    path2Length = sum(vecnorm(diff(segment2, 1, 1), 2, 2));
                    T_segment2 = path2Length / planner.cfg.vCruise;
                end
            end

            % 总时间（包含所有段）
            T_total = T_segment0 + T_segment1 + T_segment2;
            if T_total == 0
                % 如果仍然为0，使用完整路径长度估算
                T_total = pathLength / planner.cfg.vCruise;
            end

            % 将计算出的duration保存到debugInfo中（如果不存在）
            if ~isfield(debugInfo, 'info1') || isempty(debugInfo.info1)
                debugInfo.info1 = struct();
            end
            if ~isfield(debugInfo.info1, 'duration') || isempty(debugInfo.info1.duration)
                debugInfo.info1.duration = T_segment1;
            end

            if ~isfield(debugInfo, 'info2') || isempty(debugInfo.info2)
                debugInfo.info2 = struct();
            end
            if ~isfield(debugInfo.info2, 'duration') || isempty(debugInfo.info2.duration)
                debugInfo.info2.duration = T_segment2;
            end

            % 选择函数计算：必须先进行时间参数化，然后基于时间参数化后的轨迹计算
            % 计算约束满足率（与3.3节保持一致，使用航迹坐标系下的三分量约束）
            % 必须先进行时间参数化，然后基于时间参数化后的轨迹进行约束检查和选择函数计算
            try
                % 对完整路径进行时间参数化（使用与 PaperSec3_3_GuidedMorphologyConstruction.m 相同的手动时间参数化方法）
                % fullPath 的起点和终点状态：
                %   - 起点：对于 k=0，是 path_initial(1, :)（原始路径起点）；对于 k>0，是 path_initial(1, :)（回溯点之前的部分）
                %   - 终点：xGoal(1:3)
                % 但是，时间参数化需要起点和终点的完整状态（位置+速度）
                %   - 起点状态：使用 fullPath 起点的位置，速度需要从 pathStates 获取或使用 xi_k 的速度
                %   - 终点状态：使用 xGoal
                
                % 构建起点状态：使用 fullPath 起点的位置，速度从 pathStates 获取
                % 对于 k=0，fullPath 起点是 path_initial(1, :)，应该使用 pathStates{1} 的速度
                % 对于 k>0，fullPath 起点是 path_initial(1, :)，应该使用 pathStates{1} 的速度
                fullPath_start_state = [];
                if ~isempty(pathStates{1})
                    fullPath_start_state = [fullPath_start, pathStates{1}(4:6)];  % 使用 pathStates{1} 的速度
                else
                    % 回退：使用 xi_k 的速度
                    fullPath_start_state = [fullPath_start, xi_k(4:6)];
                end
                
                % 终点状态：使用 xGoal
                fullPath_end_state = xGoal;
                
                fprintf('manualTimeParameterize(fullPath, startState, endState)... ');
                fprintf('start: pos=[%.1f,%.1f,%.1f], vel=[%.2f,%.2f,%.2f] (mag=%.2f m/s); ', ...
                    fullPath_start_state(1), fullPath_start_state(2), fullPath_start_state(3), ...
                    fullPath_start_state(4), fullPath_start_state(5), fullPath_start_state(6), norm(fullPath_start_state(4:6)));
                fprintf('end: pos=[%.1f,%.1f,%.1f], vel=[%.2f,%.2f,%.2f] (mag=%.2f m/s)... ', ...
                    fullPath_end_state(1), fullPath_end_state(2), fullPath_end_state(3), ...
                    fullPath_end_state(4), fullPath_end_state(5), fullPath_end_state(6), norm(fullPath_end_state(4:6)));
                fprintf('(使用与 PaperSec3_3_GuidedMorphologyConstruction.m 相同的手动时间参数化，保证端点约束满足)\n');
                traj_full = manualTimeParameterize(fullPath, fullPath_start_state, fullPath_end_state);
                % 严格检查时间参数化结果的格式，只接受单一结构体 + 必要字段
                if ~isstruct(traj_full) || numel(traj_full) ~= 1 ...
                        || ~isfield(traj_full, 'p') || ~isfield(traj_full, 'v') ...
                        || size(traj_full.p, 1) < 2
                    fprintf('✗ manualTimeParameterize returned invalid format, skip this scaleT\n');
                    success_full = false;
                else
                    success_full = true;
                end
                
                if success_full && isfield(traj_full, 'v') && isfield(traj_full, 'a')
                    fprintf('✓ OK, ');
                    % 提取轨迹数据
                    vArr = traj_full.v(:);  % 速度大小
                    aArr = traj_full.a(:);  % 加速度大小
                    N_traj = numel(vArr);

                    % ===== 基于航迹坐标系的三分量速度 / 三分量加速度约束检查 =====
                    % 速度分量分解
                    v_forward    = vArr;                        % 前向速度：使用标量速度
                    v_horizontal = zeros(N_traj, 1);
                    v_vertical   = zeros(N_traj, 1);
                    if isfield(traj_full, 'v_vec')
                        % 确保 v_vec 是数组而不是结构体数组的字段
                        v_vec_array = traj_full.v_vec;
                        if size(v_vec_array, 1) == N_traj
                            v_vec = v_vec_array;
                            v_horizontal = sqrt(v_vec(:,1).^2 + v_vec(:,2).^2);
                            v_vertical   = v_vec(:,3);
                        end
                    end

                    % 加速度分量分解：优先使用 planner 提供的字段
                    a_forward    = zeros(N_traj, 1);
                    a_horizontal = zeros(N_traj, 1);
                    a_vertical   = zeros(N_traj, 1);
                    if isfield(traj_full, 'a_tangential') && isfield(traj_full, 'a_XY') && isfield(traj_full, 'a_XZ')
                        % 确保这些字段是数组而不是结构体数组的字段
                        a_forward    = traj_full.a_tangential(:);
                        a_horizontal = traj_full.a_XY(:);
                        a_vertical   = traj_full.a_XZ(:);
                    elseif isfield(traj_full, 'a_vec') && isfield(traj_full, 'v_vec')
                        % 确保 a_vec 和 v_vec 是数组而不是结构体数组的字段
                        a_vec_array = traj_full.a_vec;
                        v_vec_array = traj_full.v_vec;
                        % 检查维度
                        if size(a_vec_array,1) == N_traj && size(v_vec_array,1) == N_traj
                            a_vec = a_vec_array;
                            v_vec = v_vec_array;
                            for i_traj = 1:N_traj
                                a_i = a_vec(i_traj,:);
                                v_i = v_vec(i_traj,:);
                                vmag = norm(v_i);
                                if vmag > 1e-6
                                    v_unit = v_i / vmag;
                                    a_forward(i_traj) = dot(a_i, v_unit);      % 切向加速度
                                else
                                    a_forward(i_traj) = 0;
                                end
                                a_horizontal(i_traj) = norm(a_i(1:2));         % 水平面加速度幅值
                                a_vertical(i_traj)   = a_i(3);                 % 垂直方向分量
                            end
                        end
                    else
                        % 退化情形：仅使用标量加速度作为前向加速度
                        a_forward    = aArr;
                        a_horizontal = zeros(N_traj, 1);
                        a_vertical   = zeros(N_traj, 1);
                    end

                    % 使用约束阈值进行约束检查（添加小的数值容差，避免浮点数误差导致误判）
                    tol = 1e-3;
                    % 速度三分量约束
                    vForwardOK    = all(v_forward    >= (v_f_min_stage3 - tol)) & all(v_forward    <= (v_f_max_stage3 + tol));
                    vHorizontalOK = all(abs(v_horizontal) <= (v_h_max_stage3 + tol));
                    vVerticalOK   = all(v_vertical   >= (v_v_min_stage3 - tol)) & all(v_vertical   <= (v_v_max_stage3 + tol));
                    vOK           = vForwardOK && vHorizontalOK && vVerticalOK;

                    % 加速度三分量约束
                    aForwardOK    = all(abs(a_forward)    <= (a_f_max_stage3 + tol));
                    aHorizontalOK = all(abs(a_horizontal) <= (a_h_max_stage3 + tol));
                    aVerticalOK   = all(abs(a_vertical)   <= (a_v_max_stage3 + tol));
                    aOK           = aForwardOK && aHorizontalOK && aVerticalOK;

                    % 总过载约束已取消，这里不再作为硬性约束
                    nOK = true;

                    % 端点容差检查
                    % 检查 traj_full 的起点和终点是否与 fullPath 的起点和终点匹配
                    % 注意：fullPath 的起点是 segment0 的起点（对于 k=0，是 path_initial(1, :)），终点是 segment2 的终点（xGoal(1:3)）
                    % 确保 p 和 v_vec 是数组而不是结构体数组的字段
                    p_array = traj_full.p;  % 确保是数组
                    posStartDiff = norm(p_array(1,:)   - fullPath_start);
                    posGoalDiff  = norm(p_array(end,:) - fullPath_end);
                    posStartOK = posStartDiff < posTol_stage3;
                    posGoalOK  = posGoalDiff < posTol_stage3;
                    
                    if isfield(traj_full, 'v_vec') && size(traj_full.v_vec, 1) >= 1
                        v_vec_array = traj_full.v_vec;  % 确保是数组
                        velStartDiff = norm(v_vec_array(1,:)   - fullPath_start_state(4:6));
                        velGoalDiff  = norm(v_vec_array(end,:) - fullPath_end_state(4:6));
                        velStartOK = velStartDiff < velTol_stage3;
                        velGoalOK  = velGoalDiff < velTol_stage3;
                        
                        % 详细输出端点约束检查
                        fprintf('          [端点约束检查] posStart: diff=%.4f m (tol=%.1f, OK=%d), posGoal: diff=%.4f m (tol=%.1f, OK=%d)\n', ...
                            posStartDiff, posTol_stage3, posStartOK, posGoalDiff, posTol_stage3, posGoalOK);
                        fprintf('          [端点约束检查] velStart: diff=%.4f m/s (tol=%.1f, OK=%d), velGoal: diff=%.4f m/s (tol=%.1f, OK=%d)\n', ...
                            velStartDiff, velTol_stage3, velStartOK, velGoalDiff, velTol_stage3, velGoalOK);
                        fprintf('          [端点约束检查] traj_full.p(1,:)=[%.2f,%.2f,%.2f], fullPath_start=[%.2f,%.2f,%.2f]\n', ...
                            p_array(1,1), p_array(1,2), p_array(1,3), fullPath_start(1), fullPath_start(2), fullPath_start(3));
                        fprintf('          [端点约束检查] traj_full.p(end,:)=[%.2f,%.2f,%.2f], fullPath_end=[%.2f,%.2f,%.2f]\n', ...
                            p_array(end,1), p_array(end,2), p_array(end,3), fullPath_end(1), fullPath_end(2), fullPath_end(3));
                        fprintf('          [端点约束检查] traj_full.v_vec(1,:)=[%.2f,%.2f,%.2f] (mag=%.2f), startState(4:6)=[%.2f,%.2f,%.2f] (mag=%.2f)\n', ...
                            v_vec_array(1,1), v_vec_array(1,2), v_vec_array(1,3), norm(v_vec_array(1,:)), ...
                            fullPath_start_state(4), fullPath_start_state(5), fullPath_start_state(6), norm(fullPath_start_state(4:6)));
                        fprintf('          [端点约束检查] traj_full.v_vec(end,:)=[%.2f,%.2f,%.2f] (mag=%.2f), endState(4:6)=[%.2f,%.2f,%.2f] (mag=%.2f)\n', ...
                            v_vec_array(end,1), v_vec_array(end,2), v_vec_array(end,3), norm(v_vec_array(end,:)), ...
                            fullPath_end_state(4), fullPath_end_state(5), fullPath_end_state(6), norm(fullPath_end_state(4:6)));
                    else
                        velStartOK = true;  % 如果没有v_vec，假设速度约束满足
                        velGoalOK  = true;
                        fprintf('          [端点约束检查] ⚠ traj_full 缺少 v_vec，无法检查速度约束\n');
                    end
                    endpointOK = posStartOK && posGoalOK && velStartOK && velGoalOK;

                    % 构建约束标志结构（与3.3节保持一致）
                    constraintFlags = struct( ...
                        'vForwardOK',    vForwardOK, ...
                        'vHorizontalOK', vHorizontalOK, ...
                        'vVerticalOK',   vVerticalOK, ...
                        'aForwardOK',    aForwardOK, ...
                        'aHorizontalOK', aHorizontalOK, ...
                        'aVerticalOK',   aVerticalOK, ...
                        'vOK', vOK, 'aOK', aOK, 'nOK', nOK, 'endpointOK', endpointOK);

                    % 计算约束满足率（4 项：vOK, aOK, nOK, endpointOK；75%=3/4 即有一项不满足）
                    satisfactionRate_s = planner.computeConstraintSatisfaction(constraintFlags);
                    
                    % 输出约束检查详细结果
                    fprintf('constraints: vOK=%d(vF=%d,vH=%d,vV=%d), aOK=%d(aF=%d,aH=%d,aV=%d), endpointOK=%d, rate=%.1f%%\n', ...
                        vOK, vForwardOK, vHorizontalOK, vVerticalOK, ...
                        aOK, aForwardOK, aHorizontalOK, aVerticalOK, ...
                        endpointOK, satisfactionRate_s);
                    % 明确标出未满足的项（便于排查 75% 等非满分原因）
                    if satisfactionRate_s < 100
                        failed = {};
                        if ~vOK, failed{end+1} = '速度(vOK)'; end
                        if ~aOK, failed{end+1} = '加速度(aOK)'; end
                        if ~logical(nOK), failed{end+1} = '过载(nOK)'; end
                        if ~endpointOK, failed{end+1} = '端点(endpointOK)'; end
                        fprintf('          → 不满足: %s\n', strjoin(failed, ', '));
                        % 加速度不满足时，输出轨迹上最大加速度分量与限制，便于调试
                        if ~aOK
                            maxA_f = max(abs(a_forward));    maxA_h = max(abs(a_horizontal));    maxA_v = max(abs(a_vertical));
                            fprintf('          [加速度约束] 轨迹上 max|a_f|=%.2f (限 %.2f), max|a_h|=%.2f (限 %.2f), max|a_v|=%.2f (限 %.2f) m/s^2\n', ...
                                maxA_f, a_f_max_stage3, maxA_h, a_h_max_stage3, maxA_v, a_v_max_stage3);
                        end
                    end

                    % 保存时间参数化轨迹（用于后续选择）
                    timeParamTrajectories_k{s} = struct('trajectory', traj_full, 'scaleT', scaleT_s);

                    % 构建可行性分析结构（与3.3节保持一致）
                    feasibilityAnalysis_k{s} = struct( ...
                        'scaleT', scaleT_s, ...
                        'vForwardOK', vForwardOK, ...
                        'vHorizontalOK', vHorizontalOK, ...
                        'vVerticalOK', vVerticalOK, ...
                        'aForwardOK', aForwardOK, ...
                        'aHorizontalOK', aHorizontalOK, ...
                        'aVerticalOK', aVerticalOK, ...
                        'vOK', vOK, 'aOK', aOK, 'nOK', nOK, ...
                        'posStartOK', posStartOK, ...
                        'posGoalOK', posGoalOK, ...
                        'velStartOK', velStartOK, ...
                        'velGoalOK', velGoalOK, ...
                        'endpointOK', endpointOK, ...
                        'satisfactionRate', satisfactionRate_s);

                    % 基于时间参数化后的轨迹计算选择函数（与3.3节保持一致）
                    % 将traj_full转换为trajectory结构体格式（用于computeManeuverabilityMargin）
                    % 确保所有字段都是数组而不是结构体数组的字段
                    traj_struct = struct();
                    traj_struct.p = traj_full.p;  % 确保是数组
                    traj_struct.v = traj_full.v(:);  % 确保是列向量
                    traj_struct.a = traj_full.a(:);  % 确保是列向量
                    if isfield(traj_full, 'v_vec')
                        traj_struct.v_vec = traj_full.v_vec;
                    else
                        % 如果没有v_vec，从v和路径方向估算
                        % 确保 v 和 p 是数组而不是结构体数组的字段
                        v_array = traj_full.v(:);  % 确保是列向量
                        p_array = traj_full.p;     % 确保是数组
                        traj_struct.v_vec = zeros(size(p_array));
                        for i = 1:size(p_array, 1)
                            if i < size(p_array, 1)
                                dir = p_array(i+1, :) - p_array(i, :);
                                if norm(dir) > 1e-6
                                    traj_struct.v_vec(i, :) = dir / norm(dir) * v_array(i);
                                else
                                    traj_struct.v_vec(i, :) = [v_array(i), 0, 0];
                                end
                            else
                                traj_struct.v_vec(i, :) = traj_struct.v_vec(i-1, :);
                            end
                        end
                    end

                    % 计算时间步长
                    % 确保 t 和 T 是标量或数组而不是结构体数组的字段
                    if isfield(traj_full, 't')
                        t_array = traj_full.t(:);  % 确保是列向量
                        if numel(t_array) > 1
                            dt = diff(t_array);
                            dt = [dt(1); dt];
                        else
                            T_val = traj_full.T;  % 确保是标量
                            dt = ones(N_traj, 1) * (T_val / N_traj);
                        end
                    else
                        % 如果没有t字段，使用均匀时间步长
                        T_val = traj_full.T;  % 确保是标量
                        dt = ones(N_traj, 1) * (T_val / N_traj);
                    end

                    % 计算角速度（如果不存在）
                    if isfield(traj_full, 'omega')
                        omega = traj_full.omega(:);  % 确保是列向量
                    else
                        % 估算角速度（简化：使用速度方向变化率）
                        omega = zeros(N_traj, 1);
                        for i = 2:N_traj-1
                            if norm(traj_struct.v_vec(i, :)) > 1e-6 && norm(traj_struct.v_vec(i+1, :)) > 1e-6
                                v_curr = traj_struct.v_vec(i, :) / norm(traj_struct.v_vec(i, :));
                                v_next = traj_struct.v_vec(i+1, :) / norm(traj_struct.v_vec(i+1, :));
                                % 计算速度方向变化的角度（简化）
                                angle_change = acos(max(-1, min(1, dot(v_curr, v_next))));
                                omega(i) = angle_change / dt(i) * 180 / pi;  % 转换为度/秒
                            end
                        end
                    end
                    traj_struct.omega = omega;  % 添加到trajectory结构体中

                    % 计算选择函数的原始代价（与 PaperSec3_3_GuidedMorphologyConstruction.m 完全一致）
                    % M_raw: 机动性裕度积分（使用与3.3节相同的参数）
                    planner_vMin = planner.cfg.vMin;
                    planner_vMax = planner.cfg.vMax;
                    aMax_stage3_for_M = max([a_f_max_stage3, a_h_max_stage3, a_v_max_stage3]);  % 三个加速度上限的最大值（与 PaperSec3_3_GuidedMorphologyConstruction.m 一致）
                    planner_nYMax = planner.cfg.nYMax;  % 直接使用规划器配置（与 PaperSec3_3_GuidedMorphologyConstruction.m 一致）
                    planner_nZMax = planner.cfg.nZMax;  % 直接使用规划器配置（与 PaperSec3_3_GuidedMorphologyConstruction.m 一致）

                    M_raw = computeManeuverabilityMargin(traj_struct, dt, ...
                        planner_vMin, planner_vMax, aMax_stage3_for_M, planner_nYMax, planner_nZMax);

                    % E_raw: 能量成本（加速度和角速度的平方积分）
                    % 确保 a 是数组而不是结构体数组的字段
                    a_array = traj_full.a(:);  % 确保是列向量
                    E_raw = sum((a_array.^2 + omega.^2) .* dt);

                    % T_raw: 时间成本（总时间）
                    % 确保 T 是标量而不是结构体数组的字段
                    T_val = traj_full.T;  % 确保是标量
                    T_raw = T_val;

                    % 存储到scaleT候选数组中
                    M_raw_k(s) = M_raw;
                    E_raw_k(s) = E_raw;
                    T_raw_k(s) = T_raw;

                else
                    % 如果时间参数化失败，跳过该scaleT候选
                    if ~success_full
                        fprintf('✗ timeParameterize failed (success=false)\n');
                    elseif isempty(traj_full)
                        fprintf('✗ timeParameterize returned empty trajectory\n');
                    elseif ~isfield(traj_full, 'v') || ~isfield(traj_full, 'a')
                        fprintf('✗ timeParameterize missing v or a fields\n');
                    else
                        fprintf('✗ timeParameterize unknown failure\n');
                    end
                    continue;
                end
            catch ME
                % 如果出错，跳过该scaleT候选
                fprintf('✗ Error: %s\n', ME.message);
                continue;
            end
        end  % scaleT循环结束

        % 3. 对当前k的所有scaleT候选进行归一化和选择（与3.3节保持一致）：
        %    第一步：先筛掉代价为 NaN 的候选；
        %    第二步：在其中优先只考虑“约束满足率 100%%” 的候选，再根据加权总代价选择 scaleT*。
        rawValidScaleT_mask = ~isnan(M_raw_k) & ~isnan(E_raw_k) & ~isnan(T_raw_k);
        nRawValidScaleT = sum(rawValidScaleT_mask);
        fprintf('      -> Raw valid scaleT candidates (cost valid): %d / %d\n', nRawValidScaleT, nScaleT);
        
        % 如果是 k=0，保存该k下所有“代价有效”的 scaleT 的时间参数化结果（用于后续可视化）
        % 注意：这里用 rawValidScaleT_mask，而不是后面只保留 100% 约束满足率的 validScaleT_mask，
        % 这样 Figure 0 可以展示所有成功时间参数化的候选轨迹。
        if k == 0
            timeParamTrajectories_k0 = timeParamTrajectories_k;
            validScaleT_mask_k0 = rawValidScaleT_mask;
        end
        
        % 输出所有“代价有效”的 scaleT 候选的约束满足情况汇总
        if nRawValidScaleT > 0
            fprintf('      [约束满足情况汇总] k=%d:\n', k);
            for s = find(rawValidScaleT_mask)'
                if ~isempty(feasibilityAnalysis_k{s})
                    fa = feasibilityAnalysis_k{s};
                    fprintf('        scaleT=%.2f: 约束满足率=%.1f%%, vOK=%d(vF=%d,vH=%d,vV=%d), aOK=%d(aF=%d,aH=%d,aV=%d), endpointOK=%d\n', ...
                        scaleT_candidates(s), fa.satisfactionRate, ...
                        fa.vOK, fa.vForwardOK, fa.vHorizontalOK, fa.vVerticalOK, ...
                        fa.aOK, fa.aForwardOK, fa.aHorizontalOK, fa.aVerticalOK, ...
                        fa.endpointOK);
                else
                    fprintf('        scaleT=%.2f: 无可行性分析数据\n', scaleT_candidates(s));
                end
            end
        end

        % 在所有“代价有效”的候选中，优先只保留约束满足率 100%% 的候选
        validScaleT_mask = rawValidScaleT_mask;
        if any(rawValidScaleT_mask)
            satRates_k = zeros(nScaleT, 1);
            for s = 1:nScaleT
                if ~isempty(feasibilityAnalysis_k{s}) && isfield(feasibilityAnalysis_k{s}, 'satisfactionRate')
                    satRates_k(s) = feasibilityAnalysis_k{s}.satisfactionRate;
                else
                    satRates_k(s) = 0;
                end
            end
            fullyFeasible_mask = rawValidScaleT_mask & (satRates_k >= 100 - 1e-6);
            if any(fullyFeasible_mask)
                validScaleT_mask = fullyFeasible_mask;
                fprintf('      -> Using ONLY fully feasible scaleT candidates (Constraint Satisfaction Rate = 100%%)\n');
            else
                fprintf('      -> WARNING: no fully feasible scaleT (100%%) for k=%d, fallback to all cost-valid candidates.\n', k);
            end
        end

        if any(validScaleT_mask)
            % 计算归一化因子（最大值）
            eps_norm = 1e-6;
            M_max_k = max(M_raw_k(validScaleT_mask));
            E_max_k = max(E_raw_k(validScaleT_mask));
            T_max_k = max(T_raw_k(validScaleT_mask));

            % 防止除零
            if M_max_k < eps_norm, M_max_k = 1.0; end
            if E_max_k < eps_norm, E_max_k = 1.0; end
            if T_max_k < eps_norm, T_max_k = 1.0; end

            % 归一化 + 乘权重 + 汇总，找到最优scaleT
            bestScaleT_idx = 0;
            bestS_tot = inf;
            for s = find(validScaleT_mask)
                % 三项无量纲化分量（0~1）
                S_M = M_raw_k(s) / M_max_k;
                S_E = E_raw_k(s) / E_max_k;
                S_T = T_raw_k(s) / T_max_k;

                % 乘以权重后的三项代价
                SM_w = lambda_M * S_M;
                SE_w = lambda_E * S_E;
                ST_w = lambda_T * S_T;

                S_tot = SM_w + SE_w + ST_w;

                % 选择最优scaleT（最小S_tot）
                if S_tot < bestS_tot
                    bestS_tot = S_tot;
                    bestScaleT_idx = s;
                end
            end

            % 保存最优scaleT的结果
            if bestScaleT_idx > 0
                % 防御式处理：若意外得到多个索引，仅取第一个，确保 bestScaleT 为标量
                if numel(bestScaleT_idx) > 1
                    bestScaleT_idx = bestScaleT_idx(1);
                end
                bestScaleT = scaleT_candidates(bestScaleT_idx);
                candidateScaleT(idx) = bestScaleT;

                % 获取最优scaleT对应的路径和轨迹
                if ~isempty(timeParamTrajectories_k{bestScaleT_idx})
                    traj_best = timeParamTrajectories_k{bestScaleT_idx}.trajectory;

                    % 重新获取路径（需要重新调用reconstructMorphology或从之前保存）
                    % 这里简化处理：使用最优scaleT重新重构一次（或从之前保存的debugInfo中获取）
                    varargin_cell_best = {'currentPath', path_initial, ...
                        'finalControlPoint', controlPoint, ...
                        'contourPlaneP0', firstCollisionInfo.hitPoint, ...
                        'contourPlaneD0', firstCollisionInfo.pathDirAtHit, ...
                        'scaleT', bestScaleT};
                    if ~isempty(contourPoints_for_reconstruction)
                        varargin_cell_best{end+1} = 'contourPoints3D';
                        varargin_cell_best{end+1} = contourPoints_for_reconstruction;
                    end

                    [path_reconstructed_best, success_best, debugInfo_best] = reconstructionStrategy.reconstructMorphology(...
                        firstCollisionInfo, xi_k, xGoal, planner, varargin_cell_best{:});

                    if success_best && ~isempty(path_reconstructed_best)
                        % 连接路径
                        segment0 = [];
                        if k > 0 && pathIdx > 1
                            segment0 = path_initial(1:pathIdx, :);
                        elseif k == 0
                            segment0 = path_initial(1:1, :);
                        end
                        segment1 = debugInfo_best.path1;
                        segment2 = debugInfo_best.path2;

                        % 合并路径
                        fullPath = [];
                        if ~isempty(segment0), fullPath = segment0; end
                        if ~isempty(segment1)
                            if isempty(fullPath)
                                fullPath = segment1;
                            else
                                fullPath = [fullPath; segment1];
                            end
                        end
                        if ~isempty(segment2)
                            if isempty(fullPath)
                                fullPath = segment2;
                            else
                                fullPath = [fullPath; segment2];
                            end
                        end

                        candidatePaths{idx} = fullPath;
                        candidateSegments{idx} = struct('segment0', segment0, 'segment1', segment1, 'segment2', segment2);

                        % 保存选择函数值（已归一化并乘权重）
                        S_M_norm = M_raw_k(bestScaleT_idx) / M_max_k;
                        S_E_norm = E_raw_k(bestScaleT_idx) / E_max_k;
                        S_T_norm = T_raw_k(bestScaleT_idx) / T_max_k;

                        selectionComponents.S_M(idx) = lambda_M * S_M_norm;
                        selectionComponents.S_E(idx) = lambda_E * S_E_norm;
                        selectionComponents.S_T(idx) = lambda_T * S_T_norm;
                        % 防御式处理：确保写入的是标量，避免维度不匹配
                        selectionFunctionValues(idx) = bestS_tot(1);

                        % 保存约束满足率和可行性分析结果
                        if ~isempty(feasibilityAnalysis_k{bestScaleT_idx})
                            constraintSatisfactionRates(idx) = feasibilityAnalysis_k{bestScaleT_idx}.satisfactionRate;
                            bestFeasibilityAnalysis{idx} = feasibilityAnalysis_k{bestScaleT_idx};  % 保存用于后续详细输出
                        else
                            constraintSatisfactionRates(idx) = 0;
                            bestFeasibilityAnalysis{idx} = [];
                        end

                        fprintf('      ✓ k=%d: Selected scaleT=%.2f, S_total=%.4f (S_M=%.4f, S_E=%.4f, S_T=%.4f), 约束满足率=%.1f%%\n', ...
                            k, bestScaleT, bestS_tot, selectionComponents.S_M(idx), selectionComponents.S_E(idx), selectionComponents.S_T(idx), constraintSatisfactionRates(idx));
                    else
                        fprintf('      ⚠ k=%d: Failed to reconstruct with best scaleT=%.2f\n', k, bestScaleT);
                        candidatePaths{idx} = [];
                        selectionComponents.S_M(idx) = inf;
                        selectionComponents.S_E(idx) = inf;
                        selectionComponents.S_T(idx) = inf;
                        selectionFunctionValues(idx) = inf;
                        constraintSatisfactionRates(idx) = 0;
                        bestFeasibilityAnalysis{idx} = [];
                    end
                else
                    fprintf('      ⚠ k=%d: No valid trajectory for best scaleT=%.2f\n', k, bestScaleT);
                    candidatePaths{idx} = [];
                    selectionComponents.S_M(idx) = inf;
                    selectionComponents.S_E(idx) = inf;
                    selectionComponents.S_T(idx) = inf;
                    selectionFunctionValues(idx) = inf;
                    constraintSatisfactionRates(idx) = 0;
                    bestFeasibilityAnalysis{idx} = [];
                end
            else
                fprintf('      ⚠ k=%d: No valid scaleT candidates found (all %d candidates failed)\n', k, nScaleT);
                candidatePaths{idx} = [];
                candidateScaleT(idx) = nan;
                selectionComponents.S_M(idx) = inf;
                selectionComponents.S_E(idx) = inf;
                selectionComponents.S_T(idx) = inf;
                selectionFunctionValues(idx) = inf;
                constraintSatisfactionRates(idx) = 0;
                bestFeasibilityAnalysis{idx} = [];
            end
        end  % k循环结束

    end
end

% 每个k内部已经完成了scaleT的归一化和选择，现在直接选择最优k
% selectionFunctionValues已经包含了每个k的最优scaleT对应的归一化加权选择函数值

% 统一输出所有k的详细约束满足情况（只打印一次，避免调试信息重复）
fprintf('\n  [约束满足情况汇总]\n');
for idx = 1:length(backtrackDepths)
    k = backtrackDepths(idx);
    if ~isempty(bestFeasibilityAnalysis{idx})
        fa = bestFeasibilityAnalysis{idx};
        fprintf('    k=%d (scaleT=%.2f): 约束满足率=%.1f%%\n', k, candidateScaleT(idx), constraintSatisfactionRates(idx));
        fprintf('      速度约束: vForward=%d, vHorizontal=%d, vVertical=%d → vOK=%d\n', ...
            fa.vForwardOK, fa.vHorizontalOK, fa.vVerticalOK, fa.vOK);
        fprintf('      加速度约束: aForward=%d, aHorizontal=%d, aVertical=%d → aOK=%d\n', ...
            fa.aForwardOK, fa.aHorizontalOK, fa.aVerticalOK, fa.aOK);
        fprintf('      端点约束: posStart=%d, posGoal=%d, velStart=%d, velGoal=%d → endpointOK=%d\n', ...
            fa.posStartOK, fa.posGoalOK, fa.velStartOK, fa.velGoalOK, fa.endpointOK);
    elseif ~isnan(constraintSatisfactionRates(idx))
        fprintf('    k=%d: 约束满足率=%.1f%% (无详细约束信息)\n', k, constraintSatisfactionRates(idx));
    else
        fprintf('    k=%d: 无有效路径，无法进行约束检查\n', k);
    end
end

% 找到最优路径：
% 先在所有 k 中筛选出“存在约束满足率 100%% 的最佳 scaleT*” 的 k，
% 然后只在这些 k 里根据加权总代价 S_tot 选择最优 k*；
% 若全局没有任何 k 满足 100%%，则退回到所有 S_tot 有效的 k 上选最优。

% 第一步：收集所有“路径存在且代价有效”的 k
validIndices_all = [];
for idx = 1:length(backtrackDepths)
    if ~isempty(candidatePaths{idx}) && ...
            isfinite(selectionFunctionValues(idx)) && selectionFunctionValues(idx) >= 0
        validIndices_all(end+1) = idx; %#ok<AGROW>
    end
end

% 第二步：在其中找出“约束满足率 100%%” 的 k
fullyFeasible_k = [];
for ii = 1:numel(validIndices_all)
    idx_k = validIndices_all(ii);
    if constraintSatisfactionRates(idx_k) >= 100 - 1e-6
        fullyFeasible_k(end+1) = idx_k; %#ok<AGROW>
    end
end

% 优先只在 fullyFeasible_k 中按 S_tot 选最优 k*
if ~isempty(fullyFeasible_k)
    [~, minIdxInFeasible] = min(selectionFunctionValues(fullyFeasible_k));
    optimalIdx = fullyFeasible_k(minIdxInFeasible);
    optimalK = backtrackDepths(optimalIdx);
    fprintf('\n  ✓ Path generation completed (only fully feasible k considered)\n');
    fprintf('    Fully feasible k count: %d out of %d\n', numel(fullyFeasible_k), length(backtrackDepths));
    fprintf('    Optimal backtrack depth: k* = %d (S = %.2f, satisfactionRate=%.1f%%)\n', ...
        optimalK, selectionFunctionValues(optimalIdx), constraintSatisfactionRates(optimalIdx));

% 若没有任何 k 达到 100%%，则退回到所有代价有效的 k 中做选择
elseif ~isempty(validIndices_all)
    [~, minIdxInValid] = min(selectionFunctionValues(validIndices_all));
    optimalIdx = validIndices_all(minIdxInValid);
    optimalK = backtrackDepths(optimalIdx);
    fprintf('\n  ⚠ No fully feasible k (100%%) found, fallback to cost-only selection.\n');
    fprintf('    Valid k count: %d out of %d\n', numel(validIndices_all), length(backtrackDepths));
    fprintf('    Fallback optimal backtrack depth: k* = %d (S = %.2f, satisfactionRate=%.1f%%)\n', ...
        optimalK, selectionFunctionValues(optimalIdx), constraintSatisfactionRates(optimalIdx));

else
    optimalIdx = 1;  % 没有任何有效路径，使用默认 k=0
    optimalK = backtrackDepths(optimalIdx);
    fprintf('\n  ⚠ No valid paths generated\n');
end

%% ================= 步骤5：统一可视化 =================
% 循环全部完成后，再统一生成 Figure 0~4，避免在每个 k 上频繁开关图窗。
close all;
fprintf('\n[Step 5] Visualizing Section 3.6 (k=0 time-parameterized curves + 4 figures)...\n');

% 图窗大小（像素）
figureWidth = 900;
figureHeight = 700;

% 图0：k=0 的所有时间参数化轨迹（3D 视图，风格参考 Section 3.3 的 Stage2-1）
if ~isempty(timeParamTrajectories_k0)
    fprintf('  [Figure 0] Time-parameterized trajectories for k=0 (3D view)...\n');
    try
        % 收集 k=0 下所有成功时间参数化的 scaleT 的速度范围（不再按约束过滤）
        allVel_k0 = [];
        for s = 1:numel(timeParamTrajectories_k0)
            if ~isempty(timeParamTrajectories_k0{s})
                traj_s = timeParamTrajectories_k0{s}.trajectory;
                if isfield(traj_s, 'v') && ~isempty(traj_s.v)
                    allVel_k0 = [allVel_k0; traj_s.v(:)]; %#ok<AGROW>
                end
            end
        end

        if ~isempty(allVel_k0)
            vMin_k0 = floor(min(allVel_k0));
            vMax_k0 = ceil(max(allVel_k0));
            if abs(vMax_k0 - vMin_k0) < 1e-6
                vMin_k0 = max(0, vMin_k0 - 5);
                vMax_k0 = vMax_k0 + 5;
            end

            % 归一化工作空间和起终点
            L_ref_3_3 = params3_3.L_ref;
            workspaceX_norm = [0, 1];
            workspaceY_norm = [0, 1];
            workspaceZ_norm = [0, 1];
            startPos_norm_3_3 = xStart(1:3) / L_ref_3_3;
            goalPos_norm_3_3  = xGoal(1:3)  / L_ref_3_3;

            % 颜色映射
            fig0 = figure('Name', '3.6-k0: Time-parameterized trajectories (3D)', ...
                'NumberTitle', 'off', ...
                'Position', [100, 100 - 400, figureWidth, figureHeight]);
            colormap('jet');
            cmap0 = colormap(fig0);
            nColors0 = size(cmap0, 1);
            hold on; grid on; axis equal; view(-30, 20);

            % 绘制所有 k=0、成功时间参数化的 scaleT 轨迹
            for s = 1:numel(timeParamTrajectories_k0)
                if ~isempty(timeParamTrajectories_k0{s})
                    traj_s = timeParamTrajectories_k0{s}.trajectory;
                    if isfield(traj_s, 'p') && isfield(traj_s, 'v') && ~isempty(traj_s.p)
                        path_norm_s = traj_s.p / L_ref_3_3;
                        vArr_s = traj_s.v(:);
                        drawPathSegmentWithVelocity(gca, path_norm_s, vArr_s, ...
                            vMin_k0, vMax_k0, cmap0, nColors0, true, '3D');
                    end
                end
            end

            % 绘制归一化工作空间边界
            drawWorkspaceBounds(workspaceX_norm, workspaceY_norm, workspaceZ_norm);

            % 起点/终点标记及颜色（按速度大小映射）
            vStartMag_3_3 = norm(xStart(4:6));
            vGoalMag_3_3  = norm(xGoal(4:6));
            startColor_3_3 = mapVelocityToColor(vStartMag_3_3, vMin_k0, vMax_k0, cmap0);
            goalColor_3_3  = mapVelocityToColor(vGoalMag_3_3,  vMin_k0, vMax_k0, cmap0);

            plot3(startPos_norm_3_3(1), startPos_norm_3_3(2), startPos_norm_3_3(3), ...
                'o', 'MarkerSize', 10, ...
                'MarkerEdgeColor', startColor_3_3, ...
                'MarkerFaceColor', startColor_3_3, ...
                'DisplayName', 'Start');
            plot3(goalPos_norm_3_3(1), goalPos_norm_3_3(2), goalPos_norm_3_3(3), ...
                'o', 'MarkerSize', 10, ...
                'MarkerEdgeColor', goalColor_3_3, ...
                'MarkerFaceColor', goalColor_3_3, ...
                'DisplayName', 'Goal');

            xlabel('Normalized X', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
            ylabel('Normalized Y', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
            zlabel('Normalized Z', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
            xlim(workspaceX_norm); ylim(workspaceY_norm); zlim(workspaceZ_norm);

            % 颜色条
            caxis([vMin_k0, vMax_k0]);
            c0 = colorbar;
            caxis([vMin_k0, vMax_k0]);
            c0.Label.String = 'Velocity (m/s)';
            c0.Label.FontSize = 12;
            c0.Label.FontName = 'Times New Roman';
            c0.Label.FontWeight = 'normal';
            ax0 = gca;
            ax0.FontSize = 12;
            ax0.FontName = 'Times New Roman';
            ax0.FontWeight = 'normal';
            c0.FontSize = 12;
            c0.FontName = 'Times New Roman';
            c0.FontWeight = 'normal';
        end
        fprintf('    ✓ Figure 0 created successfully\n');
    catch ME
        fprintf('    ✗ Figure 0 failed: %s\n', ME.message);
    end
end

% 图1：参数说明与固定/可变参数
fprintf('  [Figure 1] Parameters affecting reconstruction...\n');
try
    % 计算路径的累积弧长（用于图1的回溯点显示）
    pathLengths_fig1 = zeros(size(path_initial, 1), 1);
    for i = 2:size(path_initial, 1)
        pathLengths_fig1(i) = pathLengths_fig1(i-1) + norm(path_initial(i, :) - path_initial(i-1, :));
    end
    currentPos_fig1 = currentState(1:3);
    dists_fig1 = vecnorm(path_initial - currentPos_fig1, 2, 2);
    [~, currentPathIdx_fig1] = min(dists_fig1);
    currentArcLength_fig1 = pathLengths_fig1(currentPathIdx_fig1);

    drawFigure1_Parameters(path_initial, firstCollisionInfo, controlPoint, ...
        xStart, xGoal, startPos, goalPos, currentState, firstCollisionIdx, backtrackDepths, ...
        workspaceX, workspaceY, workspaceZ, figureWidth, figureHeight, obstacle_zones, ...
        forwardStep, pathLengths_fig1, currentArcLength_fig1);
    fprintf('    ✓ Figure 1 created successfully\n');
catch ME
    fprintf('    ✗ Figure 1 failed: %s\n', ME.message);
end

% 图2：不同回溯深度的候选路径族
fprintf('  [Figure 2] Candidate path family for different backtrack depths...\n');
try
    drawFigure2_CandidatePaths(path_initial, candidateStates, controlPoint, ...
        obstacle_zones, backtrackDepths, planner, xGoal, startPos, goalPos, ...
        workspaceX, workspaceY, workspaceZ, figureWidth, figureHeight, candidateScaleT);
    fprintf('    ✓ Figure 2 created successfully\n');
catch ME
    fprintf('    ✗ Figure 2 failed: %s\n', ME.message);
end

% 图3：选择函数计算与比较
fprintf('  [Figure 3] Selection function evaluation and comparison...\n');
try
    drawFigure3_SelectionFunction(backtrackDepths, selectionFunctionValues, ...
        selectionComponents, lambda_M, lambda_E, lambda_T, optimalK, constraintSatisfactionRates);
    fprintf('    ✓ Figure 3 created successfully\n');
catch ME
    fprintf('    ✗ Figure 3 failed: %s\n', ME.message);
end

% 图4：最终选择的路径与对比
fprintf('  [Figure 4] Final selected path and comparison...\n');
try
    drawFigure4_OptimalPath(path_initial, candidatePaths, candidateSegments, ...
        candidateStates, controlPoint, optimalK, optimalIdx, obstacle_zones, ...
        selectionFunctionValues, selectionComponents, candidateScaleT, ...
        startPos, goalPos, xGoal, ...
        workspaceX, workspaceY, workspaceZ, figureWidth, figureHeight);
    fprintf('    ✓ Figure 4 created successfully\n');
catch ME
    fprintf('    ✗ Figure 4 failed: %s\n', ME.message);
end
