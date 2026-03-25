% PaperSec5_Step3_GeometricConflictResolutionValidation - Section 5 Step 3: Geometric Conflict Resolution
%
% 障碍物来源：PaperSec5_Step1_ExperimentSetup.mat 中 obstacle_configs 的 level1 / level2 / level3（由
%   PaperSec5_Step1_ExperimentSetup.m 第 [4] 节定义）；本脚本内修改 selectedObstacleLevel 即可切换，
%   无需在本脚本内再生成随机障碍物。
%
% 功能：
%   - 按照 5.3 节的实验设计，验证 GMP 在存在障碍物时的“几何冲突消解”能力
%   - 在一组代表性的障碍场景和端点状态对上，测试：
%       * 碰撞检测是否能正确发现引导形态与障碍物的干涉
%       * 形态重构是否能成功绕障，并保持端点条件
%
% 实验思路（对应 5.3 节）：
%   5.3.1 测试用例设置：定义有限个“障碍场景 × 端点对”元模型
%   5.3.2 测试过程与可视化：对每个用例执行“规划–碰撞检测–重构”，并生成示意图
%   5.3.3 测试结果与分析：统计碰撞检测成功率、重构成功率及失败模式

clear; clc; close all;

fprintf('========================================\n');
fprintf('Section 5 Step 3: Geometric Conflict Resolution\n');
fprintf('========================================\n\n');

%% ================= 1. 加载 Step 1 的配置 =================
fprintf('[Step 1] Loading configuration from Step_1_Setup ...\n');

thisFile = mfilename('fullpath');
[thisDir, ~, ~] = fileparts(thisFile);
projRoot = fileparts(thisDir);
srcDir   = fullfile(projRoot, 'src');
addpath(srcDir);

% 加载 Step 1 的配置
setupFile = fullfile(thisDir, 'PaperSec5_Step1_ExperimentSetup.mat');
if ~exist(setupFile, 'file')
    error('PaperSec5_Step1_ExperimentSetup.mat not found. Please run PaperSec5_Step1_ExperimentSetup.m first.');
end
load(setupFile, 'section5_setup');

dynamicsModel        = section5_setup.dynamicsModel;
workspace            = section5_setup.workspace;
constraints          = section5_setup.constraints;
selectionFunctional  = section5_setup.selectionFunctional;
collisionCfg_base    = section5_setup.collisionDetector;
reconCfg_base        = section5_setup.reconstructionStrategy;
fprintf('  ✓ Loaded reconstruction safetyDistanceXY = %.1f m\n', reconCfg_base.safetyDistanceXY);
if isfield(reconCfg_base, 'controlPointScore') && ~isempty(reconCfg_base.controlPointScore)
    cps = reconCfg_base.controlPointScore;
    fprintf('  ✓ Loaded controlPointScore (clearance=%.2f goal=%.2f turn=%.2f zFlat=%.2f ...)\n', ...
        cps.weightClearance, cps.weightGoal, cps.weightTurn, cps.weightLevelFlightZ);
elseif isfield(reconCfg_base, 'weightLevelFlightZ')
    fprintf('  ✓ Loaded legacy weightLevelFlightZ = %.3f\n', reconCfg_base.weightLevelFlightZ);
end
if isfield(reconCfg_base, 'maxIterations') && ~isempty(reconCfg_base.maxIterations)
    fprintf('  ✓ Loaded reconstruction maxIterations = %d\n', reconCfg_base.maxIterations);
end
if isfield(reconCfg_base, 'maxBacktrackDepth') && ~isempty(reconCfg_base.maxBacktrackDepth)
    fprintf('  ✓ Loaded reconstruction maxBacktrackDepth = %d (k=0..%d along path)\n', ...
        reconCfg_base.maxBacktrackDepth, reconCfg_base.maxBacktrackDepth);
end

% 几何冲突主循环：优先 section5_setup.geometricConflict（与 GMPGeometricConflictOrchestrator.run 一致），否则回退旧字段
geomLoopMaxIter = 10;
geomLoopMaxBt = 4;
geomBacktrackStepM = 20;
geomPauseColl = 0.3;
geomPauseRecon = 0.5;
if isfield(section5_setup, 'geometricConflict') && ~isempty(section5_setup.geometricConflict)
    gcx = section5_setup.geometricConflict;
    if isfield(gcx, 'maxIterations') && ~isempty(gcx.maxIterations)
        geomLoopMaxIter = gcx.maxIterations;
    end
    if isfield(gcx, 'maxBacktrackDepth') && ~isempty(gcx.maxBacktrackDepth)
        geomLoopMaxBt = gcx.maxBacktrackDepth;
    end
    if isfield(gcx, 'backtrackStepM') && ~isempty(gcx.backtrackStepM) && gcx.backtrackStepM > 1e-6
        geomBacktrackStepM = gcx.backtrackStepM;
    elseif isfield(collisionCfg_base, 'sampleStepForP0') && collisionCfg_base.sampleStepForP0 > 1e-6
        geomBacktrackStepM = collisionCfg_base.sampleStepForP0;
    end
    if isfield(gcx, 'pauseAfterCollisionDetect') && ~isempty(gcx.pauseAfterCollisionDetect)
        geomPauseColl = gcx.pauseAfterCollisionDetect;
    end
    if isfield(gcx, 'pauseAfterReconstruction') && ~isempty(gcx.pauseAfterReconstruction)
        geomPauseRecon = gcx.pauseAfterReconstruction;
    end
    fprintf('  ✓ Loaded geometricConflict: maxIter=%d, maxBacktrack=%d, backtrackStep=%.1f m\n', ...
        geomLoopMaxIter, geomLoopMaxBt, geomBacktrackStepM);
else
    if isfield(reconCfg_base, 'maxIterations') && ~isempty(reconCfg_base.maxIterations)
        geomLoopMaxIter = reconCfg_base.maxIterations;
    end
    if isfield(reconCfg_base, 'maxBacktrackDepth') && ~isempty(reconCfg_base.maxBacktrackDepth)
        geomLoopMaxBt = reconCfg_base.maxBacktrackDepth;
    end
    if isfield(collisionCfg_base, 'sampleStepForP0') && collisionCfg_base.sampleStepForP0 > 1e-6
        geomBacktrackStepM = collisionCfg_base.sampleStepForP0;
    end
    fprintf('  (No geometricConflict in mat; using reconstructionStrategy + collisionDetector)\n');
end

fprintf('  ✓ Configuration loaded (workspace & dynamics model)\n');
fprintf('\n');

% 动态扫描回放参数（用于逐步观察每一次碰撞扫描前进）
scanPlayback = struct();
scanPlayback.enableStepByStep = true;   % 每个扫描点都刷新
scanPlayback.pauseSeconds = 0.08;       % 每步停留时间（秒）
scanPlayback.pauseOnCollisionSeconds = 1.0;  % 扫描命中碰撞时额外暂停（秒）

%% ================= 2. 定义起点和终点状态 =================
fprintf('[Step 2] Defining start and goal states ...\n');

% 与 Step 1 保存的标称端点一致（section5_setup.nominal*），保证时间参数化/Figure4–6 与配置相符。
% 若未运行 Step 1 或缺少字段，则使用下方回退值。
if isfield(section5_setup, 'nominalStartState') && isfield(section5_setup, 'nominalGoalState')
    ns = section5_setup.nominalStartState(:).';
    ng = section5_setup.nominalGoalState(:).';
    if numel(ns) >= 6 && numel(ng) >= 6
        startPos = ns(1:3);
        startVel = ns(4:6);
        goalPos  = ng(1:3);
        goalVel  = ng(4:6);
        fprintf('  (端点来自 section5_setup.nominalStartState / nominalGoalState)\n');
    else
        error('section5_setup nominal states must be 1×6 [px,py,pz,vx,vy,vz].');
    end
else
    startPos = [100, 600, 200];
    startVel = [60, -60, 20];
    goalPos  = [900, 100, 800];
    goalVel  = [60, -60, -10];
    fprintf('  (警告: 未找到 nominal 字段，使用脚本内回退端点)\n');
end

% 构造端点状态对（用于规划）
xStart = [startPos, startVel];
xGoal  = [goalPos,  goalVel];

% 构造测试用例结构（用于可视化）
testCase = struct();
testCase.startPos = startPos;
testCase.startVel = startVel;
testCase.goalPos  = goalPos;
testCase.goalVel  = goalVel;

numSelected = 1;  % 只有一个测试用例

fprintf('  ✓ Start state: pos [%.1f, %.1f, %.1f] m, vel [%.1f, %.1f, %.1f] m/s (|v|=%.2f)\n', ...
    startPos(1), startPos(2), startPos(3), startVel(1), startVel(2), startVel(3), norm(startVel));
fprintf('  ✓ Goal state:  pos [%.1f, %.1f, %.1f] m, vel [%.1f, %.1f, %.1f] m/s (|v|=%.2f)\n', ...
    goalPos(1), goalPos(2), goalPos(3), goalVel(1), goalVel(2), goalVel(3), norm(goalVel));
fprintf('\n');

%% ================= 3. 初始化规划器 =================
fprintf('[Step 3] Initializing GMP planner ...\n');

planner = GMPPlanner( ...
    'vCruise', dynamicsModel.vCruise, ...
    'vMin',    dynamicsModel.vMin, ...
    'vMax',    dynamicsModel.vMax, ...
    'nYMax',   dynamicsModel.nYMax, ...
    'nZMax',   dynamicsModel.nZMax, ...
    'maxClimbRate', dynamicsModel.maxClimbRate);
if isfield(section5_setup, 'pathSampling') && isfield(section5_setup.pathSampling, 'stepSize_m')
    planner.cfg.stepSize = section5_setup.pathSampling.stepSize_m;
end

fprintf('  ✓ Planner initialized\n\n');

%% ================= 4. 从 Step1 加载障碍物（level1 / level2 / level3）=================
fprintf('[Step 4] Loading obstacles from PaperSec5_Step1_ExperimentSetup (Step1) ...\n');

xRange = workspace.xRange;
yRange = workspace.yRange;
zRange = workspace.zRange;

% 与 PaperSec5_Step1_ExperimentSetup [4] 中 obstacle_configs 字段一致（须先运行 Step1 生成 mat）
selectedObstacleLevel = 'level1';

validLevels = {'level1', 'level2', 'level3'};
if ~ismember(selectedObstacleLevel, validLevels)
    error('selectedObstacleLevel must be one of: %s', strjoin(validLevels, ', '));
end
if ~isfield(section5_setup, 'obstacle_configs') || ...
        ~isfield(section5_setup.obstacle_configs, selectedObstacleLevel)
    error(['PaperSec5_Step1_ExperimentSetup.mat is missing obstacle_configs.%s. ', ...
        'Re-run PaperSec5_Step1_ExperimentSetup.m to regenerate (level1/2/3 saved in [4]).'], ...
        selectedObstacleLevel);
end

obstacles = section5_setup.obstacle_configs.(selectedObstacleLevel);
numObs = numel(obstacles);
levelDisplayName = strrep(selectedObstacleLevel, 'level', 'Level ');

fprintf('  ✓ Loaded %s: %d obstacles (%s)\n', selectedObstacleLevel, numObs, levelDisplayName);
fprintf('\n');

%% ================= 5. 执行有障碍物的轨迹规划（单场景） =================
fprintf('[Step 5] Running trajectory planning with obstacles ...\n');
fprintf('  Using %d feasible trajectories from Step 2, obstacle level: %s (%s)\n\n', ...
    numSelected, selectedObstacleLevel, levelDisplayName);

workspaceBounds = [xRange; yRange; zRange];
envBoundsRecon = [xRange(1), yRange(1), zRange(1); ...
                  xRange(2), yRange(2), zRange(2)];
scaleFactors = selectionFunctional.scaleFactors;

results = struct('caseIdx', {}, 'originalCaseIdx', {}, ...
    'hasCollision', {}, 'collisionDetected', {}, ...
    'reconstructionSuccess', {}, 'failureReason', {}, ...
    'path_initial', {}, 'path_reconstructed', {}, ...
    'path_final', {}, 'collisionInfo', {}, ...
    'trajectory_final', {}, 'constraintSatisfaction', {}, ...
    'runTrace', {});

scenarioName = levelDisplayName;

fprintf('  === %s ===\n', scenarioName);
    
    % 构造碰撞检测器与重构策略
    collisionDetector = GMPCollisionDetector( ...
        'obstacles',        obstacles, ...
        'workspaceBounds',  workspaceBounds, ...
        'lookAheadDistance', collisionCfg_base.lookAheadDistance, ...
        'fovH',              collisionCfg_base.fovH, ...
        'fovV',              collisionCfg_base.fovV, ...
        'numRadial',         collisionCfg_base.numRadial, ...
        'numAngularH',       collisionCfg_base.numAngularH, ...
        'numAngularV',       collisionCfg_base.numAngularV, ...
        'voxelSize',         collisionCfg_base.voxelSize, ...
        'useVoxelGrid',      collisionCfg_base.useVoxelGrid, ...
        'verbose',           false);
    
    reconCtorArgs = { ...
        'zones',     collisionDetector.zones, ...
        'envBounds', envBoundsRecon, ...
        'safetyDistanceXY', reconCfg_base.safetyDistanceXY, ...
        'verbose',  false };
    if isfield(reconCfg_base, 'controlPointScore') && ~isempty(reconCfg_base.controlPointScore)
        reconCtorArgs = [reconCtorArgs, {'controlPointScore', reconCfg_base.controlPointScore}];
    elseif isfield(reconCfg_base, 'weightLevelFlightZ') && ~isempty(reconCfg_base.weightLevelFlightZ)
        reconCtorArgs = [reconCtorArgs, {'weightLevelFlightZ', reconCfg_base.weightLevelFlightZ}];
    end
    reconstructionStrategy = GMPReconstructionStrategy(reconCtorArgs{:});
    fprintf('    Reconstruction config in use: safetyDistanceXY = %.1f m\n', reconCfg_base.safetyDistanceXY);
    if isfield(reconCfg_base, 'controlPointScore') && ~isempty(reconCfg_base.controlPointScore)
        cps = reconCfg_base.controlPointScore;
        fprintf('    Reconstruction config in use: controlPointScore (zFlat=%.3f sidePen=%.3f)\n', ...
            cps.weightLevelFlightZ, cps.sideChangePenalty);
    elseif isfield(reconCfg_base, 'weightLevelFlightZ')
        fprintf('    Reconstruction config in use: weightLevelFlightZ = %.3f\n', reconCfg_base.weightLevelFlightZ);
    end
    
    % 创建动态可视化窗口（标题含 Step1 障碍级别）
    figDyn = figure('Name', sprintf('Dynamic: %s - Planning Process', levelDisplayName), ...
        'NumberTitle', 'off', 'Position', [300, 300, 1200, 900]);
    axDyn = axes('Parent', figDyn);
    hold(axDyn, 'on'); grid(axDyn, 'on'); axis(axDyn, 'equal'); view(axDyn, 3);
    
    % 绘制工作空间边界和障碍物（静态元素）
    drawWorkspaceBounds(axDyn, xRange, yRange, zRange);
    drawObstaclesHelper(axDyn, obstacles);
    
    % 存储动态可视化句柄
    dynHandles = struct();
    dynHandles.path_initial = [];
    dynHandles.path_current = [];
    dynHandles.path_segments = [];
    dynHandles.fov = [];
    dynHandles.currentPoint = [];
    dynHandles.hitPoint = [];
    dynHandles.contour = [];
    dynHandles.controlPointCandidates = [];
    dynHandles.selectedControlPoint = [];
    dynHandles.finalControlPoint = [];
    dynHandles.startGoal = [];
    
    % 对当前场景进行规划
    for k = 1:numSelected
    fprintf('  Case %d/%d ...\n', k, numSelected);
    
    % 使用定义的端点状态对
    % xStart 和 xGoal 已在第2节定义
    
    res = struct();
    res.caseIdx = k;
    res.originalCaseIdx = k;  % 由于直接定义测试用例，使用当前索引
    res.hasCollision = false;
    res.collisionDetected = false;
    res.reconstructionSuccess = false;
    res.failureReason = '';
    res.path_initial = [];
    res.path_reconstructed = [];
    res.path_final = [];  % 最终轨迹（可能经过多次重构）
    res.collisionInfo = [];
    res.trajectory_final = [];  % 最终轨迹的时间参数化结果
    res.constraintSatisfaction = struct('vOK', false, 'aOK', false, ...
        'nOK', false, 'endpointOK', false, 'allOK', false);
    res.runTrace = [];  % GMPRunTrace.toStruct()，与 orchestrator 配套

    try
        % ---------- 步骤1：生成初始引导形态（几何族，选最短路径） ----------
        fprintf('    [Step 1.1] Generating initial guided morphology (geometry family) ...\n');
        fprintf('      → Using GMPPlanner.planSingleShotWithScale() with %d scale factors\n', numel(scaleFactors));
        geometryFamily = cell(numel(scaleFactors), 1);
        posTol = constraints.posTol;
        
        for s = 1:numel(scaleFactors)
            try
                [path, info] = planner.planSingleShotWithScale(xStart, xGoal, scaleFactors(s));
                if ~isempty(path) && size(path,1) >= 2
                    posStartOK = norm(path(1,:) - xStart(1:3)) < posTol;
                    posGoalOK  = norm(path(end,:) - xGoal(1:3))  < posTol;
                    if posStartOK && posGoalOK
                        geometryFamily{s} = struct('path', path, 'info', info, 'scaleT', scaleFactors(s));
                    end
                end
            catch
                % 若某个 scaleT 失败，跳过即可
                continue;
            end
        end
        
        numValid = sum(~cellfun(@isempty, geometryFamily));
        if numValid == 0
            res.failureReason = 'No valid initial morphology';
            results(k) = res;
            fprintf('    ✗ No valid initial morphology\n');
            continue;
        end
        fprintf('      ✓ Generated %d valid candidate morphologies\n', numValid);
        
        % 选取最短路径作为初始引导形态
        fprintf('    [Step 1.2] Selecting shortest path from geometry family ...\n');
        bestLen = inf;
        bestPath = [];
        for s = 1:numel(scaleFactors)
            if ~isempty(geometryFamily{s})
                p = geometryFamily{s}.path;
                L = sum(vecnorm(diff(p,1,1),2,2));
                if L < bestLen
                    bestLen = L;
                    bestPath = p;
                end
            end
        end
        
        if isempty(bestPath)
            res.failureReason = 'No best path selected';
            results(k) = res;
            fprintf('    ✗ No best path selected\n');
            continue;
        end
        fprintf('      ✓ Selected initial morphology: length = %.1f m\n', bestLen);
        
        res.path_initial = bestPath;
        % 先初始化路径段，供初始可视化使用
        pathSegments = {bestPath};
        
        % 更新动态可视化：显示初始引导形态
        figTitle = sprintf('%s - Initial Guided Morphology', levelDisplayName);
        dynHandles = updateDynamicVisualization(axDyn, dynHandles, ...
            'path_initial', bestPath, ...
            'path_segments', pathSegments, ...
            'startPos', xStart(1:3), 'startVel', xStart(4:6), ...
            'goalPos', xGoal(1:3), 'goalVel', xGoal(4:6), ...
            'xRange', xRange, 'yRange', yRange, 'zRange', zRange, ...
            'title', figTitle);
        drawnow;
        pause(0.5);  % 短暂暂停以便观察
        
        % ---------- 步骤2：完整的GMP规划流程（碰撞检测 + 重构循环，由 GMPGeometricConflictOrchestrator 编排） ----------
        fprintf('    [Step 2] Starting GMP planning loop (collision detection + reconstruction) ...\n');
        fprintf('      → Method: Iterative morphology reconstruction until collision-free\n');
        maxReconstructionIterations = geomLoopMaxIter;
        maxBacktrackDepthRecon = geomLoopMaxBt;
        backtrackStepM = geomBacktrackStepM;
        fprintf('      → Config: maxIterations=%d, maxBacktrackDepth=%d, backtrackStep=%.1f m\n', ...
            maxReconstructionIterations, maxBacktrackDepthRecon, backtrackStepM);

        gcOpts = struct();
        gcOpts.maxIterations = maxReconstructionIterations;
        gcOpts.maxBacktrackDepth = maxBacktrackDepthRecon;
        gcOpts.backtrackStepM = backtrackStepM;
        gcOpts.pauseAfterCollisionDetect = geomPauseColl;
        gcOpts.pauseAfterReconstruction = geomPauseRecon;
        gcOpts.scanVizCfg = struct( ...
            'enable', true, ...
            'ax', axDyn, ...
            'scenarioName', scenarioName, ...
            'fovParams', struct('L', collisionCfg_base.lookAheadDistance, ...
                'alpha_H', collisionCfg_base.fovH, ...
                'alpha_V', collisionCfg_base.fovV), ...
            'xRange', xRange, 'yRange', yRange, 'zRange', zRange, ...
            'scanPlayback', scanPlayback, ...
            'vizUpdateFcn', @updateDynamicVisualization);

        geoOrch = GMPGeometricConflictOrchestrator(planner, collisionDetector, reconstructionStrategy);
        [outGc, runTrace, dynHandles] = geoOrch.run(xStart, xGoal, bestPath, gcOpts, dynHandles);

        planningSuccess = outGc.planningSuccess;
        reconstructionCount = outGc.reconstructionCount;
        currentPath = outGc.currentPath;
        pathSegments = outGc.pathSegments;
        res.runTrace = runTrace.toStruct();

        if ~isempty(outGc.firstCollisionInfo)
            res.hasCollision = true;
            res.collisionDetected = true;
            res.collisionInfo = outGc.firstCollisionInfo;
        end
        if ~isempty(outGc.path_reconstructed_first)
            res.path_reconstructed = outGc.path_reconstructed_first;
        end
        res.reconstructionSuccess = outGc.reconstructionSuccess;
        if ~isempty(outGc.failureReason)
            res.failureReason = outGc.failureReason;
        end

        if planningSuccess
            % 最终轨迹直接采用最后一次无碰撞的完整当前路径
            fprintf('    [Step 3] Finalizing collision-free trajectory ...\n');
            path_final = currentPath;
            finalLen = sum(vecnorm(diff(path_final,1,1),2,2));
            fprintf('      ✓ Final trajectory: %d waypoints, total length = %.1f m\n', ...
                size(path_final,1), finalLen);
            res.path_final = path_final;
            res.reconstructionSuccess = true;
            
            % 更新动态可视化：显示最终轨迹
            figTitle = sprintf('%s - Final Trajectory (%d reconstructions)', levelDisplayName, reconstructionCount);
            dynHandles = updateDynamicVisualization(axDyn, dynHandles, ...
                'path_final', path_final, ...
                'path_segments', pathSegments, ...
                'xRange', xRange, 'yRange', yRange, 'zRange', zRange, ...
                'title', figTitle);
            drawnow;
            
            % 时间参数化（与5.2节相同的方法）
            % ... 这里先简化，后续添加完整的时间参数化和约束检查
        else
            if isempty(res.failureReason)
                res.failureReason = sprintf('Planning failed (reconstructions=%d)', reconstructionCount);
            end
            fprintf('    ✗ Planning failed: %s\n', res.failureReason);
        end
        
        results(k) = res;
        
    catch ME
        res.failureReason = sprintf('Error: %s', ME.message);
        results(k) = res;
        fprintf('    ✗ Error: %s\n', ME.message);
    end
end  % end for k = 1:numSelected

fprintf('  ✓ %s planning completed\n\n', scenarioName);
fprintf('  ✓ Geometric conflict test completed for %s\n\n', selectedObstacleLevel);

%% ================= 7. 可视化 =================
fprintf('[Step 7] Generating visualization figures for %s ...\n\n', levelDisplayName);

colors = lines(numSelected);

% 图1：障碍物 + 初始引导形态
fprintf('[Figure 1] %s: Feasible trajectories with Step1 obstacles ...\n', levelDisplayName);
fig1 = figure('Name', sprintf('Step3 Figure 1: %s', levelDisplayName), ...
    'NumberTitle', 'off', 'Position', [100, 100, 1200, 900]);
ax1 = axes('Parent', fig1);
hold(ax1, 'on'); grid(ax1, 'on'); axis(ax1, 'equal'); view(ax1, 3);

% 绘制工作空间边界
drawWorkspaceBounds(ax1, xRange, yRange, zRange);

% 绘制简单场景的障碍物
drawObstaclesHelper(ax1, obstacles);

% 生成初始引导形态用于显示
scaleFactors = selectionFunctional.scaleFactors;
path_initial = [];
for s = 1:numel(scaleFactors)
    try
        [path, info] = planner.planSingleShotWithScale(xStart, xGoal, scaleFactors(s));
        if ~isempty(path) && size(path,1) >= 2
            posTol = constraints.posTol;
            posStartOK = norm(path(1,:) - xStart(1:3)) < posTol;
            posGoalOK  = norm(path(end,:) - xGoal(1:3))  < posTol;
            if posStartOK && posGoalOK
                path_initial = path;
                break;  % 使用第一个成功的路径
            end
        end
    catch
        continue;
    end
end

% 绘制初始引导形态
if ~isempty(path_initial) && size(path_initial,2) >= 3
    plot3(ax1, path_initial(:,1), path_initial(:,2), path_initial(:,3), ...
        '-', 'Color', colors(1,:), 'LineWidth', 1.5, ...
        'DisplayName', 'Initial trajectory');
end

% 绘制起点和终点
tc1 = testCase;
scatter3(ax1, tc1.startPos(1), tc1.startPos(2), tc1.startPos(3), ...
    100, 'g', 'filled', 'MarkerEdgeColor', 'k', 'LineWidth', 1.5, ...
    'DisplayName', 'Start');
scatter3(ax1, tc1.goalPos(1), tc1.goalPos(2), tc1.goalPos(3), ...
    100, 'r', 'filled', 'MarkerEdgeColor', 'k', 'LineWidth', 1.5, ...
    'DisplayName', 'Goal');

% 绘制起点方向箭头
arrowScale = 50;  % 箭头长度缩放因子
startVelNorm = tc1.startVel / norm(tc1.startVel) * arrowScale;
quiver3(ax1, tc1.startPos(1), tc1.startPos(2), tc1.startPos(3), ...
    startVelNorm(1), startVelNorm(2), startVelNorm(3), ...
    0, 'g', 'LineWidth', 2, 'MaxHeadSize', 0.3, 'HandleVisibility', 'off');

% 绘制终点方向箭头
goalVelNorm = tc1.goalVel / norm(tc1.goalVel) * arrowScale;
quiver3(ax1, tc1.goalPos(1), tc1.goalPos(2), tc1.goalPos(3), ...
    goalVelNorm(1), goalVelNorm(2), goalVelNorm(3), ...
    0, 'r', 'LineWidth', 2, 'MaxHeadSize', 0.3, 'HandleVisibility', 'off');

xlabel(ax1, 'X (m)'); ylabel(ax1, 'Y (m)'); zlabel(ax1, 'Z (m)');
xlim(ax1, xRange); ylim(ax1, yRange); zlim(ax1, zRange);
title(ax1, sprintf('Figure 1: %s - Feasible Trajectories with Obstacles', levelDisplayName));
legend(ax1, 'Location', 'best');
fprintf('  ✓ Figure 1 generated\n\n');

% 图2：规划结果
fprintf('[Figure 2] %s: Planning results ...\n', levelDisplayName);
fig2 = figure('Name', sprintf('Step3 Figure 2: %s Planning Results', levelDisplayName), ...
    'NumberTitle', 'off', 'Position', [150, 150, 1200, 900]);
ax2 = axes('Parent', fig2);
hold(ax2, 'on'); grid(ax2, 'on'); axis(ax2, 'equal'); view(ax2, 3);

% 绘制工作空间边界
drawWorkspaceBounds(ax2, xRange, yRange, zRange);

% 绘制简单场景的障碍物
drawObstaclesHelper(ax2, obstacles);

% 绘制规划后的新轨迹（只显示第一条）
k = 1;  % 只显示第一条轨迹
r = results(k);
if ~isempty(r.path_final) && size(r.path_final,2) >= 3
    plot3(ax2, r.path_final(:,1), r.path_final(:,2), r.path_final(:,3), ...
        '-', 'Color', colors(k,:), 'LineWidth', 2, ...
        'DisplayName', 'Planned trajectory');
elseif ~isempty(r.path_initial) && size(r.path_initial,2) >= 3
    % 如果没有最终路径，至少显示初始路径；图例文案根据实际碰撞/重构结果给出
    if isfield(r, 'collisionDetected') && r.collisionDetected
        initialLabel = 'Initial trajectory (collision detected)';
        if isfield(r, 'reconstructionSuccess') && ~r.reconstructionSuccess
            initialLabel = 'Initial trajectory (collision detected, reconstruction failed)';
        end
    else
        initialLabel = 'Initial trajectory (no collision)';
    end
    plot3(ax2, r.path_initial(:,1), r.path_initial(:,2), r.path_initial(:,3), ...
        '--', 'Color', colors(k,:), 'LineWidth', 1.5, ...
        'DisplayName', initialLabel);
end

% 绘制起点和终点
tc1 = testCase;
scatter3(ax2, tc1.startPos(1), tc1.startPos(2), tc1.startPos(3), ...
    100, 'g', 'filled', 'MarkerEdgeColor', 'k', 'LineWidth', 1.5, ...
    'DisplayName', 'Start');
scatter3(ax2, tc1.goalPos(1), tc1.goalPos(2), tc1.goalPos(3), ...
    100, 'r', 'filled', 'MarkerEdgeColor', 'k', 'LineWidth', 1.5, ...
    'DisplayName', 'Goal');

% 绘制起点方向箭头
arrowScale = 50;  % 箭头长度缩放因子
startVelNorm = tc1.startVel / norm(tc1.startVel) * arrowScale;
quiver3(ax2, tc1.startPos(1), tc1.startPos(2), tc1.startPos(3), ...
    startVelNorm(1), startVelNorm(2), startVelNorm(3), ...
    0, 'g', 'LineWidth', 2, 'MaxHeadSize', 0.3, 'HandleVisibility', 'off');

% 绘制终点方向箭头
goalVelNorm = tc1.goalVel / norm(tc1.goalVel) * arrowScale;
quiver3(ax2, tc1.goalPos(1), tc1.goalPos(2), tc1.goalPos(3), ...
    goalVelNorm(1), goalVelNorm(2), goalVelNorm(3), ...
    0, 'r', 'LineWidth', 2, 'MaxHeadSize', 0.3, 'HandleVisibility', 'off');

xlabel(ax2, 'X (m)'); ylabel(ax2, 'Y (m)'); zlabel(ax2, 'Z (m)');
xlim(ax2, xRange); ylim(ax2, yRange); zlim(ax2, zRange);
title(ax2, sprintf('Figure 2: %s - Planning Results', levelDisplayName));
legend(ax2, 'Location', 'best');
fprintf('  ✓ Figure 2 generated\n\n');

% 图4：最终轨迹的时间参数化结果
fprintf('[Figure 4] %s: Final trajectory time-parameterization results ...\n', levelDisplayName);
fig4 = figure('Name', sprintf('Figure 4: %s - Time Parameterization Results', levelDisplayName), ...
    'NumberTitle', 'off', 'Position', [220, 180, 1000, 820]);
    
    % 优先使用最终轨迹；若失败则回退到初始轨迹（并在标题中注明）
    trajPath = [];
    trajLabel = 'Final trajectory';
    if ~isempty(r.path_final) && size(r.path_final,2) >= 3
        trajPath = r.path_final;
    elseif ~isempty(r.path_initial) && size(r.path_initial,2) >= 3
        trajPath = r.path_initial;
        trajLabel = 'Initial trajectory (fallback)';
    end
    
    if ~isempty(trajPath)
        trajDyn = manualTimeParameterize(trajPath, xStart, xGoal);
        if ~isempty(trajDyn) && isfield(trajDyn, 'p') && isfield(trajDyn, 'v')
            pArr = trajDyn.p;
            vArr = trajDyn.v(:);
            
            ax4 = axes('Parent', fig4);
            hold(ax4, 'on'); grid(ax4, 'on'); axis(ax4, 'equal'); view(ax4, 3);
            drawWorkspaceBounds(ax4, xRange, yRange, zRange);  % 叠加工作空间虚线框

            vCMin = constraints.vMin;
            vCMax = constraints.vMax;
            cmap4 = jet(256);
            colormap(ax4, cmap4);
            caxis(ax4, [vCMin, vCMax]);
            
            % 轨迹按速度着色（与论文图风格一致）
            xs = pArr(:,1)'; ys = pArr(:,2)'; zs = pArr(:,3)'; cs = vArr';
            surface(ax4, [xs; xs], [ys; ys], [zs; zs], [cs; cs], ...
                'FaceColor', 'none', 'EdgeColor', 'interp', 'LineWidth', 2.2);

            % 起终点颜色与对应速度保持一致（映射到同一色标）
            vStartMag = norm(xStart(4:6));
            vGoalMag  = norm(xGoal(4:6));
            if abs(vCMax - vCMin) > 1e-9
                startIdx = 1 + round((vStartMag - vCMin) / (vCMax - vCMin) * (size(cmap4,1)-1));
                goalIdx  = 1 + round((vGoalMag  - vCMin) / (vCMax - vCMin) * (size(cmap4,1)-1));
            else
                startIdx = round(size(cmap4,1) / 2);
                goalIdx = startIdx;
            end
            startIdx = min(max(startIdx, 1), size(cmap4,1));
            goalIdx  = min(max(goalIdx,  1), size(cmap4,1));
            startColor = cmap4(startIdx, :);
            goalColor  = cmap4(goalIdx,  :);

            scatter3(ax4, pArr(1,1), pArr(1,2), pArr(1,3), 55, startColor, 'filled', ...
                'MarkerEdgeColor', 'k', 'DisplayName', sprintf('Start (|v|=%.1f m/s)', vStartMag));
            scatter3(ax4, pArr(end,1), pArr(end,2), pArr(end,3), 55, goalColor, 'filled', ...
                'MarkerEdgeColor', 'k', 'DisplayName', sprintf('Goal (|v|=%.1f m/s)', vGoalMag));

            % 起终点速度方向箭头
            arrowLen = 0.08 * max([diff(xRange), diff(yRange), diff(zRange)]);
            if norm(xStart(4:6)) > 1e-6
                dirStart = xStart(4:6) / norm(xStart(4:6));
                quiver3(ax4, pArr(1,1), pArr(1,2), pArr(1,3), ...
                    dirStart(1)*arrowLen, dirStart(2)*arrowLen, dirStart(3)*arrowLen, ...
                    0, 'Color', startColor, 'LineWidth', 2, 'MaxHeadSize', 0.35, ...
                    'DisplayName', 'Start velocity direction');
            end
            if norm(xGoal(4:6)) > 1e-6
                dirGoal = xGoal(4:6) / norm(xGoal(4:6));
                quiver3(ax4, pArr(end,1), pArr(end,2), pArr(end,3), ...
                    dirGoal(1)*arrowLen, dirGoal(2)*arrowLen, dirGoal(3)*arrowLen, ...
                    0, 'Color', goalColor, 'LineWidth', 2, 'MaxHeadSize', 0.35, ...
                    'DisplayName', 'Goal velocity direction');
            end
            
            cb = colorbar(ax4);
            cb.Label.String = 'Velocity (m/s)';
            
            xlabel(ax4, 'X (m)');
            ylabel(ax4, 'Y (m)');
            zlabel(ax4, 'Z (m)');
            xlim(ax4, xRange); ylim(ax4, yRange); zlim(ax4, zRange);
            title(ax4, sprintf('Figure 4: %s - Velocity-Colored Time Parameterization', trajLabel));
            legend(ax4, 'Location', 'best');
            fprintf('  ✓ Figure 4 generated\n\n');

            %% Figure 5：三分量速度 vs 归一化时间 + Stage-3 上下限（与 Section_3_3 图11 一致）
            fprintf('[Figure 5] Simple scenario: velocity constraints (3x1) ...\n');

            % 由 Step 1 统一配置（不再依赖 Section_3_2~3_3 或 PaperSec3_2_Initialization.mat）
            if isfield(constraints, 'stage3')
                v_f_min_stage3 = constraints.stage3.v_f_min;
                v_f_max_stage3 = constraints.stage3.v_f_max;
                v_h_max_stage3 = constraints.stage3.v_h_max;
                v_v_min_stage3 = constraints.stage3.v_v_min;
                v_v_max_stage3 = constraints.stage3.v_v_max;
            else
                error('Step3: constraints.stage3 not found in PaperSec5_Step1_ExperimentSetup.mat. Please run Step1 setup again.');
            end

            tArr = trajDyn.t(:);
            Ntr = length(tArr);
            t_min = min(tArr);
            t_max = max(tArr);
            if abs(t_max - t_min) > 1e-6
                tArr_norm = (tArr - t_min) / (t_max - t_min);
            else
                tArr_norm = zeros(Ntr, 1);
            end
            v_total = trajDyn.v(:);
            v_horizontal = zeros(Ntr, 1);
            v_vertical = zeros(Ntr, 1);
            if isfield(trajDyn, 'v_vec') && size(trajDyn.v_vec, 1) == Ntr
                for ii = 1:Ntr
                    v_i = trajDyn.v_vec(ii, :);
                    if norm(v_i) > 1e-6
                        v_horizontal(ii) = norm(v_i(1:2));
                        v_vertical(ii)   = v_i(3);
                    end
                end
            end

            fig5 = figure('Name', 'Figure 5: Simple Scenario - Velocity Constraints', ...
                'NumberTitle', 'off', 'Position', [120, 120, 900, 900]);
            tLimits_norm = [0, 1];

            subplot(3, 1, 1); hold on; grid on;
            plot(tArr_norm, v_total, '-', 'LineWidth', 2, 'Color', [0.2, 0.6, 1.0], ...
                'DisplayName', 'v_{total} (forward)');
            plot(tLimits_norm, [v_f_max_stage3, v_f_max_stage3], '--', 'LineWidth', 1.2, ...
                'Color', [0.2, 0.6, 1.0], 'DisplayName', sprintf('v_{x_f,max} = %.1f m/s', v_f_max_stage3));
            plot(tLimits_norm, [v_f_min_stage3, v_f_min_stage3], '-.', 'LineWidth', 1.2, ...
                'Color', [0.2, 0.6, 1.0], 'DisplayName', sprintf('v_{x_f,min} = %.1f m/s', v_f_min_stage3));
            ylabel('v_f (m/s)', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
            title('Velocity Constraints (3x1 Layout)', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
            ax = gca; ax.FontSize = 12; ax.FontName = 'Times New Roman'; ax.FontWeight = 'normal';
            leg = legend('Location', 'best', 'FontSize', 11, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
            leg.AutoUpdate = 'off';

            subplot(3, 1, 2); hold on; grid on;
            plot(tArr_norm, v_horizontal, '-', 'LineWidth', 1.5, 'Color', [0.8, 0.2, 0.2], ...
                'DisplayName', 'v_{horizontal}');
            plot(tLimits_norm, [v_h_max_stage3, v_h_max_stage3], '--', 'LineWidth', 1.2, ...
                'Color', [0.8, 0.2, 0.2], 'DisplayName', sprintf('v_{y_f,max} = %.1f m/s', v_h_max_stage3));
            plot(tLimits_norm, [-v_h_max_stage3, -v_h_max_stage3], '-.', 'LineWidth', 1.2, ...
                'Color', [0.8, 0.2, 0.2], 'DisplayName', sprintf('v_{y_f,min} = -%.1f m/s', v_h_max_stage3));
            ylabel('v_h (m/s)', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
            ax = gca; ax.FontSize = 12; ax.FontName = 'Times New Roman'; ax.FontWeight = 'normal';
            leg = legend('Location', 'best', 'FontSize', 11, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
            leg.AutoUpdate = 'off';

            subplot(3, 1, 3); hold on; grid on;
            plot(tArr_norm, v_vertical, '-', 'LineWidth', 1.5, 'Color', [0.2, 0.8, 0.2], ...
                'DisplayName', 'v_{vertical}');
            plot(tLimits_norm, [v_v_max_stage3, v_v_max_stage3], '--', 'LineWidth', 1.2, ...
                'Color', [0.2, 0.8, 0.2], 'DisplayName', sprintf('v_{z_f,max} = %.1f m/s', v_v_max_stage3));
            plot(tLimits_norm, [v_v_min_stage3, v_v_min_stage3], '-.', 'LineWidth', 1.2, ...
                'Color', [0.2, 0.8, 0.2], 'DisplayName', sprintf('v_{z_f,min} = %.1f m/s', v_v_min_stage3));
            xlabel('Normalized Time', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
            ylabel('v_v (m/s)', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
            ax = gca; ax.FontSize = 12; ax.FontName = 'Times New Roman'; ax.FontWeight = 'normal';
            leg = legend('Location', 'best', 'FontSize', 11, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
            leg.AutoUpdate = 'off';

            fprintf('  ✓ Figure 5 generated\n\n');

            %% Figure 6：三分量加速度 vs 归一化时间 + Stage-3 上下限（与 Section_3_3 图12 一致）
            fprintf('[Figure 6] Simple scenario: acceleration constraints (3x1) ...\n');

            % 由 Step 1 统一配置（不再依赖 Section_3_2~3_3 或 PaperSec3_2_Initialization.mat）
            if isfield(constraints, 'stage3')
                a_f_max_stage3 = constraints.stage3.a_f_max;
                a_h_max_stage3 = constraints.stage3.a_h_max;
                a_v_max_stage3 = constraints.stage3.a_v_max;
            else
                error('Step3: constraints.stage3 not found in PaperSec5_Step1_ExperimentSetup.mat. Please run Step1 setup again.');
            end

            a_forward = zeros(Ntr, 1);
            a_horizontal = zeros(Ntr, 1);
            a_vertical = zeros(Ntr, 1);
            if isfield(trajDyn, 'a_vec') && isfield(trajDyn, 'v_vec') && ...
                    size(trajDyn.a_vec, 1) == Ntr && size(trajDyn.v_vec, 1) == Ntr
                for ii = 1:Ntr
                    a_i = trajDyn.a_vec(ii, :);
                    v_i = trajDyn.v_vec(ii, :);
                    v_mag = norm(v_i);
                    if v_mag > 1e-6
                        v_unit = v_i / v_mag;
                        a_forward(ii) = dot(a_i, v_unit);
                    end
                    a_horizontal(ii) = norm(a_i(1:2));
                    a_vertical(ii) = a_i(3);
                end
            elseif isfield(trajDyn, 'a')
                a_forward = trajDyn.a(:);
                a_horizontal = trajDyn.a(:);
                a_vertical = zeros(Ntr, 1);
            end

            a_forward_plot = a_forward;
            a_horizontal_plot = a_horizontal;
            a_vertical_plot = a_vertical;
            if Ntr >= 4
                a_forward_plot(1:2) = NaN;
                a_horizontal_plot(1:2) = NaN;
                a_vertical_plot(1:2) = NaN;
                a_forward_plot(Ntr-1:Ntr) = NaN;
                a_horizontal_plot(Ntr-1:Ntr) = NaN;
                a_vertical_plot(Ntr-1:Ntr) = NaN;
            elseif Ntr >= 2
                a_forward_plot(1) = NaN;
                a_forward_plot(Ntr) = NaN;
                a_horizontal_plot(1) = NaN;
                a_horizontal_plot(Ntr) = NaN;
                a_vertical_plot(1) = NaN;
                a_vertical_plot(Ntr) = NaN;
            end

            fig6 = figure('Name', 'Figure 6: Simple Scenario - Acceleration Constraints', ...
                'NumberTitle', 'off', 'Position', [140, 100, 900, 900]);
            tLimits_norm_a = [0, 1];

            subplot(3, 1, 1); hold on; grid on;
            plot(tArr_norm, a_forward_plot, '-', 'LineWidth', 2, 'Color', [0.2, 0.6, 1.0], ...
                'DisplayName', 'a_{forward}');
            plot(tLimits_norm_a, [a_f_max_stage3, a_f_max_stage3], '--', 'LineWidth', 1.2, ...
                'Color', [0.2, 0.6, 1.0], 'DisplayName', sprintf('|a_{x_f}|_{max} = %.2f m/s^2', a_f_max_stage3));
            plot(tLimits_norm_a, [-a_f_max_stage3, -a_f_max_stage3], '-.', 'LineWidth', 1.2, ...
                'Color', [0.2, 0.6, 1.0], 'DisplayName', sprintf('|a_{x_f}|_{min} = -%.2f m/s^2', a_f_max_stage3));
            ylabel('a_f (m/s^2)', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
            title('Acceleration Constraints (3x1 Layout)', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
            ax = gca; ax.FontSize = 12; ax.FontName = 'Times New Roman'; ax.FontWeight = 'normal';
            leg = legend('Location', 'best', 'FontSize', 11, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
            leg.AutoUpdate = 'off';

            subplot(3, 1, 2); hold on; grid on;
            plot(tArr_norm, a_horizontal_plot, '-', 'LineWidth', 1.5, 'Color', [0.8, 0.2, 0.2], ...
                'DisplayName', 'a_{horizontal}');
            plot(tLimits_norm_a, [a_h_max_stage3, a_h_max_stage3], '--', 'LineWidth', 1.2, ...
                'Color', [0.8, 0.2, 0.2], 'DisplayName', sprintf('a_{y_f,max} = %.2f m/s^2', a_h_max_stage3));
            plot(tLimits_norm_a, [-a_h_max_stage3, -a_h_max_stage3], '-.', 'LineWidth', 1.2, ...
                'Color', [0.8, 0.2, 0.2], 'DisplayName', sprintf('a_{y_f,min} = -%.2f m/s^2', a_h_max_stage3));
            ylabel('a_h (m/s^2)', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
            ax = gca; ax.FontSize = 12; ax.FontName = 'Times New Roman'; ax.FontWeight = 'normal';
            leg = legend('Location', 'best', 'FontSize', 11, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
            leg.AutoUpdate = 'off';

            subplot(3, 1, 3); hold on; grid on;
            plot(tArr_norm, a_vertical_plot, '-', 'LineWidth', 1.5, 'Color', [0.2, 0.8, 0.2], ...
                'DisplayName', 'a_{vertical}');
            plot(tLimits_norm_a, [a_v_max_stage3, a_v_max_stage3], '--', 'LineWidth', 1.2, ...
                'Color', [0.2, 0.8, 0.2], 'DisplayName', sprintf('|a_{z_f}|_{max} = %.2f m/s^2', a_v_max_stage3));
            plot(tLimits_norm_a, [-a_v_max_stage3, -a_v_max_stage3], '-.', 'LineWidth', 1.2, ...
                'Color', [0.2, 0.8, 0.2], 'DisplayName', sprintf('|a_{z_f}|_{min} = -%.2f m/s^2', a_v_max_stage3));
            xlabel('Normalized Time', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
            ylabel('a_v (m/s^2)', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
            ax = gca; ax.FontSize = 12; ax.FontName = 'Times New Roman'; ax.FontWeight = 'normal';
            leg = legend('Location', 'best', 'FontSize', 11, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
            leg.AutoUpdate = 'off';

            fprintf('  ✓ Figure 6 generated\n\n');
        else
            clf(fig4);
            axes('Parent', fig4); axis off;
            text(0.05, 0.5, 'Time parameterization failed: trajectory data is invalid.', ...
                'FontSize', 12, 'Interpreter', 'none');
            fprintf('  ✓ Figure 4 generated\n\n');
        end
    else
        clf(fig4);
        axes('Parent', fig4); axis off;
        text(0.05, 0.5, 'No available trajectory for time-parameterization visualization.', ...
            'FontSize', 12, 'Interpreter', 'none');
        fprintf('  ✓ Figure 4 generated\n\n');
    end

fprintf('Demo finished: Section 5.3 geometric conflict resolution tests completed.\n');

% 辅助函数：绘制工作空间边界
function drawWorkspaceBounds(ax, xRange, yRange, zRange)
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
    edges_ws = [
        1, 2; 2, 3; 3, 4; 4, 1;
        5, 6; 6, 7; 7, 8; 8, 5;
        1, 5; 2, 6; 3, 7; 4, 8;
    ];
    for ii = 1:size(edges_ws, 1)
        plot3(ax, [vertices_ws(edges_ws(ii,1),1), vertices_ws(edges_ws(ii,2),1)], ...
                 [vertices_ws(edges_ws(ii,1),2), vertices_ws(edges_ws(ii,2),2)], ...
                 [vertices_ws(edges_ws(ii,1),3), vertices_ws(edges_ws(ii,2),3)], ...
                 '--', 'Color', [0.6, 0.6, 0.6], 'LineWidth', 0.8, 'HandleVisibility', 'off');
    end
end

% 辅助函数：绘制障碍物
function drawObstaclesHelper(ax, obstacles)
    boxDrawn = false;
    sphereDrawn = false;
    for i = 1:numel(obstacles)
        obs = obstacles(i);
        if strcmpi(obs.type, 'box')
            % 与 section5_setup.obstacle_configs / GMPCollisionDetector 一致：使用原始 center，勿夹紧到 workspace
            % （Step1 中部分障碍中心可超出 [0,1000]³；夹紧会导致与 Setup 图及碰撞几何不一致）
            c = obs.center(:)';
            sz = obs.size(:)';
            x = c(1) + sz(1)/2 * [-1 1 1 -1 -1 1 1 -1];
            y = c(2) + sz(2)/2 * [-1 -1 1 1 -1 -1 1 1];
            z = c(3) + sz(3)/2 * [-1 -1 -1 -1 1 1 1 1];
            K = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
            if ~boxDrawn
                patch(ax, 'XData', x(K')', 'YData', y(K')', 'ZData', z(K')', ...
                    'FaceColor', [1 0.8 0.8], 'FaceAlpha', 0.5, ...
                    'EdgeColor', [1 0 0], 'LineWidth', 1.2, ...
                    'DisplayName', 'Box obstacle');
                boxDrawn = true;
            else
                patch(ax, 'XData', x(K')', 'YData', y(K')', 'ZData', z(K')', ...
                    'FaceColor', [1 0.8 0.8], 'FaceAlpha', 0.5, ...
                    'EdgeColor', [1 0 0], 'LineWidth', 1.2, ...
                    'HandleVisibility', 'off');
            end
        elseif strcmpi(obs.type, 'sphere')
            c = obs.center(:)';
            r = obs.radius;
            [xs,ys,zs] = sphere(20);
            xs = xs * r + c(1);
            ys = ys * r + c(2);
            zs = zs * r + c(3);
            if ~sphereDrawn
                surf(ax, xs, ys, zs, 'FaceColor', [0.8 0.8 1], 'FaceAlpha', 0.5, ...
                    'EdgeColor', [1 0 0], 'LineWidth', 1.2, ...
                    'DisplayName', 'Sphere obstacle');
                sphereDrawn = true;
            else
                surf(ax, xs, ys, zs, 'FaceColor', [0.8 0.8 1], 'FaceAlpha', 0.5, ...
                    'EdgeColor', [1 0 0], 'LineWidth', 1.2, ...
                    'HandleVisibility', 'off');
            end
        end
    end
end

% 辅助函数：更新动态可视化
function handles = updateDynamicVisualization(ax, handles, varargin)
% updateDynamicVisualization - 更新动态规划过程的可视化
%
% 输入：
%   ax: 坐标轴句柄
%   handles: 存储图形句柄的结构体
%   varargin: 可选参数对，包括：
%     - 'path_initial': 初始引导形态
%     - 'path_current': 当前路径
%     - 'path_reconstructed': 重构后的路径
%     - 'path_final': 最终轨迹
%     - 'path_segments': 所有路径段
%     - 'startPos', 'startVel', 'goalPos', 'goalVel': 起点和终点状态
%     - 'currentPos', 'currentDir': 当前位置和方向
%     - 'hasCollision', 'collisionInfo': 碰撞信息
%     - 'contourPoints': 轮廓点
%     - 'controlPointCandidates': 候选控制点集合
%     - 'selectedControlPoint': 选中的控制点
%     - 'finalControlPoint': 最终控制点
%     - 'fovParams': FOV参数结构体
%     - 'xRange', 'yRange', 'zRange': 坐标范围

    % 解析输入参数
    p = inputParser;
    addParameter(p, 'path_initial', []);
    addParameter(p, 'path_current', []);
    addParameter(p, 'path_reconstructed', []);
    addParameter(p, 'path_final', []);
    addParameter(p, 'path_segments', {});
    addParameter(p, 'startPos', []);
    addParameter(p, 'startVel', []);
    addParameter(p, 'goalPos', []);
    addParameter(p, 'goalVel', []);
    addParameter(p, 'currentPos', []);
    addParameter(p, 'currentDir', []);
    addParameter(p, 'hasCollision', false);
    addParameter(p, 'collisionInfo', []);
    addParameter(p, 'contourPoints', []);
    addParameter(p, 'controlPointCandidates', []);
    addParameter(p, 'selectedControlPoint', []);
    addParameter(p, 'finalControlPoint', []);
    addParameter(p, 'fovParams', []);
    addParameter(p, 'xRange', []);
    addParameter(p, 'yRange', []);
    addParameter(p, 'zRange', []);
    addParameter(p, 'title', '');
    parse(p, varargin{:});
    
    % 清除旧的动态元素
    if ~isempty(handles.path_initial) && isvalid(handles.path_initial)
        delete(handles.path_initial);
    end
    if ~isempty(handles.path_current) && isvalid(handles.path_current)
        delete(handles.path_current);
    end
    if ~isempty(handles.path_segments) && iscell(handles.path_segments)
        for i = 1:numel(handles.path_segments)
            if ~isempty(handles.path_segments{i}) && isvalid(handles.path_segments{i})
                delete(handles.path_segments{i});
            end
        end
    end
    if ~isempty(handles.fov) && iscell(handles.fov)
        for i = 1:numel(handles.fov)
            if ~isempty(handles.fov{i}) && isvalid(handles.fov{i})
                delete(handles.fov{i});
            end
        end
    end
    if ~isempty(handles.currentPoint) && isvalid(handles.currentPoint)
        delete(handles.currentPoint);
    end
    if ~isempty(handles.hitPoint) && isvalid(handles.hitPoint)
        delete(handles.hitPoint);
    end
    if ~isempty(handles.contour) && isvalid(handles.contour)
        delete(handles.contour);
    end
    if ~isempty(handles.controlPointCandidates) && isvalid(handles.controlPointCandidates)
        delete(handles.controlPointCandidates);
    end
    if ~isempty(handles.selectedControlPoint) && isvalid(handles.selectedControlPoint)
        delete(handles.selectedControlPoint);
    end
    if ~isempty(handles.finalControlPoint) && isvalid(handles.finalControlPoint)
        delete(handles.finalControlPoint);
    end
    if ~isempty(handles.startGoal) && iscell(handles.startGoal)
        for i = 1:numel(handles.startGoal)
            if ~isempty(handles.startGoal{i}) && isvalid(handles.startGoal{i})
                delete(handles.startGoal{i});
            end
        end
    end
    
    % 重置句柄
    handles.path_initial = [];
    handles.path_current = [];
    handles.path_segments = {};
    handles.fov = {};
    handles.currentPoint = [];
    handles.hitPoint = [];
    handles.contour = [];
    handles.controlPointCandidates = [];
    handles.selectedControlPoint = [];
    handles.finalControlPoint = [];
    handles.startGoal = {};
    
    % 绘制初始引导形态（绿色虚线）
    if ~isempty(p.Results.path_initial) && size(p.Results.path_initial,2) >= 3
        handles.path_initial = plot3(ax, p.Results.path_initial(:,1), ...
            p.Results.path_initial(:,2), p.Results.path_initial(:,3), ...
            '--', 'Color', [0.2, 0.8, 0.2], 'LineWidth', 1.5, ...
            'DisplayName', 'Initial guided morphology');
    end
    
    % 绘制所有路径段（包括初始路径和重构后的路径）
    if ~isempty(p.Results.path_segments) && iscell(p.Results.path_segments)
        for seg = 1:numel(p.Results.path_segments)
            pathSeg = p.Results.path_segments{seg};
            if ~isempty(pathSeg) && size(pathSeg,2) >= 3
                if seg == 1
                    % 第一段是初始路径，用虚线绘制（如果还没有绘制）
                    if isempty(handles.path_initial)
                        h = plot3(ax, pathSeg(:,1), pathSeg(:,2), pathSeg(:,3), ...
                            '--', 'Color', [0.2, 0.8, 0.2], 'LineWidth', 1.5, ...
                            'DisplayName', 'Initial guided morphology');
                        handles.path_initial = h;
                    end
                else
                    % 重构后的路径段（蓝色实线）
                    h = plot3(ax, pathSeg(:,1), pathSeg(:,2), pathSeg(:,3), ...
                        '-', 'Color', [0.2, 0.4, 1.0], 'LineWidth', 2, ...
                        'DisplayName', sprintf('Reconstructed segment %d', seg-1));
                    handles.path_segments{end+1} = h;
                end
            end
        end
    end
    
    % 绘制当前路径（如果单独提供）
    if ~isempty(p.Results.path_current) && size(p.Results.path_current,2) >= 3
        handles.path_current = plot3(ax, p.Results.path_current(:,1), ...
            p.Results.path_current(:,2), p.Results.path_current(:,3), ...
            '-', 'Color', [1.0, 0.6, 0.0], 'LineWidth', 1.5, ...
            'DisplayName', 'Current path');
    end
    
    % 绘制最终轨迹（如果提供）
    if ~isempty(p.Results.path_final) && size(p.Results.path_final,2) >= 3
        handles.path_final = plot3(ax, p.Results.path_final(:,1), ...
            p.Results.path_final(:,2), p.Results.path_final(:,3), ...
            '-', 'Color', [0.8, 0.0, 0.8], 'LineWidth', 2.5, ...
            'DisplayName', 'Final trajectory');
    end
    
    % 绘制起点和终点及其方向
    if ~isempty(p.Results.startPos) && ~isempty(p.Results.goalPos)
        % 起点
        h1 = scatter3(ax, p.Results.startPos(1), p.Results.startPos(2), p.Results.startPos(3), ...
            100, 'g', 'filled', 'MarkerEdgeColor', 'k', 'LineWidth', 1.5, ...
            'DisplayName', 'Start');
        handles.startGoal{end+1} = h1;
        
        % 终点
        h2 = scatter3(ax, p.Results.goalPos(1), p.Results.goalPos(2), p.Results.goalPos(3), ...
            100, 'r', 'filled', 'MarkerEdgeColor', 'k', 'LineWidth', 1.5, ...
            'DisplayName', 'Goal');
        handles.startGoal{end+1} = h2;
        
        % 起点方向箭头
        if ~isempty(p.Results.startVel) && norm(p.Results.startVel) > 1e-6
            arrowScale = 50;
            startVelNorm = p.Results.startVel / norm(p.Results.startVel) * arrowScale;
            h3 = quiver3(ax, p.Results.startPos(1), p.Results.startPos(2), p.Results.startPos(3), ...
                startVelNorm(1), startVelNorm(2), startVelNorm(3), ...
                0, 'g', 'LineWidth', 2, 'MaxHeadSize', 0.3, 'HandleVisibility', 'off');
            handles.startGoal{end+1} = h3;
        end
        
        % 终点方向箭头
        if ~isempty(p.Results.goalVel) && norm(p.Results.goalVel) > 1e-6
            arrowScale = 50;
            goalVelNorm = p.Results.goalVel / norm(p.Results.goalVel) * arrowScale;
            h4 = quiver3(ax, p.Results.goalPos(1), p.Results.goalPos(2), p.Results.goalPos(3), ...
                goalVelNorm(1), goalVelNorm(2), goalVelNorm(3), ...
                0, 'r', 'LineWidth', 2, 'MaxHeadSize', 0.3, 'HandleVisibility', 'off');
            handles.startGoal{end+1} = h4;
        end
    end
    
    % 绘制虚拟视场（每一步都可画，不要求必须发生碰撞）
    if ~isempty(p.Results.currentPos) && ...
       ~isempty(p.Results.currentDir) && ~isempty(p.Results.fovParams)
        L = p.Results.fovParams.L;
        alpha_H = p.Results.fovParams.alpha_H;
        alpha_V = p.Results.fovParams.alpha_V;
        
        % 简化的FOV绘制：绘制四条边线
        P0 = p.Results.currentPos(:)';
        d0 = p.Results.currentDir(:)';
        d0 = d0 / max(norm(d0), 1e-6);
        
        % 构建局部坐标系
        e_x = d0;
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
        
        % 四个角点方向
        dir1 = e_x + tan_H * e_y + tan_V * e_z;
        dir2 = e_x - tan_H * e_y + tan_V * e_z;
        dir3 = e_x - tan_H * e_y - tan_V * e_z;
        dir4 = e_x + tan_H * e_y - tan_V * e_z;
        
        corner1 = P0 + L * (dir1 / norm(dir1));
        corner2 = P0 + L * (dir2 / norm(dir2));
        corner3 = P0 + L * (dir3 / norm(dir3));
        corner4 = P0 + L * (dir4 / norm(dir4));
        
        % 绘制四条边线
        h1 = plot3(ax, [P0(1), corner1(1)], [P0(2), corner1(2)], [P0(3), corner1(3)], ...
            'b-', 'LineWidth', 1.5, 'HandleVisibility', 'off');
        h2 = plot3(ax, [P0(1), corner2(1)], [P0(2), corner2(2)], [P0(3), corner2(3)], ...
            'b-', 'LineWidth', 1.5, 'HandleVisibility', 'off');
        h3 = plot3(ax, [P0(1), corner3(1)], [P0(2), corner3(2)], [P0(3), corner3(3)], ...
            'b-', 'LineWidth', 1.5, 'HandleVisibility', 'off');
        h4 = plot3(ax, [P0(1), corner4(1)], [P0(2), corner4(2)], [P0(3), corner4(3)], ...
            'b-', 'LineWidth', 1.5, 'DisplayName', 'Virtual FOV');
        
        % 按水平角/俯仰角边界绘制FOV体（四个边界平面），与四条边严格一致
        rArr = linspace(0, L, 16);
        etaArr = linspace(-1, 1, 18);
        [R, ETA] = meshgrid(rArr, etaArr);
        surfColor = [0.3, 0.6, 1.0];
        edgeColor = [0.2, 0.5, 0.9];

        % Top plane: z = +x*tan(alpha_V), y in [-x*tan(alpha_H), +x*tan(alpha_H)]
        Xt = R;
        Yt = R .* tan_H .* ETA;
        Zt = R .* tan_V;
        Xw_t = P0(1) + Xt * e_x(1) + Yt * e_y(1) + Zt * e_z(1);
        Yw_t = P0(2) + Xt * e_x(2) + Yt * e_y(2) + Zt * e_z(2);
        Zw_t = P0(3) + Xt * e_x(3) + Yt * e_y(3) + Zt * e_z(3);
        hTop = surf(ax, Xw_t, Yw_t, Zw_t, ...
            'FaceColor', surfColor, 'FaceAlpha', 0.10, ...
            'EdgeColor', edgeColor, 'EdgeAlpha', 0.12, 'HandleVisibility', 'off');

        % Bottom plane: z = -x*tan(alpha_V)
        Xb = R;
        Yb = R .* tan_H .* ETA;
        Zb = -R .* tan_V;
        Xw_b = P0(1) + Xb * e_x(1) + Yb * e_y(1) + Zb * e_z(1);
        Yw_b = P0(2) + Xb * e_x(2) + Yb * e_y(2) + Zb * e_z(2);
        Zw_b = P0(3) + Xb * e_x(3) + Yb * e_y(3) + Zb * e_z(3);
        hBottom = surf(ax, Xw_b, Yw_b, Zw_b, ...
            'FaceColor', surfColor, 'FaceAlpha', 0.10, ...
            'EdgeColor', edgeColor, 'EdgeAlpha', 0.12, 'HandleVisibility', 'off');

        % Left plane: y = +x*tan(alpha_H), z in [-x*tan(alpha_V), +x*tan(alpha_V)]
        Xl = R;
        Yl = R .* tan_H;
        Zl = R .* tan_V .* ETA;
        Xw_l = P0(1) + Xl * e_x(1) + Yl * e_y(1) + Zl * e_z(1);
        Yw_l = P0(2) + Xl * e_x(2) + Yl * e_y(2) + Zl * e_z(2);
        Zw_l = P0(3) + Xl * e_x(3) + Yl * e_y(3) + Zl * e_z(3);
        hLeft = surf(ax, Xw_l, Yw_l, Zw_l, ...
            'FaceColor', surfColor, 'FaceAlpha', 0.10, ...
            'EdgeColor', edgeColor, 'EdgeAlpha', 0.12, 'HandleVisibility', 'off');

        % Right plane: y = -x*tan(alpha_H)
        Xr = R;
        Yr = -R .* tan_H;
        Zr = R .* tan_V .* ETA;
        Xw_r = P0(1) + Xr * e_x(1) + Yr * e_y(1) + Zr * e_z(1);
        Yw_r = P0(2) + Xr * e_x(2) + Yr * e_y(2) + Zr * e_z(2);
        Zw_r = P0(3) + Xr * e_x(3) + Yr * e_y(3) + Zr * e_z(3);
        hRight = surf(ax, Xw_r, Yw_r, Zw_r, ...
            'FaceColor', surfColor, 'FaceAlpha', 0.10, ...
            'EdgeColor', edgeColor, 'EdgeAlpha', 0.12, 'DisplayName', 'Detection cone');

        handles.fov = {h1, h2, h3, h4, hTop, hBottom, hLeft, hRight};

        % 当前点（每一步都显示）
        handles.currentPoint = scatter3(ax, P0(1), P0(2), P0(3), ...
            85, [1.0, 0.55, 0.0], 'filled', 'MarkerEdgeColor', 'k', ...
            'LineWidth', 1.4, 'DisplayName', 'Current point');
    end
    
    % 绘制碰撞点
    if p.Results.hasCollision && ~isempty(p.Results.collisionInfo) && ...
       isfield(p.Results.collisionInfo, 'hitPoint')
        hitP = p.Results.collisionInfo.hitPoint;
        handles.hitPoint = scatter3(ax, hitP(1), hitP(2), hitP(3), ...
            150, 'r', 'filled', 'MarkerEdgeColor', 'k', 'LineWidth', 2, ...
            'DisplayName', 'Collision point');
    end

    % 绘制选中的控制点（如果有）
    if ~isempty(p.Results.controlPointCandidates) && size(p.Results.controlPointCandidates,2) >= 3
        cands = p.Results.controlPointCandidates;
        handles.controlPointCandidates = scatter3(ax, cands(:,1), cands(:,2), cands(:,3), ...
            28, [1.0, 0.55, 0.0], 'filled', 'MarkerEdgeColor', [0.4, 0.2, 0.0], ...
            'LineWidth', 0.6, 'DisplayName', 'Contour candidates');
    end

    % 绘制选中的控制点（如果有）
    if ~isempty(p.Results.selectedControlPoint) && numel(p.Results.selectedControlPoint) >= 3
        cp = p.Results.selectedControlPoint(:)';
        handles.selectedControlPoint = scatter3(ax, cp(1), cp(2), cp(3), ...
            120, [1.0, 0.85, 0.1], 'filled', 'MarkerEdgeColor', 'k', 'LineWidth', 1.2, ...
            'DisplayName', 'Selected control point');
    end

    % 绘制最终控制点（如果有）
    if ~isempty(p.Results.finalControlPoint) && numel(p.Results.finalControlPoint) >= 3
        cpF = p.Results.finalControlPoint(:)';
        handles.finalControlPoint = scatter3(ax, cpF(1), cpF(2), cpF(3), ...
            130, [1.0, 0.0, 1.0], 'filled', 'MarkerEdgeColor', 'k', 'LineWidth', 1.2, ...
            'DisplayName', 'Final control point');
    end
    
    % 绘制轮廓线
    if ~isempty(p.Results.contourPoints) && size(p.Results.contourPoints,2) >= 3
        if size(p.Results.contourPoints,1) > 1
            handles.contour = plot3(ax, p.Results.contourPoints(:,1), ...
                p.Results.contourPoints(:,2), p.Results.contourPoints(:,3), ...
                'r-', 'LineWidth', 2, 'DisplayName', 'Obstacle contour');
        else
            handles.contour = scatter3(ax, p.Results.contourPoints(1,1), ...
                p.Results.contourPoints(1,2), p.Results.contourPoints(1,3), ...
                100, 'r', 'filled', 'MarkerEdgeColor', 'k', 'LineWidth', 1.5, ...
                'DisplayName', 'Obstacle contour');
        end
    end
    
    % 更新坐标范围和标题
    if ~isempty(p.Results.xRange) && ~isempty(p.Results.yRange) && ~isempty(p.Results.zRange)
        xlim(ax, p.Results.xRange);
        ylim(ax, p.Results.yRange);
        zlim(ax, p.Results.zRange);
    end
    
    xlabel(ax, 'X (m)'); ylabel(ax, 'Y (m)'); zlabel(ax, 'Z (m)');
    legend(ax, 'Location', 'best', 'FontSize', 9);
    
    % 更新标题
    if ~isempty(p.Results.title)
        title(ax, p.Results.title, 'FontSize', 12);
    end
    
    % 返回更新后的 handles
    % (handles 已经在函数内部更新，直接返回即可)
end
