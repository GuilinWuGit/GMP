% PaperSec5_Step2_DynamicFeasibilityValidation - Section 5 Step 2: Dynamic Feasibility Validation
%
% 功能：
%   验证GMP方法的"100%动力学可行性"论点
%   通过100个不同的端点状态测试用例，验证生成的轨迹是否满足所有动力学约束
%
% 验证目标：
%   - 验证问题1：GMP是否可靠地产生100%动力学可行的轨迹？
%   - 统计约束满足率（速度、加速度、过载、端点条件）
%   - 分析失败原因（如果有）
%
% 输出：
%   - 统计报告：成功率、约束满足率、失败原因分析
%   - 可视化：约束满足情况、失败用例分析、统计图表
%   - 保存结果到 PaperSec5_Step2_DynamicFeasibilityResults.mat

clear; clc; close all;

fprintf('========================================\n');
fprintf('Section 5 Step 2: Dynamic Feasibility Validation\n');
fprintf('========================================\n\n');

%% ================= 1. 加载设置 =================
fprintf('[Step 1] Loading configuration from Step 1 ...\n');

thisFile = mfilename('fullpath');
[thisDir, ~, ~] = fileparts(thisFile);
projRoot = fileparts(thisDir);
srcDir   = fullfile(projRoot, 'src');
addpath(srcDir);

setupFile = fullfile(thisDir, 'PaperSec5_Step1_ExperimentSetup.mat');
if ~exist(setupFile, 'file')
    error('PaperSec5_Step1_ExperimentSetup.mat not found. Please run PaperSec5_Step1_ExperimentSetup.m first.');
end

load(setupFile, 'section5_setup');

% 提取设置
dynamicsModel = section5_setup.dynamicsModel;
workspace = section5_setup.workspace;
constraints = section5_setup.constraints;
selectionFunctional = section5_setup.selectionFunctional;

fprintf('  ✓ Configuration loaded\n');
fprintf('    Workspace: [%.0f, %.0f] × [%.0f, %.0f] × [%.0f, %.0f] m³\n', ...
    workspace.xRange, workspace.yRange, workspace.zRange);
fprintf('    Velocity range: [%.1f, %.1f] m/s\n', constraints.vMin, constraints.vMax);
fprintf('    Max acceleration: %.2f m/s²\n', constraints.aMax);
fprintf('    Max overload: %.2f g\n', constraints.nMax);
fprintf('\n');

%% ================= 2. 初始化规划器 =================
fprintf('[Step 2] Initializing GMP planner ...\n');

planner = GMPPlanner( ...
    'vCruise', dynamicsModel.vCruise, ...
    'vMin', dynamicsModel.vMin, ...
    'vMax', dynamicsModel.vMax, ...
    'nYMax', dynamicsModel.nYMax, ...
    'nZMax', dynamicsModel.nZMax, ...
    'maxClimbRate', dynamicsModel.maxClimbRate);
if isfield(section5_setup, 'pathSampling') && isfield(section5_setup.pathSampling, 'stepSize_m')
    planner.cfg.stepSize = section5_setup.pathSampling.stepSize_m;
end

fprintf('  ✓ Planner initialized\n\n');

%% ================= 3. 加载和选择测试环境 =================
fprintf('[Step 3] Loading test environments and cases ...\n');

% 从设置文件中加载测试环境和用例
% 测试用例采用10×10系统性网格设计：
%   - 10个起点状态：X: 0~200 m, Y: 800~1000 m, Z: 100~300 m
%   - 10个终点状态：X: 800~1000 m, Y: 0~200 m, Z: 700~900 m
%   - 100个端点状态对：所有起点和终点的组合

% 选择测试的复杂度级别（无障碍环境）
test_levels = {'no_obstacles'};
selected_level = 'no_obstacles';  % 无障碍环境进行动态可行性验证

fprintf('  Available complexity levels: %s\n', strjoin(test_levels, ', '));
fprintf('  Selected level for validation: %s (obstacle-free environment)\n', selected_level);

% 加载对应级别的障碍物和测试用例
if ~isfield(section5_setup, 'obstacle_configs')
    error(['PaperSec5_Step1_ExperimentSetup.mat is outdated. Please run PaperSec5_Step1_ExperimentSetup.m first to generate the updated configuration file with obstacle_configs field.']);
end

obstacles = section5_setup.obstacle_configs.(selected_level);
obstacle_zones = section5_setup.obstacle_zones_configs.(selected_level);
testCases = section5_setup.test_cases_configs.(selected_level);

numTestCases = numel(testCases);
fprintf('  ✓ Loaded %d test cases and %d obstacles for %s environment\n', ...
    numTestCases, numel(obstacles), selected_level);
fprintf('    Validation focuses on dynamic feasibility in obstacle-free workspace\n');
fprintf('    Expected test case distribution:\n');
fprintf('      - Start states: X: 0~200 m, Y: 800~1000 m, Z: 100~300 m\n');
fprintf('      - Goal states:  X: 800~1000 m, Y: 0~200 m, Z: 700~900 m\n');

% 验证测试用例的分布是否符合预期
if numTestCases > 0
    % 检查第一个测试用例的起点和终点位置
    firstStart = testCases(1).startPos;
    firstGoal = testCases(1).goalPos;
    
    startX_OK = firstStart(1) >= 0 && firstStart(1) <= 200;
    startY_OK = firstStart(2) >= 800 && firstStart(2) <= 1000;
    startZ_OK = firstStart(3) >= 100 && firstStart(3) <= 300;
    
    goalX_OK = firstGoal(1) >= 800 && firstGoal(1) <= 1000;
    goalY_OK = firstGoal(2) >= 0 && firstGoal(2) <= 200;
    goalZ_OK = firstGoal(3) >= 700 && firstGoal(3) <= 900;
    
    if ~(startX_OK && startY_OK && startZ_OK && goalX_OK && goalY_OK && goalZ_OK)
        warning('Test case distribution does not match expected ranges!');
        fprintf('    ⚠ First test case positions:\n');
        fprintf('      Start: [%.1f, %.1f, %.1f] m (expected: X:0~200, Y:800~1000, Z:100~300)\n', ...
            firstStart(1), firstStart(2), firstStart(3));
        fprintf('      Goal:  [%.1f, %.1f, %.1f] m (expected: X:800~1000, Y:0~200, Z:700~900)\n', ...
            firstGoal(1), firstGoal(2), firstGoal(3));
        fprintf('    → Please run PaperSec5_Step1_ExperimentSetup.m to regenerate the configuration file.\n');
    else
        fprintf('    ✓ Test case distribution verified (matches expected ranges)\n');
    end
end

% 显示测试用例统计
categories = unique({testCases.category});
for i = 1:numel(categories)
    cat = categories{i};
    count = sum(strcmp({testCases.category}, cat));
    fprintf('    - %s: %d cases\n', cat, count);
end
fprintf('\n');

%% ================= 3.1 可视化：100 个测试用例的端点分布 =================
fprintf('[Step 3.1] Visualizing endpoint distributions for all test cases ...\n');

figTC = figure('Name', 'Step 2: Endpoint States of 100 Test Cases', ...
    'NumberTitle', 'off', 'Position', [100, 100, 1000, 800]);
axTC = axes('Parent', figTC);
hold(axTC, 'on'); grid(axTC, 'on'); axis(axTC, 'equal'); view(axTC, 3);

% 绘制工作空间边界
ws_x = workspace.xRange;
ws_y = workspace.yRange;
ws_z = workspace.zRange;
vertices_ws = [
    ws_x(1), ws_y(1), ws_z(1);
    ws_x(2), ws_y(1), ws_z(1);
    ws_x(2), ws_y(2), ws_z(1);
    ws_x(1), ws_y(2), ws_z(1);
    ws_x(1), ws_y(1), ws_z(2);
    ws_x(2), ws_y(1), ws_z(2);
    ws_x(2), ws_y(2), ws_z(2);
    ws_x(1), ws_y(2), ws_z(2);
];
edges_ws = [
    1, 2; 2, 3; 3, 4; 4, 1;
    5, 6; 6, 7; 7, 8; 8, 5;
    1, 5; 2, 6; 3, 7; 4, 8;
];
for ii = 1:size(edges_ws, 1)
    plot3(axTC, [vertices_ws(edges_ws(ii,1),1), vertices_ws(edges_ws(ii,2),1)], ...
                  [vertices_ws(edges_ws(ii,1),2), vertices_ws(edges_ws(ii,2),2)], ...
                  [vertices_ws(edges_ws(ii,1),3), vertices_ws(edges_ws(ii,2),3)], ...
                  '--', 'Color', [0.6, 0.6, 0.6], 'LineWidth', 0.8, 'HandleVisibility', 'off');
end

% 绘制障碍物（若在 section5_setup 中有定义）
if isfield(section5_setup, 'obstacle_zones')
    obstacle_zones = section5_setup.obstacle_zones;
    for i = 1:numel(obstacle_zones)
        zone = obstacle_zones(i);
        vertices_xy = zone.vertices;
        zMin = zone.zMin;
        zMax = zone.zMax;
        
        % 底面
        vertices_bottom = [vertices_xy, repmat(zMin, size(vertices_xy,1), 1)];
        vertices_bottom = [vertices_bottom; vertices_bottom(1, :)];
        plot3(axTC, vertices_bottom(:,1), vertices_bottom(:,2), vertices_bottom(:,3), ...
            'r-', 'LineWidth', 1.5, 'HandleVisibility', 'off');
        
        % 顶面
        vertices_top = [vertices_xy, repmat(zMax, size(vertices_xy,1), 1)];
        vertices_top = [vertices_top; vertices_top(1, :)];
        plot3(axTC, vertices_top(:,1), vertices_top(:,2), vertices_top(:,3), ...
            'r-', 'LineWidth', 1.5, 'HandleVisibility', 'off');
        
        % 侧面
        for j = 1:size(vertices_xy, 1)
            plot3(axTC, [vertices_bottom(j,1), vertices_top(j,1)], ...
                         [vertices_bottom(j,2), vertices_top(j,2)], ...
                         [vertices_bottom(j,3), vertices_top(j,3)], ...
                         'r-', 'LineWidth', 1.0, 'HandleVisibility', 'off');
        end
    end
end

% 收集所有起点和终点位置
allStarts = reshape([testCases.startPos], 3, []).';
allGoals  = reshape([testCases.goalPos],  3, []).';

% 绘制 case 1（索引 1）的起点/终点为实心圆
scatter3(axTC, allStarts(1,1), allStarts(1,2), allStarts(1,3), 40, 'b', 'filled', ...
    'MarkerEdgeColor', 'k', 'DisplayName', 'Start (case 1)');
scatter3(axTC, allGoals(1,1),  allGoals(1,2),  allGoals(1,3),  40, 'm', 'filled', ...
    'MarkerEdgeColor', 'k', 'DisplayName', 'Goal (case 1)');

% 其他 99 个 case：空心圆，并在图例中单独作为 “other cases”
if numTestCases > 1
    % 实际点（不在图例中）
    scatter3(axTC, allStarts(2:end,1), allStarts(2:end,2), allStarts(2:end,3), ...
        25, 'b', 'o', 'MarkerFaceColor', 'none', 'MarkerEdgeColor', 'b', ...
        'HandleVisibility', 'off');
    scatter3(axTC, allGoals(2:end,1),  allGoals(2:end,2),  allGoals(2:end,3),  ...
        25, 'm', 'o', 'MarkerFaceColor', 'none', 'MarkerEdgeColor', 'm', ...
        'HandleVisibility', 'off');
    
    % 图例占位：只画一个不可见点，用于显示 “other cases”
    scatter3(axTC, NaN, NaN, NaN, 25, 'b', 'o', 'MarkerFaceColor', 'none', ...
        'MarkerEdgeColor', 'b', 'DisplayName', 'Start (other cases)');
    scatter3(axTC, NaN, NaN, NaN, 25, 'm', 'o', 'MarkerFaceColor', 'none', ...
        'MarkerEdgeColor', 'm', 'DisplayName', 'Goal (other cases)');
end

% 为每个端点叠加速度方向箭头
% case 1：实线箭头；其他 99 个 case：虚线箭头
arrowLen = 0.06 * max([diff(workspace.xRange), diff(workspace.yRange), diff(workspace.zRange)]);
minArrowLen = arrowLen * 0.3;  % 最小箭头长度，确保即使速度很小也能看到

for i = 1:numTestCases
    % 起点速度方向
    sp = testCases(i).startPos;
    sv = testCases(i).startVel;
    
    if isempty(sv) || numel(sv) ~= 3
        % 如果速度向量无效，使用默认方向（指向终点）
        if i <= numTestCases
            gp = testCases(i).goalPos;
            defaultDir = gp - sp;
            if norm(defaultDir) > 1e-6
                d = defaultDir / norm(defaultDir);
            else
                d = [1, 0, 0];  % 默认X方向
            end
        else
            d = [1, 0, 0];  % 默认X方向
        end
        actualArrowLen = minArrowLen;
    elseif norm(sv) < 1e-6
        % 速度向量太小，使用默认方向
        if i <= numTestCases
            gp = testCases(i).goalPos;
            defaultDir = gp - sp;
            if norm(defaultDir) > 1e-6
                d = defaultDir / norm(defaultDir);
            else
                d = [1, 0, 0];
            end
        else
            d = [1, 0, 0];
        end
        actualArrowLen = minArrowLen;
    else
        d = sv / norm(sv);
        actualArrowLen = arrowLen;
    end
    % 将箭头限制在工作空间内，避免出现 Y<0 等越界显示
    maxLenToBoundary = inf;
    if d(1) > 1e-12
        maxLenToBoundary = min(maxLenToBoundary, (workspace.xRange(2) - sp(1)) / d(1));
    elseif d(1) < -1e-12
        maxLenToBoundary = min(maxLenToBoundary, (workspace.xRange(1) - sp(1)) / d(1));
    end
    if d(2) > 1e-12
        maxLenToBoundary = min(maxLenToBoundary, (workspace.yRange(2) - sp(2)) / d(2));
    elseif d(2) < -1e-12
        maxLenToBoundary = min(maxLenToBoundary, (workspace.yRange(1) - sp(2)) / d(2));
    end
    if d(3) > 1e-12
        maxLenToBoundary = min(maxLenToBoundary, (workspace.zRange(2) - sp(3)) / d(3));
    elseif d(3) < -1e-12
        maxLenToBoundary = min(maxLenToBoundary, (workspace.zRange(1) - sp(3)) / d(3));
    end
    if isfinite(maxLenToBoundary)
        actualArrowLen = min(actualArrowLen, max(0, 0.98 * maxLenToBoundary));
    end
    
    if i == 1
        ls = '-'; lw = 0.9;
    else
        ls = '--'; lw = 0.6;
    end
    if actualArrowLen > 1e-9
        quiver3(axTC, sp(1), sp(2), sp(3), ...
            d(1)*actualArrowLen, d(2)*actualArrowLen, d(3)*actualArrowLen, ...
            0, 'Color', [0 0 1], 'LineWidth', lw, 'MaxHeadSize', 0.4, ...
            'LineStyle', ls, 'HandleVisibility', 'off');
    end
    
    % 终点速度方向
    gp = testCases(i).goalPos;
    gv = testCases(i).goalVel;
    
    if isempty(gv) || numel(gv) ~= 3
        % 如果速度向量无效，使用默认方向（从起点指向终点）
        defaultDir = gp - sp;
        if norm(defaultDir) > 1e-6
            d = defaultDir / norm(defaultDir);
        else
            d = [1, 0, 0];  % 默认X方向
        end
        actualArrowLen = minArrowLen;
    elseif norm(gv) < 1e-6
        % 速度向量太小，使用默认方向
        defaultDir = gp - sp;
        if norm(defaultDir) > 1e-6
            d = defaultDir / norm(defaultDir);
        else
            d = [1, 0, 0];
        end
        actualArrowLen = minArrowLen;
    else
        d = gv / norm(gv);
        actualArrowLen = arrowLen;
    end
    % 将箭头限制在工作空间内，避免出现 Y<0 等越界显示
    maxLenToBoundary = inf;
    if d(1) > 1e-12
        maxLenToBoundary = min(maxLenToBoundary, (workspace.xRange(2) - gp(1)) / d(1));
    elseif d(1) < -1e-12
        maxLenToBoundary = min(maxLenToBoundary, (workspace.xRange(1) - gp(1)) / d(1));
    end
    if d(2) > 1e-12
        maxLenToBoundary = min(maxLenToBoundary, (workspace.yRange(2) - gp(2)) / d(2));
    elseif d(2) < -1e-12
        maxLenToBoundary = min(maxLenToBoundary, (workspace.yRange(1) - gp(2)) / d(2));
    end
    if d(3) > 1e-12
        maxLenToBoundary = min(maxLenToBoundary, (workspace.zRange(2) - gp(3)) / d(3));
    elseif d(3) < -1e-12
        maxLenToBoundary = min(maxLenToBoundary, (workspace.zRange(1) - gp(3)) / d(3));
    end
    if isfinite(maxLenToBoundary)
        actualArrowLen = min(actualArrowLen, max(0, 0.98 * maxLenToBoundary));
    end
    
    if i == 1
        ls = '-'; lw = 0.9;
    else
        ls = '--'; lw = 0.6;
    end
    if actualArrowLen > 1e-9
        quiver3(axTC, gp(1), gp(2), gp(3), ...
            d(1)*actualArrowLen, d(2)*actualArrowLen, d(3)*actualArrowLen, ...
            0, 'Color', [0.8 0 0.8], 'LineWidth', lw, 'MaxHeadSize', 0.4, ...
            'LineStyle', ls, 'HandleVisibility', 'off');
    end
end

xlabel(axTC, 'X (m)'); ylabel(axTC, 'Y (m)'); zlabel(axTC, 'Z (m)');
xlim(axTC, workspace.xRange); ylim(axTC, workspace.yRange); zlim(axTC, workspace.zRange);
title(axTC, 'Endpoint States of 100 Test Cases (Start/Goal Positions)');
legend(axTC, 'Location', 'best');

fprintf('  ✓ Endpoint distribution visualization completed\n\n');

%% ================= 4. 执行动态可行性验证 =================
fprintf('[Step 4] Executing dynamic feasibility validation ...\n');
fprintf(['  Validating GMP', char(39), 's claim of 100%% dynamic constraint satisfaction\n']);
fprintf('  Processing %d test cases in batches...\n\n', numTestCases);

% 结果存储（预定义所有字段，保证结构体数组字段一致）
results = struct('caseIdx', {}, 'success', {}, 'feasible', {}, ...
    'constraintSatisfaction', {}, 'failureReason', {}, 'scaleT', {}, ...
    'metrics', {}, 'trajectory', {});

scaleFactors = selectionFunctional.scaleFactors;
posTol = constraints.posTol;
velTol = constraints.velTol;

% 分批处理，每批10个用例，避免输出中断
batchSize = 10;
numBatches = ceil(numTestCases / batchSize);

for batchIdx = 1:numBatches
    batchStart = (batchIdx - 1) * batchSize + 1;
    batchEnd = min(batchIdx * batchSize, numTestCases);
    
    fprintf('  Batch %d/%d: Processing cases %d-%d ...\n', batchIdx, numBatches, batchStart, batchEnd);
    
    for caseIdx = batchStart:batchEnd
        tc = testCases(caseIdx);
        xStart = [tc.startPos, tc.startVel];
        xGoal  = [tc.goalPos,  tc.goalVel];
        
        % 初始化结果（预先包含所有字段，避免结构体下标赋值不一致）
        result = struct( ...
            'caseIdx', caseIdx, ...
            'success', false, ...
            'feasible', false, ...
            'constraintSatisfaction', struct('vOK', false, 'aOK', false, ...
                'nOK', false, 'endpointOK', false, 'allOK', false), ...
            'failureReason', '', ...
            'scaleT', [], ...
            'metrics', [], ...
            'trajectory', []);
        
        try
            % 阶段1：生成几何族
        geometryFamily = cell(numel(scaleFactors), 1);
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
                continue;
            end
        end
        
        numValidGeometries = sum(~cellfun(@isempty, geometryFamily));
        if numValidGeometries == 0
            result.failureReason = 'No valid geometries';
            results(caseIdx) = result;
            continue;
        end
        
        % 对第一个用例做一次几何族可视化（初始引导形态），便于直观理解
        if batchIdx == 1 && caseIdx == batchStart
            fprintf('    Visualizing initial morphology family for case %d ...\n', caseIdx);
            
            figGeom = figure('Name', sprintf('Step2: Geometry Family (Case %d)', caseIdx), ...
                'NumberTitle', 'off', 'Position', [150, 150, 1000, 800]);
            axGeom = axes('Parent', figGeom);
            hold(axGeom, 'on'); grid(axGeom, 'on'); axis(axGeom, 'equal'); view(axGeom, 3);
            
            % 工作空间边界
            ws_x = workspace.xRange;
            ws_y = workspace.yRange;
            ws_z = workspace.zRange;
            vertices_ws = [
                ws_x(1), ws_y(1), ws_z(1);
                ws_x(2), ws_y(1), ws_z(1);
                ws_x(2), ws_y(2), ws_z(1);
                ws_x(1), ws_y(2), ws_z(1);
                ws_x(1), ws_y(1), ws_z(2);
                ws_x(2), ws_y(1), ws_z(2);
                ws_x(2), ws_y(2), ws_z(2);
                ws_x(1), ws_y(2), ws_z(2);
            ];
            edges_ws = [
                1, 2; 2, 3; 3, 4; 4, 1;
                5, 6; 6, 7; 7, 8; 8, 5;
                1, 5; 2, 6; 3, 7; 4, 8;
            ];
            for ii = 1:size(edges_ws, 1)
                plot3(axGeom, [vertices_ws(edges_ws(ii,1),1), vertices_ws(edges_ws(ii,2),1)], ...
                              [vertices_ws(edges_ws(ii,1),2), vertices_ws(edges_ws(ii,2),2)], ...
                              [vertices_ws(edges_ws(ii,1),3), vertices_ws(edges_ws(ii,2),3)], ...
                              '--', 'Color', [0.5, 0.5, 0.5], 'LineWidth', 1, 'HandleVisibility', 'off');
            end
            
            % 起点 / 终点
            scatter3(axGeom, xStart(1), xStart(2), xStart(3), 120, 'g', 'filled', ...
                'MarkerEdgeColor', 'k', 'DisplayName', 'Start');
            scatter3(axGeom, xGoal(1), xGoal(2), xGoal(3), 120, 'r', 'filled', ...
                'MarkerEdgeColor', 'k', 'DisplayName', 'Goal');
            
            % 起点 / 终点速度方向（只做方向展示，长度按工作区尺寸缩放）
            arrowLen = 0.08 * max([diff(workspace.xRange), diff(workspace.yRange), diff(workspace.zRange)]);
            vStart_vis = xStart(4:6);
            if norm(vStart_vis) > 1e-6
                dirStart = vStart_vis / norm(vStart_vis);
                quiver3(axGeom, xStart(1), xStart(2), xStart(3), ...
                    dirStart(1)*arrowLen, dirStart(2)*arrowLen, dirStart(3)*arrowLen, ...
                    0, 'Color', 'g', 'LineWidth', 1.8, 'MaxHeadSize', 0.3, ...
                    'DisplayName', 'Start Velocity');
            end
            vGoal_vis = xGoal(4:6);
            if norm(vGoal_vis) > 1e-6
                dirGoal = vGoal_vis / norm(vGoal_vis);
                quiver3(axGeom, xGoal(1), xGoal(2), xGoal(3), ...
                    dirGoal(1)*arrowLen, dirGoal(2)*arrowLen, dirGoal(3)*arrowLen, ...
                    0, 'Color', 'r', 'LineWidth', 1.8, 'MaxHeadSize', 0.3, ...
                    'DisplayName', 'Goal Velocity');
            end
            
            % 绘制几何族中所有有效路径
            colors = lines(numel(scaleFactors));
            for s = 1:numel(scaleFactors)
                if ~isempty(geometryFamily{s})
                    path_s = geometryFamily{s}.path;
                    plot3(axGeom, path_s(:,1), path_s(:,2), path_s(:,3), ...
                        '-', 'Color', colors(s,:), 'LineWidth', 1.5, ...
                        'DisplayName', sprintf('scaleT = %.2f', geometryFamily{s}.scaleT));
                end
            end
            
            xlabel(axGeom, 'X (m)'); ylabel(axGeom, 'Y (m)'); zlabel(axGeom, 'Z (m)');
            xlim(axGeom, workspace.xRange); ylim(axGeom, workspace.yRange); zlim(axGeom, workspace.zRange);
            title(axGeom, sprintf('Initial Geometry Family (Case %d)', caseIdx));
            legend(axGeom, 'Location', 'best');
        end
        
        % 阶段2：时间参数化（按 3.3 节演示方式：沿弧长线性插值速度 + 数值积分时间）
        % 不再调用 planner.timeParameterize，而是在脚本中显式构造轨迹
        timeParamTrajectories = cell(numel(scaleFactors), 1);
        % 当前用例的端点速度模长
        vStartMag_case = norm(xStart(4:6));
        vGoalMag_case  = norm(xGoal(4:6));
        % 若端点速度过小，则回退到约束区间中值
        vMid = 0.5 * (constraints.vMin + constraints.vMax);
        if vStartMag_case < 1e-6, vStartMag_case = vMid; end
        if vGoalMag_case  < 1e-6, vGoalMag_case  = vMid; end
        % 进一步限制在 [vMin, vMax] 之间
        vStartMag_case = min(max(vStartMag_case, constraints.vMin), constraints.vMax);
        vGoalMag_case  = min(max(vGoalMag_case,  constraints.vMin), constraints.vMax);

        for s = 1:numel(scaleFactors)
            if ~isempty(geometryFamily{s})
                path = geometryFamily{s}.path;
                Ns = size(path, 1);
                if Ns < 2
                    continue;
                end

                % 弧长积分
                sArr = zeros(Ns,1);
                for k = 2:Ns
                    ds = norm(path(k,:) - path(k-1,:));
                    sArr(k) = sArr(k-1) + ds;
                end
                sTotal = sArr(end);

                % 沿弧长线性插值速度模长（简单平均分布策略）
                if sTotal < 1e-6
                    vArr = ones(Ns,1) * 0.5*(vStartMag_case + vGoalMag_case);
                else
                    vArr = zeros(Ns,1);
                    for k = 1:Ns
                        u = sArr(k) / sTotal;  % 归一化弧长
                        vArr(k) = vStartMag_case + (vGoalMag_case - vStartMag_case) * u;
                    end
                end

                % 时间积分 t(k)
                tArr = zeros(Ns,1);
                for k = 2:Ns
                    ds = norm(path(k,:) - path(k-1,:));
                    vAvg = 0.5 * (vArr(k-1) + vArr(k));
                    if vAvg > 1e-6
                        dt = ds / vAvg;
                    else
                        dt = 0;
                    end
                    tArr(k) = tArr(k-1) + dt;
                end

                % 速度向量 v_vec：沿路径切向方向
                v_vec = zeros(Ns, 3);
                for k = 1:Ns
                    if k == 1
                        dir = path(2,:) - path(1,:);
                    elseif k == Ns
                        dir = path(Ns,:) - path(Ns-1,:);
                    else
                        dir = 0.5 * (path(k+1,:) - path(k-1,:));
                    end
                    dirNorm = norm(dir);
                    if dirNorm > 1e-6
                        v_vec(k,:) = dir / dirNorm * vArr(k);
                    else
                        v_vec(k,:) = [0, 0, 0];
                    end
                end

                % 加速度向量 a_vec 与加速度模长 a（简单差分）
                a_vec = zeros(Ns, 3);
                a     = zeros(Ns, 1);
                for k = 2:Ns
                    dt = tArr(k) - tArr(k-1);
                    if dt > 1e-6
                        a_vec(k,:) = (v_vec(k,:) - v_vec(k-1,:)) / dt;
                        a(k) = norm(a_vec(k,:));
                    end
                end
                if Ns >= 2
                    a(1) = a(2);
                    a_vec(1,:) = a_vec(2,:);
                end

                % 角速度 omega（简化计算，用于能量项或诊断，可选）
                omega = zeros(Ns,1);
                for k = 2:Ns-1
                    if vArr(k) > 1e-6
                        v1 = path(k,:) - path(k-1,:);
                        v2 = path(k+1,:) - path(k,:);
                        ds1 = norm(v1);
                        ds2 = norm(v2);
                        if ds1 > 1e-6 && ds2 > 1e-6
                            v1_n = v1 / ds1;
                            v2_n = v2 / ds2;
                            kappa = norm(v2_n - v1_n) / (0.5*(ds1 + ds2) + 1e-6);
                            omega(k) = vArr(k) * kappa;  % [rad/s]，这里不转为度/秒
                        end
                    end
                end

                % 构造轨迹结构（与 3.3 节演示版形式一致）
                traj = struct( ...
                    'p', path, ...          % 位置数组
                    'v', vArr, ...          % 速度标量
                    'v_vec', v_vec, ...     % 速度向量
                    'a', a, ...             % 加速度标量
                    'a_vec', a_vec, ...     % 加速度向量
                    'omega', omega, ...     % 角速度
                    't', tArr, ...          % 时间数组
                    'T', tArr(end));        % 总时间

                    timeParamTrajectories{s} = struct('trajectory', traj, ...
                        'scaleT', scaleFactors(s), 'path', path);
            end
        end
        
        numValidTimeParam = sum(~cellfun(@isempty, timeParamTrajectories));
        if numValidTimeParam == 0
            result.failureReason = 'Time parameterization failed';
            results(caseIdx) = result;
            continue;
        end
        
        % 阶段3：动力学可行性过滤与选择
        feasibleTrajectories = cell(numel(scaleFactors), 1);
        feasibilityAnalysis = cell(numel(scaleFactors), 1);
        
        for s = 1:numel(scaleFactors)
            if ~isempty(timeParamTrajectories{s})
                traj = timeParamTrajectories{s}.trajectory;
                path = timeParamTrajectories{s}.path;
                
                if numel(traj) > 1
                    traj = traj(1);
                end
                
                vArr = traj.v(:);
                aArr = traj.a(:);
                
                % 约束检查（按论文分类：空间 / 速度 / 加速度 / 过载 / 端点）
                % 1) 空间约束：轨迹是否始终位于工作空间范围内（无障碍物，仅 workspace）
                xOK = all(traj.p(:,1) >= workspace.xRange(1) & traj.p(:,1) <= workspace.xRange(2));
                yOK = all(traj.p(:,2) >= workspace.yRange(1) & traj.p(:,2) <= workspace.yRange(2));
                zOK = all(traj.p(:,3) >= workspace.zRange(1) & traj.p(:,3) <= workspace.zRange(2));
                spatialOK = xOK && yOK && zOK;
                
                % 2) 速度约束
                vOK = all(vArr >= constraints.vMin) && all(vArr <= constraints.vMax);
                
                % 3) 加速度约束
                aOK = all(abs(aArr) <= constraints.aMax);
                g_val = 9.81;
                n_vec = abs(aArr) / g_val;
                maxN = max(n_vec);
                % 4) 过载约束
                nOK = maxN <= constraints.nMax;
                
                posStartOK = norm(traj.p(1,:) - xStart(1:3)) < posTol;
                posGoalOK  = norm(traj.p(end,:) - xGoal(1:3)) < posTol;
                velStartOK = norm(traj.v_vec(1,:) - xStart(4:6)) < velTol;
                velGoalOK  = norm(traj.v_vec(end,:) - xGoal(4:6)) < velTol;
                % 5) 端点约束
                endpointOK = posStartOK && posGoalOK && velStartOK && velGoalOK;
                
                % 综合约束
                allConstraintsOK = spatialOK && vOK && aOK && nOK && endpointOK;
                
                feasibilityAnalysis{s} = struct( ...
                    'scaleT', scaleFactors(s), ...
                    'spatialOK', spatialOK, ...
                    'vOK', vOK, 'aOK', aOK, 'nOK', nOK, 'endpointOK', endpointOK, ...
                    'allConstraintsOK', allConstraintsOK, ...
                    'maxN', maxN, 'maxV', max(vArr), 'minV', min(vArr), 'maxA', max(abs(aArr)));
                
                if allConstraintsOK
                    feasibleTrajectories{s} = timeParamTrajectories{s};
                end
            end
        end
        
        numFeasible = sum(~cellfun(@isempty, feasibleTrajectories));
        
        % ========= 分支1：存在至少一条完全满足动力学约束的可行轨迹 =========
        if numFeasible > 0
        % 选择最优轨迹（基于路径长度）
        bestTraj = [];
        bestScaleT = [];
        bestCost = inf;
        
        for s = 1:numel(feasibleTrajectories)
            if ~isempty(feasibleTrajectories{s})
                traj = feasibleTrajectories{s}.trajectory;
                path = feasibleTrajectories{s}.path;
                scaleT = feasibleTrajectories{s}.scaleT;
                
                if numel(traj) > 1
                    traj = traj(1);
                end
                
                pathLength = sum(vecnorm(diff(path, 1, 1), 2, 2));
                cost = pathLength;
                
                if cost < bestCost
                    bestCost = cost;
                    bestTraj = traj;
                    bestScaleT = scaleT;
                end
            end
        end
        
        if isempty(bestTraj)
            result.failureReason = 'No optimal trajectory selected';
            results(caseIdx) = result;
            continue;
        end
        
        % 最终验证约束满足，并记录详细量化指标
        vArr = bestTraj.v(:);
        aArr = bestTraj.a(:);
        vOK = all(vArr >= constraints.vMin) && all(vArr <= constraints.vMax);
        aOK = all(abs(aArr) <= constraints.aMax);
        g_val = 9.81;
        n_vec = abs(aArr) / g_val;
        maxN_val = max(n_vec);
        nOK = maxN_val <= constraints.nMax;
        posStartErr = norm(bestTraj.p(1,:) - xStart(1:3));
        posGoalErr  = norm(bestTraj.p(end,:) - xGoal(1:3));
        velStartErr = norm(bestTraj.v_vec(1,:) - xStart(4:6));
        velGoalErr  = norm(bestTraj.v_vec(end,:) - xGoal(4:6));
        endpointOK = (posStartErr < posTol) && (posGoalErr < posTol) && ...
                     (velStartErr < velTol) && (velGoalErr < velTol);
        
        % 对于“完全满足约束”的分支：success 和 feasible 都为 true
        result.success = true;
        result.feasible = vOK && aOK && nOK && endpointOK;
        result.constraintSatisfaction = struct('vOK', vOK, 'aOK', aOK, ...
            'nOK', nOK, 'endpointOK', endpointOK, ...
            'allOK', result.feasible);
        result.scaleT = bestScaleT;
        
        % 记录量化指标，供后续逐例报告使用
        metrics = struct();
        metrics.maxV = max(vArr);
        metrics.minV = min(vArr);
        metrics.maxA = max(abs(aArr));
        metrics.maxN = maxN_val;
        metrics.vMinLimit = constraints.vMin;
        metrics.vMaxLimit = constraints.vMax;
        metrics.aMaxLimit = constraints.aMax;
        metrics.nMaxLimit = constraints.nMax;
        metrics.posErrStart = posStartErr;
        metrics.posErrGoal  = posGoalErr;
        metrics.velErrStart = velStartErr;
        metrics.velErrGoal  = velGoalErr;
        metrics.posTolLimit = posTol;
        metrics.velTolLimit = velTol;
        result.metrics = metrics;
        result.trajectory = bestTraj;
        
        if ~result.feasible
            % 记录失败原因
            reasons = {};
            if ~vOK, reasons{end+1} = 'Velocity'; end
            if ~aOK, reasons{end+1} = 'Acceleration'; end
            if ~nOK, reasons{end+1} = 'Overload'; end
            if ~endpointOK, reasons{end+1} = 'Endpoint'; end
            result.failureReason = strjoin(reasons, ', ');
        end
        
        % ========= 分支2：没有任何轨迹完全满足动力学约束 =========
        else
            % 在所有 timeParamTrajectories 中选取一条“代表性”轨迹：
            % 这里采用最简单策略：选择第一条成功时间参数化的轨迹
            repTraj = [];
            repScaleT = [];
            for s = 1:numel(timeParamTrajectories)
                if ~isempty(timeParamTrajectories{s})
                    repTraj = timeParamTrajectories{s}.trajectory;
                    repScaleT = timeParamTrajectories{s}.scaleT;
                    break;
                end
            end
            
            if isempty(repTraj)
                % 理论上不会发生，因为 numValidTimeParam>0 已经检查过
                result.failureReason = 'No valid time-parameterized trajectory';
                results(caseIdx) = result;
                continue;
            end
            
            % 使用代表性轨迹计算约束情况
            vArr = repTraj.v(:);
            aArr = repTraj.a(:);
            vOK = all(vArr >= constraints.vMin) && all(vArr <= constraints.vMax);
            aOK = all(abs(aArr) <= constraints.aMax);
            g_val = 9.81;
            n_vec = abs(aArr) / g_val;
            maxN_val = max(n_vec);
            nOK = maxN_val <= constraints.nMax;
            posStartErr = norm(repTraj.p(1,:) - xStart(1:3));
            posGoalErr  = norm(repTraj.p(end,:) - xGoal(1:3));
            velStartErr = norm(repTraj.v_vec(1,:) - xStart(4:6));
            velGoalErr  = norm(repTraj.v_vec(end,:) - xGoal(4:6));
            endpointOK = (posStartErr < posTol) && (posGoalErr < posTol) && ...
                         (velStartErr < velTol) && (velGoalErr < velTol);
            
            % 这个分支：轨迹存在（success=true），但不完全可行（feasible=false）
            result.success = true;
            result.feasible = false;
            result.constraintSatisfaction = struct('vOK', vOK, 'aOK', aOK, ...
                'nOK', nOK, 'endpointOK', endpointOK, ...
                'allOK', false);
            result.scaleT = repScaleT;
            
            % 记录量化指标
            metrics = struct();
            metrics.maxV = max(vArr);
            metrics.minV = min(vArr);
            metrics.maxA = max(abs(aArr));
            metrics.maxN = maxN_val;
            metrics.vMinLimit = constraints.vMin;
            metrics.vMaxLimit = constraints.vMax;
            metrics.aMaxLimit = constraints.aMax;
            metrics.nMaxLimit = constraints.nMax;
            metrics.posErrStart = posStartErr;
            metrics.posErrGoal  = posGoalErr;
            metrics.velErrStart = velStartErr;
            metrics.velErrGoal  = velGoalErr;
            metrics.posTolLimit = posTol;
            metrics.velTolLimit = velTol;
            result.metrics = metrics;
            result.trajectory = repTraj;
            
            % 汇总 violated 约束类别，形成 failureReason（沿用之前逻辑）
            violated = struct('spatial', false, 'velocity', false, 'acceleration', false, ...
                              'overload', false, 'endpoint', false);
            for s = 1:numel(feasibilityAnalysis)
                if ~isempty(feasibilityAnalysis{s})
                    fa = feasibilityAnalysis{s};
                    violated.spatial      = violated.spatial      || ~fa.spatialOK;
                    violated.velocity     = violated.velocity     || ~fa.vOK;
                    violated.acceleration = violated.acceleration || ~fa.aOK;
                    violated.overload     = violated.overload     || ~fa.nOK;
                    violated.endpoint     = violated.endpoint     || ~fa.endpointOK;
                end
            end
            reasonParts = {};
            if violated.spatial,      reasonParts{end+1} = 'Spatial constraints'; end
            if violated.velocity,     reasonParts{end+1} = 'Velocity constraints'; end
            if violated.acceleration, reasonParts{end+1} = 'Acceleration constraints'; end
            if violated.overload,     reasonParts{end+1} = 'Overload constraints'; end
            if violated.endpoint,     reasonParts{end+1} = 'Endpoint constraints'; end
            if isempty(reasonParts)
                detailStr = 'unspecified constraint violation';
            else
                detailStr = strjoin(reasonParts, ', ');
            end
            result.failureReason = sprintf('Trajectory violates: %s', detailStr);
        end
        
    catch ME
        result.failureReason = sprintf('Error: %s', ME.message);
    end
    
        results(caseIdx) = result;
    end
    
    % 批次统计
    batchSuccess = sum([results(batchStart:batchEnd).success]);
    batchFeasible = sum([results(batchStart:batchEnd).feasible]);
    fprintf('    Batch %d results: %d/%d success, %d/%d feasible\n', ...
        batchIdx, batchSuccess, batchEnd - batchStart + 1, batchFeasible, batchEnd - batchStart + 1);
end

fprintf('\n  ✓ Validation tests completed\n\n');

%% ================= 4.1 可视化：所有动力学可行的引导形态 =================
fprintf('[Step 4.1] Visualizing all dynamically feasible guided morphologies ...\n');

feasibleIdx = find([results.feasible]);
numFeasibleCases = numel(feasibleIdx);

if numFeasibleCases == 0
    fprintf('  No dynamically feasible trajectories to visualize.\n\n');
else
    figFeas = figure('Name', 'Step 2: Dynamically Feasible Guided Morphologies', ...
        'NumberTitle', 'off', 'Position', [150, 150, 1000, 800]);
    axFeas = axes('Parent', figFeas);
    hold(axFeas, 'on'); grid(axFeas, 'on'); axis(axFeas, 'equal'); view(axFeas, 3);

    % 工作空间边界
    ws_x = workspace.xRange;
    ws_y = workspace.yRange;
    ws_z = workspace.zRange;
    vertices_ws = [
        ws_x(1), ws_y(1), ws_z(1);
        ws_x(2), ws_y(1), ws_z(1);
        ws_x(2), ws_y(2), ws_z(1);
        ws_x(1), ws_y(2), ws_z(1);
        ws_x(1), ws_y(1), ws_z(2);
        ws_x(2), ws_y(1), ws_z(2);
        ws_x(2), ws_y(2), ws_z(2);
        ws_x(1), ws_y(2), ws_z(2);
    ];
    edges_ws = [
        1, 2; 2, 3; 3, 4; 4, 1;
        5, 6; 6, 7; 7, 8; 8, 5;
        1, 5; 2, 6; 3, 7; 4, 8;
    ];
    for ii = 1:size(edges_ws, 1)
        plot3(axFeas, [vertices_ws(edges_ws(ii,1),1), vertices_ws(edges_ws(ii,2),1)], ...
                      [vertices_ws(edges_ws(ii,1),2), vertices_ws(edges_ws(ii,2),2)], ...
                      [vertices_ws(edges_ws(ii,1),3), vertices_ws(edges_ws(ii,2),3)], ...
                      '--', 'Color', [0.7, 0.7, 0.7], 'LineWidth', 0.8, 'HandleVisibility', 'off');
    end

    % 障碍物（与 Step 3.1 保持一致）
    if isfield(section5_setup, 'obstacle_zones')
        obstacle_zones = section5_setup.obstacle_zones;
        for i = 1:numel(obstacle_zones)
            zone = obstacle_zones(i);
            vertices_xy = zone.vertices;
            zMin = zone.zMin;
            zMax = zone.zMax;
            
            % 底面
            vertices_bottom = [vertices_xy, repmat(zMin, size(vertices_xy,1), 1)];
            vertices_bottom = [vertices_bottom; vertices_bottom(1, :)];
            plot3(axFeas, vertices_bottom(:,1), vertices_bottom(:,2), vertices_bottom(:,3), ...
                'r-', 'LineWidth', 1.5, 'HandleVisibility', 'off');
            
            % 顶面
            vertices_top = [vertices_xy, repmat(zMax, size(vertices_xy,1), 1)];
            vertices_top = [vertices_top; vertices_top(1, :)];
            plot3(axFeas, vertices_top(:,1), vertices_top(:,2), vertices_top(:,3), ...
                'r-', 'LineWidth', 1.5, 'HandleVisibility', 'off');
            
            % 侧面
            for j = 1:size(vertices_xy, 1)
                plot3(axFeas, [vertices_bottom(j,1), vertices_top(j,1)], ...
                             [vertices_bottom(j,2), vertices_top(j,2)], ...
                             [vertices_bottom(j,3), vertices_top(j,3)], ...
                             'r-', 'LineWidth', 1.0, 'HandleVisibility', 'off');
            end
        end
    end

    % 颜色表，用于不同 case
    colors = lines(numFeasibleCases);

    % 起点/终点图例占位
    scatter3(axFeas, NaN, NaN, NaN, 40, 'b', 'filled', ...
        'MarkerEdgeColor', 'k', 'DisplayName', 'Start (feasible cases)');
    scatter3(axFeas, NaN, NaN, NaN, 40, 'm', 'filled', ...
        'MarkerEdgeColor', 'k', 'DisplayName', 'Goal (feasible cases)');

    % 绘制每个动力学可行 case 的轨迹和端点
    for k = 1:numFeasibleCases
        idx = feasibleIdx(k);
        r = results(idx);
        if isempty(r.trajectory) || ~isfield(r.trajectory, 'p')
            continue;
        end
        traj = r.trajectory;
        path = traj.p;

        % 轨迹曲线
        plot3(axFeas, path(:,1), path(:,2), path(:,3), '-', ...
            'Color', colors(k,:), 'LineWidth', 1.6, ...
            'DisplayName', sprintf('Case %d (scaleT=%.2f)', idx, r.scaleT));

        % 起点/终点位置
        tc = testCases(idx);
        scatter3(axFeas, tc.startPos(1), tc.startPos(2), tc.startPos(3), ...
            36, 'b', 'filled', 'MarkerEdgeColor', 'k', 'HandleVisibility', 'off');
        scatter3(axFeas, tc.goalPos(1),  tc.goalPos(2),  tc.goalPos(3),  ...
            36, 'm', 'filled', 'MarkerEdgeColor', 'k', 'HandleVisibility', 'off');

        % 起点/终点速度方向箭头（缩放到统一长度）
        vStart = tc.startVel;
        vGoal  = tc.goalVel;
        arrowLenDir = 0.06 * max([diff(workspace.xRange), diff(workspace.yRange), diff(workspace.zRange)]);

        if ~isempty(vStart) && numel(vStart) == 3 && norm(vStart) > 1e-6
            d = vStart / norm(vStart);
            quiver3(axFeas, tc.startPos(1), tc.startPos(2), tc.startPos(3), ...
                d(1)*arrowLenDir, d(2)*arrowLenDir, d(3)*arrowLenDir, ...
                0, 'Color', [0 0 1], 'LineWidth', 0.7, 'MaxHeadSize', 0.4, ...
                'HandleVisibility', 'off');
        end
        if ~isempty(vGoal) && numel(vGoal) == 3 && norm(vGoal) > 1e-6
            d = vGoal / norm(vGoal);
            quiver3(axFeas, tc.goalPos(1), tc.goalPos(2), tc.goalPos(3), ...
                d(1)*arrowLenDir, d(2)*arrowLenDir, d(3)*arrowLenDir, ...
                0, 'Color', [0.8 0 0.8], 'LineWidth', 0.7, 'MaxHeadSize', 0.4, ...
                'HandleVisibility', 'off');
        end
    end

    xlabel(axFeas, 'X (m)'); ylabel(axFeas, 'Y (m)'); zlabel(axFeas, 'Z (m)');
    xlim(axFeas, workspace.xRange); ylim(axFeas, workspace.yRange); zlim(axFeas, workspace.zRange);
    title(axFeas, sprintf('Dynamically Feasible Guided Morphologies (%d cases)', numFeasibleCases));
    legend(axFeas, 'Location', 'best');

    fprintf('  ✓ Visualized %d dynamically feasible trajectories\n\n', numFeasibleCases);
end

%% ================= 4.1.1 可视化：单个动力学可行引导形态的速度/加速度/过载分布 =================
if numFeasibleCases > 0
    % 随机选择一个动力学可行的用例（也可以改为选择第一个）
    rng(42);  % 固定随机种子，保证每次脚本运行时选择一致
    selIdxInFeasible = randi(numFeasibleCases);
    selCaseIdx = feasibleIdx(selIdxInFeasible);
    rSel = results(selCaseIdx);
    trajSel = rSel.trajectory;

    if ~isempty(trajSel) && isfield(trajSel, 't') && isfield(trajSel, 'v') && isfield(trajSel, 'a')
        tArr = trajSel.t(:);
        vArr = trajSel.v(:);
        aArr = trajSel.a(:);
        g_val = 9.81;
        n_vec = abs(aArr) / g_val;   % 过载（g）

        figDyn = figure('Name', sprintf('Step 2: Dynamics Profiles (Feasible Case %d)', selCaseIdx), ...
            'NumberTitle', 'off', 'Position', [240, 240, 1000, 800]);

        % 速度分布
        subplot(3,1,1);
        plot(tArr, vArr, 'b-', 'LineWidth', 1.6); hold on; grid on;
        yline(constraints.vMin, '--', 'Color', [0.2 0.6 0.2], 'LineWidth', 1.2);
        yline(constraints.vMax, '--', 'Color', [0.8 0.2 0.2], 'LineWidth', 1.2);
        ylabel('Speed v (m/s)');
        title(sprintf('Feasible Case %d (scaleT = %.2f): Dynamics Profiles', selCaseIdx, rSel.scaleT));
        legend({'v(t)', 'v_{min}', 'v_{max}'}, 'Location', 'best');

        % 加速度分布（裁剪首尾点，避免数值边界效应）
        subplot(3,1,2);
        if numel(tArr) > 2
            plot(tArr(2:end-1), aArr(2:end-1), 'c-', 'LineWidth', 1.6);
        else
            plot(tArr, aArr, 'c-', 'LineWidth', 1.6);
        end
        hold on; grid on;
        yline(constraints.aMax, '--', 'Color', [0.8 0.2 0.2], 'LineWidth', 1.2);
        yline(-constraints.aMax, '--', 'Color', [0.8 0.2 0.2], 'LineWidth', 1.2);
        ylabel('Acceleration a (m/s^2)');
        legend({'a(t)', '\pm a_{max}'}, 'Location', 'best');

        % 过载分布（裁剪首尾点，避免数值边界效应）
        subplot(3,1,3);
        if numel(tArr) > 2
            plot(tArr(2:end-1), n_vec(2:end-1), 'm-', 'LineWidth', 1.6);
        else
            plot(tArr, n_vec, 'm-', 'LineWidth', 1.6);
        end
        hold on; grid on;
        yline(constraints.nMax, '--', 'Color', [0.8 0.2 0.2], 'LineWidth', 1.2);
        xlabel('Time t (s)');
        ylabel('Load factor n (g)');
        legend({'n(t)', 'n_{max}'}, 'Location', 'best');
    end
end

%% ================= 4.1.2 可视化：所有动力学可行引导形态的速度/加速度/过载分布（叠加） =================
if numFeasibleCases > 0
    figDynAll = figure('Name', 'Step 2: Dynamics Profiles of All Feasible Cases', ...
        'NumberTitle', 'off', 'Position', [260, 260, 1000, 800]);

    colorsAll = lines(numFeasibleCases);

    % 速度
    subplot(3,1,1);
    hold on; grid on;
    legendEntries_v = {};
    for k = 1:numFeasibleCases
        idx = feasibleIdx(k);
        r   = results(idx);
        traj = r.trajectory;
        if isempty(traj) || ~isfield(traj,'t') || ~isfield(traj,'v')
            continue;
        end
        plot(traj.t(:), traj.v(:), '-', 'Color', colorsAll(k,:), 'LineWidth', 1.2);
        legendEntries_v{end+1} = sprintf('Case %d (scaleT=%.2f)', idx, r.scaleT); %#ok<AGROW>
    end
    yline(constraints.vMin, '--', 'Color', [0.2 0.6 0.2], 'LineWidth', 1.0);
    yline(constraints.vMax, '--', 'Color', [0.8 0.2 0.2], 'LineWidth', 1.0);
    ylabel('Speed v (m/s)');
    title(sprintf('All Feasible Cases (%d): v(t), a(t), n(t)', numFeasibleCases));

    % 加速度
    subplot(3,1,2);
    hold on; grid on;
    for k = 1:numFeasibleCases
        idx = feasibleIdx(k);
        r   = results(idx);
        traj = r.trajectory;
        if isempty(traj) || ~isfield(traj,'t') || ~isfield(traj,'a')
            continue;
        end
        tLoc = traj.t(:); aLoc = traj.a(:);
        if numel(tLoc) > 2
            plot(tLoc(2:end-1), aLoc(2:end-1), '-', 'Color', colorsAll(k,:), 'LineWidth', 1.2);
        else
            plot(tLoc, aLoc, '-', 'Color', colorsAll(k,:), 'LineWidth', 1.2);
        end
    end
    yline(constraints.aMax, '--', 'Color', [0.8 0.2 0.2], 'LineWidth', 1.0);
    yline(-constraints.aMax, '--', 'Color', [0.8 0.2 0.2], 'LineWidth', 1.0);
    ylabel('Acceleration a (m/s^2)');

    % 过载
    subplot(3,1,3);
    hold on; grid on;
    g_val_all = 9.81;
    for k = 1:numFeasibleCases
        idx = feasibleIdx(k);
        r   = results(idx);
        traj = r.trajectory;
        if isempty(traj) || ~isfield(traj,'t') || ~isfield(traj,'a')
            continue;
        end
        tLoc = traj.t(:); aLoc = traj.a(:);
        n_vec_all = abs(aLoc) / g_val_all;
        if numel(tLoc) > 2
            plot(tLoc(2:end-1), n_vec_all(2:end-1), '-', 'Color', colorsAll(k,:), 'LineWidth', 1.2);
        else
            plot(tLoc, n_vec_all, '-', 'Color', colorsAll(k,:), 'LineWidth', 1.2);
        end
    end
    yline(constraints.nMax, '--', 'Color', [0.8 0.2 0.2], 'LineWidth', 1.0);
    xlabel('Time t (s)');
    ylabel('Load factor n (g)');

    % 只在第一个子图里做图例，避免太挤
    subplot(3,1,1);
    legend([legendEntries_v, {'v_{min}','v_{max}'}], 'Location', 'best');
end

%% ================= 4.2 可视化：具有轨迹但动力学不可行的用例 =================
fprintf('[Step 4.2] Visualizing dynamically INfeasible trajectories (with trajectories) ...\n');

infeasibleIdx = find([results.success] & ~[results.feasible]);
numInfeasibleCases = numel(infeasibleIdx);

if numInfeasibleCases == 0
    fprintf('  No dynamically infeasible trajectories with valid paths.\n\n');
else
    figInfeas = figure('Name', 'Step 2: Dynamically Infeasible Trajectories', ...
        'NumberTitle', 'off', 'Position', [180, 180, 1000, 800]);
    axInfeas = axes('Parent', figInfeas);
    hold(axInfeas, 'on'); grid(axInfeas, 'on'); axis(axInfeas, 'equal'); view(axInfeas, 3);

    % 工作空间边界
    ws_x = workspace.xRange;
    ws_y = workspace.yRange;
    ws_z = workspace.zRange;
    vertices_ws = [
        ws_x(1), ws_y(1), ws_z(1);
        ws_x(2), ws_y(1), ws_z(1);
        ws_x(2), ws_y(2), ws_z(1);
        ws_x(1), ws_y(2), ws_z(1);
        ws_x(1), ws_y(1), ws_z(2);
        ws_x(2), ws_y(1), ws_z(2);
        ws_x(2), ws_y(2), ws_z(2);
        ws_x(1), ws_y(2), ws_z(2);
    ];
    edges_ws = [
        1, 2; 2, 3; 3, 4; 4, 1;
        5, 6; 6, 7; 7, 8; 8, 5;
        1, 5; 2, 6; 3, 7; 4, 8;
    ];
    for ii = 1:size(edges_ws, 1)
        plot3(axInfeas, [vertices_ws(edges_ws(ii,1),1), vertices_ws(edges_ws(ii,2),1)], ...
                        [vertices_ws(edges_ws(ii,1),2), vertices_ws(edges_ws(ii,2),2)], ...
                        [vertices_ws(edges_ws(ii,1),3), vertices_ws(edges_ws(ii,2),3)], ...
                        '--', 'Color', [0.7, 0.7, 0.7], 'LineWidth', 0.8, 'HandleVisibility', 'off');
    end

    % 障碍物
    if isfield(section5_setup, 'obstacle_zones')
        obstacle_zones = section5_setup.obstacle_zones;
        for i = 1:numel(obstacle_zones)
            zone = obstacle_zones(i);
            vertices_xy = zone.vertices;
            zMin = zone.zMin;
            zMax = zone.zMax;
            
            vertices_bottom = [vertices_xy, repmat(zMin, size(vertices_xy,1), 1)];
            vertices_bottom = [vertices_bottom; vertices_bottom(1, :)];
            plot3(axInfeas, vertices_bottom(:,1), vertices_bottom(:,2), vertices_bottom(:,3), ...
                'r-', 'LineWidth', 1.2, 'HandleVisibility', 'off');
            
            vertices_top = [vertices_xy, repmat(zMax, size(vertices_xy,1), 1)];
            vertices_top = [vertices_top; vertices_top(1, :)];
            plot3(axInfeas, vertices_top(:,1), vertices_top(:,2), vertices_top(:,3), ...
                'r-', 'LineWidth', 1.2, 'HandleVisibility', 'off');
            
            for j = 1:size(vertices_xy, 1)
                plot3(axInfeas, [vertices_bottom(j,1), vertices_top(j,1)], ...
                               [vertices_bottom(j,2), vertices_top(j,2)], ...
                               [vertices_bottom(j,3), vertices_top(j,3)], ...
                               'r-', 'LineWidth', 0.8, 'HandleVisibility', 'off');
            end
        end
    end

    % 颜色表
    colorsInfeas = lines(numInfeasibleCases);

    % 起点/终点图例占位
    scatter3(axInfeas, NaN, NaN, NaN, 40, 'b', 'o', ...
        'MarkerFaceColor', 'none', 'MarkerEdgeColor', 'b', ...
        'DisplayName', 'Start (infeasible cases)');
    scatter3(axInfeas, NaN, NaN, NaN, 40, 'm', 'o', ...
        'MarkerFaceColor', 'none', 'MarkerEdgeColor', 'm', ...
        'DisplayName', 'Goal (infeasible cases)');

    % 绘制每条不可行轨迹
    for k = 1:numInfeasibleCases
        idx = infeasibleIdx(k);
        r = results(idx);
        if isempty(r.trajectory) || ~isfield(r.trajectory, 'p')
            continue;
        end
        traj = r.trajectory;
        path = traj.p;

        % 轨迹（虚线，强调“不可行”），图例中只标 case 编号，避免过长文本
        plot3(axInfeas, path(:,1), path(:,2), path(:,3), '--', ...
            'Color', colorsInfeas(k,:), 'LineWidth', 1.4, ...
            'DisplayName', sprintf('Case %d', idx));

        % 起点/终点位置（空心圆）
        tc = testCases(idx);
        scatter3(axInfeas, tc.startPos(1), tc.startPos(2), tc.startPos(3), ...
            30, 'b', 'o', 'MarkerFaceColor', 'none', 'MarkerEdgeColor', 'b', 'HandleVisibility', 'off');
        scatter3(axInfeas, tc.goalPos(1),  tc.goalPos(2),  tc.goalPos(3),  ...
            30, 'm', 'o', 'MarkerFaceColor', 'none', 'MarkerEdgeColor', 'm', 'HandleVisibility', 'off');
    end

    xlabel(axInfeas, 'X (m)'); ylabel(axInfeas, 'Y (m)'); zlabel(axInfeas, 'Z (m)');
    xlim(axInfeas, workspace.xRange); ylim(axInfeas, workspace.yRange); zlim(axInfeas, workspace.zRange);
    title(axInfeas, sprintf('Dynamically Infeasible Trajectories (%d cases)', numInfeasibleCases));
    legend(axInfeas, 'Location', 'best');

    fprintf('  ✓ Visualized %d dynamically infeasible trajectories\n\n', numInfeasibleCases);
end

%% ================= 4.2.1 可视化：单个不可行引导形态的速度/加速度/过载分布 =================
if numInfeasibleCases > 0
    % 随机选择一个不可行用例（同样固定随机种子，保证复现实验）
    rng(43);
    selIdxInInfeasible = randi(numInfeasibleCases);
    selInfeasCaseIdx = infeasibleIdx(selIdxInInfeasible);
    rInfeas = results(selInfeasCaseIdx);
    trajInfeas = rInfeas.trajectory;

    if ~isempty(trajInfeas) && isfield(trajInfeas, 't') && isfield(trajInfeas, 'v') && isfield(trajInfeas, 'a')
        tArr_i = trajInfeas.t(:);
        vArr_i = trajInfeas.v(:);
        aArr_i = trajInfeas.a(:);
        g_val  = 9.81;
        n_vec_i = abs(aArr_i) / g_val;

        figDynInfeas = figure('Name', sprintf('Step 2: Dynamics Profiles (INfeasible Case %d)', selInfeasCaseIdx), ...
            'NumberTitle', 'off', 'Position', [260, 260, 1000, 800]);

        % 速度分布
        subplot(3,1,1);
        plot(tArr_i, vArr_i, 'b-', 'LineWidth', 1.6); hold on; grid on;
        yline(constraints.vMin, '--', 'Color', [0.2 0.6 0.2], 'LineWidth', 1.2);
        yline(constraints.vMax, '--', 'Color', [0.8 0.2 0.2], 'LineWidth', 1.2);
        ylabel('Speed v (m/s)');
        title(sprintf('INfeasible Case %d (scaleT = %.2f): Dynamics Profiles', ...
            selInfeasCaseIdx, rInfeas.scaleT));
        legend({'v(t)', 'v_{min}', 'v_{max}'}, 'Location', 'best');

        % 加速度分布（裁剪首尾点，避免数值边界效应）
        subplot(3,1,2);
        if numel(tArr_i) > 2
            plot(tArr_i(2:end-1), aArr_i(2:end-1), 'c-', 'LineWidth', 1.6);
        else
            plot(tArr_i, aArr_i, 'c-', 'LineWidth', 1.6);
        end
        hold on; grid on;
        yline(constraints.aMax, '--', 'Color', [0.8 0.2 0.2], 'LineWidth', 1.2);
        yline(-constraints.aMax, '--', 'Color', [0.8 0.2 0.2], 'LineWidth', 1.2);
        ylabel('Acceleration a (m/s^2)');
        legend({'a(t)', '\pm a_{max}'}, 'Location', 'best');

        % 过载分布（裁剪首尾点，避免数值边界效应）
        subplot(3,1,3);
        if numel(tArr_i) > 2
            plot(tArr_i(2:end-1), n_vec_i(2:end-1), 'm-', 'LineWidth', 1.6);
        else
            plot(tArr_i, n_vec_i, 'm-', 'LineWidth', 1.6);
        end
        hold on; grid on;
        yline(constraints.nMax, '--', 'Color', [0.8 0.2 0.2], 'LineWidth', 1.2);
        xlabel('Time t (s)');
        ylabel('Load factor n (g)');
        legend({'n(t)', 'n_{max}'}, 'Location', 'best');
    end
end

%% ================= 4.2.2 可视化：所有不可行引导形态的速度/加速度/过载分布（叠加） =================
if numInfeasibleCases > 0
    figDynInfeasAll = figure('Name', 'Step 2: Dynamics Profiles of All INfeasible Cases', ...
        'NumberTitle', 'off', 'Position', [280, 280, 1000, 800]);

    colorsInfAll = lines(numInfeasibleCases);

    % 速度
    subplot(3,1,1);
    hold on; grid on;
    legendEntriesInf_v = {};
    for k = 1:numInfeasibleCases
        idx = infeasibleIdx(k);
        r   = results(idx);
        traj = r.trajectory;
        if isempty(traj) || ~isfield(traj,'t') || ~isfield(traj,'v')
            continue;
        end
        plot(traj.t(:), traj.v(:), '-', 'Color', colorsInfAll(k,:), 'LineWidth', 1.2);
        legendEntriesInf_v{end+1} = sprintf('Case %d (scaleT=%.2f)', idx, r.scaleT); %#ok<AGROW>
    end
    yline(constraints.vMin, '--', 'Color', [0.2 0.6 0.2], 'LineWidth', 1.0);
    yline(constraints.vMax, '--', 'Color', [0.8 0.2 0.2], 'LineWidth', 1.0);
    ylabel('Speed v (m/s)');
    title(sprintf('All INfeasible Cases (%d): v(t), a(t), n(t)', numInfeasibleCases));

    % 加速度（裁剪首尾）
    subplot(3,1,2);
    hold on; grid on;
    for k = 1:numInfeasibleCases
        idx = infeasibleIdx(k);
        r   = results(idx);
        traj = r.trajectory;
        if isempty(traj) || ~isfield(traj,'t') || ~isfield(traj,'a')
            continue;
        end
        tLoc = traj.t(:); aLoc = traj.a(:);
        if numel(tLoc) > 2
            plot(tLoc(2:end-1), aLoc(2:end-1), '-', 'Color', colorsInfAll(k,:), 'LineWidth', 1.2);
        else
            plot(tLoc, aLoc, '-', 'Color', colorsInfAll(k,:), 'LineWidth', 1.2);
        end
    end
    yline(constraints.aMax, '--', 'Color', [0.8 0.2 0.2], 'LineWidth', 1.0);
    yline(-constraints.aMax, '--', 'Color', [0.8 0.2 0.2], 'LineWidth', 1.0);
    ylabel('Acceleration a (m/s^2)');

    % 过载（裁剪首尾）
    subplot(3,1,3);
    hold on; grid on;
    g_val_inf = 9.81;
    for k = 1:numInfeasibleCases
        idx = infeasibleIdx(k);
        r   = results(idx);
        traj = r.trajectory;
        if isempty(traj) || ~isfield(traj,'t') || ~isfield(traj,'a')
            continue;
        end
        tLoc = traj.t(:); aLoc = traj.a(:);
        n_vec_all_inf = abs(aLoc) / g_val_inf;
        if numel(tLoc) > 2
            plot(tLoc(2:end-1), n_vec_all_inf(2:end-1), '-', 'Color', colorsInfAll(k,:), 'LineWidth', 1.2);
        else
            plot(tLoc, n_vec_all_inf, '-', 'Color', colorsInfAll(k,:), 'LineWidth', 1.2);
        end
    end
    yline(constraints.nMax, '--', 'Color', [0.8 0.2 0.2], 'LineWidth', 1.0);
    xlabel('Time t (s)');
    ylabel('Load factor n (g)');

    subplot(3,1,1);
    legend([legendEntriesInf_v, {'v_{min}','v_{max}'}], 'Location', 'best');
end

%% ================= 4.3 可视化：无法生成任何可行轨迹的端点对 =================
fprintf('[Step 4.3] Visualizing endpoint pairs with NO valid trajectory ...\n');

noTrajIdx = find(~[results.success]);
numNoTrajCases = numel(noTrajIdx);

if numNoTrajCases == 0
    fprintf('  All cases produced at least one valid trajectory candidate.\n\n');
else
    figNoTraj = figure('Name', 'Step 2: Endpoint Pairs with No Valid Trajectory', ...
        'NumberTitle', 'off', 'Position', [210, 210, 1000, 800]);
    axNoTraj = axes('Parent', figNoTraj);
    hold(axNoTraj, 'on'); grid(axNoTraj, 'on'); axis(axNoTraj, 'equal'); view(axNoTraj, 3);

    % 工作空间边界
    ws_x = workspace.xRange;
    ws_y = workspace.yRange;
    ws_z = workspace.zRange;
    vertices_ws = [
        ws_x(1), ws_y(1), ws_z(1);
        ws_x(2), ws_y(1), ws_z(1);
        ws_x(2), ws_y(2), ws_z(1);
        ws_x(1), ws_y(2), ws_z(1);
        ws_x(1), ws_y(1), ws_z(2);
        ws_x(2), ws_y(1), ws_z(2);
        ws_x(2), ws_y(2), ws_z(2);
        ws_x(1), ws_y(2), ws_z(2);
    ];
    edges_ws = [
        1, 2; 2, 3; 3, 4; 4, 1;
        5, 6; 6, 7; 7, 8; 8, 5;
        1, 5; 2, 6; 3, 7; 4, 8;
    ];
    for ii = 1:size(edges_ws, 1)
        plot3(axNoTraj, [vertices_ws(edges_ws(ii,1),1), vertices_ws(edges_ws(ii,2),1)], ...
                        [vertices_ws(edges_ws(ii,1),2), vertices_ws(edges_ws(ii,2),2)], ...
                        [vertices_ws(edges_ws(ii,1),3), vertices_ws(edges_ws(ii,2),3)], ...
                        '--', 'Color', [0.7, 0.7, 0.7], 'LineWidth', 0.8, 'HandleVisibility', 'off');
    end

    % 障碍物
    if isfield(section5_setup, 'obstacle_zones')
        obstacle_zones = section5_setup.obstacle_zones;
        for i = 1:numel(obstacle_zones)
            zone = obstacle_zones(i);
            vertices_xy = zone.vertices;
            zMin = zone.zMin;
            zMax = zone.zMax;
            
            vertices_bottom = [vertices_xy, repmat(zMin, size(vertices_xy,1), 1)];
            vertices_bottom = [vertices_bottom; vertices_bottom(1, :)];
            plot3(axNoTraj, vertices_bottom(:,1), vertices_bottom(:,2), vertices_bottom(:,3), ...
                'r-', 'LineWidth', 1.2, 'HandleVisibility', 'off');
            
            vertices_top = [vertices_xy, repmat(zMax, size(vertices_xy,1), 1)];
            vertices_top = [vertices_top; vertices_top(1, :)];
            plot3(axNoTraj, vertices_top(:,1), vertices_top(:,2), vertices_top(:,3), ...
                'r-', 'LineWidth', 1.2, 'HandleVisibility', 'off');
            
            for j = 1:size(vertices_xy, 1)
                plot3(axNoTraj, [vertices_bottom(j,1), vertices_top(j,1)], ...
                               [vertices_bottom(j,2), vertices_top(j,2)], ...
                               [vertices_bottom(j,3), vertices_top(j,3)], ...
                               'r-', 'LineWidth', 0.8, 'HandleVisibility', 'off');
            end
        end
    end

    % 起点/终点图例占位（灰色，突出“无轨迹”）
    scatter3(axNoTraj, NaN, NaN, NaN, 40, [0.2 0.2 0.2], 'o', ...
        'MarkerFaceColor', 'none', 'MarkerEdgeColor', [0.2 0.2 0.2], ...
        'DisplayName', 'Start (no trajectory)');
    scatter3(axNoTraj, NaN, NaN, NaN, 40, [0.5 0.5 0.5], 'o', ...
        'MarkerFaceColor', 'none', 'MarkerEdgeColor', [0.5 0.5 0.5], ...
        'DisplayName', 'Goal (no trajectory)');

    % 绘制所有无轨迹端点对
    for k = 1:numNoTrajCases
        idx = noTrajIdx(k);
        tc  = testCases(idx);
        scatter3(axNoTraj, tc.startPos(1), tc.startPos(2), tc.startPos(3), ...
            32, [0.2 0.2 0.2], 'o', 'MarkerFaceColor','none', ...
            'MarkerEdgeColor',[0.2 0.2 0.2], 'HandleVisibility','off');
        scatter3(axNoTraj, tc.goalPos(1), tc.goalPos(2), tc.goalPos(3), ...
            32, [0.5 0.5 0.5], 'o', 'MarkerFaceColor','none', ...
            'MarkerEdgeColor',[0.5 0.5 0.5], 'HandleVisibility','off');
    end

    xlabel(axNoTraj, 'X (m)'); ylabel(axNoTraj, 'Y (m)'); zlabel(axNoTraj, 'Z (m)');
    xlim(axNoTraj, workspace.xRange); ylim(axNoTraj, workspace.yRange); zlim(axNoTraj, workspace.zRange);
    title(axNoTraj, sprintf('Endpoint Pairs with No Valid Trajectory (%d cases)', numNoTrajCases));
    legend(axNoTraj, 'Location', 'best');

    fprintf('  ✓ Visualized %d endpoint pairs without any valid trajectory\n\n', numNoTrajCases);
end

%% ================= 5. 逐例详细结果输出 =================
fprintf('[Step 5] Detailed per-case report ...\n\n');

for i = 1:numTestCases
    r = results(i);
    fprintf('  Case %3d: ', i);
    
    if ~r.success
        % 连可接受的轨迹都没有生成
        if isempty(r.failureReason)
            fprintf('FAILED (no valid trajectory). Reason: <unspecified>\n');
        else
            fprintf('FAILED (no valid trajectory). Reason: %s\n', r.failureReason);
        end
        continue;
    end
    
    if ~r.feasible
        % 有轨迹但不满足全部约束
        if isempty(r.failureReason)
            fprintf('FAILED (not fully feasible). Reason: <constraints violated>\n');
        else
            fprintf('FAILED (not fully feasible). Reason: %s\n', r.failureReason);
        end
        continue;
    end
    
    % 成功且动力学完全可行的用例
    fprintf('SUCCESS (scaleT = %.3f)\n', r.scaleT);
    
    if isfield(r, 'metrics') && ~isempty(r.metrics)
        m = r.metrics;
        fprintf('           Velocity : max = %.2f m/s, limits [%.2f, %.2f] m/s\n', ...
            m.maxV, m.vMinLimit, m.vMaxLimit);
        fprintf('           Accel.   : max = %.2f m/s^2, limit %.2f m/s^2\n', ...
            m.maxA, m.aMaxLimit);
        fprintf('           Overload : max = %.2f g, limit %.2f g\n', ...
            m.maxN, m.nMaxLimit);
        fprintf('           Pos error: start = %.3f m, goal = %.3f m (tol %.3f m)\n', ...
            m.posErrStart, m.posErrGoal, m.posTolLimit);
        fprintf('           Vel error: start = %.3f m/s, goal = %.3f m/s (tol %.3f m/s)\n', ...
            m.velErrStart, m.velErrGoal, m.velTolLimit);
    end
end

fprintf('\n');

%% ================= 6. 动态可行性验证结果分析 =================
fprintf('[Step 6] Dynamic Feasibility Validation Results ...\n');
fprintf(' Analyzing GMP 100 dynamic constraint satisfaction claim \n');

% 核心指标计算
numSuccess = sum([results.success]);
numFeasible = sum([results.feasible]);
successRate = numSuccess / numTestCases * 100;
feasibilityRate = numFeasible / numTestCases * 100;

fprintf('  === OVERALL PERFORMANCE ===\n');
fprintf('    Total test cases: %d (%s environment)\n', numTestCases, selected_level);
fprintf('    Trajectory generation success: %d/%d (%.1f%%)\n', numSuccess, numTestCases, successRate);
fprintf('    Dynamic feasibility rate: %d/%d (%.1f%%)\n', numFeasible, numTestCases, feasibilityRate);
fprintf('\n');

% 约束满足详细分析
fprintf('  === CONSTRAINT SATISFACTION ANALYSIS ===\n');

% 分析所有成功生成的轨迹的约束满足情况
constraintStats = struct('velocity', 0, 'acceleration', 0, 'overload', 0, 'endpoint', 0, 'all', 0);
totalAnalyzed = 0;

for i = 1:numTestCases
    if results(i).success
        totalAnalyzed = totalAnalyzed + 1;
        cs = results(i).constraintSatisfaction;
        if cs.vOK, constraintStats.velocity = constraintStats.velocity + 1; end
        if cs.aOK, constraintStats.acceleration = constraintStats.acceleration + 1; end
        if cs.nOK, constraintStats.overload = constraintStats.overload + 1; end
        if cs.endpointOK, constraintStats.endpoint = constraintStats.endpoint + 1; end
        if cs.allOK, constraintStats.all = constraintStats.all + 1; end
    end
end

if totalAnalyzed > 0
    fprintf('    Analyzed %d successfully generated trajectories:\n', totalAnalyzed);
    fprintf('    Perfect constraint satisfaction (all constraints): %d/%d (%.1f%%)\n', ...
        constraintStats.all, totalAnalyzed, constraintStats.all/totalAnalyzed*100);
    fprintf('    Individual constraint satisfaction:\n');
    fprintf('      - Velocity limits: %d/%d (%.1f%%)\n', ...
        constraintStats.velocity, totalAnalyzed, constraintStats.velocity/totalAnalyzed*100);
    fprintf('      - Acceleration limits: %d/%d (%.1f%%)\n', ...
        constraintStats.acceleration, totalAnalyzed, constraintStats.acceleration/totalAnalyzed*100);
    fprintf('      - Load factor limits: %d/%d (%.1f%%)\n', ...
        constraintStats.overload, totalAnalyzed, constraintStats.overload/totalAnalyzed*100);
    fprintf('      - Endpoint conditions: %d/%d (%.1f%%)\n', ...
        constraintStats.endpoint, totalAnalyzed, constraintStats.endpoint/totalAnalyzed*100);
else
    fprintf('    No trajectories were successfully generated for constraint analysis.\n');
end
fprintf('\n');

% GMP核心主张验证
fprintf('  === VALIDATION OF GMP CORE CLAIM ===\n');
fprintf('    Validation performed in obstacle-free workspace:\n');
fprintf('    - Focus: Verify GMP''s "feasibility-by-construction" principle\n');
fprintf('    - Claim: GMP reliably produces 100%% dynamically feasible trajectories\n');
if feasibilityRate >= 99.9  % 允许极小数值误差
    fprintf('    ✓ CONFIRMED: GMP achieves 100%% dynamic feasibility\n');
    fprintf('      All trajectories claimed as feasible by GMP satisfy all dynamic constraints\n');
    fprintf('      This validates GMP "feasibility-by-construction" principle\n');
    fprintf('      Reconstruction segments inherit same feasibility guarantees\n');
else
    fprintf('    ⚠ PARTIAL: GMP achieves %.1f%% dynamic feasibility\n', feasibilityRate);
    fprintf('      This suggests some trajectories violate dynamic constraints\n');
    fprintf('      Further investigation needed to identify constraint violations\n');
end
fprintf('\n');

% 失败原因统计
failureReasons = {};
for i = 1:numTestCases
    if ~results(i).success || ~results(i).feasible
        reason = results(i).failureReason;
        if ~isempty(reason)
            failureReasons{end+1} = reason;
        end
    end
end

if ~isempty(failureReasons)
    fprintf('  Failure reasons:\n');
    uniqueReasons = unique(failureReasons);
    for i = 1:numel(uniqueReasons)
        count = sum(strcmp(failureReasons, uniqueReasons{i}));
        fprintf('    %s: %d cases\n', uniqueReasons{i}, count);
    end
    fprintf('\n');
end

%% ================= 7. 保存验证结果 =================
fprintf('[Step 7] Saving dynamic feasibility validation results ...\n');

saveFile = fullfile(thisDir, 'PaperSec5_Step2_DynamicFeasibilityResults.mat');

% 保存验证结果和相关配置
step2_results = struct();
step2_results.test_environment = selected_level;
step2_results.test_cases = testCases;
step2_results.validation_results = results;
step2_results.performance_metrics = struct(...
    'numTestCases', numTestCases, ...
    'numSuccess', numSuccess, ...
    'numFeasible', numFeasible, ...
    'successRate', successRate, ...
    'feasibilityRate', feasibilityRate, ...
    'constraintStats', constraintStats);

save(saveFile, 'step2_results', '-v7.3');

fprintf('  ✓ Dynamic feasibility validation results saved to: %s\n', saveFile);
fprintf('    Results summary:\n');
fprintf('      - Test environment: %s\n', selected_level);
fprintf('      - Feasibility rate: %.1f%%\n', feasibilityRate);
fprintf('      - Perfect constraint satisfaction: %d/%d cases\n', constraintStats.all, totalAnalyzed);
fprintf('\n');

%% ================= 完成 =================
fprintf('========================================\n');
fprintf('Step 2 Dynamic Feasibility Validation Complete!\n');
fprintf('========================================\n');
fprintf('\n');
fprintf('Summary:\n');
fprintf('  Total cases: %d\n', numTestCases);
fprintf('  Success rate: %.1f%%\n', successRate);
fprintf('  Feasibility rate: %.1f%%\n', feasibilityRate);
fprintf('\n');

