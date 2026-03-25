% PaperSec5_Step1_ExperimentSetup - Section 5 实验验证 · Step 1：集中配置并生成 PaperSec5_Step1_ExperimentSetup.mat
%
% 脚本内章节顺序（与下方 %% 分节及 fprintf [n] 一致）：
%   [0] 路径与依赖（addpath）
%   [1] 程序说明
%   [2] 动力学模型 dynamicsModel + 路径几何离散 pathSampling（GMPPlanner.cfg.stepSize，非动力学量）
%   [3] 工作空间 workspace
%   [4] 多复杂度障碍物 obstacle_configs / obstacle_zones_configs
%   [5] 工作空间与障碍物可视化（level1/2/3 各一图，含标称起终点预览）
%   [6] 测试用例：动态约束预配置 + 10×10 网格 test_cases_configs
%   [7] 标称起终点 nominalStartState / nominalGoalState（须与 [5] 图中一致）
%   [8] 动力学约束详细 constraints
%   [9] 择优函数 selectionFunctional
%   [10] 碰撞检测器 collisionDetector
%   [11] 重构策略 + geometricConflict（与 GMPGeometricConflictOrchestrator 对齐）
%   [12] 保存 PaperSec5_Step1_ExperimentSetup.mat
%
% 输出：PaperSec5_Step1_ExperimentSetup.mat（供 Step2 / Step3 等加载）
% 用法：在 MATLAB 中运行本脚本后，再运行后续测试脚本。

clear; clc; close all;

fprintf('========================================\n');
fprintf('Section 5: Experimental Validation\n');
fprintf('Step 1: Setup and Configuration\n');
fprintf('========================================\n\n');

%% ================= [0] 路径与依赖 =================
% 定位工程根目录并将 GMP_Base/src 加入路径，以便调用 GMPPlanner / GMPCollisionDetector 等。
thisFile = mfilename('fullpath');
[thisDir, ~, ~] = fileparts(thisFile);
projRoot = fileparts(thisDir);
srcDir   = fullfile(projRoot, 'src');
addpath(srcDir);

%% ================= [1] 程序介绍 =================
fprintf('[1] Program Introduction\n');
fprintf('  This setup script configures all parameters for GMP experimental validation.\n');
fprintf('  The validation aims to self-verify the GMP paradigm by answering:\n');
fprintf('    (1) Does GMP produce 100%% dynamically feasible trajectories?\n');
fprintf('    (2) Does the framework effectively resolve geometric conflicts?\n');
fprintf('    (3) Does it exhibit deterministic feasibility and rapid convergence?\n');
fprintf('    (4) How do internal mechanisms influence trajectory quality?\n\n');

%% ================= [2] 动力学模型 =================
fprintf('[2] Vehicle Dynamics Model Configuration\n');

% 在此集中设置动力学参数（完全显式，不依赖 GMPPlanner 默认值）
dynCfg = struct();
dynCfg.vCruise      = 70;   % 巡航速度 (m/s)
dynCfg.vMin         = 45;   % 最小速度 (m/s)
dynCfg.vMax         = 90;   % 最大速度 (m/s)
dynCfg.nYMax        = 3.0;  % 最大法向过载 ny,max (g)
dynCfg.nZMax        = 3.0;  % 最大垂直过载 nz,max (g)
dynCfg.maxClimbRate = 10;   % 最大爬升率 (m/s)

% 创建规划器时将结构体整体传入，由 GMPPlanner 计算派生量（最小转弯半径、最大坡度等）
planner = GMPPlanner(dynCfg);

% 路径几何离散（弧长步长）：与动力学无关，单独存放并写入 planner.cfg.stepSize
pathSampling = struct();
pathSampling.stepSize_m = 20;
planner.cfg.stepSize = pathSampling.stepSize_m;

% 提取动力学模型参数（包括派生出来的约束）
dynamicsModel = struct();
dynamicsModel.vCruise      = planner.cfg.vCruise;
dynamicsModel.vMin         = planner.cfg.vMin;
dynamicsModel.vMax         = planner.cfg.vMax;
dynamicsModel.nYMax        = planner.cfg.nYMax;
dynamicsModel.nZMax        = planner.cfg.nZMax;
dynamicsModel.maxClimbRate = planner.cfg.maxClimbRate;
dynamicsModel.minTurnRadius = planner.cfg.minTurnRadius;
dynamicsModel.maxCurvature  = planner.cfg.maxCurvature;
dynamicsModel.maxSlope      = planner.cfg.maxSlope;

fprintf('  ✓ Dynamics model configured:\n');
fprintf('    Cruise speed: %.1f m/s\n', dynamicsModel.vCruise);
fprintf('    Speed range: [%.1f, %.1f] m/s\n', dynamicsModel.vMin, dynamicsModel.vMax);
fprintf('    Max overload: nY=%.1f g, nZ=%.1f g\n', dynamicsModel.nYMax, dynamicsModel.nZMax);
fprintf('    Max climb rate: %.1f m/s\n', dynamicsModel.maxClimbRate);
fprintf('    Min turn radius: %.1f m\n', dynamicsModel.minTurnRadius);
fprintf('    Path sampling step (planner.cfg.stepSize): %.1f m\n', pathSampling.stepSize_m);
fprintf('\n');

%% ================= [3] 工作空间 =================
fprintf('[3] Workspace Configuration\n');

workspace = struct();
workspace.xRange = [0, 2000];  % x轴范围 (m)
workspace.yRange = [0, 2000];  % y轴范围 (m)
workspace.zRange = [0, 1000];  % z轴范围 (m)
workspace.bounds = [workspace.xRange; workspace.yRange; workspace.zRange];  % 用于碰撞检测器

fprintf('  ✓ Workspace configured:\n');
fprintf('    X: [%.0f, %.0f] m\n', workspace.xRange(1), workspace.xRange(2));
fprintf('    Y: [%.0f, %.0f] m\n', workspace.yRange(1), workspace.yRange(2));
fprintf('    Z: [%.0f, %.0f] m\n', workspace.zRange(1), workspace.zRange(2));
fprintf('    Total volume: %.0f × %.0f × %.0f m³\n', ...
    diff(workspace.xRange), diff(workspace.yRange), diff(workspace.zRange));
fprintf('\n');

%% ================= [4] 障碍物（多复杂度级别）=================
fprintf('[4] Environment and Obstacle Configurations\n');

% level1 / level2 / level3：障碍数量与密度递增；中心由 section5_uniformLatticeCenters 在 workspace 内格点均匀分布。
% 写入 mat 前由 clampObstaclesToWorkspace 再保证几何完全落在边界内（必要时略缩小 size / r）。

% Level 1 (Simple): 3 个长方体
sizes_level1 = [
    200, 200, 100;
    250, 250, 150;
    180, 180, 120;
];
margin_l1 = max(sizes_level1 / 2, [], 1);
centers_level1 = section5_uniformLatticeCenters(workspace, 3, margin_l1);
obstacles_level1 = struct('center', {}, 'size', {}, 'type', {}, 'radius', {});
for i = 1:3
    obstacles_level1(i).type   = 'box';
    obstacles_level1(i).center = centers_level1(i, :);
    obstacles_level1(i).size   = sizes_level1(i, :);
    obstacles_level1(i).radius = NaN;
end

% Level 2: 10 个长方体
sizes_level2 = [
    150, 150, 80;
    180, 180, 100;
    120, 120, 90;
    200, 200, 110;
    160, 160, 85;
    140, 140, 95;
    170, 170, 105;
    130, 130, 75;
    190, 190, 115;
    125, 125, 70;
];
margin_l2 = max(sizes_level2 / 2, [], 1);
centers_level2 = section5_uniformLatticeCenters(workspace, 10, margin_l2);
obstacles_level2 = struct('center', {}, 'size', {}, 'type', {}, 'radius', {});
for i = 1:10
    obstacles_level2(i).type   = 'box';
    obstacles_level2(i).center = centers_level2(i, :);
    obstacles_level2(i).size   = sizes_level2(i, :);
    obstacles_level2(i).radius = NaN;
end

% Level 3: 15 盒 + 8 球（盒与球分两套格点，球偏中高 z 层以减少与盒中心重合）
sizes_level3_boxes = [
    120, 120, 60;   140, 140, 70;   100, 100, 50;
    160, 160, 80;   130, 130, 65;   150, 150, 75;
    110, 110, 55;   170, 170, 85;   125, 125, 62;
    135, 135, 67;   155, 155, 77;   105, 105, 52;
    145, 145, 72;   165, 165, 82;   115, 115, 57;
    175, 175, 87;   128, 128, 64;
];
margin_l3b = max(sizes_level3_boxes / 2, [], 1);
centers_level3_boxes = section5_uniformLatticeCenters(workspace, 15, margin_l3b);

radii_level3 = [45, 55, 40, 60, 50, 65, 48, 58];
rMax_l3 = max(radii_level3);
margin_l3s = [rMax_l3, rMax_l3, rMax_l3];
centers_level3_spheres = section5_uniformLatticeCenters(workspace, 8, margin_l3s, [0.35, 0.92]);  % z 占 workspace 中段～上层

obstacles_level3 = struct('center', {}, 'size', {}, 'type', {}, 'radius', {});
for i = 1:15
    obstacles_level3(i).type   = 'box';
    obstacles_level3(i).center = centers_level3_boxes(i, :);
    obstacles_level3(i).size   = sizes_level3_boxes(i, :);
    obstacles_level3(i).radius = NaN;
end
for i = 1:8
    obstacles_level3(15+i).type   = 'sphere';
    obstacles_level3(15+i).center = centers_level3_spheres(i, :);
    obstacles_level3(15+i).size   = NaN;
    obstacles_level3(15+i).radius = radii_level3(i);
end

% 确保障碍物（盒：中心±半长；球：中心±半径）完全位于 workspace 内
obstacles_level1 = clampObstaclesToWorkspace(obstacles_level1, workspace);
obstacles_level2 = clampObstaclesToWorkspace(obstacles_level2, workspace);
obstacles_level3 = clampObstaclesToWorkspace(obstacles_level3, workspace);
fprintf('  ✓ All obstacles constrained inside workspace (levels 1–3)\n');

% 存储所有级别的障碍物配置
obstacle_configs = struct();
obstacle_configs.level1 = obstacles_level1;
obstacle_configs.level2 = obstacles_level2;
obstacle_configs.level3 = obstacles_level3;

% 为每个复杂度级别生成obstacle_zones
obstacle_zones_configs = struct();
levels = {'level1', 'level2', 'level3'};

for level_idx = 1:numel(levels)
    level_name = levels{level_idx};
    obstacles = obstacle_configs.(level_name);

    % 初始化为空数组，不预定义字段
    obstacle_zones = struct([]);
    for i = 1:numel(obstacles)
        obs = obstacles(i);

        % 创建具有完整字段的zone结构体
        zone = struct(...
            'id', i, ...
            'type', obs.type, ...
            'vertices', [], ...
            'zMin', [], ...
            'zMax', [], ...
            'radius', NaN ...
        );

        if strcmp(obs.type, 'box')
            % 长方体障碍物
            halfXY = obs.size(1:2) / 2;
            zMin = obs.center(3) - obs.size(3)/2;
            zMax = obs.center(3) + obs.size(3)/2;
            vertices_xy = [ ...
                obs.center(1) - halfXY(1), obs.center(2) - halfXY(2);
                obs.center(1) + halfXY(1), obs.center(2) - halfXY(2);
                obs.center(1) + halfXY(1), obs.center(2) + halfXY(2);
                obs.center(1) - halfXY(1), obs.center(2) + halfXY(2)];
            zone.vertices = vertices_xy;
            zone.zMin = zMin;
            zone.zMax = zMax;
            zone.radius = NaN;  % 盒子没有半径
        elseif strcmp(obs.type, 'sphere')
            % 球形障碍物：用外接正方形近似（在XY平面上）
            r = obs.radius;
            vertices_xy = [ ...
                obs.center(1) - r, obs.center(2) - r;
                obs.center(1) + r, obs.center(2) - r;
                obs.center(1) + r, obs.center(2) + r;
                obs.center(1) - r, obs.center(2) + r];
            zone.vertices = vertices_xy;
            zone.zMin = obs.center(3) - r;
            zone.zMax = obs.center(3) + r;
            zone.radius = r;  % 保存半径信息
        end

        % 使用安全的结构体数组连接方式
        if isempty(obstacle_zones)
            obstacle_zones = zone;
        else
            obstacle_zones(end+1) = zone;  % 使用索引赋值而不是连接
        end
    end

    obstacle_zones_configs.(level_name) = obstacle_zones;

    fprintf('  ✓ %s environment: %d obstacles\n', level_name, numel(obstacles));
    numBoxes = sum(strcmp({obstacles.type}, 'box'));
    numSpheres = sum(strcmp({obstacles.type}, 'sphere'));
    fprintf('    - %d box obstacles\n', numBoxes);
    fprintf('    - %d sphere obstacles\n', numSpheres);
end
fprintf('\n');

%% ================= [5] 工作空间与障碍物可视化 =================
% 预览：工作空间线框 + 各 level 障碍 + 标称起终点与速度箭头（与第 [7] 节保存值须一致）。
% level1 / level2 / level3 各弹出一张 Figure，便于对比障碍密度。
fprintf('[5] Visualizing workspace and obstacles (level1, level2, level3) ...\n');

% 标称起终点（与第 [7] 节写入 mat 的向量须相同；此处先用于三幅图）
nominalStartState = [ ...
    200, 900, 200, ...   % 位置 (m)
    40,  -40,  10  ...    % 速度向量 (m/s)
];
nominalGoalState = [ ...
    900, 200, 600, ...   % 位置 (m)
    60,  -60, -10  ...    % 速度向量 (m/s)
];

arrowLen = 0.08 * max([diff(workspace.xRange), diff(workspace.yRange), diff(workspace.zRange)]);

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
    1, 2; 2, 3; 3, 4; 4, 1;   % 底面
    5, 6; 6, 7; 7, 8; 8, 5;   % 顶面
    1, 5; 2, 6; 3, 7; 4, 8;   % 侧面
];

for level_idx = 1:numel(levels)
    level_name = levels{level_idx};
    obstacle_zones = obstacle_zones_configs.(level_name);
    obstacles_lvl = obstacle_configs.(level_name);
    nObs = numel(obstacle_zones);

    figure('Name', sprintf('Section 5 Setup: %s (%d obstacles)', level_name, nObs), ...
        'NumberTitle', 'off', 'Position', [100 + 35*(level_idx-1), 100 + 25*(level_idx-1), 900, 700]);
    ax = axes();
    hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal'); view(ax, 3);

    for i = 1:size(edges_ws, 1)
        plot3(ax, [vertices_ws(edges_ws(i,1),1), vertices_ws(edges_ws(i,2),1)], ...
                 [vertices_ws(edges_ws(i,1),2), vertices_ws(edges_ws(i,2),2)], ...
                 [vertices_ws(edges_ws(i,1),3), vertices_ws(edges_ws(i,2),3)], ...
                 '--', 'Color', [0.5, 0.5, 0.5], 'LineWidth', 1, 'HandleVisibility', 'off');
    end

    for i = 1:nObs
        zone = obstacle_zones(i);

        if strcmp(zone.type, 'box')
            vertices_xy = zone.vertices;
            zMin = zone.zMin;
            zMax = zone.zMax;
            vertices_bottom = [vertices_xy, repmat(zMin, size(vertices_xy,1), 1)];
            vertices_bottom = [vertices_bottom; vertices_bottom(1, :)];
            plot3(ax, vertices_bottom(:,1), vertices_bottom(:,2), vertices_bottom(:,3), ...
                'r-', 'LineWidth', 2, 'DisplayName', sprintf('Obstacle %d [Box]', zone.id));
            vertices_top = [vertices_xy, repmat(zMax, size(vertices_xy,1), 1)];
            vertices_top = [vertices_top; vertices_top(1, :)];
            plot3(ax, vertices_top(:,1), vertices_top(:,2), vertices_top(:,3), ...
                'r-', 'LineWidth', 2, 'HandleVisibility', 'off');
            for j = 1:size(vertices_xy, 1)
                plot3(ax, [vertices_bottom(j,1), vertices_top(j,1)], ...
                         [vertices_bottom(j,2), vertices_top(j,2)], ...
                         [vertices_bottom(j,3), vertices_top(j,3)], ...
                         'r-', 'LineWidth', 1, 'HandleVisibility', 'off');
            end
        elseif strcmp(zone.type, 'sphere')
            center = obstacles_lvl(i).center;
            r = zone.radius;
            [xSphere, ySphere, zSphere] = sphere(20);
            xSphere = xSphere * r + center(1);
            ySphere = ySphere * r + center(2);
            zSphere = zSphere * r + center(3);
            surf(ax, xSphere, ySphere, zSphere, ...
                'FaceColor', [1, 0.3, 0.3], 'EdgeColor', 'none', ...
                'FaceAlpha', 0.6, 'DisplayName', sprintf('Obstacle %d [Sphere]', zone.id));
            theta = linspace(0, 2*pi, 50);
            xCircle = r * cos(theta) + center(1);
            yCircle = r * sin(theta) + center(2);
            zCircle = ones(size(theta)) * center(3);
            plot3(ax, xCircle, yCircle, zCircle, 'r-', 'LineWidth', 1.5, 'HandleVisibility', 'off');
            xCircle = r * cos(theta) + center(1);
            yCircle = ones(size(theta)) * center(2);
            zCircle = r * sin(theta) + center(3);
            plot3(ax, xCircle, yCircle, zCircle, 'r-', 'LineWidth', 1.5, 'HandleVisibility', 'off');
            xCircle = ones(size(theta)) * center(1);
            yCircle = r * cos(theta) + center(2);
            zCircle = r * sin(theta) + center(3);
            plot3(ax, xCircle, yCircle, zCircle, 'r-', 'LineWidth', 1.5, 'HandleVisibility', 'off');
        end
    end

    xlabel(ax, 'X (m)'); ylabel(ax, 'Y (m)'); zlabel(ax, 'Z (m)');
    xlim(ax, workspace.xRange); ylim(ax, workspace.yRange); zlim(ax, workspace.zRange);
    title(ax, sprintf('Section 5: Workspace & Obstacles (%s, N=%d)', level_name, nObs));

    scatter3(ax, nominalStartState(1), nominalStartState(2), nominalStartState(3), ...
        120, 'g', 'filled', 'MarkerEdgeColor', 'k', 'DisplayName', 'Nominal Start');
    scatter3(ax, nominalGoalState(1), nominalGoalState(2), nominalGoalState(3), ...
        120, 'r', 'filled', 'MarkerEdgeColor', 'k', 'DisplayName', 'Nominal Goal');

    vStart = nominalStartState(4:6);
    if norm(vStart) > 1e-6
        dirStart = vStart / norm(vStart);
        quiver3(ax, nominalStartState(1), nominalStartState(2), nominalStartState(3), ...
            dirStart(1)*arrowLen, dirStart(2)*arrowLen, dirStart(3)*arrowLen, ...
            0, 'Color', 'g', 'LineWidth', 1.8, 'MaxHeadSize', 0.3, ...
            'DisplayName', 'Start Velocity');
    end
    vGoal = nominalGoalState(4:6);
    if norm(vGoal) > 1e-6
        dirGoal = vGoal / norm(vGoal);
        quiver3(ax, nominalGoalState(1), nominalGoalState(2), nominalGoalState(3), ...
            dirGoal(1)*arrowLen, dirGoal(2)*arrowLen, dirGoal(3)*arrowLen, ...
            0, 'Color', 'r', 'LineWidth', 1.8, 'MaxHeadSize', 0.3, ...
            'DisplayName', 'Goal Velocity');
    end

    legend(ax, 'Location', 'best');
    fprintf('  ✓ Figure for %s: %d obstacles\n', level_name, nObs);
end

fprintf('  ✓ Workspace and obstacles visualization completed (3 figures)\n\n');

%% ================= [6] 测试用例（动态约束 + 10×10 网格）=================
fprintf('[6] Test Case Generation and Endpoint State Selection\n');

% 对应论文 5.2.1：无障碍环境下系统性端点网格，用于 Step2 动态可行性批量验证。

% --- [6.1] 动态约束初值（供本节生成 test_cases；第 [8] 节再写回 constraints 并保存）---
fprintf('  [6.1] Pre-configuring dynamic constraints for test case generation...\n');

% 约束阈值
g = 9.81;  % 重力加速度 (m/s²)
constraints = struct();
constraints.vMin = dynamicsModel.vMin;                    % 最小速度 (m/s)
constraints.vMax = dynamicsModel.vMax;                    % 最大速度 (m/s)
constraints.aMax = g * dynamicsModel.nYMax;               % 最大加速度 (m/s²)，基于法向过载约束
constraints.nMax = max(dynamicsModel.nYMax, dynamicsModel.nZMax);  % 最大过载 (g)
constraints.posTol = 1.0;                                 % 位置容差 (m)
constraints.velTol = 1.0;                                 % 速度容差 (m/s)

% Stage-3 分量速度/加速度约束（用于 Section 5 的 Figure 5/6 可视化与后续检查）
constraints.stage3 = struct();

% 速度分量约束（航迹坐标系）
constraints.stage3.v_f_min = constraints.vMin;            % v_{x_f,min}（前向/切向最小）
constraints.stage3.v_f_max = constraints.vMax;            % v_{x_f,max}（前向/切向最大）
constraints.stage3.v_h_max = (4/3) * constraints.vMax;    % v_{y_f,max}（水平面速度幅值上限）
constraints.stage3.v_v_min = (-1/2) * constraints.vMax;   % v_{z_f,min}（允许下滑）
constraints.stage3.v_v_max = (1/3) * constraints.vMax;    % v_{z_f,max}

% 加速度分量约束（航迹坐标系）
constraints.stage3.a_f_max = 0.8 * g;                   % a_{x_f,max}
constraints.stage3.a_h_max = g * dynamicsModel.nYMax;  % a_{y_f,max}
constraints.stage3.a_v_max = g * dynamicsModel.nZMax;  % a_{z_f,max}

fprintf('    ✓ Dynamic constraints pre-configured (see [8] for saved constraints)\n');

% 速度范围
vMin = constraints.vMin;
vMax = constraints.vMax;

% --- [6.2] 10×10 起终点组合（无障碍环境）---
% 生成10×10网格测试用例（无障碍环境）
% 专注于动态可行性验证
test_cases_configs = struct();
selected_level = 'no_obstacles';

fprintf('  Generating 10×10 systematic test grid for obstacle-free environment...\n');

% 定义10个起点状态
% 起点位置分布：X: 0~200, Y: 800~1000, Z: 100~300
start_states = struct();
start_x_range = [50, 200];
start_y_range = [800, 950];
start_z_range = [100, 300];

for i = 1:10
    % 在指定范围内均匀分布起点位置
    x_pos = start_x_range(1) + (i-1) * diff(start_x_range) / 9;
    % Y方向：3行分布
    y_row = mod(i-1, 3);
    y_pos = start_y_range(1) + y_row * diff(start_y_range) / 2;
    % Z方向：4层分布
    z_layer = floor((i-1) / 3);
    z_pos = start_z_range(1) + z_layer * diff(start_z_range) / 3;

    % 为每个起点分配不同的速度方向和大小
    % 速度方向大致指向终点区域（右上后方向）
    speed_options = linspace(vMin, vMax, 10);
    v_mag = speed_options(i);
    
    % 速度方向：从起点区域指向终点区域
    dir_to_goal = [800 - x_pos, 100 - y_pos, 800 - z_pos];  % 大致方向
    dir_to_goal = dir_to_goal / max(norm(dir_to_goal), 1e-6);
    
    % 添加一些变化，但保持大致方向
    angle_variation = (i-1) * pi / 20;  % 小角度变化
    v_x = v_mag * (dir_to_goal(1) * cos(angle_variation) - dir_to_goal(2) * sin(angle_variation));
    v_y = v_mag * (dir_to_goal(1) * sin(angle_variation) + dir_to_goal(2) * cos(angle_variation));
    v_z = v_mag * dir_to_goal(3) * (0.8 + 0.4 * (i-1) / 9);  % 垂直分量有变化

    start_states(i).pos = [x_pos, y_pos, z_pos];
    start_states(i).vel = [v_x, v_y, v_z];
end

% 定义10个终点状态
% 终点位置分布：X: 800~1000, Y: 0~200, Z: 700~900
goal_states = struct();
goal_x_range = [800, 950];
goal_y_range = [50, 200];
goal_z_range = [700, 900];

for i = 1:10
    % 在指定范围内均匀分布终点位置
    x_pos = goal_x_range(1) + (i-1) * diff(goal_x_range) / 9;
    % Y方向：3行分布
    y_row = mod(i-1, 3);
    y_pos = goal_y_range(1) + y_row * diff(goal_y_range) / 2;
    % Z方向：4层分布
    z_layer = floor((i-1) / 3);
    z_pos = goal_z_range(1) + z_layer * diff(goal_z_range) / 3;

    % 为每个终点分配不同的速度方向和大小
    speed_options = linspace(vMin, vMax, 10);
    v_mag = speed_options(i);
    
    % 速度方向：从起点区域指向终点区域（与起点方向一致）
    dir_from_start = [x_pos - 100, y_pos - 900, z_pos - 200];  % 大致方向
    dir_from_start = dir_from_start / max(norm(dir_from_start), 1e-6);
    
    % 添加一些变化，但保持大致方向
    angle_variation = (i-1) * pi / 20;  % 小角度变化
    v_x = v_mag * (dir_from_start(1) * cos(angle_variation) - dir_from_start(2) * sin(angle_variation));
    v_y = v_mag * (dir_from_start(1) * sin(angle_variation) + dir_from_start(2) * cos(angle_variation));
    v_z = v_mag * dir_from_start(3) * (0.8 + 0.4 * (i-1) / 9);  % 垂直分量有变化

    goal_states(i).pos = [x_pos, y_pos, z_pos];
    goal_states(i).vel = [v_x, v_y, v_z];
end

% 生成10×10网格的所有组合
test_cases = struct('startPos', {}, 'goalPos', {}, 'startVel', {}, 'goalVel', {}, ...
                   'category', {}, 'geometricComplexity', {}, 'startIdx', {}, 'goalIdx', {});

case_idx = 1;
for start_idx = 1:10
    for goal_idx = 1:10
        tc.startPos = start_states(start_idx).pos;
        tc.goalPos = goal_states(goal_idx).pos;
        tc.startVel = start_states(start_idx).vel;
        tc.goalVel = goal_states(goal_idx).vel;
        tc.category = 'systematic_grid';
        tc.geometricComplexity = selected_level;
        tc.startIdx = start_idx;
        tc.goalIdx = goal_idx;

        test_cases(case_idx) = tc;
        case_idx = case_idx + 1;
    end
end

test_cases_configs.(selected_level) = test_cases;

fprintf('    ✓ Generated 10×10 systematic test grid (%d test cases)\n', numel(test_cases));
fprintf('    Start states: %d distinct configurations\n', numel(start_states));
fprintf('    Goal states: %d distinct configurations\n', numel(goal_states));
fprintf('\n');

% 定义测试用例类别（系统性网格）
reachability_categories = struct();
reachability_categories.systematic_grid = struct('name', '10×10 Systematic Grid', 'count', 100);

%% ================= [7] 标称起终点（保存用）=================
fprintf('[7] Nominal start/goal state configuration\n');

% 须与第 [5] 节图中 nominalStartState / nominalGoalState 完全一致，避免“图与 mat 两套数”。
nominalStartState = [ ...
    200, 900, 200, ...   % 位置 (m)
    40,  -40,  10  ...    % 速度向量 (m/s)
];

nominalGoalState = [ ...
    1900, 200, 600, ...   % 位置 (m)
    60,  -60, -10  ...    % 速度向量 (m/s)
];

fprintf('  ✓ Nominal states configured for demonstration:\n');
fprintf('    Start: pos [%.1f, %.1f, %.1f] m, vel [%.1f, %.1f, %.1f] m/s\n', ...
    nominalStartState(1:3), nominalStartState(4:6));
fprintf('    Goal : pos [%.1f, %.1f, %.1f] m, vel [%.1f, %.1f, %.1f] m/s\n', ...
    nominalGoalState(1:3), nominalGoalState(4:6));
fprintf('\n');

%% ================= [8] 动力学约束（保存用）=================
fprintf('[8] Dynamic Constraints Detailed Configuration\n');

% 在 [6.1] 已创建的 constraints 上补充 details，形成完整保存结构。
% 约束检查的详细阈值（添加到已有的 constraints 结构体中）
constraints.details = struct();
constraints.details.vMin = constraints.vMin;
constraints.details.vMax = constraints.vMax;
constraints.details.aMax = constraints.aMax;
constraints.details.nYMax = dynamicsModel.nYMax;
constraints.details.nZMax = dynamicsModel.nZMax;
constraints.details.nMax = constraints.nMax;
constraints.details.maxClimbRate = dynamicsModel.maxClimbRate;
constraints.details.minTurnRadius = dynamicsModel.minTurnRadius;
constraints.details.maxCurvature = dynamicsModel.maxCurvature;
constraints.details.maxSlope = dynamicsModel.maxSlope;
constraints.details.posTol = constraints.posTol;
constraints.details.velTol = constraints.velTol;

fprintf('  ✓ Dynamic constraints detailed configuration completed\n');
fprintf('    Velocity: [%.1f, %.1f] m/s\n', constraints.vMin, constraints.vMax);
fprintf('    Acceleration: max %.2f m/s²\n', constraints.aMax);
fprintf('    Overload: max %.2f g (nY=%.2f, nZ=%.2f)\n', ...
    constraints.nMax, constraints.details.nYMax, constraints.details.nZMax);
fprintf('    Climb rate: max %.1f m/s\n', constraints.details.maxClimbRate);
fprintf('    Turn radius: min %.1f m\n', constraints.details.minTurnRadius);
fprintf('    Tolerance: pos=%.1f m, vel=%.1f m/s\n', constraints.posTol, constraints.velTol);
fprintf('\n');

%% ================= [9] 择优函数 =================
fprintf('[9] Selection Functional Configuration\n');

% 择优函数（代价函数）的权重和参数
selectionFunctional = struct();

% 代价函数：S(ξ) = λ_M ∫ M(ξ(t)) dt + λ_E ∫ E(ξ(t), u(t)) dt + λ_T ⋅ T
% 其中：
%   M(ξ(t)) = - Σ_i log(1 - |c_i(ξ(t))| / C_i,max)  (机动性裕度)
%   E(ξ, u) = a(t)² + ω(t)²  (能量消耗)
%   T 为总时间

selectionFunctional.weights = struct();
selectionFunctional.weights.lambda_M = 1.0;   % 机动性裕度权重
selectionFunctional.weights.lambda_E = 1.0;   % 能量消耗权重
selectionFunctional.weights.lambda_T = 1.0;   % 时间权重

% 几何路径选择的简化代价（用于初始引导形态选择）
selectionFunctional.geometricCost = struct();
selectionFunctional.geometricCost.usePathLength = true;      % 使用路径长度作为代价
selectionFunctional.geometricCost.useCurvature = false;      % 是否考虑曲率
selectionFunctional.geometricCost.useSlope = false;          % 是否考虑坡度

% 全局路径选择的代价函数（用于3.6节）
selectionFunctional.globalCost = struct();
selectionFunctional.globalCost.lambda_g = 1.0;   % g(n)：已走路径长度权重
selectionFunctional.globalCost.lambda_h = 1.0;   % h(n)：到目标的直线距离权重

% scaleT 候选值（用于生成几何族）
selectionFunctional.scaleFactors = [0.5, 0.75, 1.0, 1.25, 1.5];

fprintf('  ✓ Selection functional configured:\n');
fprintf('    Cost function weights:\n');
fprintf('      λ_M (maneuverability margin): %.2f\n', selectionFunctional.weights.lambda_M);
fprintf('      λ_E (energy consumption): %.2f\n', selectionFunctional.weights.lambda_E);
fprintf('      λ_T (time): %.2f\n', selectionFunctional.weights.lambda_T);
fprintf('    Geometric cost: path length=%d, curvature=%d, slope=%d\n', ...
    selectionFunctional.geometricCost.usePathLength, ...
    selectionFunctional.geometricCost.useCurvature, ...
    selectionFunctional.geometricCost.useSlope);
fprintf('    Global cost: λ_g=%.2f, λ_h=%.2f\n', ...
    selectionFunctional.globalCost.lambda_g, selectionFunctional.globalCost.lambda_h);
fprintf('    ScaleT factors: [%s]\n', num2str(selectionFunctional.scaleFactors));
fprintf('\n');

%% ================= [10] 碰撞检测器 =================
fprintf('[10] Collision Detector Configuration\n');

collisionDetector = struct();
collisionDetector.lookAheadDistance = 180;        % 前视距离 L (m)
collisionDetector.fovH = 25 * pi/180;             % 水平视场半角 (rad)
collisionDetector.fovV = 20 * pi/180;             % 垂直视场半角 (rad)
collisionDetector.numRadial = 30;                 % 径向层数
collisionDetector.numAngularH = 30;               % 水平方向角度采样数
collisionDetector.numAngularV = 30;               % 垂直方向角度采样数
collisionDetector.voxelSize = 5;                  % 网格单元大小 (m)
collisionDetector.useVoxelGrid = true;            % 是否使用网格系统
collisionDetector.sampleStepForP0 = 20.0;        % P0点采样步长 (m)

fprintf('  ✓ Collision detector configured:\n');
fprintf('    Look-ahead distance: %.1f m\n', collisionDetector.lookAheadDistance);
fprintf('    FOV: horizontal=%.1f°, vertical=%.1f°\n', ...
    collisionDetector.fovH*180/pi, collisionDetector.fovV*180/pi);
fprintf('    Sampling: radial=%d, angular H=%d, angular V=%d\n', ...
    collisionDetector.numRadial, collisionDetector.numAngularH, collisionDetector.numAngularV);
fprintf('    Voxel grid: size=%.1f m, enabled=%d\n', ...
    collisionDetector.voxelSize, collisionDetector.useVoxelGrid);
fprintf('    P0 sampling step: %.1f m\n', collisionDetector.sampleStepForP0);
fprintf('\n');

%% ================= [11] 重构策略与几何冲突主循环（单一来源）=================
fprintf('[11] Reconstruction Strategy & Geometric Conflict (orchestrator bundle)\n');

% 主循环参数：与 GMPGeometricConflictOrchestrator.run(opts) 对齐，此处为唯一修改入口
loopMaxIterations     = 10;   % 外层迭代上限（碰撞扫描–重构循环）
loopMaxBacktrackDepth = 4;    % 回溯深度 k=0..K
loopPauseAfterCollision = 0.3;  % 碰撞帧可视化后暂停 (s)
loopPauseAfterRecon    = 0.5;  % 重构帧可视化后暂停 (s)

reconstructionStrategy = struct();
reconstructionStrategy.safetyDistanceXY = 30;     % 水平安全距离 (m)
% 控制点选点评分（与 GMPReconstructionStrategy.defaultControlPointScoreWeights 一致，可只改需要项）
reconstructionStrategy.controlPointScore = struct( ...
    'weightClearance', 0.54, ...      % 清障
    'weightGoal', 0.16, ...           % 目标推进
    'weightTurn', 0.12, ...           % 转弯平滑
    'turnInFraction', 0.6, ...        % 转弯项中 turnIn 占比
    'weightPath', 0.06, ...           % 与当前路径接近
    'weightForward', 0.04, ...        % 前向性
    'weightLevelFlightZ', 0.5, ...    % 平飞同高（0 关闭）
    'sideChangePenalty', 0.20, ...    % 换侧惩罚
    'forwardFilterThreshold', -0.35); % 回头点筛选阈值
reconstructionStrategy.maxIterations = loopMaxIterations;
reconstructionStrategy.maxBacktrackDepth = loopMaxBacktrackDepth;

% 与编排器 opts 一致，供 Step3 等直接读取；backtrackStepM 默认与 P0 扫描步长一致
geometricConflict = struct();
geometricConflict.maxIterations = loopMaxIterations;
geometricConflict.maxBacktrackDepth = loopMaxBacktrackDepth;
geometricConflict.backtrackStepM = collisionDetector.sampleStepForP0;
geometricConflict.pauseAfterCollisionDetect = loopPauseAfterCollision;
geometricConflict.pauseAfterReconstruction = loopPauseAfterRecon;

fprintf('  ✓ Reconstruction strategy configured:\n');
fprintf('    Safety distance (XY): %.1f m\n', reconstructionStrategy.safetyDistanceXY);
fprintf('    Control-point score weights: clearance=%.2f goal=%.2f turn=%.2f path=%.2f fwd=%.2f zFlat=%.2f sidePen=%.2f\n', ...
    reconstructionStrategy.controlPointScore.weightClearance, ...
    reconstructionStrategy.controlPointScore.weightGoal, ...
    reconstructionStrategy.controlPointScore.weightTurn, ...
    reconstructionStrategy.controlPointScore.weightPath, ...
    reconstructionStrategy.controlPointScore.weightForward, ...
    reconstructionStrategy.controlPointScore.weightLevelFlightZ, ...
    reconstructionStrategy.controlPointScore.sideChangePenalty);
fprintf('    Loop: maxIterations=%d, maxBacktrackDepth=%d (also saved under geometricConflict)\n', ...
    loopMaxIterations, loopMaxBacktrackDepth);
fprintf('  ✓ geometricConflict (orchestrator): backtrackStepM=%.1f m (same as sampleStepForP0)\n', ...
    geometricConflict.backtrackStepM);
fprintf('\n');


%% ================= [12] 保存 PaperSec5_Step1_ExperimentSetup.mat =================
fprintf('[12] Saving Configuration\n');

saveFile = fullfile(thisDir, 'PaperSec5_Step1_ExperimentSetup.mat');

% 将所有设置保存到结构体
section5_setup = struct();
section5_setup.dynamicsModel = dynamicsModel;
section5_setup.pathSampling = pathSampling;
section5_setup.workspace = workspace;

% 保留 [4] 节中的 level1/level2/level3，并补充无障档位 no_obstacles（供 Step2）
if ~isfield(obstacle_configs, 'level1') || ~isfield(obstacle_configs, 'level2') || ~isfield(obstacle_configs, 'level3')
    error('obstacle_configs must contain level1/level2/level3 from section [4].');
end
obstacle_configs.no_obstacles = struct('center', {}, 'size', {}, 'type', {}, 'id', {});
obstacle_zones_configs.no_obstacles = struct('vertices', {}, 'zMin', {}, 'zMax', {}, 'id', {}, 'type', {}, 'radius', {});

section5_setup.obstacle_configs = obstacle_configs;
section5_setup.obstacle_zones_configs = obstacle_zones_configs;
section5_setup.test_cases_configs = test_cases_configs;
section5_setup.reachability_categories = reachability_categories;
section5_setup.nominalStartState = nominalStartState;
section5_setup.nominalGoalState  = nominalGoalState;
section5_setup.constraints = constraints;
section5_setup.selectionFunctional = selectionFunctional;
section5_setup.collisionDetector = collisionDetector;
section5_setup.reconstructionStrategy = reconstructionStrategy;
section5_setup.geometricConflict = geometricConflict;

% 保存到文件
save(saveFile, 'section5_setup', '-v7.3');

fprintf('  ✓ Configuration saved to: %s\n', saveFile);
fprintf('    Fields saved:\n');
fprintf('      - dynamicsModel\n');
fprintf('      - pathSampling (stepSize_m for GMPPlanner arc-length discretization)\n');
fprintf('      - workspace\n');
fprintf('      - obstacle_configs (no_obstacles + level1/level2/level3)\n');
fprintf('      - obstacle_zones_configs (no_obstacles + level1/level2/level3)\n');
fprintf('      - test_cases_configs (%d systematic cases for %s)\n', numel(test_cases), selected_level);
fprintf('      - reachability_categories\n');
fprintf('      - nominalStartState, nominalGoalState\n');
fprintf('      - constraints\n');
fprintf('      - selectionFunctional\n');
fprintf('      - collisionDetector\n');
fprintf('      - reconstructionStrategy\n');
fprintf('      - geometricConflict (maxIterations / maxBacktrackDepth / backtrackStepM / pauses)\n');
fprintf('\n');

%% ================= 完成 =================
% 对应章节 [1]～[12] 已全部执行；后续步骤请加载 PaperSec5_Step1_ExperimentSetup.mat。
fprintf('========================================\n');
fprintf('Step 1 Setup Complete!\n');
fprintf('========================================\n');
fprintf('\n');
fprintf('Next steps:\n');
fprintf('  1. Run PaperSec5_Step2_DynamicFeasibilityValidation.m to execute validation tests\n');
fprintf('  2. Use the saved PaperSec5_Step1_ExperimentSetup.mat file for all subsequent steps\n');
fprintf('\n');

%% ================= 本地函数：障碍物与工作空间 =================
function C = section5_uniformLatticeCenters(workspace, N, marginVec, zSpan)
    % 在 workspace 内按格点均匀取 N 个中心；marginVec=[mx,my,mz] 为各轴离边界的半宽裕量（通常取该档 max(size/2) 或 max(r)）。
    % zSpan 可选 [a,b]∈[0,1]：在 z 方向可行区间 [z0+zm, z1-zm] 上再取子区间（用于球体与长方体错层）。
    if nargin < 4 || isempty(zSpan)
        zSpan = [0, 1];
    end
    xr = workspace.xRange(:)';
    yr = workspace.yRange(:)';
    zr = workspace.zRange(:)';
    mx = marginVec(1);
    my = marginVec(2);
    mz = marginVec(3);
    xa = xr(1) + mx;
    xb = xr(2) - mx;
    ya = yr(1) + my;
    yb = yr(2) - my;
    za0 = zr(1) + mz;
    zb0 = zr(2) - mz;
    za = za0 + zSpan(1) * (zb0 - za0);
    zb = za0 + zSpan(2) * (zb0 - za0);
    if xa >= xb || ya >= yb || za >= zb
        error('section5_uniformLatticeCenters: inner range empty (margins or zSpan too large)');
    end
    if N <= 0
        C = zeros(0, 3);
        return;
    end
    if N == 1
        C = [(xa + xb) / 2, (ya + yb) / 2, (za + zb) / 2];
        return;
    end
    if N <= 6
        gx = N;
        gy = 1;
        gz = 1;
    elseif N <= 24
        gx = ceil(sqrt(N));
        gy = ceil(N / gx);
        gz = 1;
        while gx * gy < N
            gy = gy + 1;
        end
    else
        gx = max(2, round(N^(1 / 3)));
        gy = max(2, round((N / gx)^0.5));
        gz = ceil(N / (gx * gy));
        while gx * gy * gz < N
            gz = gz + 1;
        end
    end
    C = zeros(N, 3);
    k = 0;
    done = false;
    for iz = 1:gz
        for iy = 1:gy
            for ix = 1:gx
                k = k + 1;
                if k > N
                    done = true;
                    break;
                end
                tx = (ix - 0.5) / gx;
                ty = (iy - 0.5) / gy;
                tz = (iz - 0.5) / gz;
                C(k, 1) = xa + tx * (xb - xa);
                C(k, 2) = ya + ty * (yb - ya);
                C(k, 3) = za + tz * (zb - za);
            end
            if done
                break;
            end
        end
        if done
            break;
        end
    end
end

function obstacles = clampObstaclesToWorkspace(obstacles, workspace)
    xr = workspace.xRange(:)';
    yr = workspace.yRange(:)';
    zr = workspace.zRange(:)';
    for i = 1:numel(obstacles)
        obstacles(i) = clampOneObstacleToWorkspace_(obstacles(i), xr, yr, zr);
    end
end

function obs = clampOneObstacleToWorkspace_(obs, xr, yr, zr)
    if ~isfield(obs, 'type') || isempty(obs.type)
        return;
    end
    if strcmpi(obs.type, 'box')
        if ~isfield(obs, 'size') || ~isfield(obs, 'center')
            return;
        end
        sz = obs.size(:)';
        if numel(sz) < 3 || any(~isfinite(sz)) || any(sz <= 0)
            return;
        end
        span = [diff(xr), diff(yr), diff(zr)];
        for k = 1:3
            if sz(k) > span(k) * (1 - 1e-9)
                sz(k) = max(span(k) * (1 - 1e-6), 1e-3);
            end
        end
        obs.size = sz;
        h = sz / 2;
        c = obs.center(:)';
        c(1) = min(max(c(1), xr(1) + h(1)), xr(2) - h(1));
        c(2) = min(max(c(2), yr(1) + h(2)), yr(2) - h(2));
        c(3) = min(max(c(3), zr(1) + h(3)), zr(2) - h(3));
        obs.center = c;
    elseif strcmpi(obs.type, 'sphere')
        if ~isfield(obs, 'radius') || ~isfield(obs, 'center')
            return;
        end
        r = obs.radius;
        if ~isscalar(r) || ~isfinite(r) || r <= 0
            return;
        end
        rMax = min([diff(xr), diff(yr), diff(zr)]) / 2;
        if r > rMax * (1 - 1e-9)
            r = max(rMax * (1 - 1e-6), 1e-3);
        end
        obs.radius = r;
        c = obs.center(:)';
        c(1) = min(max(c(1), xr(1) + r), xr(2) - r);
        c(2) = min(max(c(2), yr(1) + r), yr(2) - r);
        c(3) = min(max(c(3), zr(1) + r), zr(2) - r);
        obs.center = c;
    end
end

%% ================= 本地函数：端点状态生成 =================
% generateEndpointStatePair — 按可达性类别随机生成端点对（供扩展实验使用，主流程可不调用）。
function tc = generateEndpointStatePair(workspace, vMin, vMax, category)
    % 根据可达性类别生成合适的端点状态对

    % 工作空间范围
    xRange = workspace.xRange;
    yRange = workspace.yRange;
    zRange = workspace.zRange;

    tc = struct();

    % 默认速度设置（确保所有case都有定义）
    startVelMag = vMin + rand() * (vMax - vMin);
    goalVelMag = vMin + rand() * (vMax - vMin);

    switch category
        case 'easy'
            % 容易可达：相似速度和方向，适中距离
            % 起点在左上区域，终点在右下区域
            startX = xRange(1) + 0.1 * diff(xRange) + rand() * 0.3 * diff(xRange);
            startY = yRange(2) - 0.3 * diff(yRange) - rand() * 0.3 * diff(yRange);
            startZ = zRange(1) + 0.2 * diff(zRange) + rand() * 0.4 * diff(zRange);

            goalX = xRange(2) - 0.3 * diff(xRange) - rand() * 0.3 * diff(xRange);
            goalY = yRange(1) + 0.1 * diff(yRange) + rand() * 0.3 * diff(yRange);
            goalZ = zRange(1) + 0.3 * diff(zRange) + rand() * 0.4 * diff(zRange);

            % 相似速度方向（大致向右下），使用较低的速度
            startVelMag = vMin + rand() * (vMax - vMin) * 0.6;
            goalVelMag = vMin + rand() * (vMax - vMin) * 0.6;
            startVelDir = [0.6, -0.4, 0.2] + 0.2 * (rand(1,3) - 0.5);
            goalVelDir = [0.6, -0.4, -0.1] + 0.2 * (rand(1,3) - 0.5);

        case 'moderate'
            % 中等可达：中等速度差异，中等距离
            startX = xRange(1) + rand() * 0.4 * diff(xRange);
            startY = yRange(1) + rand() * 0.4 * diff(yRange);
            startZ = zRange(1) + rand() * 0.6 * diff(zRange);

            goalX = xRange(1) + 0.6 * diff(xRange) + rand() * 0.4 * diff(xRange);
            goalY = yRange(1) + 0.6 * diff(yRange) + rand() * 0.4 * diff(yRange);
            goalZ = zRange(1) + rand() * 0.6 * diff(zRange);

            % 中等速度差异（已在开头设置了默认值，这里可以保持或微调）
            startVelDir = randn(1,3); startVelDir = startVelDir / norm(startVelDir);
            goalVelDir = randn(1,3); goalVelDir = goalVelDir / norm(goalVelDir);

        case 'challenging'
            % 具有挑战性：大的速度差异，对立方向，大距离
            startX = xRange(1) + rand() * 0.2 * diff(xRange);
            startY = yRange(1) + rand() * 0.2 * diff(yRange);
            startZ = zRange(1) + rand() * 0.8 * diff(zRange);

            goalX = xRange(2) - rand() * 0.2 * diff(xRange);
            goalY = yRange(2) - rand() * 0.2 * diff(yRange);
            goalZ = zRange(2) - rand() * 0.2 * diff(zRange);

            % 大的速度差异（已在开头设置了默认值）
            % 可能对立的方向
            if rand() > 0.5
                startVelDir = [-1, 1, 0] + 0.3 * (rand(1,3) - 0.5);
                goalVelDir = [1, -1, 0] + 0.3 * (rand(1,3) - 0.5);
            else
                startVelDir = randn(1,3);
                goalVelDir = -startVelDir + 0.5 * (rand(1,3) - 0.5);
            end
    end

    % 归一化速度方向
    startVelDir = startVelDir / norm(startVelDir);
    goalVelDir = goalVelDir / norm(goalVelDir);

    tc.startPos = [startX, startY, startZ];
    tc.goalPos = [goalX, goalY, goalZ];
    tc.startVel = startVelDir * startVelMag;
    tc.goalVel = goalVelDir * goalVelMag;
end

