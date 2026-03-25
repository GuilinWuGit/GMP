%% Visualize_CollisionDetection.m - 碰撞检测机制可视化脚本
% 专门用于可视化GMP规划器中的碰撞检测机制
% 展示：探测扇区、基线段、碰撞点、碰撞检测线等关键要素

clear; close all; clc; clear classes;

%% 1. 添加路径
AddPath_MissleFormation_OffLine;

%% 2. 设置测试场景
fprintf('=== 碰撞检测机制可视化 ===\n\n');

% 定义简单的测试场景
startPos = [600000, 200000, 12000];  % 起点
goalPos = [1800000, 900000, 0];       % 终点
startHeading = 0;                     % 起点航向（度）
goalHeading = 0;                      % 终点航向（度）

% 定义禁飞区（圆柱体）
zone = struct();
zone.type = 'cylinder';
zone.center = [1200000, 600000, 0];
zone.params.radius = 100000;
zone.params.zMin = 0;
zone.params.zMax = 20000;
zone.id = 1;  % 添加ID用于碰撞检测

noFlyZones = {zone};

% 安全边界
safeMargin = 30000;

% 计算场景范围
xMin = min([startPos(1), goalPos(1), zone.center(1) - zone.params.radius * 1.5]) - 200000;
xMax = max([startPos(1), goalPos(1), zone.center(1) + zone.params.radius * 1.5]) + 200000;
yMin = min([startPos(2), goalPos(2), zone.center(2) - zone.params.radius * 1.5]) - 200000;
yMax = max([startPos(2), goalPos(2), zone.center(2) + zone.params.radius * 1.5]) + 200000;

fprintf('场景设置：\n');
fprintf('  起点: [%.1f, %.1f, %.1f] m\n', startPos(1), startPos(2), startPos(3));
fprintf('  终点: [%.1f, %.1f, %.1f] m\n', goalPos(1), goalPos(2), goalPos(3));
fprintf('  禁飞区: 圆柱体，中心 [%.1f, %.1f, %.1f] m，半径 %.1f m\n', ...
    zone.center(1), zone.center(2), zone.center(3), zone.params.radius);
fprintf('\n');

%% 3. 生成理想基线
fprintf('生成理想基线...\n');
baseline = [startPos; goalPos];
fprintf('基线生成完成（直线基线）\n\n');

%% 4. 创建GMP规划器
fprintf('创建GMP规划器...\n');

% 规划参数
stepSize = 80000;              % 步长
lookAheadDistance = 200000;    % 前视距离
fovH = deg2rad(15);            % 水平视场半角（±15°）
numRaysH = 61;                 % 水平射线数

gmpPlanner = GuidedMorphologicalPlanner_V2( ...
    'noFlyZones', noFlyZones, ...
    'minAltitude', 10, ...
    'maxAltitude', 30000, ...
    'safetyDistanceXY', safeMargin, ...
    'lookAheadDistance', lookAheadDistance, ...
    'fovH', fovH, ...
    'numRaysH', numRaysH, ...
    'stepSize', stepSize, ...
    'verbose', true);

fprintf('规划器创建完成\n\n');

%% 5. 初始化规划
fprintf('初始化规划...\n');

% 转换为状态向量格式 [x, y, z, phi, theta]
% phi: 偏航角（水平方向，弧度）
% theta: 俯仰角（从垂直向上测量，弧度）
startElevation = 0;  % 起点俯仰角（度）
goalElevation = 0;   % 终点俯仰角（度）

startState = [startPos, deg2rad(startHeading), pi/2 + deg2rad(startElevation)];
goalState = [goalPos, deg2rad(goalHeading), pi/2 + deg2rad(goalElevation)];

gmpPlanner.initialize(startState, goalState, baseline);

fprintf('规划初始化完成\n\n');

%% 6. 创建可视化窗口
fprintf('创建可视化窗口...\n');

fig = figure('Name', '碰撞检测机制可视化', 'Position', [100 100 1600 900]);
ax = axes('Parent', fig);
hold(ax, 'on');
grid(ax, 'on');
view(ax, 2);  % 2D视图（XY平面）
xlabel(ax, 'X (m)', 'FontSize', 12);
ylabel(ax, 'Y (m)', 'FontSize', 12);
title(ax, '碰撞检测机制可视化', 'FontSize', 14, 'FontWeight', 'bold');
axis(ax, 'equal');

% 设置坐标轴范围
xlim(ax, [xMin, xMax]);
ylim(ax, [yMin, yMax]);

%% 7. 绘制静态元素
fprintf('绘制静态场景...\n');

% 绘制禁飞区
color_cylinder = [0.7, 0, 0];
theta = linspace(0, 2*pi, 50);
x_circle = zone.center(1) + zone.params.radius * cos(theta);
y_circle = zone.center(2) + zone.params.radius * sin(theta);
fill(ax, x_circle, y_circle, ...
    color_cylinder, 'FaceAlpha', 0.3, 'EdgeColor', color_cylinder, 'LineWidth', 2, ...
    'DisplayName', '禁飞区');
text(ax, zone.center(1), zone.center(2), 'Obstacle', ...
    'FontSize', 14, 'FontWeight', 'bold', ...
    'Color', 'k', 'HorizontalAlignment', 'center');

% 绘制理想基线（虚线）
plot(ax, baseline(:, 1), baseline(:, 2), ...
    'k--', 'LineWidth', 2, 'DisplayName', '理想基线');

% 绘制起点和终点
plot(ax, startPos(1), startPos(2), ...
    'go', 'MarkerSize', 12, 'MarkerFaceColor', 'g', 'LineWidth', 2, ...
    'DisplayName', '起点');
plot(ax, goalPos(1), goalPos(2), ...
    'ro', 'MarkerSize', 12, 'MarkerFaceColor', 'r', 'LineWidth', 2, ...
    'DisplayName', '终点');

% 绘制起点和终点的方向箭头
arrowLength = (xMax - xMin) * 0.05;
startDirVec = [cosd(startHeading), sind(startHeading)];
goalDirVec = [cosd(goalHeading), sind(goalHeading)];
quiver(ax, startPos(1), startPos(2), ...
    startDirVec(1)*arrowLength, startDirVec(2)*arrowLength, ...
    0, 'Color', 'g', 'LineWidth', 2, 'MaxHeadSize', 0.4, 'AutoScale', 'off', ...
    'HandleVisibility', 'off');
quiver(ax, goalPos(1), goalPos(2), ...
    goalDirVec(1)*arrowLength, goalDirVec(2)*arrowLength, ...
    0, 'Color', 'r', 'LineWidth', 2, 'MaxHeadSize', 0.4, 'AutoScale', 'off', ...
    'HandleVisibility', 'off');

legend(ax, 'Location', 'best', 'FontSize', 10);

fprintf('静态场景绘制完成\n\n');

%% 8. 逐步执行规划并可视化碰撞检测过程
fprintf('开始逐步规划并可视化碰撞检测过程...\n\n');

% 存储路径点
allPathPoints = [startPos];
currentPosForViz = startPos;

% 最大步数
maxSteps = 50;

% 逐步规划
for step = 1:maxSteps
    fprintf('--- 步骤 %d ---\n', step);
    
    % 在调用update()之前，保存当前位置（用于可视化）
    if step == 1
        currentPosForViz = startPos;
    else
        if ~isempty(allPathPoints) && size(allPathPoints, 1) > 0
            currentPosForViz = allPathPoints(end, :);
        else
            currentPosForViz = startPos;
        end
    end
    
    % 执行规划步骤
    [nextPos, isComplete, status] = gmpPlanner.update();
    
    fprintf('  当前位置: [%.1f, %.1f, %.1f] m\n', ...
        currentPosForViz(1), currentPosForViz(2), currentPosForViz(3));
    fprintf('  状态: %s\n', status);
    
    % 清除之前的动态元素
    h_dynamic = findobj(ax, 'Tag', 'dynamic');
    if ~isempty(h_dynamic)
        delete(h_dynamic);
    end
    
    % ========== 按逻辑顺序绘制可视化元素 ==========
    
    % 1. 绘制引导基线（完整基线，2D视图）- 基础参考，最先绘制
    if ~isempty(gmpPlanner.state.baseline) && size(gmpPlanner.state.baseline, 1) > 1
        baseline_current = gmpPlanner.state.baseline;
        plot(ax, baseline_current(:, 1), baseline_current(:, 2), ...
            'g--', 'LineWidth', 2, 'Tag', 'dynamic', 'DisplayName', '引导基线');
    end
    
    % 2. 绘制基线段（从当前点沿基线方向前进前视距离）- 用于显示碰撞检测的基线段
    if ~isempty(gmpPlanner.state.baseline) && size(gmpPlanner.state.baseline, 1) >= 2 && ...
       ~isempty(currentPosForViz) && numel(currentPosForViz) >= 2
        baseline_current = gmpPlanner.state.baseline;
        % 找到当前点在基线上的位置
        dists = vecnorm(baseline_current - currentPosForViz, 2, 2);
        [~, idx] = min(dists);
        if idx >= size(baseline_current, 1)
            idx = size(baseline_current, 1) - 1;
        end
        % 计算基线方向
        p1 = baseline_current(idx, :);
        p2 = baseline_current(min(idx+1, size(baseline_current, 1)), :);
        baselineDir = p2 - p1;
        baselineLen = norm(baselineDir);
        if baselineLen > 1e-9
            baselineDir = baselineDir / baselineLen;
            baselineDir_xy = baselineDir(1:2);
            if norm(baselineDir_xy) > 1e-9
                baselineDir_xy = baselineDir_xy / norm(baselineDir_xy);
                % 计算基线段终点（前视距离处）
                baselineEnd_xy = currentPosForViz(1:2) + baselineDir_xy * lookAheadDistance;
                % 绘制基线段（用于碰撞检测的线段）
                plot(ax, [currentPosForViz(1), baselineEnd_xy(1)], ...
                    [currentPosForViz(2), baselineEnd_xy(2)], ...
                    'g-', 'LineWidth', 3, 'Tag', 'dynamic', ...
                    'DisplayName', '基线段（碰撞检测）');
            end
        end
    end
    
    % 3. 绘制完整的探测扇区（包括中心线段和弧线）- 基于当前点和方向
    if ~isempty(gmpPlanner.lastSector)
        sector = gmpPlanner.lastSector;
        
        % 绘制扇区边界线段（左右两条射线）
        plot(ax, [sector.center(1), sector.leftBoundary(1)], ...
            [sector.center(2), sector.leftBoundary(2)], ...
            'b-', 'LineWidth', 1, 'Tag', 'dynamic', 'HandleVisibility', 'off');
        plot(ax, [sector.center(1), sector.rightBoundary(1)], ...
            [sector.center(2), sector.rightBoundary(2)], ...
            'b-', 'LineWidth', 1, 'Tag', 'dynamic', 'HandleVisibility', 'off');
        
        % 绘制扇区弧线（前视距离处的圆弧）
        if ~isempty(sector.arcPoints) && size(sector.arcPoints, 1) > 1
            plot(ax, sector.arcPoints(:, 1), sector.arcPoints(:, 2), ...
                'b-', 'LineWidth', 1, 'Tag', 'dynamic', 'HandleVisibility', 'off');
        end
        
        % 绘制中心线段（从当前点到前视距离的中心方向）
        if ~isempty(sector.centerLine) && size(sector.centerLine, 1) >= 2
            plot(ax, sector.centerLine(:, 1), sector.centerLine(:, 2), ...
                'm-', 'LineWidth', 1.5, 'Tag', 'dynamic', 'DisplayName', '中心线（探测方向）');
        end
    end
    
    % 4. 绘制碰撞点（如果有）- 这是基线与禁飞区在探测扇区内的交点
    %    以及从当前点到碰撞点的连线
    if ~isempty(gmpPlanner.lastCollisionInfo) && isfield(gmpPlanner.lastCollisionInfo, 'hitPoint')
        collisionPoint = gmpPlanner.lastCollisionInfo.hitPoint;
        if ~isempty(collisionPoint) && numel(collisionPoint) >= 2
            fprintf('  ✓ 检测到碰撞！碰撞点: [%.1f, %.1f, %.1f] m\n', ...
                collisionPoint(1), collisionPoint(2), collisionPoint(3));
            fprintf('    禁飞区ID: %d\n', gmpPlanner.lastCollisionInfo.zoneId);
            
            % 从当前点到碰撞点绘制一条线（显示碰撞关系）- 先绘制线，再绘制点
            if ~isempty(currentPosForViz) && numel(currentPosForViz) >= 2
                plot(ax, [currentPosForViz(1), collisionPoint(1)], ...
                    [currentPosForViz(2), collisionPoint(2)], ...
                    'r--', 'LineWidth', 2.5, 'Tag', 'dynamic', ...
                    'DisplayName', '碰撞检测线');
            end
            
            % 绘制碰撞点（红色X标记）- 基线与禁飞区的交点
            plot(ax, collisionPoint(1), collisionPoint(2), ...
                'rx', 'MarkerSize', 20, 'LineWidth', 3, ...
                'Tag', 'dynamic', 'DisplayName', sprintf('碰撞点 (基线×禁飞区%d)', gmpPlanner.lastCollisionInfo.zoneId));
        end
    else
        fprintf('  - 未检测到碰撞\n');
    end
    
    % 5. 绘制已生成的路径节点（航点）- 历史路径，在后面绘制避免遮挡
    if size(allPathPoints, 1) > 1
        plot(ax, allPathPoints(:, 1), allPathPoints(:, 2), ...
            'ko', 'MarkerSize', 6, 'MarkerFaceColor', 'k', ...
            'Tag', 'dynamic', 'DisplayName', '航点');
    end
    
    % 6. 绘制当前点 - 最显眼，最后绘制
    if ~isempty(currentPosForViz) && numel(currentPosForViz) >= 2
        plot(ax, currentPosForViz(1), currentPosForViz(2), ...
            'mo', 'MarkerSize', 14, 'MarkerFaceColor', 'm', 'LineWidth', 2.5, ...
            'Tag', 'dynamic', 'DisplayName', '当前点');
    end
    
    % 更新标题
    title(ax, sprintf('碰撞检测机制可视化 (步骤 %d/%d, 状态: %s)', ...
        step, maxSteps, status), 'FontSize', 14, 'FontWeight', 'bold');
    
    % 刷新显示
    drawnow;
    
    % 检查是否完成
    if isComplete
        if strcmp(status, 'complete')
            fprintf('\n✓ 规划完成，总步数: %d\n', step);
        else
            fprintf('\n✗ 规划失败，状态: %s\n', status);
        end
        break;
    end
    
    % 添加路径点
    if ~isempty(nextPos)
        allPathPoints = [allPathPoints; nextPos];
    end
    
    % 短暂暂停，便于观察
    pause(0.5);
    
    fprintf('\n');
end

fprintf('\n=== 可视化完成 ===\n');
fprintf('最终路径点数: %d\n', size(allPathPoints, 1));

