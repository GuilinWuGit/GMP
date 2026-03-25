function drawFigure1_Parameters(path_initial, collisionInfo, controlPoint, ...
    xStart, xGoal, startPos, goalPos, currentState, firstCollisionIdx, backtrackDepths, ...
    workspaceX, workspaceY, workspaceZ, figureWidth, figureHeight, obstacle_zones, ...
    forwardStep, pathLengths, currentArcLength)
% 图1：参数说明与固定/可变参数
% forwardStep: 前进步长（米）
% pathLengths: 路径的累积弧长数组
% currentArcLength: 当前点在路径上的弧长位置
% 回溯是从当前点（碰撞点）开始，沿着初始路径往前回溯k步

figure('Name', '3.6 Figure 1: Parameters Affecting Reconstruction', ...
    'NumberTitle', 'off', 'Position', [100, 100, figureWidth, figureHeight]);
hold on; grid on; axis equal; view(3);

% 绘制障碍物（半透明）
if nargin >= 16 && ~isempty(obstacle_zones)
    drawObstacles(obstacle_zones, 0.3);
end

% 绘制初始引导形态（虚线）
plot3(path_initial(:,1), path_initial(:,2), path_initial(:,3), ...
    'LineStyle', '--', 'LineWidth', 2.0, 'Color', [0.4, 0.6, 0.9], ...
    'DisplayName', 'Initial Guided Morphology');

% 绘制起点（绿色圆，固定参数）
scatter3(startPos(1), startPos(2), startPos(3), 150, [0.0, 0.8, 0.0], 'filled', ...
    'Marker', 'o', 'MarkerEdgeColor', [0.0, 0.6, 0.0], ...
    'DisplayName', 'Start State \xi_{start} (Fixed)');

% 绘制当前点（碰撞点，紫色方块）- 这是回溯的起点（k=0）
currentPos = currentState(1:3);
scatter3(currentPos(1), currentPos(2), currentPos(3), 200, [0.8, 0.2, 0.8], 'filled', ...
    'Marker', 's', 'MarkerEdgeColor', [0.6, 0.1, 0.6], ...
    'DisplayName', 'Current State \xi_0 (Backtrack Start, k=0)');

% 绘制碰撞点（红色五角星，与当前点位置相同或接近）
hitPoint = collisionInfo.hitPoint;
if norm(currentPos - hitPoint) > 1e-3
    scatter3(hitPoint(1), hitPoint(2), hitPoint(3), 200, [1.0, 0.0, 0.0], 'filled', ...
        'Marker', 'p', 'MarkerEdgeColor', [0.6, 0.0, 0.0], ...
        'DisplayName', 'Collision Point P_{hit}');
end

% 绘制控制点（绿色五角星，固定参数）
scatter3(controlPoint.position(1), controlPoint.position(2), controlPoint.position(3), ...
    200, [0.0, 0.8, 0.0], 'filled', 'Marker', 'p', ...
    'MarkerEdgeColor', [0.0, 0.6, 0.0], ...
    'DisplayName', 'P_{ctrl} (Fixed)');

% 绘制目标点（红色圆，固定参数）
scatter3(goalPos(1), goalPos(2), goalPos(3), 150, [0.8, 0.0, 0.0], 'filled', ...
    'Marker', 'o', 'MarkerEdgeColor', [0.6, 0.0, 0.0], ...
    'DisplayName', 'Goal State \xi_{goal} (Fixed)');

% 标注回溯深度范围（从当前点往前回溯k步，按弧长）
% 显示所有回溯点 k=0, 1, 2, ..., m（每个k代表回溯forwardStep米）
colors_k = lines(length(backtrackDepths));
for i = 1:length(backtrackDepths)
    k = backtrackDepths(i);
    if k == 0
        % k=0就是当前点，已经绘制过了
        continue;
    end
    % 从当前点往前回溯 k * forwardStep 米（按弧长）
    targetArcLength = currentArcLength - k * forwardStep;
    if targetArcLength < 0
        % 超出路径范围的点（显示在起点位置，用不同标记）
        scatter3(startPos(1), startPos(2), startPos(3), ...
            80, colors_k(i, :), 'Marker', 'x', 'LineWidth', 2, ...
            'MarkerEdgeColor', colors_k(i, :) * 0.7, ...
            'DisplayName', sprintf('\\xi_k (k=%d, Out of Range)', k));
        continue;
    end

    % 找到路径上最接近目标弧长的点
    [~, pathIdx] = min(abs(pathLengths - targetArcLength));
    if pathIdx < 1
        pathIdx = 1;
    elseif pathIdx > size(path_initial, 1)
        pathIdx = size(path_initial, 1);
    end

    % 在路径范围内的点
    backtrackPos = path_initial(pathIdx, :);
    scatter3(backtrackPos(1), backtrackPos(2), backtrackPos(3), ...
        100, colors_k(i, :), 'filled', 'Marker', 's', ...
        'MarkerEdgeColor', colors_k(i, :) * 0.7, ...
        'DisplayName', sprintf('\\xi_k (k=%d, %.1f m back)', k, k * forwardStep));
end

xlim(workspaceX); ylim(workspaceY); zlim(workspaceZ);
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
title(sprintf(['Figure 1: Parameters Affecting Morphology Reconstruction\n', ...
    'Fixed: P_{ctrl}, T_{scale}, \\xi_{goal} | Variable: k (Backtrack %.1f m per step from \\xi_0)'], ...
    forwardStep));
legend('Location', 'best', 'FontSize', 9);
end


