function drawFigure2_CandidatePaths(path_initial, candidateStates, controlPoint, ...
    obstacle_zones, backtrackDepths, planner, xGoal, startPos, goalPos, ...
    workspaceX, workspaceY, workspaceZ, figureWidth, figureHeight, candidateScaleT)
% 图2：不同回溯深度的候选路径族
% 使用GMPPlanner为每个回溯点ξ_k生成引导形态
% candidateScaleT: 每个k对应的scaleT值

figure('Name', '3.6 Figure 2: Candidate Path Family', ...
    'NumberTitle', 'off', 'Position', [100 + figureWidth + 20, 100, figureWidth, figureHeight]);
hold on; grid on; axis equal; view(3);

% 绘制障碍物（半透明）
drawObstacles(obstacle_zones, 0.3);

% 绘制初始引导形态（虚线，作为参考）
plot3(path_initial(:,1), path_initial(:,2), path_initial(:,3), ...
    'LineStyle', '--', 'LineWidth', 1.5, 'Color', [0.6, 0.6, 0.6], ...
    'DisplayName', 'Initial Guided Morphology (Reference)');

% 为每个候选路径分配颜色
colors = lines(length(backtrackDepths));

% 构造控制点状态（位置 + 速度方向）
controlState = [controlPoint.position, controlPoint.direction * planner.cfg.vCruise];

% 为每个回溯点ξ_k生成引导形态
validPathCount = 0;
for idx = 1:length(backtrackDepths)
    k = backtrackDepths(idx);
    if isempty(candidateStates{idx})
        continue;
    end

    xi_k = candidateStates{idx};

    % 生成Segment 1：从回溯点ξ_k到控制点
    try
        [path1, info1] = planner.planSingleShot(xi_k, controlState); %#ok<NASGU>
        if isempty(path1) || size(path1, 1) < 2
            fprintf('      ⚠ Failed to generate Segment 1 for k=%d\n', k);
            continue;
        end
    catch ME
        fprintf('      ⚠ Error generating Segment 1 for k=%d: %s\n', k, ME.message);
        continue;
    end

    % 生成Segment 2：从控制点到终点
    try
        [path2, info2] = planner.planSingleShot(controlState, xGoal); %#ok<NASGU>
        if isempty(path2) || size(path2, 1) < 2
            fprintf('      ⚠ Failed to generate Segment 2 for k=%d\n', k);
            continue;
        end
    catch ME
        fprintf('      ⚠ Error generating Segment 2 for k=%d: %s\n', k, ME.message);
        continue;
    end

    validPathCount = validPathCount + 1;

    % 获取当前k对应的scaleT值
    if idx <= length(candidateScaleT) && ~isnan(candidateScaleT(idx))
        scaleT_k = candidateScaleT(idx);
        scaleT_str = sprintf('%.2f', scaleT_k);
    else
        scaleT_str = 'default';
    end

    % 绘制Segment 1（从回溯点到控制点）
    plot3(path1(:,1), path1(:,2), path1(:,3), ...
        'Color', colors(idx, :), 'LineStyle', '-', 'LineWidth', 2.5, ...
        'DisplayName', sprintf('Segment 1 (k=%d, scaleT=%s)', k, scaleT_str));

    % 绘制Segment 2（从控制点到终点，所有k值共享，但只绘制一次）
    if idx == 1
        plot3(path2(:,1), path2(:,2), path2(:,3), ...
            'Color', [0.8, 0.0, 0.8], 'LineStyle', '-', 'LineWidth', 3.0, ...
            'DisplayName', 'Segment 2 (Common)');
    else
        plot3(path2(:,1), path2(:,2), path2(:,3), ...
            'Color', [0.8, 0.0, 0.8], 'LineStyle', '-', 'LineWidth', 2.0, ...
            'HandleVisibility', 'off');
    end

    % 标记回溯起点ξ_k（位置和速度方向）
    scatter3(xi_k(1), xi_k(2), xi_k(3), 120, colors(idx, :), 'filled', ...
        'Marker', 's', 'MarkerEdgeColor', colors(idx, :) * 0.7, 'LineWidth', 1.5, ...
        'DisplayName', sprintf('\\xi_k (k=%d, scaleT=%s)', k, scaleT_str));

    % 绘制ξ_k的速度方向
    vel_k = xi_k(4:6);
    if norm(vel_k) > 1e-6
        vel_dir = vel_k / norm(vel_k);
        quiver3(xi_k(1), xi_k(2), xi_k(3), ...
            vel_dir(1) * 30, vel_dir(2) * 30, vel_dir(3) * 30, ...
            'Color', colors(idx, :), 'LineWidth', 1.5, 'MaxHeadSize', 0.5, ...
            'HandleVisibility', 'off');
    end
end

% 绘制控制点（所有路径的共同点）
scatter3(controlPoint.position(1), controlPoint.position(2), controlPoint.position(3), ...
    200, [0.0, 0.8, 0.0], 'filled', 'Marker', 'p', ...
    'MarkerEdgeColor', [0.0, 0.6, 0.0], ...
    'DisplayName', 'P_{ctrl} (Common Waypoint)');

% 绘制控制点的速度方向
controlVel = controlPoint.direction * planner.cfg.vCruise;
if norm(controlVel) > 1e-6
    controlVelDir = controlVel / norm(controlVel);
    quiver3(controlPoint.position(1), controlPoint.position(2), controlPoint.position(3), ...
        controlVelDir(1) * 30, controlVelDir(2) * 30, controlVelDir(3) * 30, ...
        'Color', [0.0, 0.6, 0.0], 'LineWidth', 2.0, 'MaxHeadSize', 0.5, ...
        'HandleVisibility', 'off');
end

% 绘制起点（绿色圆）
scatter3(startPos(1), startPos(2), startPos(3), 150, [0.0, 0.8, 0.0], 'filled', ...
    'Marker', 'o', 'MarkerEdgeColor', [0.0, 0.6, 0.0], ...
    'DisplayName', 'Start \xi_{start}');

% 绘制终点（红色圆）
scatter3(goalPos(1), goalPos(2), goalPos(3), 150, [0.8, 0.0, 0.0], 'filled', ...
    'Marker', 'o', 'MarkerEdgeColor', [0.6, 0.0, 0.0], ...
    'DisplayName', 'Goal \xi_{goal}');

% 绘制终点的速度方向
goalVel = xGoal(4:6);
if norm(goalVel) > 1e-6
    goalVelDir = goalVel / norm(goalVel);
    quiver3(goalPos(1), goalPos(2), goalPos(3), ...
        goalVelDir(1) * 30, goalVelDir(2) * 30, goalVelDir(3) * 30, ...
        'Color', [0.8, 0.0, 0.0], 'LineWidth', 2.0, 'MaxHeadSize', 0.5, ...
        'HandleVisibility', 'off');
end

xlim(workspaceX); ylim(workspaceY); zlim(workspaceZ);
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
title(sprintf('Figure 2: Candidate Path Family Generated by GMPPlanner\nTotal: %d candidate paths (k=0 to k=%d)', ...
    validPathCount, backtrackDepths(end)));
legend('Location', 'best', 'FontSize', 9);
end



