function drawFigure4_OptimalPath(path_initial, candidatePaths, candidateSegments, ...
    candidateStates, controlPoint, optimalK, optimalIdx, obstacle_zones, ...
    selectionFunctionValues, selectionComponents, candidateScaleT, ...
    startPos, goalPos, xGoal, ...
    workspaceX, workspaceY, workspaceZ, figureWidth, figureHeight)
% 图4：最终选择的路径与对比

figure('Name', '3.6 Figure 4: Optimal Selected Path', ...
    'NumberTitle', 'off', 'Position', [100 + 3*(figureWidth+20), 100, figureWidth, figureHeight]);
hold on; grid on; axis equal; view(3);

% 绘制障碍物（半透明）
drawObstacles(obstacle_zones, 0.3);

% 绘制初始引导形态（虚线，作为参考，插值后更光滑）
path_plot = smoothPathForPlot(path_initial, 5);
plot3(path_plot(:,1), path_plot(:,2), path_plot(:,3), ...
    'LineStyle', '--', 'LineWidth', 1.5, 'Color', [0.6, 0.6, 0.6], ...
    'DisplayName', 'Initial Guided Morphology (Reference)');

% 绘制其他候选路径（半透明，细线，插值后更光滑）
colors = lines(length(candidatePaths));
for idx = 1:length(candidatePaths)
    if idx == optimalIdx || isempty(candidatePaths{idx})
        continue;
    end
    path_i_plot = smoothPathForPlot(candidatePaths{idx}, 5);
    plot3(path_i_plot(:,1), path_i_plot(:,2), path_i_plot(:,3), ...
        'Color', [colors(idx, :), 0.2], 'LineStyle', '-', 'LineWidth', 1.0, ...
        'HandleVisibility', 'off');
end

% 计算最优k对应的scaleT*（如果可用）
scaleT_star = NaN;
if nargin >= 12 && ~isempty(candidateScaleT) && ...
        optimalIdx <= length(candidateScaleT) && optimalIdx > 0 && ...
        ~isnan(candidateScaleT(optimalIdx))
    scaleT_star = candidateScaleT(optimalIdx);
end

% 绘制最优路径（高亮，粗实线，“最优轨迹”，插值后更光滑）
optimalPath = [];
if ~isempty(candidatePaths{optimalIdx})
    optimalPath = candidatePaths{optimalIdx};
    optimalPath_plot = smoothPathForPlot(optimalPath, 5);
    plot3(optimalPath_plot(:,1), optimalPath_plot(:,2), optimalPath_plot(:,3), ...
        'Color', [0.0, 0.0, 0.8], 'LineStyle', '-', 'LineWidth', 4.0, ...
        'DisplayName', buildOptimalLegendLabel(optimalK, scaleT_star));

    % 标注关键点
    if ~isempty(candidateStates{optimalIdx})
        xi_k = candidateStates{optimalIdx};
        scatter3(xi_k(1), xi_k(2), xi_k(3), 150, [0.8, 0.2, 0.8], 'filled', ...
            'Marker', 's', 'MarkerEdgeColor', [0.6, 0.1, 0.6], ...
            'DisplayName', sprintf('\\xi_{k*} (k*=%d)', optimalK));
    end

    scatter3(controlPoint.position(1), controlPoint.position(2), controlPoint.position(3), ...
        200, [0.0, 0.8, 0.0], 'filled', 'Marker', 'p', ...
        'MarkerEdgeColor', [0.0, 0.6, 0.0], ...
        'DisplayName', 'P_{ctrl}');
end

% 添加文本标注（选择函数值）
S_total = 0; %#ok<NASGU>
if optimalIdx <= length(selectionFunctionValues) && optimalIdx > 0
    S_total = selectionFunctionValues(optimalIdx);
    S_M = selectionComponents.S_M(optimalIdx); %#ok<NASGU>
    S_E = selectionComponents.S_E(optimalIdx); %#ok<NASGU>
    S_T = selectionComponents.S_T(optimalIdx); %#ok<NASGU>
end

% ===== 自适应坐标范围：保证图4显示完整路径 =====
allX = path_initial(:,1);
allY = path_initial(:,2);
allZ = path_initial(:,3);

for i = 1:length(candidatePaths)
    if ~isempty(candidatePaths{i})
        allX = [allX; candidatePaths{i}(:,1)]; %#ok<AGROW>
        allY = [allY; candidatePaths{i}(:,2)]; %#ok<AGROW>
        allZ = [allZ; candidatePaths{i}(:,3)]; %#ok<AGROW>
    end
end

% 将控制点和最优回溯点也纳入范围
if ~isempty(candidateStates) && optimalIdx <= numel(candidateStates) && ~isempty(candidateStates{optimalIdx})
    xi_k = candidateStates{optimalIdx};
    allX = [allX; xi_k(1)]; %#ok<AGROW>
    allY = [allY; xi_k(2)]; %#ok<AGROW>
    allZ = [allZ; xi_k(3)]; %#ok<AGROW>
end
allX = [allX; controlPoint.position(1)]; %#ok<AGROW>
allY = [allY; controlPoint.position(2)]; %#ok<AGROW>
allZ = [allZ; controlPoint.position(3)]; %#ok<AGROW>

minX = min(allX); maxX = max(allX);
minY = min(allY); maxY = max(allY);
minZ = min(allZ); maxZ = max(allZ);

% 适当加一点边界裕度
marginX = max(0.05 * (maxX - minX), 50);
marginY = max(0.05 * (maxY - minY), 50);
marginZ = max(0.05 * (maxZ - minZ), 50);

% 与工作空间范围取并集，防止坐标过小
xlim([min(minX - marginX, workspaceX(1)), max(maxX + marginX, workspaceX(2))]);
ylim([min(minY - marginY, workspaceY(1)), max(maxY + marginY, workspaceY(2))]);
zlim([min(minZ - marginZ, workspaceZ(1)), max(maxZ + marginZ, workspaceZ(2))]);

xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');

% 标题：使用“最优轨迹”，并在 k* 后面附上 scaleT*
if optimalIdx <= length(selectionFunctionValues) && optimalIdx > 0
    if ~isnan(scaleT_star)
        title(sprintf('Figure 4: 最优轨迹 (k*=%d, scaleT*=%.2f)\nS(\\xi_{k*})=%.2f', ...
            optimalK, scaleT_star, selectionFunctionValues(optimalIdx)));
    else
        title(sprintf('Figure 4: 最优轨迹 (k*=%d)\nS(\\xi_{k*})=%.2f', ...
            optimalK, selectionFunctionValues(optimalIdx)));
    end
else
    if ~isnan(scaleT_star)
        title(sprintf('Figure 4: 最优轨迹 (k*=%d, scaleT*=%.2f)', optimalK, scaleT_star));
    else
        title(sprintf('Figure 4: 最优轨迹 (k*=%d)', optimalK));
    end
end
% 起点和终点标记及速度方向
scatter3(startPos(1), startPos(2), startPos(3), 150, [0.0, 0.8, 0.0], 'filled', ...
    'Marker', 'o', 'MarkerEdgeColor', [0.0, 0.6, 0.0], ...
    'DisplayName', 'Start \xi_{start}');
scatter3(goalPos(1), goalPos(2), goalPos(3), 150, [0.8, 0.0, 0.0], 'filled', ...
    'Marker', 'o', 'MarkerEdgeColor', [0.6, 0.0, 0.0], ...
    'DisplayName', 'Goal \xi_{goal}');

% 起点和终点速度方向
startVel = xGoal*0; %#ok<NASGU> % 占位，避免未使用警告
if exist('xGoal','var') && numel(xGoal) >= 6
    startVel = xGoal(4:6); % 如果需要也可以改为 xStart(4:6) 传入
end
goalVel = xGoal(4:6);
if exist('startVel','var') && numel(startVel) == 3 && norm(startVel) > 1e-6
    svDir = startVel / norm(startVel);
    quiver3(startPos(1), startPos(2), startPos(3), ...
        svDir(1) * 30, svDir(2) * 30, svDir(3) * 30, ...
        'Color', [0.0, 0.6, 0.0], 'LineWidth', 2.0, 'MaxHeadSize', 0.5, ...
        'HandleVisibility', 'off');
end
if norm(goalVel) > 1e-6
    gvDir = goalVel / norm(goalVel);
    quiver3(goalPos(1), goalPos(2), goalPos(3), ...
        gvDir(1) * 30, gvDir(2) * 30, gvDir(3) * 30, ...
        'Color', [0.8, 0.0, 0.0], 'LineWidth', 2.0, 'MaxHeadSize', 0.5, ...
        'HandleVisibility', 'off');
end

legend('Location', 'best', 'FontSize', 9);
end

% =================== 辅助函数 ===================
function labelStr = buildOptimalLegendLabel(optimalK, scaleT_star)
% 构造图例中“最优轨迹”的字符串
if ~isnan(scaleT_star)
    labelStr = sprintf('最优轨迹 (k*=%d, scaleT*=%.2f)', optimalK, scaleT_star);
else
    labelStr = sprintf('最优轨迹 (k*=%d)', optimalK);
end
end

function path_out = smoothPathForPlot(path_in, upsampleFactor)
% 对三维路径做线性/样条插值，仅用于绘图，让曲线看起来更光滑。
if nargin < 2
    upsampleFactor = 1;
end
if isempty(path_in) || size(path_in,1) < 2 || upsampleFactor <= 1
    path_out = path_in;
    return;
end

% 计算弧长参数，并去除重复点，避免 interp1 报 “采样点必须唯一” 错误
diffSeg = vecnorm(diff(path_in,1,1),2,2);
s = [0; cumsum(diffSeg)];
% 使用 unique 保证采样点单调且唯一
[s_unique, ia] = unique(s, 'stable');
path_unique = path_in(ia, :);

if numel(s_unique) < 2
    % 所有点都重合，无法插值，直接返回去重后的结果
    path_out = path_unique;
    return;
end

n = size(path_unique,1);
totalSegments = (n-1) * upsampleFactor;
s_new = linspace(s_unique(1), s_unique(end), totalSegments+1).';

path_out = zeros(numel(s_new),3);
for d = 1:3
    path_out(:,d) = interp1(s_unique, path_unique(:,d), s_new, 'pchip');
end
end



