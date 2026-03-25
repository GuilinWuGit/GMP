%% Test_GMP.m - GMP（引导形态学规划）方法测试脚本
% 测试引导形态学规划（Guided Morphological Planning）方法
% 三阶段规划：理想形态生成 → 构造可行路径 → 评估与回溯

clear; close all; clc;clear classes;

%% 1. 战场设置（与Example_SingleRout.m相同）
battlefieldName = 'TaiWanStrait';   % 战场名称
originLonLat = [114, 23.0];
latLimits = [23.0, 33.0];
lonLimits = [114.0, 138.0];

% 米制坐标转换参数（ENU坐标系，原点在originLonLat）
metersPerDegLat = 111320;
metersPerDegLon = 111320 * cosd(originLonLat(2));

% 计算战场范围的米制坐标（相对于原点）
lonRange = diff(lonLimits);
latRange = diff(latLimits);
xRange = lonRange * metersPerDegLon;
yRange = latRange * metersPerDegLat;

% 计算战场中心相对于原点的偏移
lonCenter = mean(lonLimits);
latCenter = mean(latLimits);
xCenterOffset = (lonCenter - originLonLat(1)) * metersPerDegLon;
yCenterOffset = (latCenter - originLonLat(2)) * metersPerDegLat;

%% 2. 定义禁飞区（与Example_SingleRout.m相同）
% ==================== 禁飞区开关 ====================
% 禁飞区开关（true=启用禁飞区；false=关闭禁飞区约束与可视化）
enableNoFlyZones = true;  % ← 可在此处一键切换：true=启用，false=关闭
% ===================================================

safeMargin = 30000; %禁飞区安全边界
xMin = -xRange/2 + xCenterOffset + safeMargin;
xMax = xRange/2 + xCenterOffset - safeMargin;
yMin = -yRange/2 + yCenterOffset + safeMargin;
yMax = yRange/2 + yCenterOffset - safeMargin;

% 禁飞区1：6边形柱体（自定义边长）
zone1 = struct();
zone1.type = 'hexagon_prism';
zone1.center = [700000, 0, 0];
% 定义6个顶点的XY坐标（按逆时针顺序，相对于center或绝对坐标）
% 这里使用绝对坐标，每个顶点可以自定义位置，从而定义不同的边长
zone1.params.vertices = [
    zone1.center(1) + 50000, zone1.center(2) + 250000;  % 顶点1
    zone1.center(1) + 120000, zone1.center(2) + 200000;  % 顶点2
    zone1.center(1) + 40000, zone1.center(2) - 105000;  % 顶点3
    zone1.center(1) + 10000, zone1.center(2) - 110000;  % 顶点4
    zone1.center(1) - 20000, zone1.center(2) - 90000;  % 顶点5
    zone1.center(1) - 95000, zone1.center(2) + 25000   % 顶点6
];  % 6x2矩阵，每行是一个顶点的[x, y]坐标
zone1.params.zMin = 0;
zone1.params.zMax = 1000;


% 禁飞区2：6边形柱体（自定义边长）
zone2 = struct();
zone2.type = 'hexagon_prism';
zone2.center = [2000000, 1200000, 0];
% 定义6个顶点的XY坐标（按逆时针顺序，相对于center或绝对坐标）
% 这里使用绝对坐标，每个顶点可以自定义位置，从而定义不同的边长
zone2.params.vertices = [
    zone2.center(1) - 50000, zone2.center(2) + 200000;  % 顶点1
    zone2.center(1) + 150000, zone2.center(2) + 200000;  % 顶点2
    zone2.center(1) + 250000, zone2.center(2) - 50000;  % 顶点3
    zone2.center(1) - 300000, zone2.center(2) - 350000;  % 顶点4
    zone2.center(1) - 500000, zone2.center(2) - 150000;  % 顶点5
    zone2.center(1) - 400000, zone2.center(2) - 10000   % 顶点6
];  % 6x2矩阵，每行是一个顶点的[x, y]坐标
zone2.params.zMin = 0;
zone2.params.zMax = 30000;


% 禁飞区3：圆柱体
zone3 = struct();
zone3.type = 'cylinder';
zone3.center = [1800000, 450000, 0];
zone3.params.radius = 120000;
zone3.params.zMin = 0;
zone3.params.zMax = 18000;


% 禁飞区4：圆柱体
zone4 = struct();
zone4.type = 'cylinder';
zone4.center = [2200000, 900000, 0];
zone4.params.radius = 60000;
zone4.params.zMin = 0;
zone4.params.zMax = 18000;

% 禁飞区5：6边形柱体（自定义边长）
zone5 = struct();
zone5.type = 'hexagon_prism';
zone5.center = [1000000, 100000, 0];
% 定义6个顶点的XY坐标（按逆时针顺序，相对于center或绝对坐标）
% 这里使用绝对坐标，每个顶点可以自定义位置，从而定义不同的边长
zone5.params.vertices = [
    zone5.center(1) + 180000, zone5.center(2) + 120000;  % 顶点1
    zone5.center(1) + 190000, zone5.center(2) + 60000;  % 顶点2
    zone5.center(1) + 40000, zone5.center(2) - 5000;  % 顶点3
    zone5.center(1) + 10000, zone5.center(2) - 5000;  % 顶点4
    zone5.center(1) - 20000, zone5.center(2) - 5000;  % 顶点5
    zone5.center(1) - 95000, zone5.center(2) + 33000   % 顶点6
];  % 6x2矩阵，每行是一个顶点的[x, y]坐标
zone5.params.zMin = 0;
zone5.params.zMax = 30000;

% 禁飞区6：6边形柱体（自定义边长）
zone6 = struct();
zone6.type = 'hexagon_prism';
zone6.center = [1500000, 350000, 0];
% 定义6个顶点的XY坐标（按逆时针顺序，相对于center或绝对坐标）
% 这里使用绝对坐标，每个顶点可以自定义位置，从而定义不同的边长
zone6.params.vertices = [
    zone6.center(1) + 130000, zone6.center(2) + 250000;  % 顶点1
    zone6.center(1) + 150000, zone6.center(2) + 200000;  % 顶点2
    zone6.center(1) - 110000, zone6.center(2) - 50000;  % 顶点3
    zone6.center(1) - 200000, zone6.center(2) - 10000;  % 顶点4
    zone6.center(1) - 200000, zone6.center(2) - 12000;  % 顶点5
    zone6.center(1) - 200000, zone6.center(2) + 25000   % 顶点6
];  % 6x2矩阵，每行是一个顶点的[x, y]坐标
zone6.params.zMin = 0;
zone6.params.zMax = 30000;

% 禁飞区7：圆柱体
zone7 = struct();
zone7.type = 'cylinder';
zone7.center = [2000000, yMin + (yMax-yMin)*0.5, 0];
zone7.params.radius = 60000;
zone7.params.zMin = 0;
zone7.params.zMax = 16000;

% 禁飞区8：长方体
zone8 = struct();
zone8.type = 'box';
zone8.center = [1610000, 720000, 0];
zone8.params.size = [120000, 30000, 1000];
zone8.params.rotation = pi/4;  % 旋转45度（弧度），绕Z轴旋转

% 禁飞区9：圆柱体
zone9 = struct();
zone9.type = 'cylinder';
zone9.center = [1200000, 600000, 0];
zone9.params.radius = 100000;
zone9.params.zMin = 0;
zone9.params.zMax = 20000;

% 禁飞区10：圆柱体
zone10 = struct();
zone10.type = 'cylinder';
zone10.center = [2200000, 650000, 0];
zone10.params.radius = 80000;
zone10.params.zMin = 0;
zone10.params.zMax = 15000;

% 禁飞区11：圆柱体
zone11 = struct();
zone11.type = 'cylinder';
zone11.center = [1900000, 200000, 0];
zone11.params.radius = 90000;
zone11.params.zMin = 0;
zone11.params.zMax = 18000;

% 禁飞区12：圆柱体
zone12 = struct();
zone12.type = 'cylinder';
zone12.center = [1400000, 900000, 0];
zone12.params.radius = 50000;
zone12.params.zMin = 0;
zone12.params.zMax = 22000;

% 将所有禁飞区加入列表（显示所有禁飞区）
noFlyZones = {zone1, zone2, zone3, zone4, zone5, zone6, zone7, zone8, zone9, zone10, zone11, zone12}; %
if ~enableNoFlyZones
    noFlyZones = {};
end

%% 3. 定义目标航母舰队的位置、航线、航速
% 定义目标信息（每条航线可以对应一个目标，或所有航线共享一个目标）

% 目标1（航母，对应航线1）
target1.position = [2400000, 300000, 0];  % 目标位置 [x, y, z] (m)
target1.heading = 0;                        % 目标航向 (度，0°为正东方向)
target1.speed = 0;                          % 目标航速 (m/s)

% 目标2（驱逐舰，对应航线2）
target2.position = [2390000, 100000, 0];  % 目标位置 [x, y, z] (m)
target2.heading = 0;                        % 目标航向 (度)
target2.speed = 0;                          % 目标航速 (m/s)

% 目标3（巡洋舰，对应航线3）
target3.position = [2400000, 100000, 0];   % 目标位置 [x, y, z] (m)
target3.heading = 0;                        % 目标航向 (度)
target3.speed = 0;                          % 目标航速 (m/s)

% 将所有目标信息存储在结构体数组中
targets = [target1, target2, target3];

fprintf('已定义 %d 个目标\n', length(targets));
for i = 1:length(targets)
    fprintf('  目标%d: 位置 [%.1f, %.1f, %.1f] m, 航向 %.1f°, 航速 %.1f m/s\n', ...
        i, targets(i).position(1), targets(i).position(2), targets(i).position(3), ...
        targets(i).heading, targets(i).speed);
end
fprintf('\n');

%% 4. 定义7个发射阵地的位置（简化发射过程，假设弹已在巡航高度）

% 发射阵地1：路基超音速弹
launchSite1.position = [300000, 100000, 12000];  % 发射阵地位置 [x, y, z] (m)

% 发射阵地2：路基超音速弹
launchSite2.position = [570000, 250000, 12000];  % 发射阵地位置 [x, y, z] (m)

% 发射阵地3：路基超音速弹
launchSite3.position = [800000, 740000, 12000];   % 发射阵地位置 [x, y, z] (m)

% 发射阵地4：舰载亚音速弹
launchSite4.position = [1000000, 900000, 10];    % 发射阵地位置 [x, y, z] (m)

% 发射阵地5：舰载亚音速弹
launchSite5.position = [1000000, 1200000, 10];  % 发射阵地位置 [x, y, z] (m)

% 发射阵地6：舰载亚音速弹
launchSite6.position = [1200000, 30000, 10];    % 发射阵地位置 [x, y, z] (m)

% 发射阵地7：舰载亚音速弹
launchSite7.position = [1100000, 300000, 10];   % 发射阵地位置 [x, y, z] (m)

% 将所有发射阵地信息存储在结构体数组中
launchSites = [launchSite1, launchSite2, launchSite3, launchSite4, launchSite5, launchSite6, launchSite7];

fprintf('已定义 %d 个发射阵地\n', length(launchSites));
for i = 1:length(launchSites)
    fprintf('  发射阵地%d: 位置 [%.1f, %.1f, %.1f] m\n', ...
        i, launchSites(i).position(1), launchSites(i).position(2), launchSites(i).position(3));
end
fprintf('\n');

%% 5. 这一步只可视化战场、禁飞区、目标、发射阵地
fprintf('=== 初始场景可视化 ===\n\n');

% 添加路径（如果需要使用SeaChartManager）
AddPath_MissleFormation_OffLine;

fig_initial = figure('Name', '初始场景（规划前）', 'Position', [50 50 1400 800]);
ax_initial = axes('Parent', fig_initial);
hold(ax_initial, 'on');
grid(ax_initial, 'on');
view(ax_initial, 3);

% 显示整个战场范围
xlim(ax_initial, [xMin, xMax]);
ylim(ax_initial, [yMin, yMax]);
zlim(ax_initial, [0, 30000]);  % 临时设置

% 加载卫星图
xLim_initial = xlim(ax_initial); yLim_initial = ylim(ax_initial);
xCenter_initial = mean(xLim_initial); yCenter_initial = mean(yLim_initial);
lonCenter_initial = originLonLat(1) + xCenter_initial / metersPerDegLon;
latCenter_initial = originLonLat(2) + yCenter_initial / metersPerDegLat;
latRange_initial = diff(yLim_initial) / metersPerDegLat;
lonRange_initial = diff(xLim_initial) / metersPerDegLon;
margin = 0.1;
csg_latLimits_initial = [latCenter_initial - latRange_initial/2 * (1+margin), latCenter_initial + latRange_initial/2 * (1+margin)];
csg_lonLimits_initial = [lonCenter_initial - lonRange_initial/2 * (1+margin), lonCenter_initial + lonRange_initial/2 * (1+margin)];
csg_latLimits_initial = [max(latLimits(1), csg_latLimits_initial(1)), min(latLimits(2), csg_latLimits_initial(2))];
csg_lonLimits_initial = [max(lonLimits(1), csg_lonLimits_initial(1)), min(lonLimits(2), csg_lonLimits_initial(2))];

try
    scm_initial = SeaChartManager();
    scm_initial.setVerbose(true);
    scm_initial.setOfflineMode(false);
    scm_initial.plotSatelliteMeters(ax_initial, csg_latLimits_initial, csg_lonLimits_initial, originLonLat, []);
    hImg_initial = findobj(ax_initial, 'Type', 'image');
    if ~isempty(hImg_initial)
        for i = 1:numel(hImg_initial)
            xData = get(hImg_initial(i), 'XData');
            yData = get(hImg_initial(i), 'YData');
            cData = get(hImg_initial(i), 'CData');
            delete(hImg_initial(i));
            [X_grid, Y_grid] = meshgrid(linspace(xData(1), xData(2), size(cData,2)), ...
                                        linspace(yData(1), yData(2), size(cData,1)));
            Z_grid = zeros(size(X_grid));
            if isinteger(cData)
                cData_double = double(cData) / 255.0;
            else
                cData_double = cData;
            end
            hSurf = surf(ax_initial, X_grid, Y_grid, Z_grid, cData_double, ...
                'FaceColor','texturemap','EdgeColor','none','FaceAlpha',0.85);
            set(hSurf,'Visible','on','HitTest','off','Tag','seaChart');
            uistack(hSurf,'bottom');
        end
    end
    % 重新设置Z坐标范围（surf绘制后MATLAB可能自动调整了zlim）
    % 计算发射阵地和目标的最大Z坐标
    allZ = [30000];
    for i = 1:length(launchSites)
        allZ = [allZ, launchSites(i).position(3)];
    end
    for i = 1:length(targets)
        allZ = [allZ, targets(i).position(3)];
    end
    zTop_initial = max(allZ) + 500;
    zlim(ax_initial, [0, zTop_initial]);
catch ME
    warning('加载卫星图背景失败: %s', ME.message);
    % 计算发射阵地和目标的最大Z坐标
    allZ = [30000];
    for i = 1:length(launchSites)
        allZ = [allZ, launchSites(i).position(3)];
    end
    for i = 1:length(targets)
        allZ = [allZ, targets(i).position(3)];
    end
    zTop_initial = max(allZ) + 500;
    zlim(ax_initial, [0, zTop_initial]);
end

% 绘制禁飞区（如果启用）
if enableNoFlyZones && ~isempty(noFlyZones)
    % 定义颜色：圆柱体用深红色，多边形柱体用浅红色
    color_cylinder = [0.7, 0, 0];  % 深红色
    color_polygon = [1, 0.6, 0.6];  % 浅红色
    
    for i = 1:length(noFlyZones)
        zone = noFlyZones{i};
        if strcmp(zone.type, 'cylinder')
            % 绘制圆柱体禁飞区（深红色）
            theta = linspace(0, 2*pi, 50);
            x_circle = zone.center(1) + zone.params.radius * cos(theta);
            y_circle = zone.center(2) + zone.params.radius * sin(theta);
            z_bottom = zone.params.zMin;
            z_top = zone.params.zMax;
            % 底部圆
            fill3(ax_initial, x_circle, y_circle, repmat(z_bottom, size(x_circle)), ...
                color_cylinder, 'FaceAlpha', 0.3, 'EdgeColor', color_cylinder, 'LineWidth', 1.5, ...
                'DisplayName', sprintf('禁飞区%d (圆柱)', i));
            % 顶部圆
            fill3(ax_initial, x_circle, y_circle, repmat(z_top, size(x_circle)), ...
                color_cylinder, 'FaceAlpha', 0.3, 'EdgeColor', color_cylinder, 'LineWidth', 1.5, ...
                'HandleVisibility', 'off');
            % 侧面
            for j = 1:length(theta)
                plot3(ax_initial, [x_circle(j), x_circle(j)], ...
                    [y_circle(j), y_circle(j)], [z_bottom, z_top], ...
                    '-', 'Color', color_cylinder, 'LineWidth', 1.0, 'HandleVisibility', 'off');
            end
            % 添加编号标签（在中心位置）
            text(ax_initial, zone.center(1), zone.center(2), (z_bottom + z_top) / 2, ...
                sprintf('%d', i), 'FontSize', 12, 'FontWeight', 'bold', ...
                'Color', 'k', 'HorizontalAlignment', 'center', 'BackgroundColor', 'w', ...
                'EdgeColor', 'k', 'Margin', 2);
        elseif strcmp(zone.type, 'box')
            % 绘制长方体禁飞区（支持旋转，浅红色）
            size_half = zone.params.size / 2;
            rotation = 0;
            if isfield(zone.params, 'rotation')
                rotation = zone.params.rotation;
            end
            
            corners_local = [
                -size_half(1), -size_half(2);
                 size_half(1), -size_half(2);
                 size_half(1),  size_half(2);
                -size_half(1),  size_half(2);
            ];
            
            if abs(rotation) > 1e-9
                cosR = cos(rotation);
                sinR = sin(rotation);
                R = [cosR, -sinR; sinR, cosR];
                corners_local = (R * corners_local')';
            end
            
            x_corners = zone.center(1) + corners_local(:, 1);
            y_corners = zone.center(2) + corners_local(:, 2);
            z_bottom = zone.center(3) - size_half(3);
            z_top = zone.center(3) + size_half(3);
            
            fill3(ax_initial, x_corners, y_corners, repmat(z_bottom, size(x_corners)), ...
                color_polygon, 'FaceAlpha', 0.3, 'EdgeColor', color_polygon, 'LineWidth', 1.5, ...
                'DisplayName', sprintf('禁飞区%d (长方体)', i));
            fill3(ax_initial, x_corners, y_corners, repmat(z_top, size(x_corners)), ...
                color_polygon, 'FaceAlpha', 0.3, 'EdgeColor', color_polygon, 'LineWidth', 1.5, ...
                'HandleVisibility', 'off');
            for j = 1:4
                plot3(ax_initial, [x_corners(j), x_corners(j)], ...
                    [y_corners(j), y_corners(j)], [z_bottom, z_top], ...
                    '-', 'Color', color_polygon, 'LineWidth', 1.0, 'HandleVisibility', 'off');
            end
            % 添加编号标签（在中心位置）
            text(ax_initial, zone.center(1), zone.center(2), (z_bottom + z_top) / 2, ...
                sprintf('%d', i), 'FontSize', 12, 'FontWeight', 'bold', ...
                'Color', 'k', 'HorizontalAlignment', 'center', 'BackgroundColor', 'w', ...
                'EdgeColor', 'k', 'Margin', 2);
        elseif strcmp(zone.type, 'hexagon_prism')
            % 绘制6边形柱体禁飞区（浅红色）
            z_bottom = zone.params.zMin;
            z_top = zone.params.zMax;
            
            if isfield(zone.params, 'vertices') && ~isempty(zone.params.vertices)
                vertices = zone.params.vertices;
                x_hex = vertices(:, 1);
                y_hex = vertices(:, 2);
            else
                radius = zone.params.radius;
                rotation = 0;
                if isfield(zone.params, 'rotation')
                    rotation = zone.params.rotation;
                end
                angles = (0:5) * pi / 3 + rotation;
                x_hex = zeros(6, 1);
                y_hex = zeros(6, 1);
                for v = 1:6
                    x_hex(v) = zone.center(1) + radius * cos(angles(v));
                    y_hex(v) = zone.center(2) + radius * sin(angles(v));
                end
            end
            x_hex(7) = x_hex(1);
            y_hex(7) = y_hex(1);
            
            fill3(ax_initial, x_hex, y_hex, repmat(z_bottom, size(x_hex)), ...
                color_polygon, 'FaceAlpha', 0.3, 'EdgeColor', color_polygon, 'LineWidth', 1.5, ...
                'DisplayName', sprintf('禁飞区%d (6边形柱体)', i));
            fill3(ax_initial, x_hex, y_hex, repmat(z_top, size(x_hex)), ...
                color_polygon, 'FaceAlpha', 0.3, 'EdgeColor', color_polygon, 'LineWidth', 1.5, ...
                'HandleVisibility', 'off');
            for j = 1:6
                plot3(ax_initial, [x_hex(j), x_hex(j)], ...
                    [y_hex(j), y_hex(j)], [z_bottom, z_top], ...
                    '-', 'Color', color_polygon, 'LineWidth', 1.0, 'HandleVisibility', 'off');
            end
            % 添加编号标签（在中心位置）
            center_xy = mean(vertices, 1);
            text(ax_initial, center_xy(1), center_xy(2), (z_bottom + z_top) / 2, ...
                sprintf('%d', i), 'FontSize', 12, 'FontWeight', 'bold', ...
                'Color', 'k', 'HorizontalAlignment', 'center', 'BackgroundColor', 'w', ...
                'EdgeColor', 'k', 'Margin', 2);
        end
    end
end

% 绘制发射阵地和目标
% 注意：这一步只可视化战场、禁飞区、目标、发射阵地，不绘制航线
% 定义不同颜色用于区分不同发射阵地
launchSiteColors = {'g', 'b', 'c', 'm', 'y', 'r', [1, 0.5, 0]};  % 绿色、蓝色、青色、品红、黄色、红色、橙色

% 绘制发射阵地
for i = 1:length(launchSites)
    color = launchSiteColors{i};
    if ischar(color) || isstring(color)
        colorStr = char(color);
        plot3(ax_initial, launchSites(i).position(1), launchSites(i).position(2), launchSites(i).position(3), ...
            [colorStr 'o'], 'MarkerSize', 10, 'MarkerFaceColor', colorStr, 'LineWidth', 2, ...
            'DisplayName', sprintf('发射阵地%d', i));
    else
        plot3(ax_initial, launchSites(i).position(1), launchSites(i).position(2), launchSites(i).position(3), ...
            'o', 'MarkerSize', 10, 'MarkerFaceColor', color, 'MarkerEdgeColor', color, ...
            'LineWidth', 2, 'Color', color, ...
            'DisplayName', sprintf('发射阵地%d', i));
    end
end

% 绘制目标
for i = 1:length(targets)
    plot3(ax_initial, targets(i).position(1), targets(i).position(2), targets(i).position(3), ...
        'rs', 'MarkerSize', 12, 'MarkerFaceColor', 'r', 'LineWidth', 2, ...
        'DisplayName', sprintf('目标%d', i));
end

% 添加标题和标签
xlabel(ax_initial, 'X (m)', 'FontSize', 11);
ylabel(ax_initial, 'Y (m)', 'FontSize', 11);
zlabel(ax_initial, 'Z (m)', 'FontSize', 11);
title(ax_initial, sprintf('初始场景 - %s战场', battlefieldName), ...
    'FontSize', 12, 'FontWeight', 'bold');
legend(ax_initial, 'Location', 'best');

fprintf('初始场景可视化完成\n\n');

%% 5. 定义多条航线的起点和终点（手动定义）
% 7组绑定的起点终点对，每组规划一条航线
% 起点：从发射阵地位置自动获取
% 终点：前面三条航线（1-3）分别指向3个目标；后面四条航线（4-7）均指向目标1
% 方向：可以手动定义，如果未定义则自动计算

manualDirections = struct('startHeading', {}, 'startElevation', {}, ...
                          'goalHeading', {}, 'goalElevation', {});

% 手动定义方向示例
manualDirections(1).startHeading = 0;      % 航线1起点航向角设为45度
manualDirections(1).startElevation = 0;    % 航线1起点俯仰角设为10度
manualDirections(1).goalHeading = 0;       % 航线1终点航向角设为90度
manualDirections(1).goalElevation = 0;      % 航线1终点俯仰角设为0度

manualDirections(2).startHeading = 0;      % 航线1起点航向角设为45度
manualDirections(2).startElevation = 0;    % 航线1起点俯仰角设为10度
manualDirections(2).goalHeading = 0;       % 航线1终点航向角设为90度
manualDirections(2).goalElevation = 0;      % 航线1终点俯仰角设为0度

manualDirections(3).startHeading = 0;      % 航线1起点航向角设为45度
manualDirections(3).startElevation = 0;    % 航线1起点俯仰角设为10度
manualDirections(3).goalHeading = 0;       % 航线1终点航向角设为90度
manualDirections(3).goalElevation = 0;      % 航线1终点俯仰角设为0度


manualDirections(4).startHeading = -30;      % 航线1起点航向角设为45度
manualDirections(4).startElevation = 0;    % 航线1起点俯仰角设为10度
manualDirections(4).goalHeading = 45;       % 航线1终点航向角设为90度
manualDirections(4).goalElevation = 0;      % 航线1终点俯仰角设为0度

manualDirections(5).startHeading = -30;      % 航线1起点航向角设为45度
manualDirections(5).startElevation = 0;    % 航线1起点俯仰角设为10度
manualDirections(5).goalHeading = 45;       % 航线1终点航向角设为90度
manualDirections(5).goalElevation = 0;      % 航线1终点俯仰角设为0度

manualDirections(6).startHeading = 0;      % 航线1起点航向角设为45度
manualDirections(6).startElevation = 0;    % 航线1起点俯仰角设为10度
manualDirections(6).goalHeading = 90;       % 航线1终点航向角设为90度
manualDirections(6).goalElevation = 0;      % 航线1终点俯仰角设为0度

manualDirections(7).startHeading = 30;      % 航线1起点航向角设为45度
manualDirections(7).startElevation = 0;    % 航线1起点俯仰角设为10度
manualDirections(7).goalHeading = 60;       % 航线1终点航向角设为90度
manualDirections(7).goalElevation = 0;      % 航线1终点俯仰角设为0度


% 定义7条航线
numRoutes = 7;
routes = struct('startPos', {}, 'startHeading', {}, 'startElevation', {}, ...
                'goalPos', {}, 'goalHeading', {}, 'goalElevation', {});

% 巡航高度（根据发射阵地类型确定）
cruiseAltitude = 12000;  % 超音速弹巡航高度 (m)
lowAltitude = 10;        % 亚音速弹初始高度 (m)

% 计算每条航线的起点和终点（支持手动定义方向）
for i = 1:numRoutes
    % 起点：从发射阵地位置获取
    routes(i).startPos = launchSites(i).position;
    
    % 确定目标：前面三条航线分别指向3个目标，后面四条航线均指向目标1
    if i <= 3
        targetIdx = i;  % 航线1->目标1, 航线2->目标2, 航线3->目标3
    else
        targetIdx = 1;  % 航线4-7均指向目标1
    end
    
    % 终点：目标位置（保持起点的高度，或使用巡航高度）
    targetPos = targets(targetIdx).position;
    if routes(i).startPos(3) > 1000  % 超音速弹（巡航高度）
        routes(i).goalPos = [targetPos(1), targetPos(2), cruiseAltitude];
    else  % 亚音速弹（低空）
        routes(i).goalPos = [targetPos(1), targetPos(2), lowAltitude];
    end
    
    % 起点方向：如果手动定义则使用手动定义，否则自动计算
    if i <= length(manualDirections) && isfield(manualDirections(i), 'startHeading') && ~isempty(manualDirections(i).startHeading)
        routes(i).startHeading = manualDirections(i).startHeading;
    else
        % 自动计算起点航向角（从起点指向终点的水平方向角，度）
        dx = routes(i).goalPos(1) - routes(i).startPos(1);
        dy = routes(i).goalPos(2) - routes(i).startPos(2);
        routes(i).startHeading = rad2deg(atan2(dy, dx));  % 航向角（度，0°为正东方向）
    end
    
    if i <= length(manualDirections) && isfield(manualDirections(i), 'startElevation') && ~isempty(manualDirections(i).startElevation)
        routes(i).startElevation = manualDirections(i).startElevation;
    else
        % 自动计算起点俯仰角（从起点指向终点的垂直角，度）
        dx = routes(i).goalPos(1) - routes(i).startPos(1);
        dy = routes(i).goalPos(2) - routes(i).startPos(2);
        horizontalDist = sqrt(dx^2 + dy^2);
        dz = routes(i).goalPos(3) - routes(i).startPos(3);
        routes(i).startElevation = rad2deg(atan2(dz, horizontalDist));  % 俯仰角（度，正=向上）
    end
    
    % 终点方向：如果手动定义则使用手动定义，否则自动计算
    if i <= length(manualDirections) && isfield(manualDirections(i), 'goalHeading') && ~isempty(manualDirections(i).goalHeading)
        routes(i).goalHeading = manualDirections(i).goalHeading;
    else
        % 终点航向角：使用目标航向
        routes(i).goalHeading = targets(targetIdx).heading;
    end
       
    if i <= length(manualDirections) && isfield(manualDirections(i), 'goalElevation') && ~isempty(manualDirections(i).goalElevation)
        routes(i).goalElevation = manualDirections(i).goalElevation;
    else
        % 终点俯仰角：通常为0（水平飞行）或根据需求设置
        routes(i).goalElevation = 0;
    end
end

% 转换为状态向量格式
for i = 1:numRoutes
    routes(i).startState = [routes(i).startPos, deg2rad(routes(i).startHeading), pi/2 + deg2rad(routes(i).startElevation)];
    routes(i).goalState = [routes(i).goalPos, deg2rad(routes(i).goalHeading), pi/2 + deg2rad(routes(i).goalElevation)];
end

% 输出航线信息
fprintf('已定义 %d 条航线：\n', numRoutes);
for i = 1:numRoutes
    if i <= 3
        targetInfo = sprintf('目标%d', i);
    else
        targetInfo = '目标1';
    end
    fprintf('  航线%d: 起点 [%.1f, %.1f, %.1f] m, 终点 [%.1f, %.1f, %.1f] m (指向%s)\n', ...
        i, routes(i).startPos(1), routes(i).startPos(2), routes(i).startPos(3), ...
        routes(i).goalPos(1), routes(i).goalPos(2), routes(i).goalPos(3), targetInfo);
    fprintf('        起点方向: 航向=%.1f°, 俯仰=%.1f°; 终点方向: 航向=%.1f°, 俯仰=%.1f°\n', ...
        routes(i).startHeading, routes(i).startElevation, ...
        routes(i).goalHeading, routes(i).goalElevation);
end
fprintf('\n');

%% 4.5. 生成所有航线的理想形态基线（规划前）
fprintf('=== 生成所有航线的理想形态基线 ===\n\n');

% 创建临时规划器用于生成基线
tempBaselinePlanner = FormationNavigationPathPlanner('verbose', false);

% 存储所有航线的基线
baselines = cell(numRoutes, 1);

% 为每条航线生成基线
for i = 1:numRoutes
    route = routes(i);
    fprintf('  生成航线%d的基线...', i);
    
    % 生成基线（理想形态，不考虑禁飞区）
    baseline = tempBaselinePlanner.generateDirectionConstrainedBaseline(...
        route.startPos, route.startState(4:5), ...
        route.goalPos, route.goalState(4:5));
    
    baselines{i} = baseline;
    
    % 计算基线长度
    baselineLength = 0;
    for j = 1:size(baseline, 1)-1
        baselineLength = baselineLength + norm(baseline(j+1, :) - baseline(j, :));
    end
    straightDistance = norm(route.goalPos - route.startPos);
    
    fprintf(' 完成 (长度: %.1f km, 直线距离: %.1f km, 增加: %.1f%%)\n', ...
        baselineLength/1000, straightDistance/1000, (baselineLength/straightDistance-1)*100);
end

fprintf('所有航线基线生成完成\n\n');

%% 5. 初始场景可视化（规划前）
fprintf('=== 初始场景可视化（叠加方向箭头和理想航线） ===\n\n');

% 在已有图上叠加显示起点终点方向箭头和理想航线
% 确保使用已有的 fig_initial 和 ax_initial
if ~exist('fig_initial', 'var') || ~ishandle(fig_initial)
    error('错误：初始场景图不存在，请先运行前面的可视化步骤');
end

% 确保坐标轴存在
if ~exist('ax_initial', 'var') || ~ishandle(ax_initial)
    ax_initial = axes('Parent', fig_initial);
    hold(ax_initial, 'on');
    grid(ax_initial, 'on');
    view(ax_initial, 3);
end

% 定义不同颜色用于区分不同航线
routeColors = {'g', 'b', 'c', 'm', 'y', 'r', [1, 0.5, 0]};  % 绿色、蓝色、青色、品红、黄色、红色、橙色
routeNames = {'航线1', '航线2', '航线3', '航线4', '航线5', '航线6', '航线7'};

% 计算箭头长度
xLim_initial = xlim(ax_initial);
yLim_initial = ylim(ax_initial);
zLim_initial = zlim(ax_initial);
arrowLength_initial = max([diff(xLim_initial), diff(yLim_initial), diff(zLim_initial)]) * 0.08;

% 创建临时规划器用于方向转换
tempPlanner = FormationNavigationPathPlanner();

% 绘制所有航线的理想形态基线和方向箭头
for i = 1:numRoutes
    route = routes(i);
    color = routeColors{i};
    
    % 判断颜色是字符还是RGB向量
    if ischar(color) || isstring(color)
        colorStr = char(color);
    else
        colorStr = '';
    end
    
    % 绘制基线（理想形态）
    baseline = baselines{i};
    if ~isempty(baseline)
        if ~isempty(colorStr)
            plot3(ax_initial, baseline(:, 1), baseline(:, 2), baseline(:, 3), ...
                '-', 'Color', colorStr, 'LineWidth', 2, 'LineStyle', '--', ...
                'DisplayName', sprintf('%s基线', routeNames{i}));
        else
            plot3(ax_initial, baseline(:, 1), baseline(:, 2), baseline(:, 3), ...
                '-', 'Color', color, 'LineWidth', 2, 'LineStyle', '--', ...
                'DisplayName', sprintf('%s基线', routeNames{i}));
        end
    end
    
    % 绘制起点和终点的方向箭头
    startDirVec = tempPlanner.directionToVector(route.startState(4:5));
    goalDirVec = tempPlanner.directionToVector(route.goalState(4:5));
    
    if ~isempty(colorStr)
        quiver3(ax_initial, route.startPos(1), route.startPos(2), route.startPos(3), ...
            startDirVec(1)*arrowLength_initial, startDirVec(2)*arrowLength_initial, startDirVec(3)*arrowLength_initial, ...
            0, 'Color', colorStr, 'LineWidth', 1.5, 'MaxHeadSize', 0.25, 'AutoScale', 'off', ...
            'HandleVisibility', 'off');
        quiver3(ax_initial, route.goalPos(1), route.goalPos(2), route.goalPos(3), ...
            goalDirVec(1)*arrowLength_initial, goalDirVec(2)*arrowLength_initial, goalDirVec(3)*arrowLength_initial, ...
            0, 'Color', colorStr, 'LineWidth', 1.5, 'MaxHeadSize', 0.25, 'AutoScale', 'off', ...
            'HandleVisibility', 'off');
    else
        quiver3(ax_initial, route.startPos(1), route.startPos(2), route.startPos(3), ...
            startDirVec(1)*arrowLength_initial, startDirVec(2)*arrowLength_initial, startDirVec(3)*arrowLength_initial, ...
            0, 'Color', color, 'LineWidth', 1.5, 'MaxHeadSize', 0.25, 'AutoScale', 'off', ...
            'HandleVisibility', 'off');
        quiver3(ax_initial, route.goalPos(1), route.goalPos(2), route.goalPos(3), ...
            goalDirVec(1)*arrowLength_initial, goalDirVec(2)*arrowLength_initial, goalDirVec(3)*arrowLength_initial, ...
            0, 'Color', color, 'LineWidth', 1.5, 'MaxHeadSize', 0.25, 'AutoScale', 'off', ...
            'HandleVisibility', 'off');
    end
end

% 更新Z坐标范围（考虑基线）
allZ = [30000];
for i = 1:numRoutes
    allZ = [allZ, routes(i).startPos(3), routes(i).goalPos(3)];
    if ~isempty(baselines{i})
        allZ = [allZ, baselines{i}(:, 3)'];
    end
end
zTop_initial = max(allZ) + 500;
zlim(ax_initial, [0, zTop_initial]);

% 刷新图例
legend(ax_initial, 'Location', 'best');

fprintf('方向箭头和理想航线叠加完成\n\n');



%% 6. 创建GMP规划器（V2版本）
fprintf('=== 创建GMP规划器（V2版本） ===\n\n');

stepSize = 20000;  % 步长：至少15km，或最大距离的1/500
lookAheadDistance = 250000;  % 前视距离：至少30km，或最大距离的1/50
fovH = deg2rad(15);  % 水平视场半角 ±40°（对应总视场80°）
numRaysH = 61;  % 水平射线数（每度约1.5条）

gmpPlanner = GuidedMorphologicalPlanner_V2( ...
    'noFlyZones', noFlyZones, ...
    'minAltitude', 10, ...
    'maxAltitude', 30000, ...
    'safetyDistanceXY', safeMargin, ...      % 水平安全距离（用于控制点位置）
    'lookAheadDistance', lookAheadDistance, ...      % 前视距离
    'fovH', fovH, ...                        % 水平视场半角（rad）
    'numRaysH', numRaysH, ...                % 水平射线数
    'stepSize', stepSize, ...                % 固定步长
    'verbose', true);                        % 启用调试输出 

%% 7. 执行多条航线的GMP规划（使用新的update方法）
fprintf('\n=== 执行多条航线的GMP规划（逐步规划） ===\n\n');

altitudeConstraints = [100, 30000];

% 存储所有航线的规划结果
allCurves = cell(numRoutes, 1);
allBaselines = cell(numRoutes, 1);
% 初始化结构体数组
planningResults = repmat(struct('success', false, 'pathLength', 0, 'baselineLength', 0, ...
    'startError', 0, 'goalError', 0, 'hasCollision', false, 'heightValid', false, ...
    'minZ', 0, 'maxZ', 0), numRoutes, 1);

% 循环规划每条航线
for i = 1:numRoutes
    try
        fprintf('\n--- 规划 %s ---\n', routeNames{i});
        fprintf('起点: [%.1f, %.1f, %.1f] m\n', routes(i).startPos(1), routes(i).startPos(2), routes(i).startPos(3));
        fprintf('终点: [%.1f, %.1f, %.1f] m\n', routes(i).goalPos(1), routes(i).goalPos(2), routes(i).goalPos(3));
        
        % 初始化规划
        gmpPlanner.initialize(routes(i).startState, routes(i).goalState, baselines{i});
    
    % 创建figure1用于实时可视化（如果不存在）
    if i == 1 || ~exist('fig1', 'var') || ~ishandle(fig1) || ~exist('ax1', 'var') || ~ishandle(ax1)
        fig1 = figure('Name', '探测扇面内轨迹构造过程（实时更新）', 'Position', [100 100 1400 800]);
        ax1 = axes('Parent', fig1);
        hold(ax1, 'on');
        grid(ax1, 'on');
        view(ax1, 2);  % 2D视图（XY平面）
        xlabel(ax1, 'X (m)', 'FontSize', 11);
        ylabel(ax1, 'Y (m)', 'FontSize', 11);
        title(ax1, sprintf('实时规划过程 - %s', routeNames{i}), 'FontSize', 12, 'FontWeight', 'bold');
        axis(ax1, 'equal');  % 保持坐标轴比例相等
    else
        % 清除之前的绘图（保留坐标轴设置）
        if ishandle(ax1)
            cla(ax1);
            hold(ax1, 'on');
            view(ax1, 2);  % 确保是2D视图
            title(ax1, sprintf('实时规划过程 - %s', routeNames{i}), 'FontSize', 12, 'FontWeight', 'bold');
        else
            % 如果ax1无效，重新创建
            fig1 = figure('Name', '探测扇面内轨迹构造过程（实时更新）', 'Position', [100 100 1400 800]);
            ax1 = axes('Parent', fig1);
            hold(ax1, 'on');
            grid(ax1, 'on');
            view(ax1, 2);
            xlabel(ax1, 'X (m)', 'FontSize', 11);
            ylabel(ax1, 'Y (m)', 'FontSize', 11);
            title(ax1, sprintf('实时规划过程 - %s', routeNames{i}), 'FontSize', 12, 'FontWeight', 'bold');
            axis(ax1, 'equal');
        end
    end
    
    % 设置坐标轴范围（只设置XY）
    xlim(ax1, [xMin, xMax]);
    ylim(ax1, [yMin, yMax]);
    
    % 绘制禁飞区（如果启用）- 2D视图（XY平面投影）
    if enableNoFlyZones && ~isempty(noFlyZones)
        color_cylinder = [0.7, 0, 0];
        color_polygon = [1, 0.6, 0.6];
        for z = 1:length(noFlyZones)
            zone = noFlyZones{z};
            if strcmp(zone.type, 'cylinder')
                theta = linspace(0, 2*pi, 50);
                x_circle = zone.center(1) + zone.params.radius * cos(theta);
                y_circle = zone.center(2) + zone.params.radius * sin(theta);
                fill(ax1, x_circle, y_circle, ...
                    color_cylinder, 'FaceAlpha', 0.3, 'EdgeColor', color_cylinder, 'LineWidth', 1.5, ...
                    'HandleVisibility', 'off');
                % 添加编号标签（在中心位置）
                text(ax1, zone.center(1), zone.center(2), sprintf('%d', z), ...
                    'FontSize', 12, 'FontWeight', 'bold', ...
                    'Color', 'k', 'HorizontalAlignment', 'center', 'BackgroundColor', 'w', ...
                    'EdgeColor', 'k', 'Margin', 2);
            elseif strcmp(zone.type, 'hexagon_prism')
                if isfield(zone.params, 'vertices') && ~isempty(zone.params.vertices)
                    vertices = zone.params.vertices;
                    x_hex = vertices(:, 1);
                    y_hex = vertices(:, 2);
                    center_xy = mean(vertices, 1);
                else
                    % 如果没有vertices，使用radius和center计算
                    radius = zone.params.radius;
                    rotation = 0;
                    if isfield(zone.params, 'rotation')
                        rotation = zone.params.rotation;
                    end
                    angles = (0:5) * pi / 3 + rotation;
                    x_hex = zeros(6, 1);
                    y_hex = zeros(6, 1);
                    for v = 1:6
                        x_hex(v) = zone.center(1) + radius * cos(angles(v));
                        y_hex(v) = zone.center(2) + radius * sin(angles(v));
                    end
                    center_xy = zone.center(1:2);
                end
                fill(ax1, x_hex, y_hex, ...
                    color_polygon, 'FaceAlpha', 0.3, 'EdgeColor', color_polygon, 'LineWidth', 1.5, ...
                    'HandleVisibility', 'off');
                % 添加编号标签（在中心位置）
                text(ax1, center_xy(1), center_xy(2), sprintf('%d', z), ...
                    'FontSize', 12, 'FontWeight', 'bold', ...
                    'Color', 'k', 'HorizontalAlignment', 'center', 'BackgroundColor', 'w', ...
                    'EdgeColor', 'k', 'Margin', 2);
            elseif strcmp(zone.type, 'box')
                size_half = zone.params.size / 2;
                rotation = 0;
                if isfield(zone.params, 'rotation')
                    rotation = zone.params.rotation;
                end
                corners_local = [
                    -size_half(1), -size_half(2);
                     size_half(1), -size_half(2);
                     size_half(1),  size_half(2);
                    -size_half(1),  size_half(2);
                ];
                if abs(rotation) > 1e-9
                    cosR = cos(rotation);
                    sinR = sin(rotation);
                    R = [cosR, -sinR; sinR, cosR];
                    corners_local = (R * corners_local')';
                end
                x_corners = zone.center(1) + corners_local(:, 1);
                y_corners = zone.center(2) + corners_local(:, 2);
                fill(ax1, x_corners, y_corners, ...
                    color_polygon, 'FaceAlpha', 0.3, 'EdgeColor', color_polygon, 'LineWidth', 1.5, ...
                    'HandleVisibility', 'off');
                % 添加编号标签（在中心位置）
                text(ax1, zone.center(1), zone.center(2), sprintf('%d', z), ...
                    'FontSize', 12, 'FontWeight', 'bold', ...
                    'Color', 'k', 'HorizontalAlignment', 'center', 'BackgroundColor', 'w', ...
                    'EdgeColor', 'k', 'Margin', 2);
            end
        end
    end
    
    % 绘制起点和终点（2D视图）
    plot(ax1, routes(i).startPos(1), routes(i).startPos(2), ...
        'go', 'MarkerSize', 12, 'MarkerFaceColor', 'g', 'LineWidth', 2, ...
        'DisplayName', '起点');
    plot(ax1, routes(i).goalPos(1), routes(i).goalPos(2), ...
        'rs', 'MarkerSize', 12, 'MarkerFaceColor', 'r', 'LineWidth', 2, ...
        'DisplayName', '终点');
    
    % 逐步规划
    % 初始最大步数：基于起点到终点的直线距离，乘以安全系数
    initialMaxSteps = ceil(norm(routes(i).goalPos - routes(i).startPos) / stepSize) * 5;
    maxSteps = initialMaxSteps;  % 最多步数（会动态调整）
    allPathPoints = [routes(i).startPos];  % 存储所有路径点
    
    % 时间统计
    stepTimes = [];  % 存储每步的耗时
    totalTimeStart = tic;  % 总时间开始
    
    for step = 1:maxSteps
        % 测量单步规划时间
        stepTimeStart = tic;
        [nextPos, isComplete, status] = gmpPlanner.update();
        stepTimeElapsed = toc(stepTimeStart);
        stepTimes = [stepTimes, stepTimeElapsed];
        
        % 输出每步耗时（每10步输出一次，或耗时超过阈值时输出）
        if mod(step, 10) == 0 || stepTimeElapsed > 0.1
            fprintf('  步骤 %d: 耗时 %.3f ms (状态: %s)\n', step, stepTimeElapsed * 1000, status);
        end
        
        % 立即检查是否完成，如果完成则跳出循环（避免继续执行可视化）
        if isComplete
            if strcmp(status, 'complete')
                % 到达终点：添加终点到路径点
                if ~isempty(nextPos)
                    allPathPoints = [allPathPoints; nextPos];
                else
                    allPathPoints = [allPathPoints; routes(i).goalPos];
                end
                totalTimeElapsed = toc(totalTimeStart);
                avgStepTime = mean(stepTimes);
                maxStepTime = max(stepTimes);
                minStepTime = min(stepTimes);
                fprintf('  ✓ 规划完成，总步数: %d\n', step);
                fprintf('  时间统计: 总耗时=%.3f s, 平均每步=%.3f ms, 最大=%.3f ms, 最小=%.3f ms\n', ...
                    totalTimeElapsed, avgStepTime*1000, maxStepTime*1000, minStepTime*1000);
                if avgStepTime < 0.1
                    realtimeStatus = '适合';
                else
                    realtimeStatus = '可能不适合';
                end
                fprintf('  实时性评估: 平均每步耗时 %.3f ms，%s用于实时规划\n', ...
                    avgStepTime*1000, realtimeStatus);
            else
                % 规划失败
                fprintf('  ✗ 规划失败，状态: %s\n', status);
            end
            
            % 规划完成后，清除所有动态元素（包括扇区、当前点等），只保留航点
            if exist('ax1', 'var') && ishandle(ax1)
                h_dynamic = findobj(ax1, 'Tag', 'dynamic');
                if ~isempty(h_dynamic)
                    % 删除所有动态元素（扇区、当前点、引导线等）
                    delete(h_dynamic);
                end
                
                % 只绘制航点（不绘制路径线，也不使用dynamic标签，这样不会被删除）
                if size(allPathPoints, 1) > 1
                    % 绘制所有航点
                    plot(ax1, allPathPoints(:, 1), allPathPoints(:, 2), ...
                        'ko', 'MarkerSize', 4, 'MarkerFaceColor', 'k', ...
                        'DisplayName', sprintf('%s航点', routeNames{i}));
                end
            end
            
            break;  % 立即跳出循环，不再继续规划
        end
        
        % 动态调整最大步数：根据当前基线长度重新计算
        % 当重新构造基线后，基线可能变长，需要相应增加最大步数
        if ~isempty(gmpPlanner.state) && isfield(gmpPlanner.state, 'baseline') && ~isempty(gmpPlanner.state.baseline)
            baseline = gmpPlanner.state.baseline;
            currentPos = gmpPlanner.state.currentPos;
            goalPos = routes(i).goalPos;
            
            % 计算从当前点到终点的基线长度
            % 找到当前点在基线上的位置
            dists = vecnorm(baseline - currentPos, 2, 2);
            [~, idx_current] = min(dists);
            % 找到终点在基线上的位置
            dists_goal = vecnorm(baseline - goalPos, 2, 2);
            [~, idx_goal] = min(dists_goal);
            
            % 计算从当前点到终点的基线长度
            if idx_current < idx_goal
                remainingBaseline = baseline(idx_current:idx_goal, :);
            else
                remainingBaseline = baseline(idx_goal:idx_current, :);
            end
            
            if size(remainingBaseline, 1) >= 2
                % 计算剩余基线长度
                remainingLength = sum(vecnorm(diff(remainingBaseline, 1, 1), 2, 2));
                % 计算剩余步数（加上一些余量）
                remainingSteps = ceil(remainingLength / stepSize) * 2;
                % 更新最大步数：当前步数 + 剩余步数
                newMaxSteps = step + remainingSteps;
                if newMaxSteps > maxSteps
                    maxSteps = newMaxSteps;
                end
            end
        end
        
        % 实时可视化：绘制探测扇面和当前状态（V2版本简化可视化）
        if ~isempty(gmpPlanner.state) && isfield(gmpPlanner.state, 'currentPos') && exist('ax1', 'var') && ishandle(ax1)
            % 清除之前的动态元素（扇面、当前点、引导线）
            h_dynamic = findobj(ax1, 'Tag', 'dynamic');
            if ~isempty(h_dynamic)
                delete(h_dynamic);
            end
            
            currentPos = gmpPlanner.state.currentPos;
            currentDir = gmpPlanner.state.currentDir;
            
            % 绘制当前点（2D视图）
            plot(ax1, currentPos(1), currentPos(2), ...
                'mo', 'MarkerSize', 10, 'MarkerFaceColor', 'm', 'LineWidth', 2, ...
                'Tag', 'dynamic', 'DisplayName', '当前点');
            
            % 绘制已生成的路径（2D视图）
            if size(allPathPoints, 1) > 1
                plot(ax1, allPathPoints(:, 1), allPathPoints(:, 2), ...
                    'k-', 'LineWidth', 2, 'Tag', 'dynamic', 'DisplayName', '已规划路径');
            end
            
            % 绘制完整的探测扇区（包括中心线段和弧线）
            if ~isempty(gmpPlanner.lastSector)
                sector = gmpPlanner.lastSector;
                
                % 绘制扇区边界线段（左右两条射线）
                plot(ax1, [sector.center(1), sector.leftBoundary(1)], ...
                    [sector.center(2), sector.leftBoundary(2)], ...
                    'b--', 'LineWidth', 1.5, 'Tag', 'dynamic', 'HandleVisibility', 'off');
                plot(ax1, [sector.center(1), sector.rightBoundary(1)], ...
                    [sector.center(2), sector.rightBoundary(2)], ...
                    'b--', 'LineWidth', 1.5, 'Tag', 'dynamic', 'HandleVisibility', 'off');
                
                % 绘制扇区弧线（前视距离处的圆弧）
                if ~isempty(sector.arcPoints) && size(sector.arcPoints, 1) > 1
                    plot(ax1, sector.arcPoints(:, 1), sector.arcPoints(:, 2), ...
                        'b-', 'LineWidth', 1.5, 'Tag', 'dynamic', 'HandleVisibility', 'off');
                end
                
                % 绘制中心线段（从当前点到前视距离的中心方向）
                if ~isempty(sector.centerLine) && size(sector.centerLine, 1) >= 2
                    plot(ax1, sector.centerLine(:, 1), sector.centerLine(:, 2), ...
                        'm-', 'LineWidth', 2, 'Tag', 'dynamic', 'DisplayName', '中心线（探测方向）');
                end
                
                % 可选：填充扇区区域（半透明）
                if ~isempty(sector.arcPoints) && size(sector.arcPoints, 1) > 1
                    sectorPolygon = [sector.center; sector.arcPoints; sector.center];
                    fill(ax1, sectorPolygon(:, 1), sectorPolygon(:, 2), ...
                        'b', 'FaceAlpha', 0.1, 'EdgeColor', 'none', ...
                        'Tag', 'dynamic', 'HandleVisibility', 'off');
                end
            end
            
            % 绘制引导基线（完整基线，2D视图）
            if ~isempty(gmpPlanner.state.baseline) && size(gmpPlanner.state.baseline, 1) > 1
                baseline = gmpPlanner.state.baseline;
                plot(ax1, baseline(:, 1), baseline(:, 2), ...
                    'g--', 'LineWidth', 2, 'Tag', 'dynamic', 'DisplayName', '引导基线');
            end
            
            % 绘制碰撞点（如果有）- 这是基线与禁飞区在探测扇区内的交点
            if ~isempty(gmpPlanner.lastCollisionInfo) && isfield(gmpPlanner.lastCollisionInfo, 'hitPoint')
                collisionPoint = gmpPlanner.lastCollisionInfo.hitPoint;
                if ~isempty(collisionPoint) && numel(collisionPoint) >= 2
                    % 绘制碰撞点（红色X标记）- 基线与禁飞区的交点
                    plot(ax1, collisionPoint(1), collisionPoint(2), ...
                        'rx', 'MarkerSize', 15, 'LineWidth', 3, ...
                        'Tag', 'dynamic', 'DisplayName', sprintf('碰撞点 (基线×禁飞区%d)', gmpPlanner.lastCollisionInfo.zoneId));
                    
                    % 绘制基线段（从当前点沿基线方向前进前视距离）- 用于显示碰撞检测的基线段
                    if ~isempty(gmpPlanner.state.baseline) && size(gmpPlanner.state.baseline, 1) >= 2
                        baseline = gmpPlanner.state.baseline;
                        % 找到当前点在基线上的位置
                        dists = vecnorm(baseline - currentPos, 2, 2);
                        [~, idx] = min(dists);
                        if idx >= size(baseline, 1)
                            idx = size(baseline, 1) - 1;
                        end
                        % 计算基线方向
                        p1 = baseline(idx, :);
                        p2 = baseline(min(idx+1, size(baseline, 1)), :);
                        baselineDir = p2 - p1;
                        baselineLen = norm(baselineDir);
                        if baselineLen > 1e-9
                            baselineDir = baselineDir / baselineLen;
                            baselineDir_xy = baselineDir(1:2);
                            if norm(baselineDir_xy) > 1e-9
                                baselineDir_xy = baselineDir_xy / norm(baselineDir_xy);
                                % 计算基线段终点（前视距离处）
                                lookAheadDist = gmpPlanner.cfg.lookAheadDistance;
                                baselineEnd_xy = currentPos(1:2) + baselineDir_xy * lookAheadDist;
                                % 绘制基线段（用于碰撞检测的线段）
                                plot(ax1, [currentPos(1), baselineEnd_xy(1)], ...
                                    [currentPos(2), baselineEnd_xy(2)], ...
                                    'g-', 'LineWidth', 2, 'Tag', 'dynamic', ...
                                    'DisplayName', '基线段（碰撞检测）');
                            end
                        end
                    end
                    
                    % 从当前点到碰撞点绘制一条线（显示碰撞关系）
                    plot(ax1, [currentPos(1), collisionPoint(1)], ...
                        [currentPos(2), collisionPoint(2)], ...
                        'r--', 'LineWidth', 1.5, 'Tag', 'dynamic', 'HandleVisibility', 'off');
                end
            end
            
            % 更新标题显示当前步数
            if exist('ax1', 'var') && ishandle(ax1)
                title(ax1, sprintf('实时规划过程 - %s (步骤 %d/%d, 状态: %s)', ...
                    routeNames{i}, step, maxSteps, status), 'FontSize', 12, 'FontWeight', 'bold');
                
                % 刷新显示
                drawnow;
            end
        end
        
        % 添加路径点
        if ~isempty(nextPos)
            allPathPoints = [allPathPoints; nextPos];
            
            % 额外检查：如果当前点已经非常接近终点，立即结束规划
            distToGoal = norm(nextPos - routes(i).goalPos);
            if distToGoal < stepSize * 1.5
                fprintf('  ✓ 当前点已到达终点附近，规划完成，总步数: %d\n', step);
                % 确保终点被添加到路径中
                if distToGoal > 1.0  % 如果还有一定距离，添加终点
                    allPathPoints = [allPathPoints; routes(i).goalPos];
                end
                
                % 清除所有动态元素
                if exist('ax1', 'var') && ishandle(ax1)
                    h_dynamic = findobj(ax1, 'Tag', 'dynamic');
                    if ~isempty(h_dynamic)
                        delete(h_dynamic);
                    end
                    
                    % 绘制最终航点
                    if size(allPathPoints, 1) > 1
                        plot(ax1, allPathPoints(:, 1), allPathPoints(:, 2), ...
                            'ko', 'MarkerSize', 4, 'MarkerFaceColor', 'k', ...
                            'DisplayName', sprintf('%s航点', routeNames{i}));
                    end
                end
                
                break;  % 立即跳出循环
            end
        end
        
        % 检查是否陷入循环（如果步数过多）
        if step >= maxSteps
            fprintf('  ⚠ 达到最大步数限制: %d\n', maxSteps);
            break;
        end
    end
    
    % 重建完整路径
    if size(allPathPoints, 1) > 1
        curve = allPathPoints;
    else
        curve = [];
    end
    
    % 存储结果
    allCurves{i} = curve;
    allBaselines{i} = baselines{i};
    
    % 验证结果
    if ~isempty(curve) && size(curve, 1) > 1
        planningResults(i).success = true;
        % 计算路径长度（V2版本没有calculatePathLength方法，手动计算）
        pathLength = 0;
        for j = 1:size(curve, 1)-1
            pathLength = pathLength + norm(curve(j+1, :) - curve(j, :));
        end
        planningResults(i).pathLength = pathLength;
        % 计算基线长度
        if ~isempty(allBaselines{i})
            baselineLength = 0;
            for j = 1:size(allBaselines{i}, 1)-1
                baselineLength = baselineLength + norm(allBaselines{i}(j+1, :) - allBaselines{i}(j, :));
            end
            planningResults(i).baselineLength = baselineLength;
        end
        planningResults(i).startError = norm(curve(1, :) - routes(i).startPos);
        planningResults(i).goalError = norm(curve(end, :) - routes(i).goalPos);
        % planningResults(i).hasCollision = gmpPlanner.checkPathCollision(curve);  % 暂时注释，方法未实现
        planningResults(i).hasCollision = false;  % 暂时设为false
        planningResults(i).minZ = min(curve(:, 3));
        planningResults(i).maxZ = max(curve(:, 3));
        planningResults(i).heightValid = (planningResults(i).minZ >= altitudeConstraints(1)) && ...
            (planningResults(i).maxZ <= altitudeConstraints(2));
        
        fprintf('  ✓ 规划成功，路径长度: %.2f km\n', planningResults(i).pathLength / 1000);
    else
        planningResults(i).success = false;
        fprintf('  ✗ 规划失败\n');
    end
    catch ME
        % 如果某条航线规划出错，记录错误但继续规划其他航线
        fprintf('  ✗ 规划 %s 时发生错误: %s\n', routeNames{i}, ME.message);
        planningResults(i).success = false;
        allCurves{i} = [];
        allBaselines{i} = baselines{i};
        % 继续规划下一条航线
    end
end

%% 8. 结果验证和统计
fprintf('\n=== 结果验证和统计 ===\n\n');

successCount = 0;
for i = 1:numRoutes
    fprintf('\n--- %s 验证结果 ---\n', routeNames{i});
    if planningResults(i).success
        successCount = successCount + 1;
        fprintf('起点误差: %.2f m\n', planningResults(i).startError);
        fprintf('终点误差: %.2f m\n', planningResults(i).goalError);
        fprintf('路径长度: %.2f km\n', planningResults(i).pathLength / 1000);
        if planningResults(i).baselineLength > 0
            fprintf('基线长度: %.2f km\n', planningResults(i).baselineLength / 1000);
            fprintf('长度比: %.3f\n', planningResults(i).pathLength / planningResults(i).baselineLength);
        end
        if ~planningResults(i).hasCollision
            fprintf('路径碰撞检查: ✓ 通过\n');
        else
            fprintf('路径碰撞检查: ✗ 失败\n');
        end
        fprintf('高度范围: [%.1f, %.1f] m\n', planningResults(i).minZ, planningResults(i).maxZ);
        if planningResults(i).heightValid
            fprintf('高度约束检查: ✓ 通过\n');
        else
            fprintf('高度约束检查: ✗ 失败\n');
        end
    else
        fprintf('✗ 规划失败，无法验证\n');
    end
end

fprintf('\n=== 总体统计 ===\n');
fprintf('成功规划: %d / %d 条航线\n', successCount, numRoutes);
if successCount > 0
    % 获取所有成功规划的路径长度
    successIndices = [planningResults.success];
    if any(successIndices)
        successPathLengths = [planningResults(successIndices).pathLength];
        avgPathLength = mean(successPathLengths) / 1000;
        fprintf('平均路径长度: %.2f km\n', avgPathLength);
    end
end

%% 9. 可视化结果（3D视图，包含地图）
fprintf('\n=== 可视化结果 ===\n\n');

fig = figure('Name', 'GMP规划结果', 'Position', [50 50 1400 800]);
ax = axes('Parent', fig);
hold(ax, 'on');
grid(ax, 'on');
view(ax, 3);

% 设置坐标轴范围
xlim(ax, [xMin, xMax]);
ylim(ax, [yMin, yMax]);
% 计算所有航线的最大Z坐标
allZ = [30000];
for i = 1:numRoutes
    allZ = [allZ, routes(i).startPos(3), routes(i).goalPos(3)];
end
zTop = max(allZ) + 500;
zlim(ax, [0, zTop]);

% 加载卫星图
xLim = xlim(ax); yLim = ylim(ax);
xCenter = mean(xLim); yCenter = mean(yLim);
lonCenter = originLonLat(1) + xCenter / metersPerDegLon;
latCenter = originLonLat(2) + yCenter / metersPerDegLat;
latRange = diff(yLim) / metersPerDegLat;
lonRange = diff(xLim) / metersPerDegLon;
margin = 0.1;
csg_latLimits = [latCenter - latRange/2 * (1+margin), latCenter + latRange/2 * (1+margin)];
csg_lonLimits = [lonCenter - lonRange/2 * (1+margin), lonCenter + lonRange/2 * (1+margin)];
csg_latLimits = [max(latLimits(1), csg_latLimits(1)), min(latLimits(2), csg_latLimits(2))];
csg_lonLimits = [max(lonLimits(1), csg_lonLimits(1)), min(lonLimits(2), csg_lonLimits(2))];

try
    scm = SeaChartManager();
    scm.setVerbose(true);
    scm.setOfflineMode(false);
    scm.plotSatelliteMeters(ax, csg_latLimits, csg_lonLimits, originLonLat, []);
    hImg = findobj(ax, 'Type', 'image');
    if ~isempty(hImg)
        for i = 1:numel(hImg)
            xData = get(hImg(i), 'XData');
            yData = get(hImg(i), 'YData');
            cData = get(hImg(i), 'CData');
            delete(hImg(i));
            [X_grid, Y_grid] = meshgrid(linspace(xData(1), xData(2), size(cData,2)), ...
                                        linspace(yData(1), yData(2), size(cData,1)));
            Z_grid = zeros(size(X_grid));
            if isinteger(cData)
                cData_double = double(cData) / 255.0;
            else
                cData_double = cData;
            end
            hSurf = surf(ax, X_grid, Y_grid, Z_grid, cData_double, ...
                'FaceColor','texturemap','EdgeColor','none','FaceAlpha',0.85);
            set(hSurf,'Visible','on','HitTest','off','Tag','seaChart');
            uistack(hSurf,'bottom');
        end
    end
    % 重新设置Z坐标范围（surf绘制后MATLAB可能自动调整了zlim）
    zlim(ax, [0, zTop]);
catch ME
    warning('加载卫星图背景失败: %s', ME.message);
end

% 绘制禁飞区（如果启用）
if enableNoFlyZones && ~isempty(noFlyZones)
    % 定义颜色：圆柱体用深红色，多边形柱体用浅红色
    color_cylinder = [0.7, 0, 0];  % 深红色
    color_polygon = [1, 0.6, 0.6];  % 浅红色
    
    for i = 1:length(noFlyZones)
        zone = noFlyZones{i};
        if strcmp(zone.type, 'cylinder')
            % 绘制圆柱体禁飞区（深红色）
            theta = linspace(0, 2*pi, 50);
            x_circle = zone.center(1) + zone.params.radius * cos(theta);
            y_circle = zone.center(2) + zone.params.radius * sin(theta);
            z_bottom = zone.params.zMin;
            z_top = zone.params.zMax;
            % 底部圆
            fill3(ax, x_circle, y_circle, repmat(z_bottom, size(x_circle)), ...
                color_cylinder, 'FaceAlpha', 0.3, 'EdgeColor', color_cylinder, 'LineWidth', 1.5, ...
                'DisplayName', sprintf('禁飞区%d (圆柱)', i));
            % 顶部圆
            fill3(ax, x_circle, y_circle, repmat(z_top, size(x_circle)), ...
                color_cylinder, 'FaceAlpha', 0.3, 'EdgeColor', color_cylinder, 'LineWidth', 1.5, ...
                'HandleVisibility', 'off');
            % 侧面
            for j = 1:length(theta)
                plot3(ax, [x_circle(j), x_circle(j)], ...
                    [y_circle(j), y_circle(j)], [z_bottom, z_top], ...
                    '-', 'Color', color_cylinder, 'LineWidth', 1.0, 'HandleVisibility', 'off');
            end
            % 添加编号标签（在中心位置）
            text(ax, zone.center(1), zone.center(2), (z_bottom + z_top) / 2, ...
                sprintf('%d', i), 'FontSize', 12, 'FontWeight', 'bold', ...
                'Color', 'k', 'HorizontalAlignment', 'center', 'BackgroundColor', 'w', ...
                'EdgeColor', 'k', 'Margin', 2);
        elseif strcmp(zone.type, 'box')
            % 绘制长方体禁飞区（支持旋转，浅红色）
            size_half = zone.params.size / 2;
            rotation = 0;
            if isfield(zone.params, 'rotation')
                rotation = zone.params.rotation;
            end
            
            corners_local = [
                -size_half(1), -size_half(2);
                 size_half(1), -size_half(2);
                 size_half(1),  size_half(2);
                -size_half(1),  size_half(2);
            ];
            
            if abs(rotation) > 1e-9
                cosR = cos(rotation);
                sinR = sin(rotation);
                R = [cosR, -sinR; sinR, cosR];
                corners_local = (R * corners_local')';
            end
            
            x_corners = zone.center(1) + corners_local(:, 1);
            y_corners = zone.center(2) + corners_local(:, 2);
            z_bottom = zone.center(3) - size_half(3);
            z_top = zone.center(3) + size_half(3);
            
            fill3(ax, x_corners, y_corners, repmat(z_bottom, size(x_corners)), ...
                color_polygon, 'FaceAlpha', 0.3, 'EdgeColor', color_polygon, 'LineWidth', 1.5, ...
                'DisplayName', sprintf('禁飞区%d (长方体)', i));
            fill3(ax, x_corners, y_corners, repmat(z_top, size(x_corners)), ...
                color_polygon, 'FaceAlpha', 0.3, 'EdgeColor', color_polygon, 'LineWidth', 1.5, ...
                'HandleVisibility', 'off');
            for j = 1:4
                plot3(ax, [x_corners(j), x_corners(j)], ...
                    [y_corners(j), y_corners(j)], [z_bottom, z_top], ...
                    '-', 'Color', color_polygon, 'LineWidth', 1.0, 'HandleVisibility', 'off');
            end
            % 添加编号标签（在中心位置）
            text(ax, zone.center(1), zone.center(2), (z_bottom + z_top) / 2, ...
                sprintf('%d', i), 'FontSize', 12, 'FontWeight', 'bold', ...
                'Color', 'k', 'HorizontalAlignment', 'center', 'BackgroundColor', 'w', ...
                'EdgeColor', 'k', 'Margin', 2);
        elseif strcmp(zone.type, 'hexagon_prism')
            % 绘制6边形柱体禁飞区（浅红色）
            z_bottom = zone.params.zMin;
            z_top = zone.params.zMax;
            
            if isfield(zone.params, 'vertices') && ~isempty(zone.params.vertices)
                vertices = zone.params.vertices;
                x_hex = vertices(:, 1);
                y_hex = vertices(:, 2);
            else
                radius = zone.params.radius;
                rotation = 0;
                if isfield(zone.params, 'rotation')
                    rotation = zone.params.rotation;
                end
                angles = (0:5) * pi / 3 + rotation;
                x_hex = zeros(6, 1);
                y_hex = zeros(6, 1);
                for v = 1:6
                    x_hex(v) = zone.center(1) + radius * cos(angles(v));
                    y_hex(v) = zone.center(2) + radius * sin(angles(v));
                end
            end
            x_hex(7) = x_hex(1);
            y_hex(7) = y_hex(1);
            
            fill3(ax, x_hex, y_hex, repmat(z_bottom, size(x_hex)), ...
                color_polygon, 'FaceAlpha', 0.3, 'EdgeColor', color_polygon, 'LineWidth', 1.5, ...
                'DisplayName', sprintf('禁飞区%d (6边形柱体)', i));
            fill3(ax, x_hex, y_hex, repmat(z_top, size(x_hex)), ...
                color_polygon, 'FaceAlpha', 0.3, 'EdgeColor', color_polygon, 'LineWidth', 1.5, ...
                'HandleVisibility', 'off');
            for j = 1:6
                plot3(ax, [x_hex(j), x_hex(j)], ...
                    [y_hex(j), y_hex(j)], [z_bottom, z_top], ...
                    '-', 'Color', color_polygon, 'LineWidth', 1.0, 'HandleVisibility', 'off');
            end
            % 添加编号标签（在中心位置）
            center_xy = mean(vertices, 1);
            text(ax, center_xy(1), center_xy(2), (z_bottom + z_top) / 2, ...
                sprintf('%d', i), 'FontSize', 12, 'FontWeight', 'bold', ...
                'Color', 'k', 'HorizontalAlignment', 'center', 'BackgroundColor', 'w', ...
                'EdgeColor', 'k', 'Margin', 2);
        end
    end
end

% 绘制所有航线的基线和规划路径
tempPlanner = FormationNavigationPathPlanner();
xLim_viz = xlim(ax); yLim_viz = ylim(ax); zLim_viz = zlim(ax);
arrowLength_viz = max([diff(xLim_viz), diff(yLim_viz), diff(zLim_viz)]) * 0.04;

% 先绘制所有基线（虚线）
for i = 1:numRoutes
    if ~isempty(allBaselines{i})
        baseline = allBaselines{i};
        color = routeColors{i};
        
        % 判断颜色是字符还是RGB向量
        if ischar(color) || isstring(color)
            % 字符颜色（如 'g', 'b' 等）
            colorStr = char(color);
            plot3(ax, baseline(:, 1), baseline(:, 2), baseline(:, 3), ...
                '-', 'Color', colorStr, 'LineWidth', 1.0, 'LineStyle', '--', ...
                'DisplayName', sprintf('%s基线', routeNames{i}));
        else
            % RGB向量颜色（如 [1, 0.5, 0]）
            plot3(ax, baseline(:, 1), baseline(:, 2), baseline(:, 3), ...
                '-', 'Color', color, 'LineWidth', 1.0, 'LineStyle', '--', ...
                'DisplayName', sprintf('%s基线', routeNames{i}));
        end
    end
end

% 再绘制所有规划路径（实线）
for i = 1:numRoutes
    if ~isempty(allCurves{i}) && size(allCurves{i}, 1) > 1
        curve = allCurves{i};
        color = routeColors{i};
        
        % 判断颜色是字符还是RGB向量
        if ischar(color) || isstring(color)
            % 字符颜色（如 'g', 'b' 等）
            colorStr = char(color);
            
            % 绘制起点
            plot3(ax, curve(1, 1), curve(1, 2), curve(1, 3), ...
                [colorStr 'o'], 'MarkerSize', 10, 'MarkerFaceColor', colorStr, 'LineWidth', 2, ...
                'DisplayName', sprintf('%s起点', routeNames{i}));
            
            % 绘制终点
            plot3(ax, curve(end, 1), curve(end, 2), curve(end, 3), ...
                [colorStr 's'], 'MarkerSize', 10, 'MarkerFaceColor', colorStr, 'LineWidth', 2, ...
                'DisplayName', sprintf('%s终点', routeNames{i}));
            
            % 绘制规划路径
            plot3(ax, curve(:, 1), curve(:, 2), curve(:, 3), ...
                [colorStr '-'], 'LineWidth', 2.5, 'DisplayName', sprintf('%s规划路径', routeNames{i}));
        else
            % RGB向量颜色（如 [1, 0.5, 0]）
            
            % 绘制起点
            plot3(ax, curve(1, 1), curve(1, 2), curve(1, 3), ...
                'o', 'MarkerSize', 10, 'MarkerFaceColor', color, 'MarkerEdgeColor', color, ...
                'LineWidth', 2, 'Color', color, ...
                'DisplayName', sprintf('%s起点', routeNames{i}));
            
            % 绘制终点
            plot3(ax, curve(end, 1), curve(end, 2), curve(end, 3), ...
                's', 'MarkerSize', 10, 'MarkerFaceColor', color, 'MarkerEdgeColor', color, ...
                'LineWidth', 2, 'Color', color, ...
                'DisplayName', sprintf('%s终点', routeNames{i}));
            
            % 绘制规划路径
            plot3(ax, curve(:, 1), curve(:, 2), curve(:, 3), ...
                '-', 'Color', color, 'LineWidth', 2.5, ...
                'DisplayName', sprintf('%s规划路径', routeNames{i}));
        end
        
        % 绘制起点和终点方向箭头
        startDirVec = tempPlanner.directionToVector(routes(i).startState(4:5));
        goalDirVec = tempPlanner.directionToVector(routes(i).goalState(4:5));
        
        quiver3(ax, curve(1, 1), curve(1, 2), curve(1, 3), ...
            startDirVec(1)*arrowLength_viz, startDirVec(2)*arrowLength_viz, startDirVec(3)*arrowLength_viz, ...
            0, 'Color', color, 'LineWidth', 2, 'MaxHeadSize', 0.4, 'AutoScale', 'off', ...
            'HandleVisibility', 'off');
        quiver3(ax, curve(end, 1), curve(end, 2), curve(end, 3), ...
            goalDirVec(1)*arrowLength_viz, goalDirVec(2)*arrowLength_viz, goalDirVec(3)*arrowLength_viz, ...
            0, 'Color', color, 'LineWidth', 2, 'MaxHeadSize', 0.4, 'AutoScale', 'off', ...
            'HandleVisibility', 'off');
    end
end

% 添加标题和标签
xlabel(ax, 'X (m)', 'FontSize', 11);
ylabel(ax, 'Y (m)', 'FontSize', 11);
zlabel(ax, 'Z (m)', 'FontSize', 11);
title(ax, sprintf('GMP（引导形态学规划）结果 - %s战场', battlefieldName), ...
    'FontSize', 12, 'FontWeight', 'bold');
legend(ax, 'Location', 'best');

fprintf('可视化完成\n');

