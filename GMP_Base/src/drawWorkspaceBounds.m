function drawWorkspaceBounds(xRange, yRange, zRange)
% 绘制归一化工作空间立方体边界（虚线）

% 计算工作空间立方体的8个顶点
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

% 定义立方体的12条边
edges_ws = [
    1, 2; 2, 3; 3, 4; 4, 1;  % 底面4条边
    5, 6; 6, 7; 7, 8; 8, 5;  % 顶面4条边
    1, 5; 2, 6; 3, 7; 4, 8;  % 垂直4条边
];

% 绘制所有边（虚线）
for ii = 1:size(edges_ws, 1)
    plot3([vertices_ws(edges_ws(ii,1),1), vertices_ws(edges_ws(ii,2),1)], ...
          [vertices_ws(edges_ws(ii,1),2), vertices_ws(edges_ws(ii,2),2)], ...
          [vertices_ws(edges_ws(ii,1),3), vertices_ws(edges_ws(ii,2),3)], ...
          '--', 'Color', [0.6, 0.6, 0.6], 'LineWidth', 0.8, 'HandleVisibility', 'off');
end
end



