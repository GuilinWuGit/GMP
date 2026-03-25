function drawObstacles(obstacle_zones, alpha)
% 绘制障碍物的辅助函数

if isempty(obstacle_zones)
    return;
end

if isstruct(obstacle_zones) && isfield(obstacle_zones, 'center')
    % 单个障碍物
    center = obstacle_zones.center;
    sizeVec = obstacle_zones.size;

    % 绘制3D盒子
    drawBox3D(center, sizeVec, [0.9, 0.4, 0.4], alpha);
elseif iscell(obstacle_zones)
    % 多个障碍物
    for i = 1:length(obstacle_zones)
        if isstruct(obstacle_zones{i}) && isfield(obstacle_zones{i}, 'center')
            center = obstacle_zones{i}.center;
            sizeVec = obstacle_zones{i}.size;
            drawBox3D(center, sizeVec, [0.9, 0.4, 0.4], alpha);
        end
    end
end
end



