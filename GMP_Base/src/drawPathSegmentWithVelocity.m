function drawPathSegmentWithVelocity(ax, path_norm, vArr, vMin, vMax, cmap, nColors, is3D, projType)
% 绘制路径，用颜色表示速度（支持 3D 和 XY/XZ/YZ 投影）

% 验证坐标轴句柄
try
    if isempty(ax) || ~ishghandle(ax) || ~isa(ax, 'matlab.graphics.axis.Axes')
        ax = gca;
    end
catch
    ax = gca;
end

% 数据验证和转换
if isempty(path_norm) || isempty(vArr)
    return;
end

% 确保 path_norm 是 Nx3 矩阵
if size(path_norm, 2) ~= 3
    if size(path_norm, 1) == 3 && size(path_norm, 2) == 1
        path_norm = path_norm';
    else
        warning('drawPathSegmentWithVelocity: path_norm 维度不正确，跳过绘制');
        return;
    end
end

% 确保 vArr 是列向量
if size(vArr, 2) > size(vArr, 1)
    vArr = vArr';
end

% 确保长度一致
Ns = size(path_norm, 1);
if length(vArr) ~= Ns
    warning('drawPathSegmentWithVelocity: path_norm 和 vArr 长度不一致，使用较短的长度');
    Ns = min(Ns, length(vArr));
    path_norm = path_norm(1:Ns, :);
    vArr = vArr(1:Ns);
end
if Ns < 2
    return;
end

% 移除 NaN/Inf
validIdx = ~(any(isnan(path_norm), 2) | any(isinf(path_norm), 2) | isnan(vArr) | isinf(vArr));
if sum(validIdx) < 2
    return;
end
path_norm = path_norm(validIdx, :);
vArr = vArr(validIdx);
Ns = size(path_norm, 1);

lw = 1.5;

% 激活坐标轴并设置 hold
try
    if ishghandle(ax) && isa(ax, 'matlab.graphics.axis.Axes')
        axes(ax);
    end
catch
    ax = gca;
end
wasHoldOn = ishold(ax);
if ~wasHoldOn
    hold(ax, 'on');
end

% 预先计算所有线段的颜色
if abs(vMax - vMin) < 1e-6
    colorIndices = ones(Ns-1, 1) * round(nColors / 2);
else
    colorIndices = zeros(Ns-1, 1);
    for k = 1:Ns-1
        vAvg = 0.5 * (vArr(k) + vArr(k+1));
        vNorm = (vAvg - vMin) / (vMax - vMin);
        vNorm = max(0, min(1, vNorm));
        colorIdx = round(vNorm * (nColors - 1)) + 1;
        colorIdx = max(1, min(nColors, colorIdx));
        colorIndices(k) = colorIdx;
    end
end

uniqueColors = unique(colorIndices);

% 根据投影类型绘制
if is3D || strcmp(projType, '3D')
    for cIdx = 1:length(uniqueColors)
        colorIdx = uniqueColors(cIdx);
        color = cmap(colorIdx, :);
        segIdx = find(colorIndices == colorIdx);
        xAll = []; yAll = []; zAll = [];
        for k = segIdx(:)'
            x1 = path_norm(k, 1); x2 = path_norm(k+1, 1);
            y1 = path_norm(k, 2); y2 = path_norm(k+1, 2);
            z1 = path_norm(k, 3); z2 = path_norm(k+1, 3);
            if ~(isnan(x1) || isnan(x2) || isnan(y1) || isnan(y2) || isnan(z1) || isnan(z2) || ...
                 isinf(x1) || isinf(x2) || isinf(y1) || isinf(y2) || isinf(z1) || isinf(z2))
                xAll = [xAll, x1, x2, NaN];
                yAll = [yAll, y1, y2, NaN];
                zAll = [zAll, z1, z2, NaN];
            end
        end
        if ~isempty(xAll)
            plot3(ax, xAll, yAll, zAll, '-', 'Color', color, 'LineWidth', lw);
        end
    end
elseif strcmp(projType, 'XY')
    for cIdx = 1:length(uniqueColors)
        colorIdx = uniqueColors(cIdx);
        color = cmap(colorIdx, :);
        segIdx = find(colorIndices == colorIdx);
        xAll = []; yAll = [];
        for k = segIdx(:)'
            x1 = path_norm(k, 1); x2 = path_norm(k+1, 1);
            y1 = path_norm(k, 2); y2 = path_norm(k+1, 2);
            if ~(isnan(x1) || isnan(x2) || isnan(y1) || isnan(y2) || ...
                 isinf(x1) || isinf(x2) || isinf(y1) || isinf(y2))
                xAll = [xAll, x1, x2, NaN];
                yAll = [yAll, y1, y2, NaN];
            end
        end
        if ~isempty(xAll)
            plot(ax, xAll, yAll, '-', 'Color', color, 'LineWidth', lw);
        end
    end
elseif strcmp(projType, 'XZ')
    for cIdx = 1:length(uniqueColors)
        colorIdx = uniqueColors(cIdx);
        color = cmap(colorIdx, :);
        segIdx = find(colorIndices == colorIdx);
        xAll = []; zAll = [];
        for k = segIdx(:)'
            x1 = path_norm(k, 1); x2 = path_norm(k+1, 1);
            z1 = path_norm(k, 3); z2 = path_norm(k+1, 3);
            if ~(isnan(x1) || isnan(x2) || isnan(z1) || isnan(z2) || ...
                 isinf(x1) || isinf(x2) || isinf(z1) || isinf(z2))
                xAll = [xAll, x1, x2, NaN];
                zAll = [zAll, z1, z2, NaN];
            end
        end
        if ~isempty(xAll)
            plot(ax, xAll, zAll, '-', 'Color', color, 'LineWidth', lw);
        end
    end
elseif strcmp(projType, 'YZ')
    for cIdx = 1:length(uniqueColors)
        colorIdx = uniqueColors(cIdx);
        color = cmap(colorIdx, :);
        segIdx = find(colorIndices == colorIdx);
        yAll = []; zAll = [];
        for k = segIdx(:)'
            y1 = path_norm(k, 2); y2 = path_norm(k+1, 2);
            z1 = path_norm(k, 3); z2 = path_norm(k+1, 3);
            if ~(isnan(y1) || isnan(y2) || isnan(z1) || isnan(z2) || ...
                 isinf(y1) || isinf(y2) || isinf(z1) || isinf(z2))
                yAll = [yAll, y1, y2, NaN];
                zAll = [zAll, z1, z2, NaN];
            end
        end
        if ~isempty(yAll)
            plot(ax, yAll, zAll, '-', 'Color', color, 'LineWidth', lw);
        end
    end
end

% 恢复 hold 状态
if ~wasHoldOn
    hold(ax, 'off');
end
end


