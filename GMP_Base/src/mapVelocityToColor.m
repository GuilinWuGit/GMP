function color = mapVelocityToColor(vVal, vMin, vMax, cmap)
% 根据速度大小将标量 vVal 映射到 colormap 中的一种颜色

if nargin < 4 || isempty(cmap)
    cmap = jet(256);
end
nColors = size(cmap, 1);
if nColors == 0
    color = [0, 0, 1];
    return;
end

if abs(vMax - vMin) < 1e-6
    color = cmap(round(nColors/2), :);
    return;
end

vNorm = (vVal - vMin) / (vMax - vMin);
vNorm = max(0, min(1, vNorm));  % 限制在[0,1]
idx = round(vNorm * (nColors - 1)) + 1;
idx = max(1, min(nColors, idx));
color = cmap(idx, :);
end



