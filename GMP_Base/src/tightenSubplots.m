function tightenSubplots(fig)
% 调整 2x2 子图的间距，使布局更加紧凑

% 获取所有子图
axesHandles = findall(fig, 'type', 'axes');

% 移除 colorbar
axesHandles = axesHandles(arrayfun(@(ax) ~isa(ax, 'matlab.graphics.illustration.ColorBar'), axesHandles));

if numel(axesHandles) ~= 4
    return;  % 仅处理 4 个子图的情况
end

% 紧凑布局参数
gapH  = 0.01;  % 水平间距
gapV  = 0.05;  % 垂直间距
margin = 0.05; % 边缘留白

% 子图宽度和高度
subplotWidth  = (1 - 2*margin - gapH) / 2;
subplotHeight = (1 - 2*margin - gapV) / 2;

% 设置位置（注意 axesHandles 的顺序可能与创建顺序相反，这里假定为 1–4）
set(axesHandles(1), 'Position', [margin, margin + subplotHeight + gapV, subplotWidth, subplotHeight]);                 % 左上
set(axesHandles(2), 'Position', [margin + subplotWidth + gapH, margin + subplotHeight + gapV, subplotWidth, subplotHeight]); % 右上
set(axesHandles(3), 'Position', [margin, margin, subplotWidth, subplotHeight]);                                       % 左下
set(axesHandles(4), 'Position', [margin + subplotWidth + gapH, margin, subplotWidth, subplotHeight]);                % 右下
end



