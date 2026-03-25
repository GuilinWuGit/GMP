function drawFigure3_SelectionFunction(backtrackDepths, selectionFunctionValues, ...
    selectionComponents, lambda_M, lambda_E, lambda_T, optimalK, constraintSatisfactionRates) %#ok<INUSD>
% 图3：选择函数计算与比较（两个子图：约束满足率和选择函数值）
% 参考 Show_Steps_3_3.m 中图9的实现

% 图3的图窗大小（像素）
figureWidth = 900;
figureHeight = 700;
figure('Name', '3.6 Figure 3: Selection Function Evaluation', ...
    'NumberTitle', 'off', 'Position', [100 + 2*(figureWidth+20), 100, figureWidth, figureHeight]);

% 准备数据（过滤inf值，用于显示）
S_M_data = selectionComponents.S_M;
S_E_data = selectionComponents.S_E;
S_T_data = selectionComponents.S_T;
S_total = selectionFunctionValues;

% 将inf值替换为0，以便在图中正确显示（使用0而不是NaN，确保图表能显示）
S_M_data(~isfinite(S_M_data)) = 0;
S_E_data(~isfinite(S_E_data)) = 0;
S_T_data(~isfinite(S_T_data)) = 0;
S_total(~isfinite(S_total)) = 0;

% 约束满足率数据（已经是百分比）
satisfactionAll = constraintSatisfactionRates(:)';
satisfactionAll(~isfinite(satisfactionAll)) = 0;  % 将NaN替换为0

% 使用回溯深度k作为横坐标
x_pos = backtrackDepths(:)';

% 调试输出
fprintf('    [Debug] Selection function values:\n');
for i = 1:length(backtrackDepths)
    k = backtrackDepths(i);
    if isfinite(S_total(i))
        fprintf('      k=%d: S=%.2f (S_M=%.2f, S_E=%.2f, S_T=%.2f), 约束满足率=%.1f%%\n', ...
            k, S_total(i), S_M_data(i), S_E_data(i), S_T_data(i), satisfactionAll(i));
    else
        fprintf('      k=%d: S=inf (invalid path), 约束满足率=%.1f%%\n', k, satisfactionAll(i));
    end
end

% 上子图：约束满足率
subplot(2, 1, 1);
hold on; grid on;
ax = gca;
% 确保数据是列向量
if isrow(satisfactionAll)
    satisfactionAll = satisfactionAll(:);
end
if isrow(x_pos)
    x_pos = x_pos(:);
end
bar(x_pos, satisfactionAll, 'FaceColor', [0.3 0.7 0.9], 'EdgeColor', 'k', 'LineWidth', 1, ...
    'BarWidth', 0.6);  % 柱状图宽度
ylim([0, 105]);
xlim([min(x_pos)-0.5, max(x_pos)+0.5]);
ylabel('Constraint Satisfaction Rate (%)', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
ax.FontSize = 12;
ax.FontName = 'Times New Roman';
ax.FontWeight = 'normal';
ax.XTick = x_pos;
ax.XTickLabel = arrayfun(@(k) sprintf('k=%d', k), backtrackDepths, 'UniformOutput', false);
title('Constraint Satisfaction Rate', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');

% 下子图：选择函数值（已归一化并乘权重）：S_M, S_E, S_T, S_total
subplot(2, 1, 2);
hold on; grid on;
ax = gca;
% 确保数据是列向量
if isrow(x_pos)
    x_pos = x_pos(:);
end
% 使用 grouped bar，在每个k值位置绘制一组柱状
dataMat = [S_M_data(:), S_E_data(:), S_T_data(:), S_total(:)];
% 确保dataMat没有NaN值
dataMat(~isfinite(dataMat)) = 0;
barHandles = bar(x_pos, dataMat, 'grouped');
% 设置颜色（与3.3节图9保持一致）
if length(barHandles) >= 1
    set(barHandles(1), 'FaceColor', [0.2 0.8 0.2]);   % S_M 绿色
end
if length(barHandles) >= 2
    set(barHandles(2), 'FaceColor', [0.8 0.2 0.2]);   % S_E 红色
end
if length(barHandles) >= 3
    set(barHandles(3), 'FaceColor', [0.2 0.2 0.8]);   % S_T 蓝色
end
if length(barHandles) >= 4
    set(barHandles(4), 'FaceColor', [0.6 0.6 0.6]);   % S_total 灰色
end

% 标记最优路径（直接用k值作为横坐标）
optimalIdx = find(backtrackDepths == optimalK, 1);
if ~isempty(optimalIdx) && ~isnan(S_total(optimalIdx))
    plot(optimalK, S_total(optimalIdx), ...
        'r*', 'MarkerSize', 15, 'LineWidth', 2, 'DisplayName', 'Selected');
end

xlim([min(x_pos)-0.5, max(x_pos)+0.5]);
% 设置Y轴范围，确保即使所有值都是0也能看到图表
yMax = max([max(S_M_data), max(S_E_data), max(S_T_data), max(S_total)]);
if yMax <= 0 || ~isfinite(yMax)
    yMax = 1.0;  % 如果所有值都是0或无效，设置默认范围
end
ylim([0, yMax * 1.1]);
xlabel('Backtrack Depth k', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
ylabel('Selection Function Value', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
ax.FontSize = 12;
ax.FontName = 'Times New Roman';
ax.FontWeight = 'normal';
ax.XTick = x_pos;
ax.XTickLabel = arrayfun(@(k) sprintf('k=%d', k), backtrackDepths, 'UniformOutput', false);
title('Selection Function Value', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');

leg = legend({'S_M','S_E','S_T','S_{total}','Selected'}, ...
    'Location', 'north', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
leg.AutoUpdate = 'off';  % 禁用自动更新

% 设置图3所有坐标轴的字体大小
axesHandles = findall(gcf, 'type', 'axes');
axesHandles = axesHandles(arrayfun(@(axh) ~isa(axh, 'matlab.graphics.illustration.ColorBar'), axesHandles));
for i = 1:length(axesHandles)
    axesHandles(i).FontSize = 12;
    axesHandles(i).FontName = 'Times New Roman';
    axesHandles(i).FontWeight = 'normal';
end

% 强制刷新图形，确保所有绘制完成
drawnow;
end



