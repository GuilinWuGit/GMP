function M_integral = computeManeuverabilityMargin(trajectory, dt, vMin, vMax, aMax, nYMax, nZMax)
% 计算机动性裕度积分（与 3.3 节保持一致）的独立函数实现
%
% 输入：
%   trajectory: 结构体，至少包含字段
%       .p      [N×3]  位置
%       .v      [N×1]  速度模长
%       .a      [N×1]  切向/总加速度标量（用于 aMax 约束）
%       .omega  [N×1]  航向角速度（deg/s，可选）
%       .v_vec  [N×3]  速度向量（用于竖直分量加速度，可选）
%   dt:   [N×1] 相邻采样点时间步长
%   vMin, vMax: 允许的速度范围
%   aMax:       允许的加速度标量上限
%   nYMax:      横向过载上限 (g)
%   nZMax:      竖直过载上限 (g)
%
% 输出：
%   M_integral: 机动性裕度积分标量

N = numel(trajectory.v);
M_values = zeros(N,1);
g = 9.81;

for i = 1:N
    v_i = trajectory.v(i);

    % 速度裕度项（相对于 [vMin, vMax]）
    v_center = (vMin + vMax) / 2;
    v_range  = (vMax - vMin) / 2;
    if v_range > 1e-6
        margin_v = 1 - abs(v_i - v_center) / v_range;
        margin_v = max(eps, min(1, margin_v));
        M_values(i) = M_values(i) - log(margin_v);
    end

    % 切向/总加速度裕度项（相对于 aMax）
    a_i = trajectory.a(i);
    if aMax > 1e-6
        margin_a = 1 - abs(a_i) / aMax;
        margin_a = max(eps, min(1, margin_a));
        M_values(i) = M_values(i) - log(margin_a);
    end

    % 横向过载裕度（由航向角速度 omega 估算 a_y）
    if v_i > 1e-6 && isfield(trajectory, 'omega') && i <= numel(trajectory.omega)
        a_y_i = v_i * trajectory.omega(i) * pi / 180;
        a_y_max = g * nYMax;
        if a_y_max > 1e-6
            margin_a_y = 1 - abs(a_y_i) / a_y_max;
            margin_a_y = max(eps, min(1, margin_a_y));
            M_values(i) = M_values(i) - log(margin_a_y);
        end
    end

    % 竖直过载裕度（由 v_vec 的竖直分量差分得到 a_z）
    if i > 1 && i < N && isfield(trajectory, 'v_vec') ...
            && size(trajectory.v_vec,1) >= N && size(trajectory.v_vec,2) >= 3
        v_z_prev = trajectory.v_vec(i-1,3);
        v_z_next = trajectory.v_vec(i+1,3);
        dt_avg = 0.5 * (dt(i-1) + dt(i));
        if dt_avg > 1e-6
            a_z_i = (v_z_next - v_z_prev) / (2*dt_avg);
            a_z_max = g * nZMax;
            if a_z_max > 1e-6
                margin_a_z = 1 - abs(a_z_i) / a_z_max;
                margin_a_z = max(eps, min(1, margin_a_z));
                M_values(i) = M_values(i) - log(margin_a_z);
            end
        end
    end
end

M_integral = sum(M_values .* dt);
end



