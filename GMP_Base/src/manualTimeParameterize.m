function traj = manualTimeParameterize(path, xStart, xGoal)
% manualTimeParameterize - 手动时间参数化（平滑版）
%
% 功能：在保持端点速度匹配的前提下，降低加速度突变
%
% 输入：
%   path    - 路径点数组 [N×3]
%   xStart  - 起点状态 [1×6]: [pos, vel]
%   xGoal   - 终点状态 [1×6]: [pos, vel]
%
% 输出：
%   traj    - 轨迹结构体，包含 p, v, v_vec, a, a_vec, omega, t, T 等字段

    Ns = size(path, 1);
    if Ns < 2
        traj = [];
        return;
    end
    
    % 端点速度模长
    vStartMag = norm(xStart(4:6));
    vGoalMag  = norm(xGoal(4:6));
    if vStartMag < 1e-6
        vStartMag = 60.0;  % 默认巡航速度
    end
    if vGoalMag < 1e-6
        vGoalMag = 60.0;  % 默认巡航速度
    end
    
    % 累积弧长
    sArr = zeros(Ns, 1);
    for k = 2:Ns
        ds = norm(path(k, :) - path(k-1, :));
        sArr(k) = sArr(k-1) + ds;
    end
    sTotal = sArr(end);

    % 轻量曲率光滑（端点保持不变）：
    % 仅用于后续方向/导数计算，减少局部折点导致的加速度尖峰。
    pathGeom = path;
    if Ns >= 7
        pathGeom = localCurvatureSmooth(pathGeom, 3, 0.22, 8*pi/180);
    end
    
    % 按弧长做 smoothstep 速度插值（端点斜率为 0，减小切向加速度跳变）
    if sTotal < 1e-6
        vArr = ones(Ns, 1) * (vStartMag + vGoalMag) / 2;
    else
        vArr = zeros(Ns, 1);
        for k = 1:Ns
            u = sArr(k) / sTotal;  % 归一化弧长
            alpha = 3*u^2 - 2*u^3;  % smoothstep
            vArr(k) = vStartMag + (vGoalMag - vStartMag) * alpha;
        end
    end
    
    % 先计算路径切向（基于曲率光滑后的 pathGeom），再在端点做方向平滑混合
    tangent = zeros(Ns, 3);
    for k = 1:Ns
        if k == 1
            dir = pathGeom(2, :) - pathGeom(1, :);
        elseif k == Ns
            dir = pathGeom(Ns, :) - pathGeom(Ns-1, :);
        else
            dir = 0.5 * (pathGeom(k+1, :) - pathGeom(k-1, :));
        end
        dirNorm = norm(dir);
        if dirNorm > 1e-9
            tangent(k, :) = dir / dirNorm;
        elseif k > 1
            tangent(k, :) = tangent(k-1, :);
        else
            tangent(k, :) = [1, 0, 0];
        end
    end

    % 计算速度向量（端点严格匹配输入；邻域内平滑过渡到路径切向）
    v_vec = zeros(Ns, 3);
    vStartVec = xStart(4:6);
    vGoalVec  = xGoal(4:6);
    if norm(vStartVec) > 1e-6
        dirStart = vStartVec / norm(vStartVec);
    else
        dirStart = tangent(1, :);
    end
    if norm(vGoalVec) > 1e-6
        dirGoal = vGoalVec / norm(vGoalVec);
    else
        dirGoal = tangent(Ns, :);
    end

    blendN = min(max(round(0.03 * Ns), 6), max(6, floor(Ns/4)));  % 端点混合窗口
    for k = 1:Ns
        if k == 1
            % 起点严格匹配输入速度向量
            if norm(vStartVec) > 1e-6
                v_vec(1, :) = vStartVec;
            else
                v_vec(1, :) = dirStart * vArr(1);
            end
        elseif k == Ns
            % 终点严格匹配输入速度向量
            if norm(vGoalVec) > 1e-6
                v_vec(Ns, :) = vGoalVec;
            else
                v_vec(Ns, :) = dirGoal * vArr(Ns);
            end
        else
            dirUse = tangent(k, :);
            % 起点附近：从端点方向平滑过渡到切向
            if k <= blendN
                w = (k-1) / max(blendN-1, 1);
                b = 3*w^2 - 2*w^3;
                dirUse = (1 - b) * dirStart + b * dirUse;
            end
            % 终点附近：从切向平滑过渡到端点方向
            if k >= Ns - blendN + 1
                w = (Ns-k) / max(blendN-1, 1);
                b = 3*w^2 - 2*w^3;
                dirUse = (1 - b) * dirGoal + b * dirUse;
            end
            dnorm = norm(dirUse);
            if dnorm > 1e-9
                dirUse = dirUse / dnorm;
            else
                dirUse = tangent(k, :);
            end
            v_vec(k, :) = dirUse * vArr(k);
        end
    end

    % 对速度向量做轻度平滑（保留端点严格约束）
    if Ns >= 7
        win = min(15, 2*floor(Ns/20) + 1);  % 奇数窗口
        for j = 1:3
            v_sm = movmean(v_vec(:, j), win, 'Endpoints', 'shrink');
            v_vec(2:Ns-1, j) = v_sm(2:Ns-1);
        end
        for k = 2:Ns-1
            mag = norm(v_vec(k, :));
            if mag > 1e-9
                v_vec(k, :) = v_vec(k, :) / mag * vArr(k);
            else
                v_vec(k, :) = tangent(k, :) * vArr(k);
            end
        end
        % 端点速度保持严格匹配
        if norm(vStartVec) > 1e-6
            v_vec(1, :) = vStartVec;
        end
        if norm(vGoalVec) > 1e-6
            v_vec(Ns, :) = vGoalVec;
        end
    end

    % 时间积分（拐弯处自适应放慢，抑制横/垂向加速度尖峰）
    tArr = zeros(Ns, 1);
    for k = 2:Ns
        ds = norm(path(k, :) - path(k-1, :));
        if ds < 1e-6
            dt = 0;
        else
            vPrev = norm(v_vec(k-1, :));
            vCurr = norm(v_vec(k, :));
            vAvg = 0.5 * (vPrev + vCurr);
            if vAvg < 1e-6
                dt = 0;
            else
                % 根据相邻速度方向夹角拉伸局部时间（角越大，时间越长）
                cang = dot(v_vec(k-1, :), v_vec(k, :)) / (vPrev * vCurr + 1e-12);
                cang = min(max(cang, -1), 1);
                turnAng = acos(cang);  % [0, pi]
                turnStretch = 1.0 + 3.0 * (turnAng / pi)^1.2;
                dt = (ds / vAvg) * turnStretch;
            end
        end
        tArr(k) = tArr(k-1) + dt;
    end
    
    % 计算加速度（中心差分，降低数值微分噪声）
    a_vec = zeros(Ns, 3);
    a = zeros(Ns, 1);
    for k = 2:Ns-1
        dt = tArr(k+1) - tArr(k-1);
        if dt > 1e-6
            a_vec(k, :) = (v_vec(k+1, :) - v_vec(k-1, :)) / dt;
            a(k) = norm(a_vec(k, :));
        end
    end
    if Ns >= 3
        a_vec(1, :) = a_vec(2, :);
        a_vec(Ns, :) = a_vec(Ns-1, :);
        a(1) = a(2);
        a(Ns) = a(Ns-1);
    elseif Ns == 2
        dt = tArr(2) - tArr(1);
        if dt > 1e-6
            a_vec(2, :) = (v_vec(2, :) - v_vec(1, :)) / dt;
            a_vec(1, :) = a_vec(2, :);
            a(:) = norm(a_vec(2, :));
        end
    end
    
    % 计算角速度（简化处理）
    omega = zeros(Ns, 1);
    for k = 2:Ns-1
        if vArr(k) > 1e-6
            % 计算曲率
            v1 = pathGeom(k, :) - pathGeom(k-1, :);
            v2 = pathGeom(k+1, :) - pathGeom(k, :);
            ds1 = norm(v1);
            ds2 = norm(v2);
            if ds1 > 1e-6 && ds2 > 1e-6
                v1_n = v1 / ds1;
                v2_n = v2 / ds2;
                % 简化的曲率估计
                kappa = norm(v2_n - v1_n) / (0.5 * (ds1 + ds2) + 1e-6);
                omega(k) = vArr(k) * kappa * 180 / pi;  % 转换为度/秒
            end
        end
    end
    
    % 构建轨迹结构（与 PaperSec3_3_GuidedMorphologyConstruction.m 保持一致）
    % 注意：必须用“纯数组”字段构建，否则 struct('states', cell_array, ...) 会按 cell 维度展开成结构体数组
    traj = struct(...
        'p', path, ...               % 位置数组 [Ns×3]
        'v', vArr, ...               % 速度标量数组 [Ns×1]
        'v_vec', v_vec, ...          % 速度向量数组 [Ns×3]
        'a', a, ...                  % 加速度标量数组 [Ns×1]
        'a_vec', a_vec, ...          % 加速度向量数组 [Ns×3]
        'omega', omega, ...          % 角速度数组 [Ns×1]
        't', tArr, ...               % 时间数组 [Ns×1]
        'T', tArr(end));             % 总时间（标量）
    % 状态点序列（cell 数组）单独赋值，保证 traj 为单一结构体
    states = cell(Ns, 1);
    for k = 1:Ns
        states{k} = struct(...
            'p', path(k, :), ...
            'v', v_vec(k, :), ...
            't', tArr(k));
    end
    traj.states = states;
end

function pathOut = localCurvatureSmooth(pathIn, nIter, alpha, angleThr)
% 仅在高曲率位置做拉普拉斯平滑，端点固定不动
    pathOut = pathIn;
    N = size(pathOut, 1);
    if N < 5
        return;
    end
    alpha = min(max(alpha, 0), 0.45);
    for it = 1:max(1, nIter)
        pathPrev = pathOut;
        for k = 2:N-1
            v1 = pathPrev(k, :) - pathPrev(k-1, :);
            v2 = pathPrev(k+1, :) - pathPrev(k, :);
            n1 = norm(v1); n2 = norm(v2);
            if n1 < 1e-9 || n2 < 1e-9
                continue;
            end
            cang = dot(v1, v2) / (n1*n2);
            cang = min(max(cang, -1), 1);
            ang = acos(cang);
            if ang >= angleThr
                lap = 0.5 * (pathPrev(k-1, :) + pathPrev(k+1, :)) - pathPrev(k, :);
                pathOut(k, :) = pathPrev(k, :) + alpha * lap;
            end
        end
    end
end

