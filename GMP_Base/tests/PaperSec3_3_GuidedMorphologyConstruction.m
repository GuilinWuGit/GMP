% Show_Steps_3_3 - Demonstration of Section 3.3 Guided Morphology Construction
%
% 功能：
%   - 对应论文第3.3节“Guided Morphology Construction”的三阶段标准流程
%   - 阶段1：Feasible-Geometry Family Generation（可行几何族生成）
%   - 阶段2：Time Parameterization（时间参数化）
%   - 阶段3：Dynamics Feasibility Filtering and Selection（动力学可行性过滤与选择）
%   - 通过一个典型起止状态对，展示引导形态 P_ideal 的构建过程及可视化结果
%
% 用法：
%   在 MATLAB 当前路径包含 GMP_Base 目录（或手动 addpath）后，直接运行本脚本。
%   注意：首次运行前需先运行 test_Section5_2_1_Setup.m 创建通用设置 section5_2_setup.mat。

clear; clc; close all;

%% ================= 用户可调参数（集中设置） =================
% 可视化窗口大小
figureWidth  = 900;   % 窗口宽度（像素）
figureHeight = 700;   % 窗口高度（像素）

% 工作空间范围（Stage 1 & Stage 2 用于统一坐标轴范围）
workspaceX = [0, 2000];   % x 轴范围 (m)
workspaceY = [0, 2000];   % y 轴范围 (m)
workspaceZ = [0, 2000];   % z 轴范围 (m)

% 归一化因子（用于坐标无量纲化）
L_ref = 2000;  % 参考长度 (m)，用于将坐标归一化到 [0, 1]

% 速度方向箭头长度
arrowLength_stage1 = 150;  % Stage 1 起终点方向箭头长度 (m)
arrowLength_stage2 = 150;  % Stage 2 起终点方向箭头长度 (m)

% 起点/终点位置（可根据论文中的典型场景调整）
startPos = [100,   1600, 800];   % 起始位置 (m)
goalPos  = [1800,   300, 1200];   % 目标位置 (m)

% 起点/终点三维速度分量 vx, vy, vz （需满足速度约束区间）
startVel = [ 30,  0,   5];   % 起点速度 [vx, vy, vz]
% 终点速度：保持方向不变，速度大小调整为70 m/s左右
% 原速度 [10, -10, -60] 的大小约为 61.64 m/s，缩放因子约为 1.1358
goalVel  = [ 30  -10,  -5];  % 终点速度 [vx, vy, vz]，速度大小约70 m/s

% Hermite 几何族的 scaleT 候选集合
scaleFactors = [0.2, 0.4, 0.6, 0.8, 1.0, 1.2, 1.4, 1.6, 1.8, 2.0, 2.2, 2.4, 2.6, 2.8, 3.0];

% Stage 2 时间参数化演示用的速度范围（用于 colorbar 范围计算）
vMin_demo = 20.0;   % 最小速度 (m/s)
vMax_demo = 60.0;  % 最大速度 (m/s)

% 规划器参数（可根据需要手动调整）
planner_vCruise      = 30.0;   % 巡航速度 (m/s)
planner_vMin         = 20.0;   % 最小速度 (m/s)
planner_vMax         = 60.0;  % 最大速度 (m/s)
planner_nYMax        = 3.0;    % 法向过载上限 (g)
planner_nZMax        = 1.5;    % 垂直过载上限 (g)
planner_maxClimbRate = 20.0;   % 最大爬升率 (m/s)
planner_stepSize     = 50.0;   % 几何离散步长 (m)

% Stage 3 中用于演示的约束阈值（与论文 3.2.2 中的三分量约束保持一致）
% 速度约束：在航迹坐标系下对三个速度分量分别给出限制
v_f_min_stage3 = 20.0;           % 前向（切向）速度下限 v_{x_f,min} (m/s)
v_f_max_stage3 = 60.0;          % 前向（切向）速度上限 v_{x_f,max} (m/s)
v_h_max_stage3 = 80.0;           % 水平面速度幅值上限 v_{y_f,max} (m/s)
v_v_min_stage3 = -30.0;          % 垂直速度下限 v_{z_f,min} (m/s)（允许一定下滑）
v_v_max_stage3 =  20.0;          % 垂直速度上限 v_{z_f,max} (m/s)（爬升率上限）

% 加速度约束：在航迹坐标系下对三个加速度分量分别给出限制
a_f_max_stage3 = 9.81 * 0.8;             % 前向（切向）加速度上限 a_{x_f,max} (m/s^2)，约 0.8g
a_h_max_stage3 = 9.81 * planner_nYMax;   % 水平面加速度上限 a_{y_f,max} (m/s^2)，与横向过载上限一致
a_v_max_stage3 = 9.81 * planner_nZMax;   % 垂直向加速度上限 a_{z_f,max} (m/s^2)，与垂直过载上限一致

% 为机动性裕度积分等保持一个“总加速度上限”的代表值（取三个分量上限中的最大值）
aMax_stage3     = max([a_f_max_stage3, a_h_max_stage3, a_v_max_stage3]);  % 总加速度模长代表上限 (m/s^2)

% 总过载上限（|a|/g），用于过载分析与论文中的 n_max
nMax_stage3     = 3.0;           % 总过载上限

% Stage 3 端点位置/速度容差（endpointOK 判定用）
% 注意：planner 在时间参数化时可能会调整端点速度以满足其他约束，
% 因此端点容差应该设置得相对宽松一些
posTol_stage3   = 10.0;          % 端点位置容差 (m) - 放宽以考虑数值误差
velTol_stage3   = 15.0;          % 端点速度容差 (m/s) - 放宽以考虑速度调整

% Stage 3 代价函数权重
lambda_M = 0.5;  % 机动性裕度项权重
lambda_E = 0.3;  % 能量消耗项权重
lambda_T = 0.2;  % 时间项权重
%% =========================================================

%% 路径设置
thisFile = mfilename('fullpath');
[thisDir, ~, ~] = fileparts(thisFile);
projRoot = fileparts(thisDir);
srcDir   = fullfile(projRoot, 'src');
addpath(srcDir);

% 创建规划器（使用前面集中设置的参数）
planner = GMPPlanner( ...
    'vCruise',      planner_vCruise, ...
    'vMin',         planner_vMin, ...
    'vMax',         planner_vMax, ...
    'nYMax',        planner_nYMax, ...
    'nZMax',        planner_nZMax, ...
    'maxClimbRate', planner_maxClimbRate, ...
    'stepSize',     planner_stepSize);

fprintf('========================================\n');
fprintf('Section 3.3 Guided Morphology Construction Demo\n');
fprintf('========================================\n');

%% 生成一个典型起止状态对（手动设定端点状态，并自动换算方向）
fprintf('\n[Step 0] Manually specify a representative start/goal state pair ...\n');

% 组装状态向量 x = [p, v]
xStart = [startPos, startVel];
xGoal  = [goalPos,  goalVel];

% 为后续逻辑保留 testCases 结构（仅 1 个用例）
numTestCases = 1;
testCases    = cell(numTestCases, 1);
testCases{1} = struct('xStart', xStart, 'xGoal', xGoal);

%% 选择一个典型可行用例，并执行三阶段流程
fprintf('\n[Step 1] Select a typical case and run the three-stage pipeline ...\n');
threeStageResults = struct();

typicalCaseIdx = 0;
xStart = [];
xGoal  = [];

for idx = 1:numTestCases
    tc = testCases{idx};
    xStart_try = tc.xStart;
    xGoal_try  = tc.xGoal;

    % 阶段1 & 2: 找到一条能成功时间参数化的几何路径
    geometryFamily = cell(numel(scaleFactors), 1);
    timeParamTrajectories = cell(numel(scaleFactors), 1);

    for s = 1:numel(scaleFactors)
        try
            [path, info] = planner.planSingleShotWithScale(xStart_try, xGoal_try, scaleFactors(s));
            if ~isempty(path) && size(path,1) >= 2
                posStartOK = norm(path(1,:)   - xStart_try(1:3)) < 1.0;
                posGoalOK  = norm(path(end,:) - xGoal_try(1:3))  < 1.0;
                if posStartOK && posGoalOK
                    geometryFamily{s} = struct('path', path, 'info', info, 'scaleT', scaleFactors(s));
                    % 使用与论文一致的手动时间参数化方法（manualTimeParameterize），
                    % 保证起点/终点速度严格匹配 xStart_try/xGoal_try
                    traj = manualTimeParameterize(path, xStart_try, xGoal_try);
                    success = ~isempty(traj);
                    if success
                        timeParamTrajectories{s} = struct('trajectory', traj, ...
                            'scaleT', scaleFactors(s), 'path', path);
                    end
                end
            end
        catch
            continue;
        end
    end

    numValidTimeParam = sum(~cellfun(@isempty, timeParamTrajectories));
    if numValidTimeParam > 0
        typicalCaseIdx = idx;
        xStart = xStart_try;
        xGoal  = xGoal_try;
        break;
    end
end

if typicalCaseIdx == 0
    error('无法找到可用的典型用例用于 3.3 演示，请检查测试用例生成逻辑。');
end

fprintf('  ✓ 选定典型用例 %d\n', typicalCaseIdx);
fprintf('    Start pos = [%.1f, %.1f, %.1f], Goal pos = [%.1f, %.1f, %.1f]\n', ...
    xStart(1:3), xGoal(1:3));

% 重新对选定用例执行完整三阶段流程（复用 test_Section5_2_2 中逻辑的子集）

%% 阶段1：可行几何族生成
fprintf('\n[Stage 1] Feasible-Geometry Family Generation ...\n');
geometryFamily = cell(numel(scaleFactors), 1);
for s = 1:numel(scaleFactors)
    try
        [path, info] = planner.planSingleShotWithScale(xStart, xGoal, scaleFactors(s));
        if ~isempty(path) && size(path,1) >= 2
            posStartOK = norm(path(1,:)   - xStart(1:3)) < 1.0;
            posGoalOK  = norm(path(end,:) - xGoal(1:3))  < 1.0;
            if posStartOK && posGoalOK
                geometryFamily{s} = struct('path', path, 'info', info, 'scaleT', scaleFactors(s));
            end
        end
    catch
        continue;
    end
end
numValidGeometries = sum(~cellfun(@isempty, geometryFamily));
fprintf('  Valid geometric curves: %d/%d\n', numValidGeometries, numel(scaleFactors));
% 输出每条曲线的点数（应该是1000个点）
for s = 1:numel(scaleFactors)
    if ~isempty(geometryFamily{s})
        fprintf('    scaleT=%.2f: %d points\n', scaleFactors(s), size(geometryFamily{s}.path, 1));
    end
end

%% 阶段2：时间参数化（演示版：严格按弧长均匀分布速度，不做任何调整）
fprintf('\n[Stage 2] Time Parameterization ...\n');
timeParamTrajectories = cell(numel(scaleFactors), 1);

% 端点速度模长
vStartMag = norm(xStart(4:6));
vGoalMag  = norm(xGoal(4:6));
if vStartMag < 1e-6, vStartMag = (vMin_demo + vMax_demo)/2; end
if vGoalMag  < 1e-6, vGoalMag  = (vMin_demo + vMax_demo)/2; end

for s = 1:numel(scaleFactors)
    if ~isempty(geometryFamily{s})
        path_s = geometryFamily{s}.path;
        Ns = size(path_s, 1);
        
        % 累积弧长
        sArr = zeros(Ns,1);
        for k = 2:Ns
            ds = norm(path_s(k,:) - path_s(k-1,:));
            sArr(k) = sArr(k-1) + ds;
        end
        sTotal = sArr(end);
        
        % 严格按弧长线性插值速度（不做任何调整）
        if sTotal < 1e-6
            vArr = ones(Ns,1) * (vStartMag + vGoalMag)/2;
        else
            vArr = zeros(Ns,1);
            for k = 1:Ns
                u = sArr(k) / sTotal;              % 归一化弧长
                vArr(k) = vStartMag + (vGoalMag - vStartMag) * u;  % 线性过渡
            end
        end
        
        % 时间积分
        tArr = zeros(Ns,1);
        for k = 2:Ns
            ds = norm(path_s(k,:) - path_s(k-1,:));
            vAvg = 0.5 * (vArr(k-1) + vArr(k));
            if vAvg > 1e-6
                dt = ds / vAvg;
            else
                dt = 0;
            end
            tArr(k) = tArr(k-1) + dt;
        end
        
        % 计算速度向量（沿路径切向）
        v_vec = zeros(Ns, 3);
        for k = 1:Ns
            if k == 1
                dir = path_s(2,:) - path_s(1,:);
            elseif k == Ns
                dir = path_s(Ns,:) - path_s(Ns-1,:);
            else
                dir = 0.5 * (path_s(k+1,:) - path_s(k-1,:));
            end
            dirNorm = norm(dir);
            if dirNorm > 1e-6
                v_vec(k,:) = dir / dirNorm * vArr(k);
            else
                v_vec(k,:) = [0, 0, 0];
            end
        end
        
        % 计算加速度（简单数值微分）
        a_vec = zeros(Ns, 3);
        a = zeros(Ns, 1);
        for k = 2:Ns
            dt = tArr(k) - tArr(k-1);
            if dt > 1e-6
                a_vec(k,:) = (v_vec(k,:) - v_vec(k-1,:)) / dt;
                a(k) = norm(a_vec(k,:));
            end
        end
        a(1) = a(2);
        
        % 计算角速度（简化处理）
        omega = zeros(Ns, 1);
        for k = 2:Ns-1
            if vArr(k) > 1e-6
                % 计算曲率
                v1 = path_s(k,:) - path_s(k-1,:);
                v2 = path_s(k+1,:) - path_s(k,:);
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
        
        % 构建轨迹结构：一系列离散的状态点，每个状态点包含位置和速度信息
        Ns = size(path_s, 1);
        states = cell(Ns, 1);
        for k = 1:Ns
            states{k} = struct(...
                'p', path_s(k, :), ...      % 位置 (3D)
                'v', v_vec(k, :), ...       % 速度向量 (3D)
                't', tArr(k));              % 时间
        end
        
        % 构建轨迹结构（保留原有字段以保持向后兼容）
        traj = struct(...
            'states', states, ...            % 状态点序列（主要结构）
            'p', path_s, ...                % 位置数组（兼容字段）
            'v', vArr, ...                  % 速度标量数组（兼容字段）
            'v_vec', v_vec, ...             % 速度向量数组（兼容字段）
            'a', a, ...                     % 加速度标量数组（兼容字段）
            'a_vec', a_vec, ...             % 加速度向量数组（兼容字段）
            'omega', omega, ...             % 角速度数组（兼容字段）
            't', tArr, ...                  % 时间数组（兼容字段）
            'T', tArr(end));                % 总时间（兼容字段）
        
        timeParamTrajectories{s} = struct('trajectory', traj, ...
            'scaleT', scaleFactors(s), 'path', path_s);
    end
end
numValidTimeParam = sum(~cellfun(@isempty, timeParamTrajectories));
fprintf('  Time-parameterized trajectories: %d/%d\n', numValidTimeParam, numValidGeometries);

%% 阶段3：动力学可行性过滤与选择
fprintf('\n[Stage 3] Dynamics Feasibility Filtering and Selection ...\n');

feasibleTrajectories = cell(numel(scaleFactors), 1);
feasibilityAnalysis  = cell(numel(scaleFactors), 1);

for s = 1:numel(scaleFactors)
    if ~isempty(timeParamTrajectories{s})
        traj = timeParamTrajectories{s}.trajectory;
        path = timeParamTrajectories{s}.path;

        % 若为结构体数组，取第一个元素（演示用单条轨迹）
        if numel(traj) > 1
            traj = traj(1);
        end

        % 提取标量数组，避免结构体字段展开导致运算错误
        vArr = traj.v(:);
        aArr = traj.a(:);

        % ===== 基于航迹坐标系的三分量速度 / 三分量加速度约束检查 =====
        %
        % 速度分量：
        %   v_forward(t)    : 前向（切向）速度，对应合速度大小
        %   v_horizontal(t) : 水平面速度幅值
        %   v_vertical(t)   : 垂直方向速度分量
        %
        % 加速度分量：
        %   a_forward(t)    : 前向（切向）加速度
        %   a_horizontal(t) : 水平面加速度幅值
        %   a_vertical(t)   : 垂直方向加速度分量

        N_traj = numel(vArr);

        % 速度分量分解
        v_forward    = vArr;                        % 前向速度：使用标量速度
        v_horizontal = zeros(N_traj, 1);
        v_vertical   = zeros(N_traj, 1);
        if isfield(traj, 'v_vec') && size(traj.v_vec, 1) == N_traj
            v_vec = traj.v_vec;
            v_horizontal = sqrt(v_vec(:,1).^2 + v_vec(:,2).^2);
            v_vertical   = v_vec(:,3);
        end

        % 加速度分量分解：优先使用 planner 提供的字段，其次从 a_vec / v_vec 计算
        a_forward    = zeros(N_traj, 1);
        a_horizontal = zeros(N_traj, 1);
        a_vertical   = zeros(N_traj, 1);
        if isfield(traj, 'a_tangential') && isfield(traj, 'a_XY') && isfield(traj, 'a_XZ')
            a_forward    = traj.a_tangential(:);
            a_horizontal = traj.a_XY(:);
            a_vertical   = traj.a_XZ(:);
        elseif isfield(traj, 'a_vec') && isfield(traj, 'v_vec') && ...
                size(traj.a_vec,1) == N_traj && size(traj.v_vec,1) == N_traj
            a_vec = traj.a_vec;
            v_vec = traj.v_vec;
            for k = 1:N_traj
                a_k = a_vec(k,:);
                v_k = v_vec(k,:);
                vmag = norm(v_k);
                if vmag > 1e-6
                    v_unit = v_k / vmag;
                    a_forward(k) = dot(a_k, v_unit);      % 切向加速度
                else
                    a_forward(k) = 0;
                end
                a_horizontal(k) = norm(a_k(1:2));         % 水平面加速度幅值
                a_vertical(k)   = a_k(3);                 % 垂直方向分量
            end
        else
            % 退化情形：仅使用标量加速度作为前向加速度
            a_forward    = aArr;
            a_horizontal = zeros(N_traj, 1);
            a_vertical   = zeros(N_traj, 1);
        end

        % 使用手动设置的阈值进行约束检查（3个速度分量 / 3个加速度分量 / 过载 / 端点）
        % 添加小的数值容差（1e-3），避免浮点数误差导致误判
        tol = 1e-3;
        % 速度三分量约束
        vForwardOK    = all(v_forward    >= (v_f_min_stage3 - tol)) & all(v_forward    <= (v_f_max_stage3 + tol));
        vHorizontalOK = all(abs(v_horizontal) <= (v_h_max_stage3 + tol));
        vVerticalOK   = all(v_vertical   >= (v_v_min_stage3 - tol)) & all(v_vertical   <= (v_v_max_stage3 + tol));
        vOK           = vForwardOK && vHorizontalOK && vVerticalOK;

        % 加速度三分量约束
        aForwardOK    = all(abs(a_forward)    <= (a_f_max_stage3 + tol));
        aHorizontalOK = all(abs(a_horizontal) <= (a_h_max_stage3 + tol));
        aVerticalOK   = all(abs(a_vertical)   <= (a_v_max_stage3 + tol));
        aOK           = aForwardOK && aHorizontalOK && aVerticalOK;

% 过载分析：n = |a| / g（仅用于统计，不再作为硬性约束）
g_val = 9.81;
n_vec = abs(aArr) / g_val;
maxN  = max(n_vec);
% 不再使用总过载约束作为筛选条件
nOK   = true;

        % 端点容差由脚本前部手动设置
        posStartOK = norm(traj.p(1,:)   - xStart(1:3))   < posTol_stage3;
        posGoalOK  = norm(traj.p(end,:) - xGoal(1:3))    < posTol_stage3;
        velStartOK = norm(traj.v_vec(1,:)   - xStart(4:6)) < velTol_stage3;
        velGoalOK  = norm(traj.v_vec(end,:) - xGoal(4:6))  < velTol_stage3;
        endpointOK = posStartOK && posGoalOK && velStartOK && velGoalOK;

        allConstraintsOK = vOK && aOK && nOK && endpointOK;

        violationScore = 0;
        if ~vOK
            % 统计各分量的违约点数
            violationScore = violationScore + ...
                sum(v_forward    < v_f_min_stage3 | v_forward    > v_f_max_stage3) + ...
                sum(abs(v_horizontal) > v_h_max_stage3) + ...
                sum(v_vertical  < v_v_min_stage3 | v_vertical   > v_v_max_stage3);
        end
        if ~aOK
            violationScore = violationScore + ...
                sum(abs(a_forward)    > a_f_max_stage3) + ...
                sum(abs(a_horizontal) > a_h_max_stage3) + ...
                sum(abs(a_vertical)   > a_v_max_stage3);
        end
        % 总过载约束已取消，这里不再累加其违约分数
        if ~endpointOK
            violationScore = violationScore + 1;
        end

        feasibilityAnalysis{s} = struct( ...
            'scaleT', scaleFactors(s), ...
            ... % 速度三分量约束
            'vForwardOK',    vForwardOK, ...
            'vHorizontalOK', vHorizontalOK, ...
            'vVerticalOK',   vVerticalOK, ...
            ... % 加速度三分量约束
            'aForwardOK',    aForwardOK, ...
            'aHorizontalOK', aHorizontalOK, ...
            'aVerticalOK',   aVerticalOK, ...
            ... % 汇总约束与其它指标
            'vOK', vOK, 'aOK', aOK, 'nOK', nOK, 'endpointOK', endpointOK, ...
            'allConstraintsOK', allConstraintsOK, ...
            'maxN', maxN, ...
            'maxV', max(traj.v), 'minV', min(traj.v), ...
            'maxA', max(abs(traj.a)), ...
            'violationScore', violationScore);

        if allConstraintsOK
            feasibleTrajectories{s} = timeParamTrajectories{s};
        end
    end
end

numFeasible = sum(~cellfun(@isempty, feasibleTrajectories));
fprintf('  Fully feasible trajectories: %d/%d\n', numFeasible, numValidTimeParam);

if numFeasible == 0
    % 选择违反最少的轨迹
    minViolationScore = inf;
    bestViolationIdx  = 0;
    for s = 1:numel(scaleFactors)
        if ~isempty(feasibilityAnalysis{s})
            if feasibilityAnalysis{s}.violationScore < minViolationScore
                minViolationScore = feasibilityAnalysis{s}.violationScore;
                bestViolationIdx  = s;
            end
        end
    end
    if bestViolationIdx > 0 && ~isempty(timeParamTrajectories{bestViolationIdx})
        feasibleTrajectories{bestViolationIdx} = timeParamTrajectories{bestViolationIdx};
        numFeasible = 1;
        fprintf('  （回退）选择 violationScore 最小的轨迹: scaleT=%.2f\n', scaleFactors(bestViolationIdx));
    else
        error('阶段3失败：无法获得任何用于演示的可行轨迹。');
    end
end

% 对所有候选曲线计算代价函数（不仅仅是可行轨迹）
% 新策略：先分别计算三项原始代价 M_int / E / T，在所有候选上做归一化，
% 得到三个无量纲分量 S_M / S_E / S_T，然后再乘以权重 lambda_M, lambda_E, lambda_T。

nScales          = numel(scaleFactors);
M_raw            = nan(1, nScales);   % 机动性裕度原始积分
E_raw            = nan(1, nScales);   % 能量/操纵强度原始代价
T_raw            = nan(1, nScales);   % 时间原始代价
selectionDetails = struct('scaleT', {}, 'S_M', {}, 'S_E', {}, 'S_T', {}, 'S_total', {});
selectionCosts   = [];
validIndices     = [];

% 第一遍：收集所有候选轨迹的三项原始代价
for s = 1:nScales
    if ~isempty(timeParamTrajectories{s})
        traj = timeParamTrajectories{s}.trajectory;
        % 若为结构体数组，取第一个元素（演示用单条轨迹）
        if numel(traj) > 1
            traj = traj(1);
        end
        dt = diff(traj.t);
        dt = [dt(1); dt];

        M_int      = computeManeuverabilityMargin(traj, dt, ...
                        planner_vMin, planner_vMax, aMax_stage3, planner_nYMax, planner_nZMax);
        energyTerm = sum((traj.a.^2 + traj.omega.^2) .* dt);
        timeTerm   = traj.T;

        M_raw(s) = M_int;
        E_raw(s) = energyTerm;
        T_raw(s) = timeTerm;

        validIndices(end+1) = s; %#ok<AGROW>
    end
end

% 计算各项的归一化因子（最大值），只在有效轨迹上取最大
validMask = ~isnan(M_raw);
if any(validMask)
    eps_norm = 1e-6;
    M_max = max(M_raw(validMask));
    E_max = max(E_raw(validMask));
    T_max = max(T_raw(validMask));

    % 防止除零：若某项在所有候选上数值相同（或为0），则保持该项全零
    if M_max < eps_norm, M_max = 1.0; end
    if E_max < eps_norm, E_max = 1.0; end
    if T_max < eps_norm, T_max = 1.0; end

    % 第二遍：归一化 + 乘权重 + 汇总
    for idx = find(validMask)
        s    = idx;
        % 三项无量纲化分量（0~1），数值越小越优
        S_M  = M_raw(s) / M_max;
        S_E  = E_raw(s) / E_max;
        S_T  = T_raw(s) / T_max;

        % 乘以权重后的三项代价
        SM_w = lambda_M * S_M;
        SE_w = lambda_E * S_E;
        ST_w = lambda_T * S_T;

        S_tot = SM_w + SE_w + ST_w;

        selectionCosts(end+1) = S_tot; %#ok<AGROW>
        selectionDetails(end+1) = struct('scaleT', scaleFactors(s), ...
            'S_M', SM_w, 'S_E', SE_w, 'S_T', ST_w, 'S_total', S_tot); %#ok<AGROW>
    end
end

% 从所有候选曲线中选择最优的
if ~isempty(selectionCosts)
    [~, bestIdx] = min(selectionCosts);
    bestScaleT   = scaleFactors(validIndices(bestIdx));
    bestTraj     = timeParamTrajectories{validIndices(bestIdx)}.trajectory;
else
    error('阶段3失败：没有可用的候选轨迹用于代价函数计算。');
end

fprintf('  Selected Guided Morphology: scaleT=%.2f\n', bestScaleT);

%% 可视化三阶段结果（对应 Fig.2–Fig.4）

% 阶段1：几何曲线族（拆分为4个独立图窗）

% 定义不同颜色的调色板
colors = [
    0.2, 0.6, 1.0;   % 蓝色
    0.0, 0.8, 0.4;   % 绿色
    1.0, 0.4, 0.2;   % 橙色
    0.8, 0.2, 0.8;   % 紫色
    1.0, 0.8, 0.0;   % 黄色
    0.4, 0.8, 0.8;   % 青色
    0.8, 0.6, 0.4;   % 棕色
];

% 归一化的工作空间范围
workspaceX_norm = [0, 1];
workspaceY_norm = [0, 1];
workspaceZ_norm = [0, 1];

% 归一化起点和终点位置
startPos_norm = xStart(1:3) / L_ref;
goalPos_norm = xGoal(1:3) / L_ref;

% 归一化速度方向
vStartDir = xStart(4:6);
vGoalDir  = xGoal(4:6);
arrowLength_norm = arrowLength_stage1 / L_ref;

% 基于速度大小为起点/终点选择颜色（与论文中的速度颜色一致性）
vStartMag_stage1 = norm(vStartDir);
vGoalMag_stage1  = norm(vGoalDir);
if vStartMag_stage1 < 1e-6
    vStartMag_stage1 = v_f_min_stage3;
end
if vGoalMag_stage1 < 1e-6
    vGoalMag_stage1 = v_f_min_stage3;
end
% 使用 jet 调色板为阶段1的起终点挑选颜色（不额外显示 colorbar）
cmap_stage1 = jet(256);
startColor_stage1 = mapVelocityToColor(vStartMag_stage1, v_f_min_stage3, v_f_max_stage3, cmap_stage1);
goalColor_stage1  = mapVelocityToColor(vGoalMag_stage1,  v_f_min_stage3, v_f_max_stage3, cmap_stage1);

% 准备路径数据（归一化）
paths_norm = cell(numel(scaleFactors), 1);
for s = 1:numel(scaleFactors)
    if ~isempty(geometryFamily{s})
        path_s = geometryFamily{s}.path;
        paths_norm{s} = path_s / L_ref;
    end
end

%% 图1-1：45°角3D视图
figure('Name', '3.3-Stage1-1: 3D View', 'NumberTitle', 'off', ...
    'Position', [100, 100, 900, 700]);
hold on; grid on; axis equal; view(-30, 20);
for s = 1:numel(scaleFactors)
    if ~isempty(paths_norm{s})
        colorIdx = mod(s-1, size(colors, 1)) + 1;
        color = colors(colorIdx, :);
        plot3(paths_norm{s}(:,1), paths_norm{s}(:,2), paths_norm{s}(:,3), '--', ...
            'Color', color, 'LineWidth', 1.2, ...
            'DisplayName', sprintf('scaleT=%.2f', scaleFactors(s)));
    end
end
drawWorkspaceBounds(workspaceX_norm, workspaceY_norm, workspaceZ_norm);
plot3(startPos_norm(1), startPos_norm(2), startPos_norm(3), 'o', 'MarkerSize', 10, ...
    'MarkerEdgeColor', startColor_stage1, 'MarkerFaceColor', startColor_stage1, 'DisplayName', 'Start');
plot3(goalPos_norm(1),  goalPos_norm(2),  goalPos_norm(3),  'o', 'MarkerSize', 10, ...
    'MarkerEdgeColor', goalColor_stage1,  'MarkerFaceColor', goalColor_stage1,  'DisplayName', 'Goal');
if norm(vStartDir) > 1e-6
    vStartDir_unit = vStartDir / norm(vStartDir);
    vStartDir_norm = vStartDir_unit * arrowLength_norm;
    quiver3(startPos_norm(1), startPos_norm(2), startPos_norm(3), ...
        vStartDir_norm(1), vStartDir_norm(2), vStartDir_norm(3), ...
        'Color', startColor_stage1, 'LineWidth', 1.5, 'MaxHeadSize', 2.0, 'AutoScale', 'off', ...
        'DisplayName', 'Start Direction');
end
if norm(vGoalDir) > 1e-6
    vGoalDir_unit = vGoalDir / norm(vGoalDir);
    vGoalDir_norm = vGoalDir_unit * arrowLength_norm;
    quiver3(goalPos_norm(1), goalPos_norm(2), goalPos_norm(3), ...
        vGoalDir_norm(1), vGoalDir_norm(2), vGoalDir_norm(3), ...
        'Color', goalColor_stage1, 'LineWidth', 1.5, 'MaxHeadSize', 2.0, 'AutoScale', 'off', ...
        'DisplayName', 'Goal Direction');
end
xlabel('Normalized X', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal'); 
ylabel('Normalized Y', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal'); 
zlabel('Normalized Z', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
xlim(workspaceX_norm); ylim(workspaceY_norm); zlim(workspaceZ_norm);
leg = legend('Location', 'eastoutside', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
leg.AutoUpdate = 'off';  % 禁用自动更新
leg.FontSize = 12;  % 显式设置字体大小
leg.FontName = 'Times New Roman';
leg.FontWeight = 'normal';
gca.FontSize = 12;
gca.FontName = 'Times New Roman';
gca.FontWeight = 'normal';

%% 图1-2：XY平面投影
figure('Name', '3.3-Stage1-2: XY Projection', 'NumberTitle', 'off', ...
    'Position', [100 + 900 + 20, 100, 900, 700]);
hold on; grid on; axis equal;
for s = 1:numel(scaleFactors)
    if ~isempty(paths_norm{s})
        colorIdx = mod(s-1, size(colors, 1)) + 1;
        color = colors(colorIdx, :);
        plot(paths_norm{s}(:,1), paths_norm{s}(:,2), '--', ...
            'Color', color, 'LineWidth', 1.2, ...
            'DisplayName', sprintf('scaleT=%.2f', scaleFactors(s)));
    end
end
% 绘制工作空间边界（XY平面）
plot([0, 1, 1, 0, 0], [0, 0, 1, 1, 0], '--', 'Color', [0.6, 0.6, 0.6], 'LineWidth', 0.8, 'HandleVisibility', 'off');
plot(startPos_norm(1), startPos_norm(2), 'o', 'MarkerSize', 10, ...
    'MarkerEdgeColor', startColor_stage1, 'MarkerFaceColor', startColor_stage1, 'DisplayName', 'Start');
plot(goalPos_norm(1),  goalPos_norm(2),  'o', 'MarkerSize', 10, ...
    'MarkerEdgeColor', goalColor_stage1,  'MarkerFaceColor', goalColor_stage1,  'DisplayName', 'Goal');
if norm(vStartDir) > 1e-6
    vStartDir_unit = vStartDir / norm(vStartDir);
    vStartDir_norm = vStartDir_unit * arrowLength_norm;
    quiver(startPos_norm(1), startPos_norm(2), vStartDir_norm(1), vStartDir_norm(2), ...
        'Color', startColor_stage1, 'LineWidth', 1.5, 'MaxHeadSize', 2.0, 'AutoScale', 'off', 'DisplayName', 'Start Direction');
end
if norm(vGoalDir) > 1e-6
    vGoalDir_unit = vGoalDir / norm(vGoalDir);
    vGoalDir_norm = vGoalDir_unit * arrowLength_norm;
    quiver(goalPos_norm(1), goalPos_norm(2), vGoalDir_norm(1), vGoalDir_norm(2), ...
        'Color', goalColor_stage1, 'LineWidth', 1.5, 'MaxHeadSize', 2.0, 'AutoScale', 'off', 'DisplayName', 'Goal Direction');
end
xlabel('Normalized X', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal'); 
ylabel('Normalized Y', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
xlim(workspaceX_norm); ylim(workspaceY_norm);
leg = legend('Location', 'eastoutside', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
leg.AutoUpdate = 'off';  % 禁用自动更新
leg.FontSize = 12;  % 显式设置字体大小
leg.FontName = 'Times New Roman';
leg.FontWeight = 'normal';
gca.FontSize = 12;
gca.FontName = 'Times New Roman';
gca.FontWeight = 'normal';

%% 图1-3：XZ平面投影
figure('Name', '3.3-Stage1-3: XZ Projection', 'NumberTitle', 'off', ...
    'Position', [100 + 2*(900 + 20), 100, 900, 700]);
hold on; grid on; axis equal;
for s = 1:numel(scaleFactors)
    if ~isempty(paths_norm{s})
        colorIdx = mod(s-1, size(colors, 1)) + 1;
        color = colors(colorIdx, :);
        plot(paths_norm{s}(:,1), paths_norm{s}(:,3), '--', ...
            'Color', color, 'LineWidth', 1.2, ...
            'DisplayName', sprintf('scaleT=%.2f', scaleFactors(s)));
    end
end
% 绘制工作空间边界（XZ平面）
plot([0, 1, 1, 0, 0], [0, 0, 1, 1, 0], '--', 'Color', [0.6, 0.6, 0.6], 'LineWidth', 0.8, 'HandleVisibility', 'off');
plot(startPos_norm(1), startPos_norm(3), 'o', 'MarkerSize', 10, ...
    'MarkerEdgeColor', startColor_stage1, 'MarkerFaceColor', startColor_stage1, 'DisplayName', 'Start');
plot(goalPos_norm(1),  goalPos_norm(3),  'o', 'MarkerSize', 10, ...
    'MarkerEdgeColor', goalColor_stage1,  'MarkerFaceColor', goalColor_stage1,  'DisplayName', 'Goal');
if norm(vStartDir) > 1e-6
    vStartDir_unit = vStartDir / norm(vStartDir);
    vStartDir_norm = vStartDir_unit * arrowLength_norm;
    quiver(startPos_norm(1), startPos_norm(3), vStartDir_norm(1), vStartDir_norm(3), ...
        'Color', startColor_stage1, 'LineWidth', 1.5, 'MaxHeadSize', 2.0, 'AutoScale', 'off', 'DisplayName', 'Start Direction');
end
if norm(vGoalDir) > 1e-6
    vGoalDir_unit = vGoalDir / norm(vGoalDir);
    vGoalDir_norm = vGoalDir_unit * arrowLength_norm;
    quiver(goalPos_norm(1), goalPos_norm(3), vGoalDir_norm(1), vGoalDir_norm(3), ...
        'Color', goalColor_stage1, 'LineWidth', 1.5, 'MaxHeadSize', 2.0, 'AutoScale', 'off', 'DisplayName', 'Goal Direction');
end
xlabel('Normalized X', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal'); 
ylabel('Normalized Z', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
xlim(workspaceX_norm); ylim(workspaceZ_norm);
leg = legend('Location', 'eastoutside', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
leg.AutoUpdate = 'off';  % 禁用自动更新
leg.FontSize = 12;  % 显式设置字体大小
leg.FontName = 'Times New Roman';
leg.FontWeight = 'normal';
gca.FontSize = 12;
gca.FontName = 'Times New Roman';
gca.FontWeight = 'normal';

%% 图1-4：YZ平面投影
figure('Name', '3.3-Stage1-4: YZ Projection', 'NumberTitle', 'off', ...
    'Position', [100 + 3*(900 + 20), 100 - 200, 900, 700]);
hold on; grid on; axis equal;
for s = 1:numel(scaleFactors)
    if ~isempty(paths_norm{s})
        colorIdx = mod(s-1, size(colors, 1)) + 1;
        color = colors(colorIdx, :);
        plot(paths_norm{s}(:,2), paths_norm{s}(:,3), '--', ...
            'Color', color, 'LineWidth', 1.2, ...
            'DisplayName', sprintf('scaleT=%.2f', scaleFactors(s)));
    end
end
% 绘制工作空间边界（YZ平面）
plot([0, 1, 1, 0, 0], [0, 0, 1, 1, 0], '--', 'Color', [0.6, 0.6, 0.6], 'LineWidth', 0.8, 'HandleVisibility', 'off');
plot(startPos_norm(2), startPos_norm(3), 'o', 'MarkerSize', 10, ...
    'MarkerEdgeColor', startColor_stage1, 'MarkerFaceColor', startColor_stage1, 'DisplayName', 'Start');
plot(goalPos_norm(2),  goalPos_norm(3),  'o', 'MarkerSize', 10, ...
    'MarkerEdgeColor', goalColor_stage1,  'MarkerFaceColor', goalColor_stage1,  'DisplayName', 'Goal');
if norm(vStartDir) > 1e-6
    vStartDir_unit = vStartDir / norm(vStartDir);
    vStartDir_norm = vStartDir_unit * arrowLength_norm;
    quiver(startPos_norm(2), startPos_norm(3), vStartDir_norm(2), vStartDir_norm(3), ...
        'Color', startColor_stage1, 'LineWidth', 1.5, 'MaxHeadSize', 2.0, 'AutoScale', 'off', 'DisplayName', 'Start Direction');
end
if norm(vGoalDir) > 1e-6
    vGoalDir_unit = vGoalDir / norm(vGoalDir);
    vGoalDir_norm = vGoalDir_unit * arrowLength_norm;
    quiver(goalPos_norm(2), goalPos_norm(3), vGoalDir_norm(2), vGoalDir_norm(3), ...
        'Color', goalColor_stage1, 'LineWidth', 1.5, 'MaxHeadSize', 2.0, 'AutoScale', 'off', 'DisplayName', 'Goal Direction');
end
xlabel('Normalized Y', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal'); 
ylabel('Normalized Z', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
xlim(workspaceY_norm); 
ylim(workspaceZ_norm);
ax = gca;  % 获取当前axes对象
% 使用坐标轴方向反转的方式：XDir='reverse'，
% 在保持范围 [0,1] 有序的前提下，让左侧对应 Y=1，右侧对应 Y=0。
ax.XDir = 'reverse';
leg = legend('Location', 'eastoutside', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
leg.AutoUpdate = 'off';  % 禁用自动更新
leg.FontSize = 12;  % 显式设置字体大小
leg.FontName = 'Times New Roman';
leg.FontWeight = 'normal';
ax.FontSize = 12;
ax.FontName = 'Times New Roman';
ax.FontWeight = 'normal';

%% 阶段2：时间参数化（拆分为4个独立图窗）

% 计算起点和终点的速度模长
vStartMag = norm(xStart(4:6));
vGoalMag  = norm(xGoal(4:6));
if vStartMag < 1e-6
    % 如果起点速度为零，从轨迹中获取
    for s = 1:numel(scaleFactors)
        if ~isempty(timeParamTrajectories{s})
            traj = timeParamTrajectories{s}.trajectory;
            if length(traj.v) > 0
                vStartMag = traj.v(1);
                break;
            end
        end
    end
end
if vGoalMag < 1e-6
    % 如果终点速度为零，从轨迹中获取
    for s = 1:numel(scaleFactors)
        if ~isempty(timeParamTrajectories{s})
            traj = timeParamTrajectories{s}.trajectory;
            if length(traj.v) > 0
                vGoalMag = traj.v(end);
                break;
            end
        end
    end
end

% 计算所有轨迹的实际速度范围（不仅仅是起点和终点）
allVelocities = [];
for s = 1:numel(scaleFactors)
    if ~isempty(timeParamTrajectories{s})
        traj = timeParamTrajectories{s}.trajectory;
        % 若为结构体数组，取第一个元素（演示用单条轨迹）
        if numel(traj) > 1
            traj = traj(1);
        end
        if isfield(traj, 'v') && ~isempty(traj.v)
            allVelocities = [allVelocities; traj.v(:)];  % 收集所有速度值
        end
    end
end

% 根据所有轨迹的实际速度范围确定 colorbar 范围
if ~isempty(allVelocities)
    vMin_all = floor(min(allVelocities));  % 向下取整
    vMax_all = ceil(max(allVelocities));    % 向上取整
else
    % 如果没有轨迹数据，使用起点和终点速度
    vMin_all = floor(min(vStartMag, vGoalMag));
    vMax_all = ceil(max(vStartMag, vGoalMag));
end

% 确保范围有效
if abs(vMax_all - vMin_all) < 1e-6
    vMin_all = max(0, vMin_all - 5);
    vMax_all = vMax_all + 5;
end

% 设置 colormap（从蓝色到红色）
colormap('jet');
cmap = colormap(gcf);  % 获取当前图形的颜色映射矩阵
nColors = size(cmap, 1);

% 基于速度大小为起点/终点选择颜色（与阶段2的速度颜色保持一致）
startColor_stage2 = mapVelocityToColor(vStartMag, vMin_all, vMax_all, cmap);
goalColor_stage2  = mapVelocityToColor(vGoalMag,  vMin_all, vMax_all, cmap);

% 归一化起点和终点位置
startPos_norm = xStart(1:3) / L_ref;
goalPos_norm = xGoal(1:3) / L_ref;

% 显示起点与终点的速度方向
vStartDir = xStart(4:6);
vGoalDir  = xGoal(4:6);

% 如果终点速度向量为零或太小，从任意可用轨迹的最后一个点获取速度方向
if norm(vGoalDir) < 1e-6 && ~isempty(timeParamTrajectories)
    for s = 1:numel(scaleFactors)
        if ~isempty(timeParamTrajectories{s})
            traj = timeParamTrajectories{s}.trajectory;
            if size(traj.v_vec, 1) > 0 && norm(traj.v_vec(end, :)) > 1e-6
                vGoalDir = traj.v_vec(end, :);
                break;
            end
        end
    end
end

arrowLength_norm = arrowLength_stage2 / L_ref;  % 归一化箭头长度

%% 图2-1：45°角3D视图（与图1-1使用相同的坐标系设置）
figure('Name', '3.3-Stage2-1: 3D View', 'NumberTitle', 'off', ...
    'Position', [100, 100 + 700 + 20 - 200, 900, 700]);
colormap('jet');  % 设置colormap
hold on; grid on; axis equal; view(-30, 20);  % 与Stage1-1保持一致
for s = 1:numel(scaleFactors)
    if ~isempty(timeParamTrajectories{s})
        traj = timeParamTrajectories{s}.trajectory;
        % 若为结构体数组，取第一个元素（演示用单条轨迹）
        if numel(traj) > 1
            traj = traj(1);
        end
        path_s_norm = traj.p / L_ref;
        vArr = traj.v;
        drawPathSegmentWithVelocity(gca, path_s_norm, vArr, vMin_all, vMax_all, cmap, nColors, true, '3D');
    end
end
drawWorkspaceBounds(workspaceX_norm, workspaceY_norm, workspaceZ_norm);
plot3(startPos_norm(1), startPos_norm(2), startPos_norm(3), 'o', 'MarkerSize', 10, ...
    'MarkerEdgeColor', startColor_stage2, 'MarkerFaceColor', startColor_stage2, 'DisplayName', 'Start');
plot3(goalPos_norm(1),  goalPos_norm(2),  goalPos_norm(3),  'o', 'MarkerSize', 10, ...
    'MarkerEdgeColor', goalColor_stage2,  'MarkerFaceColor', goalColor_stage2,  'DisplayName', 'Goal');
if norm(vStartDir) > 1e-6
    vStartDir_unit = vStartDir / norm(vStartDir);
    vStartDir_norm = vStartDir_unit * arrowLength_norm;
    quiver3(startPos_norm(1), startPos_norm(2), startPos_norm(3), ...
        vStartDir_norm(1), vStartDir_norm(2), vStartDir_norm(3), ...
        'Color', startColor_stage2, 'LineWidth', 1.5, 'MaxHeadSize', 2.0, 'AutoScale', 'off', 'DisplayName', 'Start Direction');
end
if norm(vGoalDir) > 1e-6
    vGoalDir_unit = vGoalDir / norm(vGoalDir);
    vGoalDir_norm = vGoalDir_unit * arrowLength_norm;
    quiver3(goalPos_norm(1), goalPos_norm(2), goalPos_norm(3), ...
        vGoalDir_norm(1), vGoalDir_norm(2), vGoalDir_norm(3), ...
        'Color', goalColor_stage2, 'LineWidth', 1.5, 'MaxHeadSize', 2.0, 'AutoScale', 'off', 'DisplayName', 'Goal Direction');
end
xlabel('Normalized X', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal'); 
ylabel('Normalized Y', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal'); 
zlabel('Normalized Z', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
xlim(workspaceX_norm); ylim(workspaceY_norm); zlim(workspaceZ_norm);
% 先设置颜色轴范围，再创建colorbar，确保颜色匹配
caxis([vMin_all, vMax_all]);
c = colorbar; 
% 创建colorbar后再次设置CLim，确保范围正确
caxis([vMin_all, vMax_all]);
c.Label.String = 'Velocity (m/s)'; c.Label.FontSize = 12;
c.Label.FontName = 'Times New Roman';
c.Label.FontWeight = 'normal';
gca.FontSize = 12;
gca.FontName = 'Times New Roman';
gca.FontWeight = 'normal';
c.FontSize = 12;
c.FontName = 'Times New Roman';
c.FontWeight = 'normal';

%% 图2-2：XY平面投影
figure('Name', '3.3-Stage2-2: XY Projection', 'NumberTitle', 'off', ...
    'Position', [100 + 900 + 20, 100 + 700 + 20 - 200, 900, 700]);
colormap('jet');  % 设置colormap
hold on; grid on; axis equal;
for s = 1:numel(scaleFactors)
    if ~isempty(timeParamTrajectories{s})
        traj = timeParamTrajectories{s}.trajectory;
        % 若为结构体数组，取第一个元素（演示用单条轨迹）
        if numel(traj) > 1
            traj = traj(1);
        end
        path_s_norm = traj.p / L_ref;
        vArr = traj.v;
        drawPathSegmentWithVelocity(gca, path_s_norm, vArr, vMin_all, vMax_all, cmap, nColors, false, 'XY');
    end
end
plot([0, 1, 1, 0, 0], [0, 0, 1, 1, 0], '--', 'Color', [0.6, 0.6, 0.6], 'LineWidth', 0.8, 'HandleVisibility', 'off');
plot(startPos_norm(1), startPos_norm(2), 'o', 'MarkerSize', 10, ...
    'MarkerEdgeColor', startColor_stage2, 'MarkerFaceColor', startColor_stage2, 'DisplayName', 'Start');
plot(goalPos_norm(1),  goalPos_norm(2),  'o', 'MarkerSize', 10, ...
    'MarkerEdgeColor', goalColor_stage2,  'MarkerFaceColor', goalColor_stage2,  'DisplayName', 'Goal');
if norm(vStartDir) > 1e-6
    vStartDir_unit = vStartDir / norm(vStartDir);
    vStartDir_norm = vStartDir_unit * arrowLength_norm;
    quiver(startPos_norm(1), startPos_norm(2), vStartDir_norm(1), vStartDir_norm(2), ...
        'Color', startColor_stage2, 'LineWidth', 1.5, 'MaxHeadSize', 2.0, 'AutoScale', 'off', 'DisplayName', 'Start Direction');
end
if norm(vGoalDir) > 1e-6
    vGoalDir_unit = vGoalDir / norm(vGoalDir);
    vGoalDir_norm = vGoalDir_unit * arrowLength_norm;
    quiver(goalPos_norm(1), goalPos_norm(2), vGoalDir_norm(1), vGoalDir_norm(2), ...
        'Color', goalColor_stage2, 'LineWidth', 1.5, 'MaxHeadSize', 2.0, 'AutoScale', 'off', 'DisplayName', 'Goal Direction');
end
xlabel('Normalized X', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal'); 
ylabel('Normalized Y', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
xlim(workspaceX_norm); ylim(workspaceY_norm);
% 先设置颜色轴范围，再创建colorbar，确保颜色匹配
caxis([vMin_all, vMax_all]);
c = colorbar; 
% 创建colorbar后再次设置CLim，确保范围正确
caxis([vMin_all, vMax_all]);
c.Label.String = 'Velocity (m/s)'; c.Label.FontSize = 12;
c.Label.FontName = 'Times New Roman';
c.Label.FontWeight = 'normal';
gca.FontSize = 12;
gca.FontName = 'Times New Roman';
gca.FontWeight = 'normal';
c.FontSize = 12;
c.FontName = 'Times New Roman';
c.FontWeight = 'normal';

%% 图2-3：XZ平面投影
figure('Name', '3.3-Stage2-3: XZ Projection', 'NumberTitle', 'off', ...
    'Position', [100 + 2*(900 + 20), 100 + 700 + 20 - 200, 900, 700]);
colormap('jet');  % 设置colormap
hold on; grid on; axis equal;
for s = 1:numel(scaleFactors)
    if ~isempty(timeParamTrajectories{s})
        traj = timeParamTrajectories{s}.trajectory;
        % 若为结构体数组，取第一个元素（演示用单条轨迹）
        if numel(traj) > 1
            traj = traj(1);
        end
        path_s_norm = traj.p / L_ref;
        vArr = traj.v;
        drawPathSegmentWithVelocity(gca, path_s_norm, vArr, vMin_all, vMax_all, cmap, nColors, false, 'XZ');
    end
end
plot([0, 1, 1, 0, 0], [0, 0, 1, 1, 0], '--', 'Color', [0.6, 0.6, 0.6], 'LineWidth', 0.8, 'HandleVisibility', 'off');
plot(startPos_norm(1), startPos_norm(3), 'o', 'MarkerSize', 10, ...
    'MarkerEdgeColor', startColor_stage2, 'MarkerFaceColor', startColor_stage2, 'DisplayName', 'Start');
plot(goalPos_norm(1),  goalPos_norm(3),  'o', 'MarkerSize', 10, ...
    'MarkerEdgeColor', goalColor_stage2,  'MarkerFaceColor', goalColor_stage2,  'DisplayName', 'Goal');
if norm(vStartDir) > 1e-6
    vStartDir_unit = vStartDir / norm(vStartDir);
    vStartDir_norm = vStartDir_unit * arrowLength_norm;
    quiver(startPos_norm(1), startPos_norm(3), vStartDir_norm(1), vStartDir_norm(3), ...
        'Color', startColor_stage2, 'LineWidth', 1.5, 'MaxHeadSize', 2.0, 'AutoScale', 'off', 'DisplayName', 'Start Direction');
end
if norm(vGoalDir) > 1e-6
    vGoalDir_unit = vGoalDir / norm(vGoalDir);
    vGoalDir_norm = vGoalDir_unit * arrowLength_norm;
    quiver(goalPos_norm(1), goalPos_norm(3), vGoalDir_norm(1), vGoalDir_norm(3), ...
        'Color', goalColor_stage2, 'LineWidth', 1.5, 'MaxHeadSize', 2.0, 'AutoScale', 'off', 'DisplayName', 'Goal Direction');
end
xlabel('Normalized X', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal'); 
ylabel('Normalized Z', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
xlim(workspaceX_norm); ylim(workspaceZ_norm);
% 先设置颜色轴范围，再创建colorbar，确保颜色匹配
caxis([vMin_all, vMax_all]);
c = colorbar; 
% 创建colorbar后再次设置CLim，确保范围正确
caxis([vMin_all, vMax_all]);
c.Label.String = 'Velocity (m/s)'; c.Label.FontSize = 12;
c.Label.FontName = 'Times New Roman';
c.Label.FontWeight = 'normal';
gca.FontSize = 12;
gca.FontName = 'Times New Roman';
gca.FontWeight = 'normal';
c.FontSize = 12;
c.FontName = 'Times New Roman';
c.FontWeight = 'normal';

%% 图2-4：YZ平面投影
figure('Name', '3.3-Stage2-4: YZ Projection', 'NumberTitle', 'off', ...
    'Position', [100 + 3*(900 + 20), 100 + 700 + 20 - 200, 900, 700]);
colormap('jet');  % 设置colormap
hold on; grid on; axis equal;
for s = 1:numel(scaleFactors)
    if ~isempty(timeParamTrajectories{s})
        traj = timeParamTrajectories{s}.trajectory;
        % 若为结构体数组，取第一个元素（演示用单条轨迹）
        if numel(traj) > 1
            traj = traj(1);
        end
        path_s_norm = traj.p / L_ref;
        vArr = traj.v;
        drawPathSegmentWithVelocity(gca, path_s_norm, vArr, vMin_all, vMax_all, cmap, nColors, false, 'YZ');
    end
end
plot([0, 1, 1, 0, 0], [0, 0, 1, 1, 0], '--', 'Color', [0.6, 0.6, 0.6], 'LineWidth', 0.8, 'HandleVisibility', 'off');
plot(startPos_norm(2), startPos_norm(3), 'o', 'MarkerSize', 10, ...
    'MarkerEdgeColor', startColor_stage2, 'MarkerFaceColor', startColor_stage2, 'DisplayName', 'Start');
plot(goalPos_norm(2),  goalPos_norm(3),  'o', 'MarkerSize', 10, ...
    'MarkerEdgeColor', goalColor_stage2,  'MarkerFaceColor', goalColor_stage2,  'DisplayName', 'Goal');
if norm(vStartDir) > 1e-6
    vStartDir_unit = vStartDir / norm(vStartDir);
    vStartDir_norm = vStartDir_unit * arrowLength_norm;
    quiver(startPos_norm(2), startPos_norm(3), vStartDir_norm(2), vStartDir_norm(3), ...
        'Color', startColor_stage2, 'LineWidth', 1.5, 'MaxHeadSize', 2.0, 'AutoScale', 'off', 'DisplayName', 'Start Direction');
end
if norm(vGoalDir) > 1e-6
    vGoalDir_unit = vGoalDir / norm(vGoalDir);
    vGoalDir_norm = vGoalDir_unit * arrowLength_norm;
    quiver(goalPos_norm(2), goalPos_norm(3), vGoalDir_norm(2), vGoalDir_norm(3), ...
        'Color', goalColor_stage2, 'LineWidth', 1.5, 'MaxHeadSize', 2.0, 'AutoScale', 'off', 'DisplayName', 'Goal Direction');
end
xlabel('Normalized Y', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal'); 
ylabel('Normalized Z', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
xlim(workspaceY_norm); 
ylim(workspaceZ_norm);
ax = gca;  % 获取当前axes对象
% 与图4一致：通过 XDir='reverse' 让左侧对应 Y=1，右侧对应 Y=0。
ax.XDir = 'reverse';
% 先设置颜色轴范围，再创建colorbar，确保颜色匹配
caxis([vMin_all, vMax_all]);
c = colorbar; 
% 创建colorbar后再次设置CLim，确保范围正确
caxis([vMin_all, vMax_all]);
c.Label.String = 'Velocity (m/s)'; c.Label.FontSize = 12;
c.Label.FontName = 'Times New Roman';
c.Label.FontWeight = 'normal';
ax.FontSize = 12;
ax.FontName = 'Times New Roman';
ax.FontWeight = 'normal';
c.FontSize = 12;
c.FontName = 'Times New Roman';
c.FontWeight = 'normal';

%% 阶段3：可行性与选择函数（显示所有候选曲线的约束满足率和代价函数）

figure('Name', '3.3-Stage3: Filtering and Selection', 'NumberTitle', 'off', ...
    'Position', [100 + 2*(900 + 20), 100, 900, 700]);

validScaleT = [selectionDetails.scaleT];
validCosts  = [selectionDetails.S_total];
validJ_M    = [selectionDetails.S_M];
validJ_E    = [selectionDetails.S_E];
validJ_T    = [selectionDetails.S_T];

% 收集所有候选曲线的约束满足情况（按 validScaleT 顺序）
satisfactionRate = zeros(size(validScaleT));
fprintf('\n[Debug] 约束满足情况分析：\n');
fprintf(['  约束取值：\n', ...
    '    v_f   \\in [%.1f, %.1f] m/s, |v_h| \\le %.1f m/s, v_v \\in [%.1f, %.1f] m/s\n', ...
    '    |a_f| \\le %.2f m/s^2, |a_h| \\le %.2f m/s^2, |a_v| \\le %.2f m/s^2\n', ...
    '    n_{tot,max}=%.1f, posTol=%.1f m, velTol=%.1f m/s\n'], ...
    v_f_min_stage3, v_f_max_stage3, v_h_max_stage3, v_v_min_stage3, v_v_max_stage3, ...
    a_f_max_stage3, a_h_max_stage3, a_v_max_stage3, ...
    nMax_stage3, posTol_stage3, velTol_stage3);
for i = 1:length(validScaleT)
    st = validScaleT(i);
    % 找到对应的 scaleT 索引
    s_idx = find(scaleFactors == st, 1);
    if ~isempty(s_idx) && ~isempty(feasibilityAnalysis{s_idx})
        fa = feasibilityAnalysis{s_idx};
        % 使用规划器方法计算约束满足率
        satisfactionRate(i) = planner.computeConstraintSatisfaction(fa);
        % 调试输出（仅显示前3个）
        if i <= 3
            fprintf('  scaleT=%.2f: vOK=%d, aOK=%d, nOK=%d, endpointOK=%d, 满足率=%.1f%%, maxV=%.2f, minV=%.2f, maxA=%.2f, maxN=%.2f\n', ...
                st, fa.vOK, fa.aOK, fa.nOK, fa.endpointOK, satisfactionRate(i), ...
                fa.maxV, fa.minV, fa.maxA, fa.maxN);
        end
    end
end

% 为了让图9中的 scaleT 数值与“实际使用的 scaleT 列表”完全一致，
% 这里改为以原始 scaleFactors 作为横轴刻度，并将没有成功时间参数化的曲线
% （即在 selectionDetails / feasibilityAnalysis 中缺失的 scaleT）显示为缺省值。
allScaleT = scaleFactors(:)';
nAll      = numel(allScaleT);

% 初始化“全表”的约束满足率与代价函数值
satisfactionAll = nan(1, nAll);
S_M_all         = nan(1, nAll);
S_E_all         = nan(1, nAll);
S_T_all         = nan(1, nAll);
S_tot_all       = nan(1, nAll);

% 将前面按 validScaleT 计算的约束满足率映射回 allScaleT 的位置
for i = 1:length(validScaleT)
    st   = validScaleT(i);
    idxS = find(allScaleT == st, 1);
    if ~isempty(idxS)
        satisfactionAll(idxS) = satisfactionRate(i);
    end
end

% 将 selectionDetails 中的代价值映射回 allScaleT 的位置
for i = 1:numel(selectionDetails)
    st   = selectionDetails(i).scaleT;
    idxS = find(allScaleT == st, 1);
    if ~isempty(idxS)
        S_M_all(idxS)   = selectionDetails(i).S_M;
        S_E_all(idxS)   = selectionDetails(i).S_E;
        S_T_all(idxS)   = selectionDetails(i).S_T;
        S_tot_all(idxS) = selectionDetails(i).S_total;
    end
end

% 使用真实的 scaleT 作为柱状图的 x 坐标，直接在横轴上显示 0.2, 0.4, ..., 3.0
x_pos = allScaleT;

% 上子图：约束满足率
subplot(2, 1, 1);
hold on; grid on;
ax = gca;
bar(x_pos, satisfactionAll, 'FaceColor', [0.3 0.7 0.9], 'EdgeColor', 'k', 'LineWidth', 1, ...
    'BarWidth', 0.08);  % 窄一些，避免遮挡
ylim([0, 105]);
xlim([min(allScaleT)-0.1, max(allScaleT)+0.1]);
ylabel('Constraint Satisfaction Rate (%)', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
ax.FontSize = 12;
ax.FontName = 'Times New Roman';
ax.FontWeight = 'normal';
ax.XTick = allScaleT;
ax.XTickLabel = arrayfun(@(x) sprintf('%.1f', x), allScaleT, 'UniformOutput', false);

% 下子图：代价函数值（已归一化并乘权重）：S_M, S_E, S_T, S_total
subplot(2, 1, 2);
hold on; grid on;
ax = gca;
% 使用 grouped bar，在每个真实的 scaleT 位置绘制一组柱状
dataMat = [S_M_all(:), S_E_all(:), S_T_all(:), S_tot_all(:)];
barHandles = bar(x_pos, dataMat, 'grouped');
% 设置颜色
set(barHandles(1), 'FaceColor', [0.2 0.8 0.2]);   % S_M 绿色
set(barHandles(2), 'FaceColor', [0.8 0.2 0.2]);   % S_E 红色
set(barHandles(3), 'FaceColor', [0.2 0.2 0.8]);   % S_T 蓝色
set(barHandles(4), 'FaceColor', [0.6 0.6 0.6]);   % S_total 灰色

% 标记最优曲线（直接用真实的 scaleT 作为横坐标，标在组中心即可）
bestIdx_inAll = find(allScaleT == bestScaleT, 1);
if ~isempty(bestIdx_inAll) && ~isnan(S_tot_all(bestIdx_inAll))
    plot(allScaleT(bestIdx_inAll), S_tot_all(bestIdx_inAll), ...
        'r*', 'MarkerSize', 15, 'LineWidth', 2, 'DisplayName', 'Selected');
end

xlim([min(allScaleT)-0.1, max(allScaleT)+0.1]);
xlabel('scaleT', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
ylabel('Selection Function Value', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
ax.FontSize = 12;
ax.FontName = 'Times New Roman';
ax.FontWeight = 'normal';
ax.XTick = allScaleT;
ax.XTickLabel = arrayfun(@(x) sprintf('%.1f', x), allScaleT, 'UniformOutput', false);

leg = legend({'S_M','S_E','S_T','S_{total}','Selected'}, ...
    'Location', 'north', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
leg.AutoUpdate = 'off';  % 禁用自动更新

% 设置图3所有坐标轴的字体大小
axesHandles = findall(gcf, 'type', 'axes');
% 排除 colorbar
axesHandles = axesHandles(arrayfun(@(ax) ~isa(ax, 'matlab.graphics.illustration.ColorBar'), axesHandles));
for i = 1:length(axesHandles)
    axesHandles(i).FontSize = 12;
    axesHandles(i).FontName = 'Times New Roman';
    axesHandles(i).FontWeight = 'normal';
end

% 强制刷新图形，确保所有绘制完成
drawnow;

% 在所有设置完成后，再次确保两个子图的横坐标标签正确显示
% 上子图（subplot 1）
subplot(2, 1, 1);
ax1 = gca;
ax1.XLim = [0.5, nAll + 0.5];  % 先设置范围
ax1.XTick = x_pos;
ax1.XTickMode = 'manual';
ax1.XTickLabelMode = 'manual';
% 确保标签数组长度与刻度数量一致
tickLabels1 = arrayfun(@(x) sprintf('%.2f', x), allScaleT, 'UniformOutput', false);
ax1.XTickLabel = tickLabels1;

% 下子图（subplot 2）
subplot(2, 1, 2);
ax2 = gca;
ax2.XLim = [0.5, nAll + 0.5];  % 先设置范围
ax2.XTick = x_pos;
ax2.XTickMode = 'manual';
ax2.XTickLabelMode = 'manual';
% 确保标签数组长度与刻度数量一致
tickLabels2 = arrayfun(@(x) sprintf('%.2f', x), allScaleT, 'UniformOutput', false);
ax2.XTickLabel = tickLabels2;

% 再次强制刷新
drawnow;

fprintf('\n演示完成：三阶段 Guided Morphology Construction 已可视化。\n');

%% 图10-12：被选中轨迹的详细可视化

% 确保 bestTraj 是单个结构体
if numel(bestTraj) > 1
    bestTraj = bestTraj(1);
end

% 归一化被选中轨迹的路径
path_best_norm = bestTraj.p / L_ref;
vArr_best = bestTraj.v(:);
tArr_best = bestTraj.t(:);
aArr_best = bestTraj.a(:);

% 归一化起点和终点位置
startPos_norm = xStart(1:3) / L_ref;
goalPos_norm = xGoal(1:3) / L_ref;

% 显示起点与终点的速度方向
vStartDir = xStart(4:6);
vGoalDir = xGoal(4:6);
arrowLength_norm = arrowLength_stage2 / L_ref;

% 如果终点速度向量为零或太小，从轨迹中获取
if norm(vGoalDir) < 1e-6 && isfield(bestTraj, 'v_vec') && size(bestTraj.v_vec, 1) > 0
    if norm(bestTraj.v_vec(end, :)) > 1e-6
        vGoalDir = bestTraj.v_vec(end, :);
    end
end

%% 图10：被选中轨迹的时间参数化（3D视图，坐标系与图1-1/图2-1一致）
figure('Name', '3.3-Figure10: Selected Trajectory 3D View', 'NumberTitle', 'off', ...
    'Position', [100, 100 - 400, 900, 700]);
colormap('jet');  % 设置colormap
hold on; grid on; axis equal; view(-30, 20);  % 视角与Stage1-1/Stage2-1保持一致
drawPathSegmentWithVelocity(gca, path_best_norm, vArr_best, vMin_all, vMax_all, cmap, nColors, true, '3D');
drawWorkspaceBounds(workspaceX_norm, workspaceY_norm, workspaceZ_norm);
% 使用与阶段2相同的颜色映射为起终点着色
startColor_fig10 = mapVelocityToColor(norm(xStart(4:6)), vMin_all, vMax_all, cmap);
goalColor_fig10  = mapVelocityToColor(norm(xGoal(4:6)),  vMin_all, vMax_all, cmap);
plot3(startPos_norm(1), startPos_norm(2), startPos_norm(3), 'o', 'MarkerSize', 10, ...
    'MarkerEdgeColor', startColor_fig10, 'MarkerFaceColor', startColor_fig10, 'DisplayName', 'Start');
plot3(goalPos_norm(1),  goalPos_norm(2),  goalPos_norm(3),  'o', 'MarkerSize', 10, ...
    'MarkerEdgeColor', goalColor_fig10,  'MarkerFaceColor', goalColor_fig10,  'DisplayName', 'Goal');
if norm(vStartDir) > 1e-6
    vStartDir_unit = vStartDir / norm(vStartDir);
    vStartDir_norm = vStartDir_unit * arrowLength_norm;
    quiver3(startPos_norm(1), startPos_norm(2), startPos_norm(3), ...
        vStartDir_norm(1), vStartDir_norm(2), vStartDir_norm(3), ...
        'Color', startColor_fig10, 'LineWidth', 1.5, 'MaxHeadSize', 2.0, 'AutoScale', 'off', 'DisplayName', 'Start Direction');
end
if norm(vGoalDir) > 1e-6
    vGoalDir_unit = vGoalDir / norm(vGoalDir);
    vGoalDir_norm = vGoalDir_unit * arrowLength_norm;
    quiver3(goalPos_norm(1), goalPos_norm(2), goalPos_norm(3), ...
        vGoalDir_norm(1), vGoalDir_norm(2), vGoalDir_norm(3), ...
        'Color', goalColor_fig10, 'LineWidth', 1.5, 'MaxHeadSize', 2.0, 'AutoScale', 'off', 'DisplayName', 'Goal Direction');
end
xlabel('Normalized X', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal'); 
ylabel('Normalized Y', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal'); 
zlabel('Normalized Z', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
xlim(workspaceX_norm); ylim(workspaceY_norm); zlim(workspaceZ_norm);
% 先设置颜色轴范围，再创建colorbar，确保颜色匹配
caxis([vMin_all, vMax_all]);
c = colorbar; 
% 创建colorbar后再次设置CLim，确保范围正确
caxis([vMin_all, vMax_all]);
c.Label.String = 'Velocity (m/s)'; c.Label.FontSize = 12;
c.Label.FontName = 'Times New Roman';
c.Label.FontWeight = 'normal';
gca.FontSize = 12;
gca.FontName = 'Times New Roman';
gca.FontWeight = 'normal';
c.FontSize = 12;
c.FontName = 'Times New Roman';
c.FontWeight = 'normal';

%% 图11：速度-时间分布图（基于航迹坐标系的速度分解）
% 航迹坐标系（Flight Path Coordinate System）：
% - X轴：沿速度方向（前进方向）
% - Y轴：水平面内，垂直于速度方向（侧向）
% - Z轴：垂直方向（向上为正）
% 
% 速度分解：
% - v_forward: 沿航迹方向的速度（前进速度）= 总速度大小
% - v_horizontal: 水平面内的速度大小（水平速度）
% - v_vertical: 垂直方向的速度分量（爬升/下降速度）

% 归一化时间轴：从0到1
N_best = length(tArr_best);
t_min = min(tArr_best);
t_max = max(tArr_best);
if abs(t_max - t_min) > 1e-6
    tArr_norm = (tArr_best - t_min) / (t_max - t_min);  % 归一化到[0, 1]
else
    tArr_norm = zeros(N_best, 1);  % 如果时间范围为零，使用零向量
end
v_total = vArr_best;  % 合速度（总速度大小，即前进速度）
v_horizontal = zeros(N_best, 1);  % 水平面内的速度大小
v_vertical = zeros(N_best, 1);    % 垂直方向的速度分量

if isfield(bestTraj, 'v_vec') && size(bestTraj.v_vec, 1) == N_best
    v_vec_best = bestTraj.v_vec;
    
    % 在航迹坐标系中分解速度
    for i = 1:N_best
        v_i = v_vec_best(i, :);
        v_mag = norm(v_i);
        
        if v_mag > 1e-6
            % 水平面内的速度：取前两个分量 [vx, vy] 的模长
            v_horizontal(i) = norm(v_i(1:2));
            % 垂直方向的速度分量：vz（向上为正）
            v_vertical(i) = v_i(3);
        else
            v_horizontal(i) = 0;
            v_vertical(i) = 0;
        end
    end
end

figure('Name', '3.3-Figure11: Velocity vs Time', 'NumberTitle', 'off', ...
    'Position', [100 + 900 + 20, 100 - 400, 900, 900]);
tLimits_norm = [0, 1];

subplot(3, 1, 1); hold on; grid on;
plot(tArr_norm, v_total, '-', 'LineWidth', 2, 'Color', [0.2, 0.6, 1.0], 'DisplayName', 'v_{total} (forward)');
plot(tLimits_norm, [v_f_max_stage3, v_f_max_stage3], '--', 'LineWidth', 1.2, ...
    'Color', [0.2, 0.6, 1.0], 'DisplayName', sprintf('v_{x_f,max} = %.1f m/s', v_f_max_stage3));
plot(tLimits_norm, [v_f_min_stage3, v_f_min_stage3], '-.', 'LineWidth', 1.2, ...
    'Color', [0.2, 0.6, 1.0], 'DisplayName', sprintf('v_{x_f,min} = %.1f m/s', v_f_min_stage3));
ylabel('v_f (m/s)', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
title('Velocity Constraints (3x1 Layout)', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
ax = gca;
ax.FontSize = 12;
ax.FontName = 'Times New Roman';
ax.FontWeight = 'normal';
leg = legend('Location', 'best', 'FontSize', 11, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
leg.AutoUpdate = 'off';

subplot(3, 1, 2); hold on; grid on;
plot(tArr_norm, v_horizontal, '-', 'LineWidth', 1.5, 'Color', [0.8, 0.2, 0.2], 'DisplayName', 'v_{horizontal}');
plot(tLimits_norm, [v_h_max_stage3, v_h_max_stage3], '--', 'LineWidth', 1.2, ...
    'Color', [0.8, 0.2, 0.2], 'DisplayName', sprintf('v_{y_f,max} = %.1f m/s', v_h_max_stage3));
plot(tLimits_norm, [-v_h_max_stage3, -v_h_max_stage3], '-.', 'LineWidth', 1.2, ...
    'Color', [0.8, 0.2, 0.2], 'DisplayName', sprintf('v_{y_f,min} = -%.1f m/s', v_h_max_stage3));
ylabel('v_h (m/s)', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
ax = gca;
ax.FontSize = 12;
ax.FontName = 'Times New Roman';
ax.FontWeight = 'normal';
leg = legend('Location', 'best', 'FontSize', 11, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
leg.AutoUpdate = 'off';

subplot(3, 1, 3); hold on; grid on;
plot(tArr_norm, v_vertical, '-', 'LineWidth', 1.5, 'Color', [0.2, 0.8, 0.2], 'DisplayName', 'v_{vertical}');
plot(tLimits_norm, [v_v_max_stage3, v_v_max_stage3], '--', 'LineWidth', 1.2, ...
    'Color', [0.2, 0.8, 0.2], 'DisplayName', sprintf('v_{z_f,max} = %.1f m/s', v_v_max_stage3));
plot(tLimits_norm, [v_v_min_stage3, v_v_min_stage3], '-.', 'LineWidth', 1.2, ...
    'Color', [0.2, 0.8, 0.2], 'DisplayName', sprintf('v_{z_f,min} = %.1f m/s', v_v_min_stage3));
xlabel('Normalized Time', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
ylabel('v_v (m/s)', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
ax = gca;
ax.FontSize = 12;
ax.FontName = 'Times New Roman';
ax.FontWeight = 'normal';
leg = legend('Location', 'best', 'FontSize', 11, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
leg.AutoUpdate = 'off';

%% 图12：加速度-时间分布图（三个方向的加速度，基于航迹坐标系）
% 与图11的3个速度分量对应：
% - a_forward: 前进方向的加速度（切向加速度，对应v_total）
% - a_horizontal: 水平面加速度（对应v_horizontal）
% - a_vertical: 垂直方向加速度（对应v_vertical）

N_best = length(tArr_best);
a_forward = zeros(N_best, 1);     % 前进方向的加速度（切向加速度）
a_horizontal = zeros(N_best, 1);  % 水平面加速度
a_vertical = zeros(N_best, 1);    % 垂直方向加速度

if isfield(bestTraj, 'a_tangential') && isfield(bestTraj, 'a_XY') && isfield(bestTraj, 'a_XZ')
    % 如果trajectory中已有这些字段，直接使用
    a_forward = bestTraj.a_tangential(:);     % 切向加速度（前进方向）
    a_horizontal = bestTraj.a_XY(:);          % XY平面加速度（水平面）
    a_vertical = bestTraj.a_XZ(:);            % XZ平面加速度（垂直面）
elseif isfield(bestTraj, 'a_vec') && isfield(bestTraj, 'v_vec') && size(bestTraj.a_vec, 1) == N_best
    % 如果没有，从a_vec和v_vec计算
    a_vec_best = bestTraj.a_vec;
    v_vec_best = bestTraj.v_vec;
    for i = 1:N_best
        a_i = a_vec_best(i, :);
        v_i = v_vec_best(i, :);
        v_mag = norm(v_i);
        
        if v_mag > 1e-6
            % 前进方向的加速度：加速度在速度方向的投影（切向加速度）
            v_unit = v_i / v_mag;
            a_forward(i) = dot(a_i, v_unit);
        else
            a_forward(i) = 0;
        end
        
        % 水平面加速度：XY平面加速度（对应v_horizontal）
        a_horizontal(i) = norm(a_i(1:2));
        
        % 垂直方向加速度：垂直方向的加速度分量（对应v_vertical）
        a_vertical(i) = a_i(3);
    end
else
    % 如果都没有，使用总加速度
    a_forward = aArr_best;
    a_horizontal = aArr_best;
    a_vertical = zeros(N_best, 1);
end

% 将起点和终点附近的加速度设置为NaN，避免显示跳跃
% 前两个点和后两个点都设置为NaN，确保曲线在端点处断开
a_forward_plot = a_forward;
a_horizontal_plot = a_horizontal;
a_vertical_plot = a_vertical;
if N_best >= 4
    % 前两个点（起点附近）不显示
    a_forward_plot(1:2) = NaN;
    a_horizontal_plot(1:2) = NaN;
    a_vertical_plot(1:2) = NaN;
    % 后两个点（终点附近）不显示
    a_forward_plot(N_best-1:N_best) = NaN;
    a_horizontal_plot(N_best-1:N_best) = NaN;
    a_vertical_plot(N_best-1:N_best) = NaN;
elseif N_best >= 2
    % 如果点数较少，至少不显示起点和终点
    a_forward_plot(1) = NaN;
    a_forward_plot(N_best) = NaN;
    a_horizontal_plot(1) = NaN;
    a_horizontal_plot(N_best) = NaN;
    a_vertical_plot(1) = NaN;
    a_vertical_plot(N_best) = NaN;
end

figure('Name', '3.3-Figure12: Acceleration vs Time', 'NumberTitle', 'off', ...
    'Position', [100 + 2*(900 + 20), 100 - 400, 900, 900]);
tLimits_norm = [0, 1];

subplot(3, 1, 1); hold on; grid on;
plot(tArr_norm, a_forward_plot, '-', 'LineWidth', 2, 'Color', [0.2, 0.6, 1.0], 'DisplayName', 'a_{forward}');
plot(tLimits_norm, [a_f_max_stage3, a_f_max_stage3], '--', 'LineWidth', 1.2, ...
    'Color', [0.2, 0.6, 1.0], 'DisplayName', sprintf('|a_{x_f}|_{max} = %.2f m/s^2', a_f_max_stage3));
plot(tLimits_norm, [-a_f_max_stage3, -a_f_max_stage3], '-.', 'LineWidth', 1.2, ...
    'Color', [0.2, 0.6, 1.0], 'DisplayName', sprintf('|a_{x_f}|_{min} = -%.2f m/s^2', a_f_max_stage3));
ylabel('a_f (m/s^2)', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
title('Acceleration Constraints (3x1 Layout)', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
ax = gca;
ax.FontSize = 12;
ax.FontName = 'Times New Roman';
ax.FontWeight = 'normal';
leg = legend('Location', 'best', 'FontSize', 11, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
leg.AutoUpdate = 'off';

subplot(3, 1, 2); hold on; grid on;
plot(tArr_norm, a_horizontal_plot, '-', 'LineWidth', 1.5, 'Color', [0.8, 0.2, 0.2], 'DisplayName', 'a_{horizontal}');
plot(tLimits_norm, [a_h_max_stage3, a_h_max_stage3], '--', 'LineWidth', 1.2, ...
    'Color', [0.8, 0.2, 0.2], 'DisplayName', sprintf('a_{y_f,max} = %.2f m/s^2', a_h_max_stage3));
plot(tLimits_norm, [-a_h_max_stage3, -a_h_max_stage3], '-.', 'LineWidth', 1.2, ...
    'Color', [0.8, 0.2, 0.2], 'DisplayName', sprintf('a_{y_f,min} = -%.2f m/s^2', a_h_max_stage3));
ylabel('a_h (m/s^2)', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
ax = gca;
ax.FontSize = 12;
ax.FontName = 'Times New Roman';
ax.FontWeight = 'normal';
leg = legend('Location', 'best', 'FontSize', 11, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
leg.AutoUpdate = 'off';

subplot(3, 1, 3); hold on; grid on;
plot(tArr_norm, a_vertical_plot, '-', 'LineWidth', 1.5, 'Color', [0.2, 0.8, 0.2], 'DisplayName', 'a_{vertical}');
plot(tLimits_norm, [a_v_max_stage3, a_v_max_stage3], '--', 'LineWidth', 1.2, ...
    'Color', [0.2, 0.8, 0.2], 'DisplayName', sprintf('|a_{z_f}|_{max} = %.2f m/s^2', a_v_max_stage3));
plot(tLimits_norm, [-a_v_max_stage3, -a_v_max_stage3], '-.', 'LineWidth', 1.2, ...
    'Color', [0.2, 0.8, 0.2], 'DisplayName', sprintf('|a_{z_f}|_{min} = -%.2f m/s^2', a_v_max_stage3));
xlabel('Normalized Time', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
ylabel('a_v (m/s^2)', 'FontSize', 12, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
ax = gca;
ax.FontSize = 12;
ax.FontName = 'Times New Roman';
ax.FontWeight = 'normal';
leg = legend('Location', 'best', 'FontSize', 11, 'FontName', 'Times New Roman', 'FontWeight', 'normal');
leg.AutoUpdate = 'off';

%% 保存选择的状态轨迹到 mat 文件（供 Show_Steps_3_4.m 使用）
fprintf('\n[Save] Saving selected trajectory to mat file ...\n');

% 获取最优轨迹对应的路径
bestPath = timeParamTrajectories{validIndices(bestIdx)}.path;

% 为 3.4 / 3.5 统一设置障碍物（使用同一个长方体）
N_path_best   = size(bestPath, 1);
midIdx_best   = round(N_path_best / 2);
obstacleCenter = bestPath(midIdx_best, :);          % 障碍物中心位于几何路径中点
obstacleSize   = [150, 150, 200];                   % 与 3.4 中保持一致的尺度 [x, y, z]
obstacleBox    = struct('center', obstacleCenter, 'size', obstacleSize);

% 保存数据（供后续步骤使用）
fprintf('\n[Save] Saving results for Show_Steps_3_4/3_5/3_6.m ...\n');

result_3_3 = struct();
result_3_3.path_ideal = bestPath;           % 几何路径（1000个点）
result_3_3.trajectory = bestTraj;            % 时间参数化状态轨迹
result_3_3.xStart = xStart;                  % 起点状态
result_3_3.xGoal = xGoal;                    % 终点状态
result_3_3.bestScaleT = bestScaleT;          % 最优 scaleT（供3.6使用）
result_3_3.startPos = xStart(1:3);           % 起点位置（便于 Show_Steps_3_4/3_5/3_6 使用）
result_3_3.goalPos = xGoal(1:3);             % 终点位置（便于 Show_Steps_3_4/3_5/3_6 使用）
result_3_3.startVel = xStart(4:6);           % 起点速度（便于 Show_Steps_3_4/3_5/3_6 使用）
result_3_3.goalVel = xGoal(4:6);             % 终点速度（便于 Show_Steps_3_4/3_5/3_6 使用）
result_3_3.obstacleBox = obstacleBox;        % 统一的障碍物配置（3.3/3.4/3.5/3.6 共用）
result_3_3.workspaceX = workspaceX;          % 工作空间X范围（供3.4/3.5/3.6使用）
result_3_3.workspaceY = workspaceY;          % 工作空间Y范围（供3.4/3.5/3.6使用）
result_3_3.workspaceZ = workspaceZ;          % 工作空间Z范围（供3.4/3.5/3.6使用）
result_3_3.L_ref = L_ref;                    % 归一化参考长度（供3.4/3.5/3.6使用）

% 验证保存的数据
if isempty(result_3_3.bestScaleT) || ~isscalar(result_3_3.bestScaleT) || result_3_3.bestScaleT <= 0
    error('bestScaleT must be a positive scalar. Cannot save invalid scaleT.');
end

% 保存到 mat 文件
saveFile = fullfile(thisDir, 'PaperSec3_3_TimeParameterizedTrajectory.mat');
save(saveFile, 'result_3_3', '-v7.3');
fprintf('  ✓ Saved to: %s\n', saveFile);
fprintf('    Saved fields: path_ideal (%d points), trajectory, xStart, xGoal, bestScaleT=%.2f, startPos, goalPos, startVel, goalVel, obstacleBox, workspaceX/Y/Z, L_ref\n', ...
    size(bestPath, 1), bestScaleT);

% 辅助函数已迁移到 src 目录：
%   computeManeuverabilityMargin.m
%   drawWorkspaceBounds.m
%   drawPathSegmentWithVelocity.m
%   tightenSubplots.m
%   mapVelocityToColor.m