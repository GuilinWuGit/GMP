% Section_3.2_Initialization - Initialization of motion frames and constraints
%
% 对应论文第 3.2 节的四个子部分：
%   3.2.1 Motion Frames
%   3.2.2 Constraint Specification
%   3.2.3 Endpoint States
%   3.2.4 GMP-Planner Configuration
%
% 本脚本仅做“初始化”：统一设置坐标系、约束、端点状态和规划器参数，
% 并将结果保存到 result_3_2_initialization.mat，供 3.3–3.6 各节复用。

clear; clc; close all;

%% 路径与依赖设置
thisFile = mfilename('fullpath');
[thisDir, ~, ~] = fileparts(thisFile);
projRoot = fileparts(thisDir);
srcDir   = fullfile(projRoot, 'src');
addpath(srcDir);

g = 9.81;   % 重力加速度 (m/s^2)

fprintf('========================================\n');
fprintf('Section 3.2: Initialization of Frames and Constraints\n');
fprintf('========================================\n\n');

%% 3.2.1 Motion Frames
% Ground-fixed frame Og-XgYgZg：
%   - Xg：前向/东向
%   - Yg：侧向/北向
%   - Zg：竖直向上

frames.ground.origin = [0, 0, 0];
frames.ground.ex     = [1, 0, 0];
frames.ground.ey     = [0, 1, 0];
frames.ground.ez     = [0, 0, 1];

% Flight-path frame Of-XfYfZf：
%   - Xf：沿瞬时速度方向
%   - Yf：水平面内、与 Xf 垂直，右手系
%   - Zf：竖直向上，满足右手定则
%
% 实际计算中，Xf, Yf, Zf 会沿轨迹由 GMPPlanner 在线构造，这里只记录其物理含义。

frames.flightPath.description = ...
    'Xf: along velocity; Yf: horizontal and orthogonal to Xf; Zf: vertical up (right-handed)';

%% 3.2.2 Constraint Specification
% 空间约束：工作空间 W 及静态障碍物集合 O

workspace.X = [0, 1000];   % X 轴范围 (m)
workspace.Y = [0, 1000];   % Y 轴范围 (m)
workspace.Z = [0, 1000];   % Z 轴范围 (m)

% 单个矩形盒障碍物（与 3.3–3.5 中示例保持一致）
obstacle.center = [500, 500, 400];   % 盒体中心 (m)
obstacle.size   = [200, 200, 200];   % 盒体边长 (m)
obstacle.type   = 'box';
obstacle.id     = 1;
obstacles = obstacle;               % 如需多个障碍物可扩展为 struct 数组

% 速度约束（航迹坐标系下的三个速度分量，对应论文式 (16)）
%   V_xf_min <= V_xf(t) <= V_xf_max  （前向速度）
%   V_yf_min <= V_yf(t) <= V_yf_max  （侧向/横向速度）
%   V_zf_min <= V_zf(t) <= V_zf_max  （竖直速度）

vConstraints.xf.min =  45.0;    % V_{x_f,min}  (m/s)
vConstraints.xf.max = 120.0;    % V_{x_f,max}  (m/s)

vConstraints.yf.min = -80.0;    % V_{y_f,min}  (m/s)
vConstraints.yf.max =  80.0;    % V_{y_f,max}  (m/s)

vConstraints.zf.min = -30.0;    % V_{z_f,min}  (m/s)
vConstraints.zf.max =  20.0;    % V_{z_f,max}  (m/s)

% 加速度 / 载荷因子约束（航迹坐标系下的三个加速度分量，对应论文式 (17)）
%   a_xf_min <= a_xf(t) <= a_xf_max
%   a_yf_min <= a_yf(t) <= a_yf_max
%   a_zf_min <= a_zf(t) <= a_zf_max

aConstraints.xf.min = -0.8 * g;   % a_{x_f,min} (m/s^2) 约 -0.8 g
aConstraints.xf.max =  0.8 * g;   % a_{x_f,max} (m/s^2) 约  0.8 g

aConstraints.yf.min = -3.0 * g;   % a_{y_f,min} (m/s^2) 约 -3 g
aConstraints.yf.max =  3.0 * g;   % a_{y_f,max} (m/s^2) 约  3 g

aConstraints.zf.min = -1.5 * g;   % a_{z_f,min} (m/s^2) 约 -1.5 g
aConstraints.zf.max =  1.5 * g;   % a_{z_f,max} (m/s^2) 约  1.5 g

% 载荷因子形式（便于机动裕度积分使用）
nConstraints.y.max = aConstraints.yf.max / g;  % n_{y,max}
nConstraints.z.max = aConstraints.zf.max / g;  % n_{z,max}

%% 3.2.2-bis Parameters for Section 3.3 demonstration (Guided Morphology)
% 将 3.3 节需要的“物理/约束/规划器”参数集中保存，3.3 只读不再重复设置。

% 工作空间与归一化因子
params3_3.workspaceX = [0, 2000];
params3_3.workspaceY = [0, 2000];
params3_3.workspaceZ = [0, 2000];
params3_3.L_ref      = 2000;

% 起点/终点位置与速度（与 PaperSec3_3_GuidedMorphologyConstruction.m 保持一致）
params3_3.startPos = [100, 1600,  800];
params3_3.goalPos  = [1800,  300, 1200];
params3_3.startVel = [30,   0,  5];
params3_3.goalVel  = [30, -10, -5];

% Hermite 几何族的 scaleT 候选
params3_3.scaleFactors = [0.2, 0.4, 0.6, 0.8, 1.0, 1.2, 1.4, 1.6, 1.8, ...
                          2.0, 2.2, 2.4, 2.6, 2.8, 3.0];

% Stage 2 时间参数化示意用速度范围
params3_3.vMin_demo = 20.0;
params3_3.vMax_demo = 60.0;

% 规划器参数
params3_3.planner_vCruise      = 60.0;
params3_3.planner_vMin         = 20.0;
params3_3.planner_vMax         = 60.0;
params3_3.planner_nYMax        = 6.0;
params3_3.planner_nZMax        = 3.0;
params3_3.planner_maxClimbRate = 20.0;
params3_3.planner_stepSize     = 50.0;

% Stage 3 航迹坐标系下三分量速度/加速度约束
params3_3.v_f_min_stage3 = 20.0;
params3_3.v_f_max_stage3 = 60.0;
params3_3.v_h_max_stage3 = 80.0;
params3_3.v_v_min_stage3 = -30.0;
params3_3.v_v_max_stage3 =  20.0;

params3_3.a_f_max_stage3 = 9.81 * 0.8;
params3_3.a_h_max_stage3 = 9.81 * params3_3.planner_nYMax;
params3_3.a_v_max_stage3 = 9.81 * params3_3.planner_nZMax;

% 端点容差与选择函数权重
params3_3.posTol_stage3 = 10.0;
params3_3.velTol_stage3 = 15.0;
params3_3.lambda_M      = 0.5;
params3_3.lambda_E      = 0.3;
params3_3.lambda_T      = 0.2;

%% 3.2.3 Endpoint States
% 按照 3.2.1 建立的坐标系：
%   - 配置状态（位置）在地面坐标系 Og-XgYgZg 中表示；
%   - 速度状态在航迹坐标系 Of-XfYfZf 中表示（数值上与初始航迹方向一致）。

% 端点位置（地面坐标系），与 3.3 节示例保持一致
startPos_g = [100, 800, 200];   % 起点位置 xs (m)
goalPos_g  = [900, 200, 600];   % 终点位置 xg (m)

% 端点速度（此处数值在 Og 坐标中给出，规划时将投影到局部航迹坐标系）
startVel_g = [30, -30,  5];    % 起点速度 (m/s)
goalVel_g  = [30, -30, -20];    % 终点速度 (m/s)

% 组合为 6 维状态向量 x = [p^T, v^T]^T
x_s = [startPos_g, startVel_g];
x_g = [goalPos_g,  goalVel_g];

endpointStates.x_s = x_s;
endpointStates.x_g = x_g;

%% 3.2.4 GMP-Planner Configuration
% 初始化 GMPPlanner，并将上述约束与配置写入其 cfg 结构中。

planner = GMPPlanner();
cfg = planner.cfg;

% 速度与加速度/过载约束（主约束与 3.3 节 Stage-3 设置保持一致）
cfg.vMin  = vConstraints.xf.min;
cfg.vMax  = vConstraints.xf.max;
cfg.aMax  = aConstraints.xf.max;      % 以前向加速度上限作为标称 aMax
cfg.nYMax = nConstraints.y.max;
cfg.nZMax = nConstraints.z.max;

% 工作空间边界
cfg.workspaceX = workspace.X;
cfg.workspaceY = workspace.Y;
cfg.workspaceZ = workspace.Z;

% 虚拟视场（Virtual FOV）参数（与 3.4 节示例保持一致）
cfg.L_fov   = 300;             % 视场前视距离 L (m)
cfg.alpha_H = 25 * pi/180;     % 水平半锥角 α_H (rad)
cfg.alpha_V = 20 * pi/180;     % 垂直半锥角 α_V (rad)

% 回退步长与选择函数权重（与 3.3、3.6 节保持一致）
cfg.backtrackStep = 50.0;      % 单步回退弧长 (m)
cfg.lambda_M      = 0.3;       % 机动性裕度权重
cfg.lambda_E      = 0.3;       % 能量成本权重
cfg.lambda_T      = 0.4;       % 时间成本权重

planner.cfg = cfg;  % 回写到规划器对象

%% 打包并保存初始化结果
init.frames         = frames;
init.workspace      = workspace;
init.obstacles      = obstacles;
init.vConstraints   = vConstraints;
init.aConstraints   = aConstraints;
init.nConstraints   = nConstraints;
init.endpointStates = endpointStates;
init.plannerConfig  = cfg;
init.section3_3     = params3_3;

save(fullfile(thisDir, 'PaperSec3_2_Initialization.mat'), 'init');

fprintf('Section 3.2 initialization finished.\n');
fprintf('Parameters saved to tests/PaperSec3_2_Initialization.mat\n');


