# GMP使用指南

## 目录

1. [基本使用](#基本使用)
2. [参数配置](#参数配置)
3. [禁飞区定义](#禁飞区定义)
4. [高级功能](#高级功能)
5. [常见问题](#常见问题)

## 基本使用

### 1. 创建规划器实例

```matlab
% 使用默认配置
gmpPlanner = GuidedMorphologicalPlanner_V3();

% 或使用自定义配置
gmpPlanner = GuidedMorphologicalPlanner_V3(...
    'noFlyZones', zones, ...
    'stepSize', 20000, ...
    'lookAheadDistance', 30000, ...
    'verbose', true ...
);
```

### 2. 定义起点和终点状态

状态可以有两种格式：

**格式1：5维状态** `[x, y, z, phi, theta]`
- `x, y, z`: 位置坐标（米）
- `phi`: 偏航角（弧度）
- `theta`: 俯仰角（弧度，从垂直向上测量）

**格式2：6维状态** `[x, y, z, vx, vy, vz]`
- `x, y, z`: 位置坐标（米）
- `vx, vy, vz`: 速度向量（米/秒）

```matlab
% 使用5维格式
startState = [300000, 100000, 12000, deg2rad(45), pi/2];
goalState = [2400000, 300000, 0, deg2rad(90), pi/2];

% 或使用6维格式
startState = [300000, 100000, 12000, 70*cos(deg2rad(45)), 70*sin(deg2rad(45)), 0];
goalState = [2400000, 300000, 0, 70*cos(deg2rad(90)), 70*sin(deg2rad(90)), 0];
```

### 3. 初始化规划器

```matlab
% 基本初始化（使用直线近似作为初始引导序列）
gmpPlanner.initialize(startState, goalState);

% 或提供自定义初始引导序列
initialSequence = [startPos; intermediatePoint; goalPos];
gmpPlanner.initialize(startState, goalState, initialSequence);
```

### 4. 执行规划循环

```matlab
maxSteps = 100;
for step = 1:maxSteps
    [nextPos, isComplete, status] = gmpPlanner.update();
    
    if isComplete
        fprintf('规划完成，状态: %s\n', status);
        break;
    end
    
    % 可选：实时可视化
    if mod(step, 10) == 0
        visualizeCurrentState(gmpPlanner);
    end
end
```

### 5. 获取规划结果

```matlab
% 获取完整轨迹
trajectory = gmpPlanner.getTrajectory();

% 获取状态序列
stateSequence = gmpPlanner.stateSequence;

% 获取最终状态
finalState = gmpPlanner.state;
```

## 参数配置

### 核心参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `stepSize` | 20000 | 规划步长（米） |
| `lookAheadDistance` | 30000 | 前视距离（米） |
| `fovH` | 40° | 水平视场半角（度） |
| `numRaysH` | 61 | 水平射线数 |
| `safetyDistanceXY` | 3000 | 水平安全距离（米） |
| `safetyDistanceZ` | 500 | 垂直安全距离（米） |

### 动力学约束参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `v_cruise` | 70 | 巡航速度（m/s） |
| `v_min` | 45 | 最小速度/失速速度（m/s） |
| `v_max` | 90 | 最大速度（m/s） |
| `n_max` | 3.0 | 最大法向过载（g） |
| `maxClimbRate` | 10 | 最大爬升率（m/s） |
| `minDeceleration` | 5.0 | 最小减速度（m/s²） |

### 搜索参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `maxBacktrackDepth` | 5 | 最大回溯深度（步数） |
| `maxSearchNodes` | 100 | 最大搜索节点数 |

### 配置示例

```matlab
% 针对高速固定翼无人机
gmpPlanner = GuidedMorphologicalPlanner_V3(...
    'stepSize', 30000, ...
    'lookAheadDistance', 50000, ...
    'v_cruise', 100, ...
    'v_min', 60, ...
    'v_max', 120, ...
    'n_max', 4.0 ...
);
```

## 禁飞区定义

### 支持的类型

1. **圆柱体（Cylinder）**
```matlab
zone = struct();
zone.type = 'cylinder';
zone.center = [x, y, z];
zone.params.radius = 100000;  % 半径（米）
zone.params.zMin = 0;
zone.params.zMax = 20000;
```

2. **长方体（Box）**
```matlab
zone = struct();
zone.type = 'box';
zone.center = [x, y, z];
zone.params.size = [width, length, height];
zone.params.rotation = 0;  % 可选：旋转角度（弧度）
```

3. **六边形柱体（Hexagon Prism）**
```matlab
zone = struct();
zone.type = 'hexagon_prism';
zone.center = [x, y, z];
zone.params.vertices = [v1; v2; v3; v4; v5; v6];  % 6个顶点 [N×2]
zone.params.zMin = 0;
zone.params.zMax = 20000;
```

### 完整示例

```matlab
% 定义多个禁飞区
zones = {};

% 禁飞区1：圆柱体
zone1 = struct();
zone1.type = 'cylinder';
zone1.center = [1200000, 600000, 0];
zone1.params.radius = 100000;
zone1.params.zMin = 0;
zone1.params.zMax = 20000;
zones{end+1} = zone1;

% 禁飞区2：长方体
zone2 = struct();
zone2.type = 'box';
zone2.center = [1500000, 800000, 5000];
zone2.params.size = [200000, 200000, 10000];
zones{end+1} = zone2;

% 创建规划器
gmpPlanner = GuidedMorphologicalPlanner_V3('noFlyZones', zones);
```

## 高级功能

### 1. 实时可视化

```matlab
function visualizeCurrentState(gmpPlanner)
    % 获取当前状态
    currentPos = gmpPlanner.state.currentPos;
    sector = gmpPlanner.lastSector;
    collisionInfo = gmpPlanner.lastCollisionInfo;
    
    % 绘制当前点
    plot3(currentPos(1), currentPos(2), currentPos(3), 'ro', 'MarkerSize', 10);
    
    % 绘制探测扇区
    if ~isempty(sector)
        plot(sector.arcPoints(:,1), sector.arcPoints(:,2), 'b--', 'LineWidth', 1);
    end
    
    % 绘制碰撞点
    if ~isempty(collisionInfo)
        plot3(collisionInfo.hitPoint(1), collisionInfo.hitPoint(2), ...
              collisionInfo.hitPoint(3), 'rx', 'MarkerSize', 15);
    end
    
    drawnow;
end
```

### 2. 自定义初始引导序列

```matlab
% 使用Dubins路径生成初始序列
initialSequence = generateDubinsPath(startPos, startDir, goalPos, goalDir, minTurnRadius);

% 或使用多项式轨迹
initialSequence = generatePolynomialTrajectory(startState, goalState);

% 初始化规划器
gmpPlanner.initialize(startState, goalState, initialSequence);
```

### 3. 性能监控

```matlab
% 启用详细输出
gmpPlanner.verbose = true;

% 监控规划过程
tic;
for step = 1:maxSteps
    [nextPos, isComplete, status] = gmpPlanner.update();
    if isComplete
        break;
    end
end
planningTime = toc;

fprintf('规划完成，耗时: %.2f秒，步数: %d\n', planningTime, step);
```

## 常见问题

### Q1: 规划失败怎么办？

**A:** 检查以下几点：
1. 起点和终点是否在禁飞区外
2. 是否存在从起点到终点的可行路径
3. 动力学约束是否过于严格
4. 尝试增加 `maxBacktrackDepth` 和 `maxSearchNodes`

### Q2: 如何调整规划精度？

**A:** 调整以下参数：
- `stepSize`: 减小步长可提高精度，但会增加计算时间
- `numRaysH`: 增加射线数可提高碰撞检测精度
- `numCurvePoints`: 增加曲线采样点数可提高轨迹平滑度

### Q3: 如何针对不同飞行器调整参数？

**A:** 根据飞行器特性调整动力学约束参数：
- **固定翼无人机**：使用默认参数
- **高速固定翼**：增加 `v_max`，减小 `minTurnRadius`
- **巡飞弹**：增加 `v_min`，调整 `minDeceleration`
- **多旋翼**：放宽约束，增加机动性

### Q4: 如何验证轨迹的动力学可行性？

**A:** 使用内置的约束验证功能：

```matlab
% 获取规划结果
trajectory = gmpPlanner.getTrajectory();
stateSequence = gmpPlanner.stateSequence;

% 验证动力学约束
[isFeasible, violations] = gmpPlanner.checkDynamicsConstraints(trajectory, stateSequence);

if ~isFeasible
    fprintf('轨迹违反动力学约束:\n');
    for i = 1:length(violations)
        fprintf('  - %s\n', violations{i});
    end
end
```

## 更多信息

- 详细API文档请参考 [API.md](API.md)
- 示例代码请参考 `examples/` 目录
- 测试脚本请参考 `tests/` 目录

