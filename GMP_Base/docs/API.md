# GMP API文档

## 类：GuidedMorphologicalPlanner_V3

### 构造函数

```matlab
obj = GuidedMorphologicalPlanner_V3(varargin)
```

创建GMP规划器实例。

**参数（Name-Value对）：**
- `'noFlyZones'`: 禁飞区列表（cell数组）
- `'stepSize'`: 规划步长（默认：20000米）
- `'lookAheadDistance'`: 前视距离（默认：30000米）
- `'fovH'`: 水平视场半角（默认：40度，弧度）
- `'numRaysH'`: 水平射线数（默认：61）
- `'safetyDistanceXY'`: 水平安全距离（默认：3000米）
- `'safetyDistanceZ'`: 垂直安全距离（默认：500米）
- `'minAltitude'`: 最小高度（默认：100米）
- `'maxAltitude'`: 最大高度（默认：30000米）
- `'verbose'`: 详细输出标志（默认：false）

**示例：**
```matlab
gmpPlanner = GuidedMorphologicalPlanner_V3(...
    'noFlyZones', zones, ...
    'stepSize', 20000, ...
    'verbose', true ...
);
```

---

### 主要方法

#### initialize

```matlab
initialize(obj, startState, goalState, maneuverSequence)
```

初始化规划状态。

**参数：**
- `startState`: 起点状态 `[x, y, z, phi, theta]` 或 `[x, y, z, vx, vy, vz]`
- `goalState`: 终点状态（格式同startState）
- `maneuverSequence`: 初始引导机动序列 `[N×3]`（可选）

**示例：**
```matlab
startState = [300000, 100000, 12000, deg2rad(45), pi/2];
goalState = [1000000, 800000, 10000, deg2rad(90), pi/2];
gmpPlanner.initialize(startState, goalState);
```

---

#### update

```matlab
[nextPos, isComplete, status] = update(obj)
```

执行一步规划（IGMO核心循环）。

**返回值：**
- `nextPos`: 下一个位置 `[1×3]`
- `isComplete`: 是否完成规划（逻辑值）
- `status`: 状态字符串
  - `'complete'`: 规划完成
  - `'normal'`: 正常进行
  - `'reconstructing_zone_X'`: 正在重构（X为禁飞区ID）
  - `'collision_detected_zone_X_reconstruction_failed'`: 重构失败

**示例：**
```matlab
[nextPos, isComplete, status] = gmpPlanner.update();
if isComplete
    fprintf('规划完成: %s\n', status);
end
```

---

#### getTrajectory

```matlab
trajectory = getTrajectory(obj)
```

获取完整规划轨迹。

**返回值：**
- `trajectory`: 轨迹点序列 `[N×3]`

**示例：**
```matlab
trajectory = gmpPlanner.getTrajectory();
plot3(trajectory(:,1), trajectory(:,2), trajectory(:,3), 'b-');
```

---

#### checkDynamicsConstraints

```matlab
[isFeasible, violations] = checkDynamicsConstraints(obj, maneuverSequence, stateSequence)
```

验证动力学约束。

**参数：**
- `maneuverSequence`: 机动序列 `[N×3]`
- `stateSequence`: 状态序列 `[M×6]`（可选）

**返回值：**
- `isFeasible`: 是否满足所有约束（逻辑值）
- `violations`: 违反的约束列表（cell数组）

**示例：**
```matlab
[isFeasible, violations] = gmpPlanner.checkDynamicsConstraints(...
    trajectory, gmpPlanner.stateSequence);
if ~isFeasible
    for i = 1:length(violations)
        fprintf('违反约束: %s\n', violations{i});
    end
end
```

---

#### computeCost

```matlab
cost = computeCost(obj, maneuverSequence, stateSequence)
```

计算代价函数。

**参数：**
- `maneuverSequence`: 机动序列 `[N×3]`
- `stateSequence`: 状态序列 `[M×6]`（可选）

**返回值：**
- `cost`: 总代价（标量）

**示例：**
```matlab
cost = gmpPlanner.computeCost(trajectory, gmpPlanner.stateSequence);
fprintf('轨迹代价: %.2f\n', cost);
```

---

#### computeHeuristic

```matlab
h = computeHeuristic(obj, currentState, goalState)
```

计算启发式函数。

**参数：**
- `currentState`: 当前状态
- `goalState`: 目标状态

**返回值：**
- `h`: 启发式代价估计（标量）

---

### 属性

#### cfg

配置参数结构体，包含所有规划参数。

**主要字段：**
- `stepSize`: 规划步长
- `lookAheadDistance`: 前视距离
- `v_cruise`: 巡航速度
- `v_min`: 最小速度
- `v_max`: 最大速度
- `minTurnRadius`: 最小转弯半径
- `maxClimbRate`: 最大爬升率
- `maxBacktrackDepth`: 最大回溯深度
- `maxSearchNodes`: 最大搜索节点数

**示例：**
```matlab
% 修改配置
gmpPlanner.cfg.stepSize = 30000;
gmpPlanner.cfg.v_cruise = 100;
```

---

#### state

规划状态结构体。

**主要字段：**
- `currentPos`: 当前位置 `[1×3]`
- `currentDir`: 当前方向 `[1×3]`
- `goalPos`: 目标位置 `[1×3]`
- `goalDir`: 目标方向 `[1×3]`
- `maneuverSequence`: 当前机动序列 `[N×3]`
- `pathSegments`: 路径段列表（cell数组）

**示例：**
```matlab
currentPos = gmpPlanner.state.currentPos;
currentDir = gmpPlanner.state.currentDir;
```

---

#### stateSequence

状态序列 `[N×6]`，用于回溯搜索。

**格式：** `[x, y, z, dir_x, dir_y, dir_z]`

---

#### zones

禁飞区列表（struct数组）。

**格式：**
```matlab
zone.vertices  % 多边形顶点 [N×2]
zone.zMin      % 最小高度
zone.zMax      % 最大高度
zone.id        % 禁飞区ID
```

---

#### lastSector

最后扫描的扇区信息（struct）。

**主要字段：**
- `center`: 扇区中心 `[1×2]`
- `leftBoundary`: 左边界点 `[1×2]`
- `rightBoundary`: 右边界点 `[1×2]`
- `arcPoints`: 弧线点 `[N×2]`
- `centerLine`: 中心线 `[2×2]`

---

#### lastCollisionInfo

最后检测到的碰撞信息（struct）。

**主要字段：**
- `hitPoint`: 碰撞点 `[1×3]`
- `zoneId`: 禁飞区ID

---

#### isPlanningComplete

规划是否完成（逻辑值）。

---

#### verbose

详细输出标志（逻辑值）。

---

### 辅助方法（私有）

以下方法主要用于内部实现，但部分可以通过反射访问：

- `parseState(state)`: 解析状态向量
- `scanSector(P0, d0, cfg, zones)`: 扇区扫描
- `detectCollisionFromBaseline(...)`: 碰撞检测
- `reconstructManeuver(...)`: 机动重构
- `generateManeuverSequenceFromControlPoints(...)`: 从控制点生成机动序列
- `searchBacktrackTree(...)`: 回溯搜索树
- `generateManeuverStrategies(...)`: 生成机动策略

---

## 工具函数

### 状态转换

```matlab
[pos, dir] = parseState(state)
```

将状态向量转换为位置和方向。

**输入：**
- `state`: `[x, y, z, phi, theta]` 或 `[x, y, z, vx, vy, vz]`

**输出：**
- `pos`: 位置 `[1×3]`
- `dir`: 方向（单位向量）`[1×3]`

---

## 错误处理

### 常见错误

1. **"Index exceeds the number of array elements"**
   - 原因：状态向量格式不正确
   - 解决：确保状态向量为5维或6维

2. **"规划失败"**
   - 原因：无法找到可行路径
   - 解决：检查起点、终点和禁飞区配置

3. **"动力学约束违反"**
   - 原因：生成的轨迹违反动力学约束
   - 解决：调整动力学参数或增加回溯深度

---

## 性能优化建议

1. **减少射线数**：降低 `numRaysH` 可提高速度，但会降低碰撞检测精度
2. **增加步长**：增大 `stepSize` 可减少规划步数，但会降低精度
3. **限制搜索深度**：减小 `maxBacktrackDepth` 可提高速度，但可能降低成功率
4. **使用并行计算**：对于大规模问题，考虑使用并行计算工具箱

---

## 版本历史

- **V3.0** (2024): 初始开源版本
  - 实现IGMO框架
  - 多分辨率回溯搜索树
  - 动力学约束验证
  - 完整的碰撞检测机制

