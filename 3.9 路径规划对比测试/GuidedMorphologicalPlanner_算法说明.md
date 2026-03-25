# GuidedMorphologicalPlanner 算法实现说明

## 1. 算法概述

引导形态学规划（Guided Morphological Planning, GMP）是一种三阶段的路径规划方法，将复杂的多约束规划问题拆解为三个逻辑清晰的子问题：

1. **理想形态生成**：使用分段三次样条 + SLERP方向控制方法生成满足除避障外所有约束的理想基线路径
2. **可行路径构造**：在理想形态上从起点开始逐步构造，使用前视感知扇面检测障碍，动态添加控制点生成新轨迹
3. **全局择优重构**：补全分叉树中未完成的路径，择优选择最优可行路径

## 2. 核心思想

- **从"发现路径"到"构造轨迹"**：不进行盲目随机搜索，而是受预先生成的理想形态引导
- **理想形态编码先验知识**：内生性地满足终端方向、动力学约束等任务要求
- **动态控制点添加**：在检测到障碍时，通过几何方法构造避障控制点，使用分段三次样条+SLERP方法生成新轨迹
- **分叉树择优**：记录所有路径分叉点，在全局择优阶段补全并选择最优路径

## 3. 三阶段实现

### 3.1 第一阶段：理想形态生成

**函数**：`generateIdealMorphology(obj, startPos, startDir, goalPos, goalDir, middleControlPoints)`

**实现方法**：分段三次样条 + SLERP方向控制（详见《基线生成原理_分段三次样条+SLERP方向控制.md》）

**核心步骤**：

1. **构建控制点序列**：
   - 起点 $P_0 = P_s$
   - 中间控制点 $P_1, \ldots, P_{n-1}$（可选）
   - 终点 $P_n = P_g$

2. **计算参数化**：
   - 使用弦长参数化为每个控制点分配参数值 $t_i$

3. **构建方向向量数组**：
   - 将每个控制点的方向约束转换为3D单位向量 $\vec{v}_i$

4. **分段插值**：
   - 对于每个评估点，确定所在段
   - 使用SLERP在该段的起点和终点方向之间插值，得到均匀变化的方向
   - 计算切向量：$\vec{T}_0 = \vec{v}_k \cdot L_k$，$\vec{T}_1 = \vec{v}_{k+1} \cdot L_k$
   - 对每个维度（X, Y, Z）分别使用三次Hermite插值

5. **边界条件保证**：
   - 确保起点、终点和中间控制点精确匹配
   - 确保高度约束

**连续性保证**：
- ✓ **C0连续**（位置连续）：保证
- ✓ **C1连续**（一阶导数连续）：保证
- ✗ **C2连续**（二阶导数连续）：不保证

**输出**：满足位置、方向、高度约束的理想基线路径，路径在控制点处C1连续

### 3.2 第二阶段：可行路径构造

**函数**：`constructFeasiblePath(obj, startPos, startDir, goalPos, goalDir, baseline)`

**核心机制**：基于前视感知扇面的动态控制点添加

#### 3.2.1 航迹坐标系构建

**函数**：`buildTrajectoryFrame(obj, currentPos, currentDir)`

对于当前点 $q_{current}$ 和当前方向 $\vec{d}_{current}$，构建航迹坐标系：
- **X轴**：沿当前方向 $\vec{e}_x = \vec{d}_{current} / \|\vec{d}_{current}\|$
- **Y轴**：在XY平面内垂直于X轴（右手坐标系）
- **Z轴**：垂直向上

#### 3.2.2 前视感知扇面

**函数**：`buildLookAheadSector(obj, currentPos, currentDir, lookAheadDistance, lookAheadAngle)`

**扇面定义**：
- **中心方向**：当前航迹方向
- **前视距离**：$L$（米）
- **前视角**：$\theta$（弧度，例如 $\pi/3$ = 60°）
- **扇面形状**：以当前点为顶点，沿中心方向，左右各 $\theta/2$ 角度的扇形区域

**可视化**：需要绘制扇面边界（两条射线和圆弧边界）

#### 3.2.3 扇面内障碍检测

**函数**：`checkSectorCollision(obj, currentPos, baseline, lookAheadDistance, lookAheadAngle)`

**检测方法**：
1. 在前视感知扇面内，沿理想形态基线采样
2. 检查采样点是否在禁飞区内
3. 如果检测到碰撞，返回：
   - `hasCollision = true`
   - `collisionSegment`：碰撞的基线段
   - `intersectionPoints`：基线与禁飞区的交点列表

#### 3.2.4 无障情况：前进一步

如果前视感知扇面内理想形态未碰撞禁飞区：
- 沿理想形态基线向前移动一个步长 `stepSize`
- 更新当前点和当前方向
- 继续下一步

#### 3.2.5 有障情况：构造新的可行轨迹

**函数**：`constructNewFeasibleTrajectories(obj, currentPos, currentDir, baseline, intersectionPoints, goalPos, goalDir)`

**关键步骤**：

1. **找到最近交点**：
   - 理想形态基线与禁飞区相交，形成至少1个交点（通常2个，可能多个）
   - 从当前点指向最近的交点 $P_{intersect}$

2. **构造探测线段**：
   - 从当前点指向最近交点构造线段
   - 线段长度 = 前视距离 $L$

3. **左右转动探测线段**：
   - 在航迹坐标系中，左右转动该线段（转动角度由前视角决定）
   - 找到该线段与禁飞区的左右两个边界交点：
     - $P_{left}$：左侧边界交点
     - $P_{right}$：右侧边界交点

4. **构造控制点位置**：
   - 在左右边界交点基础上，加上安全距离 $d_{safe}$：
     - $P_{control\_left} = P_{left} + d_{safe} \cdot \vec{n}_{left}$
     - $P_{control\_right} = P_{right} + d_{safe} \cdot \vec{n}_{right}$
   - 其中 $\vec{n}_{left}$ 和 $\vec{n}_{right}$ 是远离禁飞区的单位法向量

5. **构造控制点方向**：
   - 使用交点 $P_{intersect}$ 处的基线方向作为两个控制点的方向
   - 这确保了新轨迹在控制点处与理想形态方向一致

6. **生成两条新轨迹**：
   - 分别使用左侧控制点 $P_{control\_left}$ 和右侧控制点 $P_{control\_right}$ 生成两条新轨迹
   - 对于每个控制点：
     - 将控制点添加到控制点序列中
     - 使用**分段三次样条 + SLERP方向控制**方法（与第一阶段相同）生成新轨迹
     - 新轨迹从当前点开始，经过控制点，继续沿理想形态方向
   - 得到两条轨迹：$T_{left}$（左侧轨迹）和 $T_{right}$（右侧轨迹）

7. **选择最优轨迹**：
   - 计算两条轨迹的长度：$L_{left}$ 和 $L_{right}$
   - 选择长度较短的那条轨迹作为主分支，继续往下探索
   - 将另一条轨迹存入分叉树，标记为"待扩展"状态，供全局择优重构阶段使用

#### 3.2.6 分叉树记录

**数据结构**：
```matlab
branchNode = struct(...
    'id', branchId, ...                    % 分支ID
    'parentId', parentBranchId, ...        % 父分支ID
    'currentPos', currentPos, ...          % 当前点位置
    'currentDir', currentDir, ...          % 当前方向
    'controlPoints', controlPoints, ...    % 控制点序列（带标记）
    'baseline', baseline, ...              % 当前基线
    'status', 'active', ...                % 状态：'active', 'completed', 'failed'
    'path', path, ...                      % 已生成的路径段
    'leftControlPoint', leftCP, ...        % 左侧控制点（被舍弃）
    'rightControlPoint', rightCP, ...      % 右侧控制点（被舍弃）
    'selectedControlPoint', selectedCP);   % 选中的控制点
```

**标记系统**：
- 每个控制点都有唯一标记（ID）
- 记录控制点的来源（原始基线、避障添加、分叉点等）
- 记录被舍弃的控制点，用于全局择优重构

#### 3.2.7 路径分叉处理

当构造避障控制点时：
- 创建两个分支：左侧控制点分支和右侧控制点分支
- 选择离基线最近的控制点作为主分支（继续扩展）
- 另一个控制点分支标记为"待扩展"，存入分叉树
- 主分支继续向前构造，直到到达终点或再次遇到障碍

### 3.3 第三阶段：全局择优重构

**函数**：`globalOptimalReconstruction(obj, branchTree, startPos, startDir, goalPos, goalDir)`

**核心机制**：补全分叉树中未完成的路径，择优选择最优可行路径

#### 3.3.1 分叉树遍历

**函数**：`traverseBranchTree(obj, branchTree)`

- 遍历分叉树中的所有分支节点
- 识别状态为"待扩展"或"失败"的分支
- 为每个未完成的分支生成补全路径

#### 3.3.2 路径补全

**函数**：`completeBranchPath(obj, branchNode, goalPos, goalDir)`

对于未完成的分支：

1. **获取分支状态**：
   - 当前点位置和方向
   - 已生成的控制点序列
   - 被舍弃的控制点（如果有）

2. **补全路径**：
   - 从当前点开始，使用**分段三次样条 + SLERP方向控制**方法
   - 如果存在被舍弃的控制点，尝试使用该控制点生成路径
   - 否则，直接生成从当前点到终点的路径

3. **验证路径**：
   - 检查路径是否碰撞禁飞区
   - 检查路径是否满足高度约束
   - 如果满足，标记为"已完成"

#### 3.3.3 路径评估与择优

**函数**：`evaluateAndSelectBestPath(obj, completedPaths)`

**评估方法**：

由于在构造航迹的过程中，所有约束（平滑度、方向误差、约束满足度）已经内生性地满足，因此路径评估与择优只需要比较路径长度即可。

**评估指标**：
- **路径长度**：$L_{path}$（唯一评估指标）

**评估步骤**：
1. 对于所有已完成且满足约束的路径，计算其总长度
2. 选择长度最短的路径作为最优路径

**注意**：
- 平滑度约束：在生成轨迹时使用分段三次样条+SLERP方法，保证了路径的平滑性（C1连续）
- 方向约束：在生成轨迹时严格满足起点和终点的方向约束
- 约束满足度：在构造过程中已经验证路径不碰撞禁飞区，且满足高度约束

#### 3.3.4 最优路径选择

- 计算所有已完成路径的长度
- 选择长度最短的路径作为最终结果
- 如果所有路径都违反约束，返回空路径

## 4. 关键辅助函数

### 4.1 理想形态生成相关（复用FormationNavigationPathPlanner方法）

- `generateDirectionConstrainedBaseline`：生成分段三次样条 + SLERP方向控制的基线
- `slerp`：球面线性插值
- `directionToVector`：将球坐标方向转换为3D单位向量
- `piecewiseCubicHermiteInterp`：分段三次Hermite插值

### 4.2 航迹坐标系与扇面

- `buildTrajectoryFrame`：构建航迹坐标系（X轴沿航迹方向）
- `buildLookAheadSector`：构建前视感知扇面
- `visualizeLookAheadSector`：可视化前视感知扇面
- `checkSectorCollision`：检查扇面内是否有障碍

### 4.3 几何计算

- `findBaselineIntersections`：找到基线与禁飞区的所有交点
- `findNearestIntersection`：找到当前点到交点的最近交点
- `rotateLineSegment`：在航迹坐标系中转动线段
- `findBoundaryIntersections`：找到转动后的线段与禁飞区的左右边界交点
- `computeOutwardNormal`：计算禁飞区边界的向外法向量

### 4.4 控制点构造

- `constructAvoidanceControlPoints`：构造避障控制点（位置和方向）
- `selectControlPoint`：选择离基线最近的控制点
- `addControlPointToSequence`：将新控制点添加到控制点序列（带标记）

### 4.5 分叉树管理

- `createBranchNode`：创建分支节点
- `addBranchToTree`：添加分支到分叉树
- `updateBranchStatus`：更新分支状态
- `getIncompleteBranches`：获取未完成的分支列表

### 4.6 路径评估

- `calculatePathLength`：计算路径总长度
- `calculateMaxTurnAngle`：计算最大转角
- `calculateMinTurnRadius`：计算最小转弯半径
- `calculateDirectionError`：计算方向误差
- `evaluatePathScore`：计算路径综合评分

### 4.7 碰撞检测

- `isInNoFlyZone`：检查点是否在禁飞区内
- `checkPathCollision`：检查路径是否碰撞（包括密集采样检查）
- `checkPointInZone`：检查点是否在单个禁飞区内（支持cylinder、box、hexagon_prism、sphere）

## 5. 关键参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `lookAheadDistance` | 5000 m | 前视距离L（扇面半径） |
| `lookAheadAngle` | π/3 (60°) | 前视角θ（扇面角度） |
| `stepSize` | 1000 m | 固定步长（无障时前进步长） |
| `safetyMargin` | 500 m | 安全边距（控制点距离禁飞区边界的距离） |
| `minTurnRadius` | 5000 m | 最小转弯半径ρmin（用于验证路径可行性） |
| `maxIterations` | 1000 | 最大迭代次数（第二阶段） |
| `numCurvePoints` | 200 | 曲线采样点数（基线生成） |
| `pathLengthWeight` | 0.4 | 路径长度权重w1（全局择优） |
| `smoothnessWeight` | 0.3 | 平滑度权重w2（全局择优） |
| `directionWeight` | 0.2 | 方向误差权重w3（全局择优） |
| `constraintWeight` | 0.1 | 约束满足权重w4（全局择优） |

## 6. 使用示例

```matlab
% 创建规划器
gmpPlanner = GuidedMorphologicalPlanner( ...
    'noFlyZones', noFlyZones, ...
    'minAltitude', 100, ...
    'maxAltitude', 30000, ...
    'safetyMargin', 10000, ...
    'lookAheadDistance', 50000, ...      % 前视距离50km（大场景）
    'lookAheadAngle', pi/3, ...          % 前视角60°
    'stepSize', 5000, ...                % 步长5km（大场景）
    'numCurvePoints', 200, ...
    'verbose', true, ...
    'enableRealtimeViz', true);

% 定义起点和终点状态 [x, y, z, phi, theta]
startState = [50000, 10000, 100, deg2rad(20), pi/2];
goalState = [2500000, 1200000, 100, deg2rad(75), pi/2];

% 高度约束
altitudeConstraints = [100, 30000];

% 执行规划
curve = gmpPlanner.plan(startState, goalState, altitudeConstraints);

% 可视化结果
if ~isempty(curve)
    gmpPlanner.visualize(curve);
end
```

## 7. 算法特点

### 7.1 优势

1. **系统性规避约束冲突**：三阶段分解避免了同时处理所有约束的复杂性
2. **几何精确的避障**：通过几何方法精确计算避障控制点，而非随机采样
3. **保证平滑性**：使用分段三次样条+SLERP方法，保证路径C1连续
4. **分叉树择优**：记录所有路径分叉，在全局阶段择优选择最优路径
5. **前视感知可视化**：实时显示前视感知扇面，便于理解规划过程

### 7.2 核心创新点

1. **前视感知扇面**：基于航迹坐标系构建扇形感知区域，更符合实际飞行感知
2. **动态控制点添加**：通过几何计算精确构造避障控制点，而非随机采样
3. **分叉树管理**：系统记录所有路径分叉，支持全局择优重构
4. **统一基线生成方法**：理想形态生成和避障轨迹生成使用相同的方法（分段三次样条+SLERP），保证一致性

### 7.3 实现细节

1. **航迹坐标系**：每个规划步骤都基于当前点的航迹坐标系，符合实际飞行场景
2. **交点计算**：精确计算基线与禁飞区的交点，支持多种禁飞区类型
3. **边界交点**：通过转动探测线段找到禁飞区的左右边界交点
4. **控制点标记**：每个控制点都有唯一标记，便于追踪和重构

### 7.4 可扩展方向

1. 支持3D全空间规划（当前主要在XY平面）
2. 支持更复杂的禁飞区形状（当前支持cylinder、box、hexagon_prism、sphere）
3. 动态调整前视距离和前视角
4. 更智能的分叉选择策略（当前选择离基线最近的控制点）
5. 支持多目标优化（路径长度、平滑度、安全性等）

## 8. 输出信息

当 `verbose = true` 时，规划器会输出：

- **第一阶段**：
  - 理想形态生成完成信息
  - 基线长度和转弯半径信息
  
- **第二阶段**：
  - 每步的规划进度
  - 前视感知扇面检测结果（是否有障碍）
  - 避障控制点构造信息（交点、边界交点、控制点位置）
  - 分叉点信息（创建新分支）
  
- **第三阶段**：
  - 分叉树遍历信息
  - 路径补全结果
  - 路径评估结果（长度、平滑度、方向误差）
  - 最优路径选择结果
  - 最终路径统计信息

## 9. 数据结构

### 9.1 控制点标记

```matlab
controlPoint = struct(...
    'id', pointId, ...                    % 控制点ID
    'position', [x, y, z], ...            % 位置
    'direction', [phi, theta], ...        % 方向（球坐标）
    'type', 'baseline', ...               % 类型：'baseline', 'avoidance', 'branch'
    'source', 'ideal', ...                % 来源：'ideal', 'avoidance_left', 'avoidance_right'
    'branchId', branchId, ...             % 所属分支ID
    'parentId', parentPointId);           % 父控制点ID
```

### 9.2 分叉树节点

```matlab
branchNode = struct(...
    'id', branchId, ...                   % 分支ID
    'parentId', parentBranchId, ...       % 父分支ID
    'level', level, ...                   % 分支层级
    'currentPos', currentPos, ...         % 当前点位置
    'currentDir', currentDir, ...         % 当前方向
    'controlPoints', controlPoints, ...   % 控制点序列（带标记）
    'baseline', baseline, ...             % 当前基线
    'status', 'active', ...               % 状态：'active', 'completed', 'failed', 'pending'
    'path', path, ...                     % 已生成的路径段
    'leftControlPoint', leftCP, ...       % 左侧控制点（被舍弃）
    'rightControlPoint', rightCP, ...     % 右侧控制点（被舍弃）
    'selectedControlPoint', selectedCP, ... % 选中的控制点
    'score', score);                      % 路径评分
```

## 10. 注意事项

1. **路径可能为空**：如果无法找到可行路径，`plan` 方法返回空数组 `[]`
2. **基线碰撞检查**：如果基线未碰撞禁飞区，直接返回基线，跳过第二、三阶段
3. **实时可视化**：需要设置 `enableRealtimeViz = true` 才能看到规划过程和前视感知扇面
4. **参数调优**：根据场景复杂度调整 `stepSize`、`lookAheadDistance`、`lookAheadAngle` 等参数
5. **大场景优化**：对于大场景（>1000km），建议使用自适应参数调整（见Test_GMP.m示例）
6. **分叉树规模**：分叉树可能很大，需要合理设置最大分支数或深度限制

