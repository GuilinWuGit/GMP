# GuidedMorphologicalPlanner V2 算法实现说明（草案）

## 1. 总体框架与设计目标

- **总体框架**：继续采用 GMP 的三阶段思想，但以统一几何内核和 LiDAR 视角重写第二阶段：
  1. **理想基线生成**：从任务起点到终点，生成一条满足任务约束（终端方向、飞行高度、最小转弯半径等）的「理想形态基线」。
  2. **局部避障构造可行路径**：在基线附近，以当前点为中心构造前视探测扇区（视作 LiDAR 视场），在扇区内扫描禁飞区真实轮廓，基于轮廓在禁飞区外推安全距离生成避障控制点，并用分段样条生成新的引导线。
  3. **分叉树记录与全局择优**：每次绕障都产生左右等多个候选控制点，选择其中一条作为当前主分支，另一些挂入分叉树，在第三阶段统一补全并根据代价（长度、安全裕度等）进行全局择优。

- **统一几何内核**：所有禁飞区（圆柱、盒子、多边形柱体）在几何层面统一为「二维足迹多边形 + 高度区间」的 3D 棱柱，不再为不同形状写不同的几何算法。
- **雷达视角的前视探测**：将前视扇区视为机载 3D LiDAR 的视场，按角度发射射线，获得「局部障碍轮廓」，再在轮廓上设计控制点与新轨迹。
- **安全距离在控制/轨迹层体现**：不再通过「膨胀禁飞区」制造安全边界，而是通过控制点、轨迹生成与验证，保证轨迹与真实禁飞区之间始终保持给定安全距离。
- **模块清晰、可单元测试**：把几何运算、扇区扫描、碰撞检测、控制点选择、轨迹生成拆成相互独立的模块，每个模块可以单独测试与替换。

---

## 2. 数据建模

### 2.1 禁飞区统一表示（3D 棱柱）

所有禁飞区在算法内部统一为：

```matlab
NoFlyZone.type      = 'polygon_prism';   % 统一类型
NoFlyZone.vertices  = [N×2];            % 足迹多边形顶点 (x_i, y_i)，顺/逆时针
NoFlyZone.zMin      = double;           % 底面高度
NoFlyZone.zMax      = double;           % 顶面高度
NoFlyZone.id        = int;              % 可选：编号
```

- **圆柱体**：由 `center, radius, zMin, zMax` 输入，在初始化阶段离线生成正 N 边形近似圆，填入 `vertices`。
- **长方体 / box**：由 `center, size, rotation` 计算 4 个顶点，填入 `vertices`。
- **多边形柱体 / 六边形柱体**：直接使用已有 `params.vertices`，补充 `zMin, zMax`。

> 之后所有几何计算只基于 `vertices, zMin, zMax`，不再在算法层区分 cylinder/box/hexagon。

### 2.2 配置与状态

```matlab
% 配置
GMPConfig.lookAheadDistance   % L：前视距离
GMPConfig.fovH                % 水平视场半角 (rad)
GMPConfig.fovV                % 垂直视场半角 (rad)，2.5D 可设为 0
GMPConfig.numRaysH            % 水平射线数
GMPConfig.numRaysV            % 垂直射线数，2.5D = 1
GMPConfig.safetyDistanceXY    % 水平安全距离
GMPConfig.safetyDistanceZ     % 垂直安全距离
GMPConfig.minTurnRadius
GMPConfig.stepSize
GMPConfig.minAltitude
GMPConfig.maxAltitude

% 状态
GMPState.currentPos    % [1×3]
GMPState.currentDir    % [1×3] 单位向量
GMPState.goalPos       % [1×3]
GMPState.goalDir       % [1×3]
GMPState.baseline      % [M×3] 当前引导基线
GMPState.pathSegments  % cell，每段 [K×3] 轨迹
```

---

## 3. 几何内核：射线 vs 禁飞区棱柱

### 3.1 函数接口

```matlab
[hit, sHit, hitPoint, zoneId] = rayIntersectZones(P0, r, L, zones, cfg)
% P0       : [1×3] 起点
% r        : [1×3] 单位方向
% L        : 最大射程
% zones    : NoFlyZone 数组
% hit      : 是否命中任一禁飞区
% sHit     : 最近命中距离
% hitPoint : [1×3] 命中点（真实禁飞区边界）
% zoneId   : 命中的禁飞区编号
```

### 3.2 算法步骤

对每个禁飞区 `zone`：

1. **高度区间裁剪（z 维）**

   射线：`z(s) = z0 + s * r_z`，区域：`[zMin, zMax]`  
   计算 `s` 使得 `z(s) ∈ [zMin, zMax]`，得到 `[s_z_min, s_z_max]`。  
   与 `[0, L]` 取交，得到有效区间 `[s_low, s_high]`。若区间为空，则该射线不会穿过该禁飞区。

2. **XY 平面线段–多边形交点**

   有效线段端点：

   - `P_low_xy  = P0_xy + s_low * r_xy`
   - `P_high_xy = P0_xy + s_high * r_xy`

   调用统一函数：

   ```matlab
   pts = lineSegmentPolygonIntersection2D(P_low_xy, P_high_xy, zone.vertices);
   ```

   对每个 `pts(j)`，通过在 XY 投影求出对应 `s_j`，约束 `s_j ∈ [s_low, s_high]`，选最小的一个作为该区的 `sHit_zone`。

3. **在所有禁飞区中取最近命中**

   在所有 `zone` 的 `sHit_zone` 里取最小值，得到全局 `sHit, hitPoint, zoneId`。

> 该几何内核用于：扇区扫描、当前点碰撞检测、轨迹验证，是 GMP V2 的几何基础。

---

## 4. 扇区扫描（LiDAR 视场）

### 4.1 函数接口

```matlab
hits = scanSector(P0, d0, cfg, zones)
% hits(k):
%   .phi, .theta
%   .dirWorld
%   .hasHit
%   .sHit
%   .hitPoint
%   .zoneId
```

### 4.2 航迹坐标系与视场离散

1. **航迹坐标系**

   - `e_x`：沿当前飞行方向 `d0`
   - `e_z`：世界坐标系「向上」方向在与 `e_x` 正交的分量，归一化
   - `e_y = e_z × e_x`，形成右手系

2. **射线离散（2.5D 简化）**

   - 水平角：`phi_k = linspace(-fovH, fovH, numRaysH)`
   - 对每个 `phi_k`：
     - 机体系方向：`r_body = [cos(phi_k), sin(phi_k), 0]`
     - 世界系方向：`r = r_body(1)*e_x + r_body(2)*e_y`

3. **逐射线求最近命中**

   对每个 `r` 调用 `rayIntersectZones(P0, r, L, zones, cfg)`，得到 `hits(k)`。

> 结果 `hits` 可以视为「局部障碍轮廓表」：每个角度对应是否命中，以及最近命中点的位置。

---

## 5. 碰撞判定（是否需要避障）

### 5.1 函数接口

```matlab
[hasCollision, collisionInfo] = detectCollisionFromScan(hits, cfg)
% collisionInfo:
%   .hitRayIndex    % 中心线或最近危险射线索引
%   .hitPoint       % [1×3] 碰撞点（禁飞区真实边界）
%   .zoneId
```

### 5.2 策略示例

- 找到中心线对应的射线索引 `k0`（`phi ≈ 0`）。  
- 若 `hits(k0).hasHit == true` → 直接判定碰撞，使用该射线信息。  
- 若中心线无命中，但在 `|phi| < 某阈值` 内存在 `sHit` 较小的命中，也可以视为「即将进入障碍区」，选择最近的作为碰撞参考。  
- 若视场内全部 `hasHit==false` → `hasCollision=false`。

> 此处的 `hitPoint` 始终是**真实禁飞区轮廓上的点**，后续控制点与新轨迹都以此为参考。

---

## 6. 控制点选择（在边界外推安全距离）

### 6.1 函数接口

```matlab
[P_control_left, P_control_right] = selectControlPoints(P0, d0, hits, zones, cfg, collisionInfo)
```

### 6.2 步骤

1. 确认当前处理的禁飞区 `zoneId = collisionInfo.zoneId`。  
2. 在所有射线中筛选该禁飞区命中的射线索引集合：

   ```matlab
   K_zone = find([hits.zoneId] == zoneId & [hits.hasHit]);
   ```

3. 在 `K_zone` 对应的角度序列 `{phi_k}` 上，找到与 `collisionInfo.hitRayIndex` 相连的「命中区间」，并确定区间左右边界：
   - 从碰撞射线向左右扫，找到命中 → 无命中的转折点，定义为「左边界射线 k_L」和「右边界射线 k_R」；
   - 对应的边界命中点 `H_L = hits(k_L).hitPoint`，`H_R = hits(k_R).hitPoint`。

4. 对 `H_L, H_R` 计算禁飞区外法线方向 `n_L, n_R`（仅在 XY 平面）：
   - 可通过禁飞区多边形的局部边向量求法线，并用多边形重心判断内外；
   - 最终得到指向「远离禁飞区内部」的一致外法线。

5. 控制点外推（水平安全距离）：

   ```matlab
   P_control_left  = H_L + [n_L, 0] * cfg.safetyDistanceXY;
   P_control_right = H_R + [n_R, 0] * cfg.safetyDistanceXY;
   ```

   Z 坐标可取：

   - 当前高度 `P0.z`，或
   - 命中点高度 `H_L.z / H_R.z`，再根据高度安全策略微调。

> 安全性完全体现在「控制点在禁飞区外安全距离之外」，几何检测始终基于真实禁飞区边界。

---

## 7. 新引导线生成与验证

### 7.1 新引导线生成

```matlab
curve = generateGuidanceCurve(P0, d0, goalPos, goalDir, controlPoints, cfg)
% controlPoints: {P_control_left} 或 {P_control_left, P_control_right}
% curve: [N×3] 轨迹点序列
```

建议：

- 使用分段三次 Hermite 样条或已有的「分段三次样条 + SLERP 方向控制」：
  - 起点：`P0, d0`
  - 中间：控制点（1～2 个）
  - 终点：`goalPos, goalDir`
- 对 X/Y/Z 三维分别插值，或在统一参数下处理。
- 高度限制：生成后对 `z` 分量进行 `[minAltitude, maxAltitude]` 裁剪。

### 7.2 轨迹安全性验证

```matlab
isSafe = validateCurveSafety(curve, zones, cfg)
```

方法：

1. 按弧长均匀采样曲线，得到一系列点 `Q_i`。  
2. 对每个线段 `Q_i → Q_{i+1}`，调用与 `rayIntersectZones` 相同的几何内核检查是否进入**真实禁飞区体积**。  
3. 计算每个采样点至禁飞区棱柱的最小距离，要求：
   - 水平距离 ≥ `safetyDistanceXY`
   - 高度距离 ≥ `safetyDistanceZ`（视需求）
4. 若任一点违反安全距离 → `isSafe = false`，可尝试另一侧控制点或增加安全距离重新生成。

---

## 8. 与 V1 的关系与迁移建议

- V2 保留了 V1 的「三阶段架构」和「控制点 + 分叉树」思想，但：
  - **禁飞区建模统一**，不再出现按类型分支的几何实现；
  - **前视探测完全基于 LiDAR 扇区扫描**，不再沿基线采样检查；
  - **安全距离逻辑从「膨胀禁飞区」迁移到「控制点与轨迹验证」上**。

- 迁移策略：
  1. 新建 `GuidedMorphologicalPlanner_V2.m` 与本文档对应实现，不动老版本；
  2. 在测试脚本中，让两版 GMP 在同一场景并行输出轨迹，对比行为；
  3. 在确认 V2 在典型场景（特别是「二次进入、近乎平行、小段穿越」）表现稳定后，再逐步替换界面与调用。

---

## 9. 后续可扩展方向（选做）

- **完整 3D LiDAR 视场**：在垂直方向增加射线（θ 维），支持从上方／下方绕障的 3D 机动。
- **动态安全距离**：根据飞行速度、机动能力、自身状态，动态调整 `safetyDistanceXY/Z`。
- **概率地图 / 不确定性建模**：在禁飞区边界存在测量误差时，用概率 / 置信区间替代硬边界，并在控制点与轨迹验证时考虑不确定性裕度。


