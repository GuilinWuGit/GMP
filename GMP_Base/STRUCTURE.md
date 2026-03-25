# GMP代码库结构说明

## 目录结构

```
GMP_Base/
├── src/                                    # 核心源代码目录
│   └── GuidedMorphologicalPlanner_V3.m     # GMP规划器主类（2094行）
│
├── examples/                               # 示例代码目录
│   ├── example_basic.m                     # 基础使用示例
│   └── example_advanced.m                  # 高级使用示例（多路径规划、可视化）
│
├── tests/                                  # 测试脚本目录
│   └── Test_GMP_Multi_V3.m                # 完整测试脚本（1589行）
│
├── docs/                                   # 文档目录
│   ├── USAGE.md                            # 使用指南
│   └── API.md                              # API文档
│
├── README.md                               # 项目说明文件
└── STRUCTURE.md                            # 本文件（结构说明）
```

## 文件说明

### 核心代码

#### `src/GuidedMorphologicalPlanner_V3.m`

GMP规划器的主类实现，包含：

**主要功能模块：**
1. **构造函数**：初始化规划器，配置参数
2. **initialize**：初始化规划状态
3. **update**：执行一步规划（IGMO核心循环）
4. **getTrajectory**：获取完整轨迹
5. **checkDynamicsConstraints**：验证动力学约束
6. **computeCost**：计算代价函数
7. **computeHeuristic**：计算启发式函数

**核心算法：**
- 扇区扫描（`scanSector`）
- 碰撞检测（`detectCollisionFromBaseline`）
- 机动重构（`reconstructManeuver`）
- 多分辨率回溯搜索树（`searchBacktrackTree`）
- 机动策略生成（`generateManeuverStrategies`）

**几何工具：**
- 禁飞区转换（`convertZonesToPolygonPrism`）
- 线段-多边形相交（`lineSegmentPolygonIntersection2D`）
- 样条曲线生成（`generateManeuverSequenceFromControlPoints`）
- 球面线性插值（`slerp`）

### 示例代码

#### `examples/example_basic.m`

基础使用示例，演示：
- 创建规划器实例
- 定义禁飞区
- 定义起点和终点
- 执行规划循环
- 获取和验证结果
- 简单可视化

#### `examples/example_advanced.m`

高级使用示例，演示：
- 自定义配置参数
- 复杂禁飞区场景
- 多路径规划任务
- 实时性能监控
- 综合可视化（2D/3D视图、性能统计）
- 综合报告生成

### 测试脚本

#### `tests/Test_GMP_Multi_V3.m`

完整测试脚本，包含：
- 完整的战场环境设置
- 多个禁飞区定义
- 多条路径规划
- 详细的统计信息
- 完整的可视化（初始场景、实时可视化、最终结果）

### 文档

#### `docs/USAGE.md`

详细使用指南，包括：
- 基本使用步骤
- 参数配置说明
- 禁飞区定义方法
- 高级功能使用
- 常见问题解答

#### `docs/API.md`

完整API文档，包括：
- 类和方法说明
- 参数和返回值
- 使用示例
- 错误处理
- 性能优化建议

## 代码统计

- **总代码行数**：约4000+行
- **核心类**：1个（GuidedMorphologicalPlanner_V3）
- **主要方法**：20+个
- **辅助方法**：30+个
- **示例代码**：2个
- **测试脚本**：1个

## 依赖关系

### MATLAB工具箱

- **必需**：MATLAB R2018b或更高版本
- **可选**：并行计算工具箱（用于并行加速）

### 外部依赖

- 无外部依赖（纯MATLAB实现）

## 扩展建议

### 未来可添加的功能

1. **形态库管理模块**
   - 形态库的构建和管理
   - 形态的序列化和反序列化
   - 形态库的优化和更新

2. **可视化工具模块**
   - 实时规划过程可视化
   - 3D轨迹动画
   - 性能分析图表

3. **基准测试模块**
   - 标准测试场景
   - 性能基准测试
   - 对比实验脚本

4. **工具函数库**
   - Dubins路径生成
   - 多项式轨迹生成
   - 环境生成工具

## 维护说明

### 代码规范

- 使用MATLAB编码规范
- 函数和变量使用驼峰命名
- 添加详细的注释和文档字符串
- 保持代码模块化和可读性

### 版本管理

- 使用Git进行版本控制
- 遵循语义化版本号（Semantic Versioning）
- 维护CHANGELOG记录变更

### 测试要求

- 所有新功能需要添加测试用例
- 保持测试脚本的可运行性
- 定期进行回归测试

## 贡献指南

### 如何贡献

1. Fork代码库
2. 创建功能分支
3. 提交更改
4. 创建Pull Request

### 代码审查

- 所有提交需要经过代码审查
- 确保代码符合规范
- 添加必要的测试和文档

## 许可证

[待定]

## 联系方式

[待定]

