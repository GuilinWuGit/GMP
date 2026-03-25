# Guided Morphological Planning (GMP) - 开源代码库

## 简介

本代码库实现了**引导形态学规划（Guided Morphological Planning, GMP）**方法，这是一种专门用于强动力学约束飞行器（如固定翼无人机、巡飞弹、弹道导弹等）的离线运动学动力学轨迹规划框架。

## 核心特性

- **引导形态先验性融合运动约束**：每个引导形态在设计时即将动力学约束编码到其"基因"中，确保生成的轨迹先天满足约束
- **多分辨率回溯搜索树**：智能探索回溯深度和机动修复策略，实现局部修复而全局优化
- **严格动力学可行性保证**：生成的轨迹100%满足速度、转弯半径、爬升率等强动力学约束
- **模块化设计**：清晰的代码结构，易于理解、扩展和维护

## 目录结构

```
GMP_Base/
├── src/                          # 核心源代码
│   └── GuidedMorphologicalPlanner_V3.m  # GMP规划器主类
├── examples/                     # 示例代码
│   ├── example_basic.m          # 基础使用示例
│   └── example_advanced.m       # 高级使用示例
├── tests/                        # 测试脚本
│   └── Test_GMP_Multi_V3.m      # 完整测试脚本
├── docs/                         # 文档
│   ├── USAGE.md                 # 使用指南
│   └── API.md                   # API文档
└── README.md                    # 本文件
```

## 快速开始

### 1. 环境要求

- MATLAB R2018b 或更高版本
- 可选：并行计算工具箱（用于并行加速）

### 2. 安装

1. 下载代码库
2. 将 `GMP_Base` 目录添加到MATLAB路径：
   ```matlab
   addpath('path/to/GMP_Base/src');
   ```

### 3. 基本使用

```matlab
% 创建规划器实例
gmpPlanner = GuidedMorphologicalPlanner_V3();

% 定义起点和终点状态
startState = [x_s, y_s, z_s, v_s, psi_s, gamma_s];
goalState = [x_g, y_g, z_g, v_g, psi_g, gamma_g];

% 初始化规划器
gmpPlanner.initialize(startState, goalState);

% 执行规划循环
maxSteps = 100;
for step = 1:maxSteps
    [nextPos, isComplete, status] = gmpPlanner.update();
    if isComplete
        break;
    end
end

% 获取规划结果
trajectory = gmpPlanner.getTrajectory();
```

详细使用说明请参考 [使用指南](docs/USAGE.md)。

## 论文引用

如果您在研究中使用了本代码，请引用：

```
@article{gmp2024,
  title={Guided Morphological Planning (GMP): A Kinodynamic Path Planning Framework for Systems with Strong Dynamic Constraints},
  author={...},
  journal={AEROSPACE},
  year={2024}
}
```

## 许可证

[待定]

## 贡献

欢迎提交问题报告和改进建议。请通过GitHub Issues或Pull Requests参与贡献。

## 联系方式

[待定]

## 致谢

感谢所有为本项目做出贡献的研究者和开发者。

