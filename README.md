# Stanford Arm 运动仿真与分析

机器人学课程个人作业（作业 7）。目标是基于 Stanford Arm 的 **RRPRRR 六自由度结构**，独立实现运动仿真动画、工作空间可视化以及典型奇异位形的分析。

> 当前处于架构与任务规划阶段：尚未实现和验证运动学算法或动画。下文的文件名是规划，不代表已有功能。

## 题目

> 用动画做 Stanford Arm 机器人的运动仿真，并展示其工作空间的形状，分析其奇异性，可以用 AI 辅助。

此项目为个人独立作业。允许参考公开资料理解数学原理、机器人构型和项目组织方式，但不直接复制同类作业的代码、报告、图片或动画。AI 生成的内容需要自行运行、理解和核查。

## 技术路线

- Python 3.12；NumPy 处理运动学和雅可比矩阵
- Matplotlib 做机器人骨架、三维工作空间和运动动画
- SciPy 可用于数值验证或轨迹平滑；pytest 用于测试
- 不依赖现成的 Stanford Arm 机器人库完成核心任务，也不引入 ROS、MuJoCo 或 Web 后端

## 目录

```text
stanford_arm/           核心程序（由后续任务实现）
  model.py              DH 参数、关节类型、限位
  kinematics.py         齐次变换、正运动学
  workspace.py          工作空间采样
  singularity.py        几何雅可比、奇异性检查
  visualization.py      三维动画及绘图
scripts/
  animate.py            运动动画入口
  plot_workspace.py     工作空间绘图入口
  analyze_singularity.py  奇异性分析入口
tests/                  数值测试
docs/
  TASKS.md              阶段任务与验收标准
  REFERENCES.md         参考项目与引用边界
outputs/                生成结果；默认不提交
AGENTS.md               Codex 工作约定
requirements.txt        基础依赖
```

以上核心 .py 文件尚待创建。允许根据实际需要简化或合并模块，优先保证可读性。

## 开发顺序

1. **P0**：确定 DH 约定与模型参数，实现正运动学并验证。
2. **P1**：实现机械臂运动动画并能导出 GIF/MP4。
3. **P2**：数值计算并绘制工作空间，分析第三关节伸缩的影响。
4. **P3**：实现雅可比矩阵，验证正常及奇异位形。
5. **P4**：整理中文实验说明、展示材料及复现步骤。

详见 [阶段任务](docs/TASKS.md)、[参考资料](docs/REFERENCES.md) 和 GitHub Issues。

## 运行

当前仅初始化项目结构。P0/P1 完成后补充确实验证过的安装及运行命令。
