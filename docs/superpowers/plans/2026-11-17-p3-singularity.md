# P3 奇异性分析 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 按 Issue #4 独立实现并验证几何雅可比，分别确认本体位置和腕部姿态奇异性。

**Architecture:** P0 提供世界帧/工具位姿；新模块用改进 DH 的 zi/oi 构造列，另以 FK 中心差分独立核对。对腕中心位置、腕角速度和完整 TCP 矩阵分别作秩/SVD；静态姿态直接复用 P1 RobotScene。

**Tech Stack:** 既有 Python 3.12、NumPy、Matplotlib、Pillow、pytest，无新增依赖或优化器。

**Spec:** `AGENTS.md`、`docs/TASKS.md` P3、GitHub Issue #4（含补充要求）。用户授权自主实现、提交和 PR。

## Global Constraints

- 从最新 main 在 `D:\robot` 创建 `feat/p3-singularity`，保护未提交修改和既有输出。
- P0～P2 核心与配置原样保留，不重新建 DH/FK，不实施 P4。
- 完整 J 输出顺序 [TCP 世界线速度;世界角速度]；R 列为 [zi×(p−oi);zi]，P 列为 [zi;0]。
- FD 使用 Rdot R^T 的反对称部分提取世界角速度；hR=1e-6 rad，hP=1e-6 m，中心差分不越限。
- 归一化同时处理输入与输出：L 默认为 q3 区间中点 0.55 m；x3=q3/L，输出 [v/L;ω]。
- 秩按 sigma > rtol*sigma_max，默认 rtol=1e-9；不以原始混合量纲条件数判断奇异。
- 数据放 ignored `outputs/p3/`；主要 PNG 提交 `docs/media/`。

## 设计决定

- 正常 q=[25°,40°,0.55 m,−35°,50°,20°]；腕部候选仅置 q5=0，本体候选仅置 q2=0，其余保持不变。
- A 为腕中心位置 Jv 的前三列；C 为末三关节角速度列；同时复核完整 TCP J，分别报告秩/奇异值。
- 两条正侧逼近序列：q2、q5 从 20° 降到 1e-6°，另计算精确零角。趋势显示 sigma_min/sigma_max 与统一相对阈值，精确零位在独立表/谱图展示。
- 三张主图：三种机械臂姿态、两个逼近趋势、三个矩阵的奇异值谱。使用 P1 同一几何渲染器，不把三种独立姿态连成轨迹。
- 保留实际数值而不将舍入值强制改成零；谱图仅为对数显示设置明确的绘图下限。

## Review Focus

- zi 与 z_(i-1)、oi 取点以及 R/P 列是否正确。
- FD 旋转部分是世界角速度，不能换成 body 表达；边界处不默默裁剪扰动。
- 本体候选腕保持非奇异，腕部候选本体保持非奇异；参考零角姿态不作为正常样例。
- A 的 R/P 混合输入也需要特征长度处理；归一化不改变数学秩但影响数值大小。
- 位置工作空间空缺、关节限位和瞬时秩亏不能混淆。

### Task 1: 雅可比与数值验证

**Files:** `stanford_arm/singularity.py`、`tests/test_singularity.py`。

**Interfaces:** `geometric_jacobian(q,model,point='tool')`；`finite_difference_jacobian(...)`；`normalize_jacobian(J,L)`；`normalized_blocks(q,model,L)`；`matrix_metrics(matrix,rtol)`。

- [x] 先写并观察 29 项核心用例因模块缺失失败，覆盖 FD、R/P 列、解析行列式、候选秩和归一化。
- [x] 实现 zi/oi 列及独立 FK 差分，29 项核心测试通过。
- [x] 提交核心与测试。

### Task 2: 实验、图像和交付

**Files:** `scripts/analyze_singularity.py`、`stanford_arm/singularity_plots.py`、`tests/test_singularity_cli.py`、`docs/P3_VALIDATION.md`、README/TASKS、`docs/media/p3_*.png`。

- [x] 5 项 CLI 用例先因入口缺失失败；实际绘图发现转义标签问题后定位修复，34 项新增用例通过。
- [x] 标准实验实际运行，重读 NPZ/JSON/全部 PNG；姿态直接复用 P1 且没有连接轨迹。
- [x] 记录构型、阈值、秩/奇异值、FD 误差、中文物理解释和限制。
- [x] 独立审阅完成，无可执行 P3 问题；157 项通过，图像和验收记录已提交。
- [x] 推送并创建关联 Issue #4 的 PR，核对远端提交（代码/图像交付 `648eb3d` 本地与远端一致）。

## 执行记录

- 开始时工作树干净，ignored 输出保留；main 同步到 `4b4f673` 后创建功能分支。
- P0～P2 基线 123 passed；继续沿用用户授权的自主实施方式，不设额外设计审批或工作目录。
- 实验已运行：19 构型 FD（3 代表位形+16 随机正常位形），TCP 归一化最大误差 1.730e-10，腕中心 1.354e-10。
- 候选数值秩 (Abar,C,Jbar)：正常 (3,3,6)、腕部 (3,2,5)、本体 (2,3,5)。图像已初检，P1 组件复用且核心未改。
- Task 1 complete：`f9803f5`；新增 34 项与旧 123 项合计 157 passed。
- 图像重读与单图检查完成。P1 原绘图测试的部分全套运行出现过 Matplotlib 投影 RuntimeWarning；定向复跑与警告视为错误的全套均通过。未修改/屏蔽基础模块，已如实记录。
- 本体缺失的径向速度残差 3.103e-17；腕部 J4/J6 列差范数 0。TCP 线速度 3×6 块三种构型均秩 3，避免把腕中心位置任务与完整 TCP 任务混淆。
- Final review：未发现 Critical/Important/可执行 Minor 级 P3 问题；独立复核 157 passed，数学与图片一致。
- Final known limitation：P1 Matplotlib 投影警告在审阅复跑中再次出现；执行者最新完整常规运行无警告，仍按间歇、未永久解决状态记录。不修改已验证早期模块，也不屏蔽警告。
- Final scope：P4、控制/动力学、硬件安全、全部联合奇异、Ubuntu 及绘图库永久修复不属于本次完成声明。
- Task 2 complete：[PR #9](https://github.com/Ihtbfas/stanford-arm-simulation/pull/9) 已创建，关联 Issue #4，待合并；主要图像、测试及验收记录均已推送。
