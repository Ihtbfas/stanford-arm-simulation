# P2 工作空间 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 按 Issue #3 计算腕中心位置空间、伸缩范围对比，并提供可复现图像与测试。

**Architecture:** 只从关节空间采样，再调用 P0 FK 得到点。相同种子的 J1/J2 与 J3 单位随机数用于不同伸缩上限的配对比较；数据、绘图和入口分开，不添加第二套运动学。

**Tech Stack:** 既有 Python 3.12、NumPy、Matplotlib、Pillow、pytest，无新依赖。

**Spec:** `AGENTS.md`、`docs/TASKS.md` P2 和 GitHub Issue #3（含补充要求）。用户授权自主实现、提交并创建 PR。

## Global Constraints

- 在 `D:\robot` 从最新 main 创建 `feat/p2-workspace`，保护原有修改和输出。
- P0 配置/DH/FK 与 P1 动画核心原样保留；不提前开发 P3/P4。
- 主对象为 `frame_transforms(q, model)[3,:3,3]` 腕中心，主采样仅变化 J1～J3。
- 工具点独立调用 `forward_kinematics`，图和名称与腕中心区分。
- 不以凸包填洞，不以有限点云声称严格边界、体积或完整位姿空间。
- 全部数据存入 ignored `outputs/p2/`；关键 PNG 按 Issue 要求复制到 `docs/media/`。

## 设计决定

- 默认 24,000 组、种子 20261117；比较 q3=[0.20,0.45]/[0.20,0.65]/[0.20,0.90] m。角限位直接读取 P0；J4～J6 在主采样固定。
- 配对样本保持 J1/J2 及 J3 单位随机数一致。工具对照复用相同前三关节，单独采样末三关节。
- 绘制四张图：腕中心 3D、三投影、伸缩上限对比（XY/XZ）、可选腕中心/工具点 XY 对照。
- 米制、相同物理尺度、中文图题（本机字体可用）；字体不可用时英文回退，中文解释仍在文档中。
- 以 P0 已有几何公式解释肩偏置造成的轴向空缺、伸缩范围造成的径向层及肩角造成的下部截断；q1 限位不简单等价于整块缺失扇区。

## Review Focus

- 腕中心与 TCP 定义、尾关节采样和变量单位。
- 比较上限时同一角样本，且所有构型仍在 P0 原始限位内。
- 点云颜色/密度不能解释成空间均匀采样、概率或精确体积。
- 几何手算、随机 P0 重算、伸缩两端及不随腕转改变的性质。
- 图像真实来自保存的数据，轴比例/单位明确，参数与模型快照足够复现。

### Task 1: 工作空间采样与数值验证

**Files:** `stanford_arm/workspace.py`、`tests/test_workspace.py`。

**Interfaces:** `positions(q, model, target)`；`sample_workspace(model, count, seed, q3_max=None, target='wrist') -> WorkspaceSample`；`audit_sample(sample,model,checks=64)`。

- [x] 写并观察 17 项测试因模块缺失失败，覆盖手算、独立几何、配对比较、伸缩与工具偏置。
- [x] 实现调用 P0 的简洁采样与抽查函数；全部 17 项通过。
- [x] 提交核心和测试。

### Task 2: 绘图、运行与交付

**Files:** `stanford_arm/workspace_plots.py`、`scripts/plot_workspace.py`、`tests/test_workspace_cli.py`、`docs/P2_VALIDATION.md`、`README.md`、`docs/TASKS.md`、`docs/media/p2_*.png`。

**Interfaces:** `python scripts/plot_workspace.py --include-tool --media-dir docs/media`；可设置 samples/seed/q3 上限/输出目录；保存 NPZ 数据与 JSON 元信息。

- [x] 先写并观察 5 项 CLI 测试因入口缺失失败；实现后全套 123 passed。
- [x] 默认研究实际运行；重读数据与全部图像，抽查每组 64 构型，FK 差为零；图像样式已检查调整。
- [x] 记录真实参数、数值、形状解释及限制，更新 P2 状态。
- [x] 独立代码审阅通过，无问题需修复；全套 123 passed，主要 PNG 已提交。
- [x] 推送并创建关联 Issue #3 的 PR，核对远端提交（代码/图像交付 `ed7d51d` 本地与远端一致）。

## 执行记录

- 开始时工作树干净，ignored 输出保留；main 快进到 P1 合并 `d35817f`，再创建功能分支。
- 基线测试 101 passed；已确认本机有 Microsoft YaHei 字体。
- 沿用用户授权的自主实施方式；不增加设计确认或额外 worktree，项目保留在指定目录。
- 数据实测：4 组各 24,000 构型；主腕中心水平半径观测为 0.1500000001～0.9110449715 m；工具点为 0.0309354286～1.0260024911 m（均为样本观测，不宣称完整边界）。
- 配对工具偏置范数相对 0.12 m 最大误差 1.249e-16 m。123 项测试通过，P0/P1 核心差异为零。
- Task 1 complete：`cbada83`；已实际运行标准研究、重读全部图像/数据并通过 123 项测试。
- Task 2 complete：成图、数据分析和文档已完成；[PR #8](https://github.com/Ihtbfas/stanford-arm-simulation/pull/8) 已创建，关联 Issue #3，待合并。解析必要关系与样本极值明确区分。
- Final review：无 Critical/Important/Minor 级问题；独立复跑 123 passed。三组 72,000 个腕中心点另用几何公式复核，最大误差 2.22e-16 m，执行者已复现。
- Final scope：保留 Ubuntu、硬件/碰撞/动力学、完整边界/位姿空间和 P3/P4 的未验证/范围外状态，不宣称完成。
