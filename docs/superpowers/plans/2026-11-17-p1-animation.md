# P1 三维动画 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 按 Issue #2 提供真实可播放的 Stanford Arm 动画和可在 GitHub 检查的短预览。

**Architecture:** 复用 P0 配置和 FK，增加简单的时间轨迹函数与 Matplotlib 实体几何绘图。先生成受限位约束的关节命令，再由既有 FK 获得每帧几何；绘图厚度不会进入运动学。

**Tech Stack:** Python 3.12、NumPy、Matplotlib、Pillow；系统 FFmpeg 用于 MP4，缺少时 GIF 可独立导出。

**Spec:** `AGENTS.md`、`docs/TASKS.md` P1、GitHub Issue #2（含 2026-11-17 补充要求）。用户已授权自主实施、推送并创建 PR。

## Global Constraints

- 工作目录 `D:\robot`，从最新 main 创建 `feat/p1-animation`，保护原有修改。
- 不修改 P0 的 `config.json`、`model.py`、`kinematics.py`；不复制 DH/FK 实现。
- 只做 P1，不提前实现 P2～P4。
- 球腕三个轴共点，不添加虚构运动学连杆；工具 x/y/z 轴和不对称标记使 J6 可见。
- 完整媒体写入被忽略的 `outputs/p1/`；例外按 Issue 提交 `docs/media/p1_preview.gif` 与关键帧 PNG。

## 设计决定

- 选择 Matplotlib 的低面数圆柱/腕环。相比线框可辨性更好，比引入三维框架更轻。
- 默认 24 s、20 fps、1280×720；GitHub 预览覆盖同一全程，压缩为 12 s、10 fps、720×432，注明播放速度为 2 倍。
- 0～1 s 总览；1～11 s 依次独立演示 J1/J2/J4/J5/J6；11～15 s 伸缩；15～23 s 六关节协调；23～24 s 停留。
- 位置采用五次 smoothstep 逐段插值，节点速度、加速度为零。通过时间缩放调整演示速度，不声称满足未定义的硬件速度限位。
- 相机与等比例轴范围对整段固定；显示工具轨迹、当前 q、TCP 坐标、阶段与时间。

## Review Focus

- 改进 DH 的运动轴使用变换后 zi；不能套用标准 DH 的 z_(i-1)。
- J3 只有位移，伸缩外壳长度固定，内杆末端始终落在腕中心。
- 腕部 o3=o4=o5=o6，不用外观偏移充当新连杆。
- J6 位置不变但工具 x/y 方向必须改变；轨迹仅指 TCP。
- GIF 无需 FFmpeg，时间/尺寸参数非法时明确报错；媒体必须逐帧解码并检查。

### Task 1: 轨迹与实体绘图

**Files:** `stanford_arm/motion.py`、`stanford_arm/visualization.py`、`tests/test_motion.py`、`tests/test_visualization.py`、`requirements.txt`。

**Interfaces:** `demo_state(native_time) -> (q, phase, active)`；`sample_demo(model, fps=20, duration=24) -> DemoMotion`；`RobotScene(model, motion, width, height)`，`update(index)` 更新既有 artists；`cylinder_faces(start,end,radius)` 生成显示表面。

- [x] 先写并运行失败测试：36 项因模块缺失失败，覆盖限位、独立性、平滑、J3/J6 与实际 artists。
- [x] 实现时间命令、FK 缓存和可更新的实体绘图，保留 P0 文件原样。
- [x] 运行全套测试（95 passed），输出关键帧；初始/协调帧已目视检查，调整相机并增加工具方向指示。
- [x] 提交源代码与测试。

### Task 2: 导出、媒体验收与文档

**Files:** `scripts/animate.py`、`tests/test_animation_cli.py`、`docs/P1_VALIDATION.md`、`docs/media/`、`README.md`、`docs/TASKS.md`。

**Interfaces:** `python scripts/animate.py --format auto --preview docs/media/p1_preview.gif --keyframe docs/media/p1_keyframe.png`；支持 `--format gif`、`--show`、fps/duration/尺寸/输出目录；导出原始关节命令 JSON。

- [x] 先写并观察 6 项导出测试失败，再实现入口与 MP4/GIF 导出；全套 101 passed。
- [x] 实际生成完整 MP4（480 帧，24 s，20 fps）与短 GIF（120 帧，12 s，10 fps）；完整解码通过。
- [x] 检查 12 张 MP4 真正解码帧及 GIF 中的 J6/伸缩帧；已做一次相机/工具方向显示优化。
- [x] 记录真实命令、数据、几何与外观边界；更新 P1 勾选。
- [x] 独立审阅、最终测试（101 passed）；没有实质性问题需修复，预览/关键帧已提交。
- [x] 推送并创建关联 Issue #2 的 PR，核对远端 SHA（代码/媒体交付提交 `32bf459` 本地与远端一致）。

## 执行记录

- 基线工作树干净，既有 ignored outputs 保留；main 快进到 `e797a5a`，从该提交创建功能分支。
- P0 基线测试 **59 passed**；发现系统 FFmpeg 8.0.1，可导出 MP4。
- 沿用此前自主实施方式，不设重复设计审批或额外 worktree；项目留在用户指定位置。
- 当前实现使用固定相机、各向同性比例、低面数实体和同心球腕环；工具方向放大图使用相同 FK 旋转矩阵。
- 媒体实测：MP4 3,062,375 B、1280×720；短 GIF 2,088,145 B、720×432；PNG 与两种动画重新打开/解码成功。
- Task 1 complete：`88e0bf6`，几何/轨迹与导出测试合计 101 passed。P0 三个核心文件相对基线无差异。
- Task 2 complete：源代码、测试、关键帧和短 GIF 已推送；[PR #7](https://github.com/Ihtbfas/stanford-arm-simulation/pull/7) 已创建，关联 Issue #2，待合并。没有此前未提交修改需要恢复。
- Final review：可提交 PR，Critical/Important 均无；独立复跑 101 passed，P0 三个文件保持原样。
- Final minor (deferred)：非默认 GIF 帧率（如 6 fps）存在 10 ms 时间量化；已写入 README 和验收记录。交付 10 fps 预览的实际 12 s 已验证，默认路径不受影响。
- Final scope ruling：审阅未覆盖 P2～P4、任意模型、硬件/碰撞/动力学、制造几何、Ubuntu 和 GUI；保留为明确的范围与未验证限制，不追加工作。
