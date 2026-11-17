# P0 模型与正运动学 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 完成 Issue #1 中可复现、独立验证的 RRPRRR 正运动学。

**Architecture:** JSON 为唯一参数源；简单数据类读取参数，独立函数计算改进 DH、逐节/累计变换和工具位姿。独立的几何公式只用于测试，不调用生产 DH 函数。

**Tech Stack:** Python 3.12、NumPy、pytest；标准库 JSON/argparse。

**Spec:** 仓库 `AGENTS.md`、`docs/TASKS.md` P0、GitHub Issue #1，以及本次用户明确只做 P0 的指示。

## Global Constraints

- 核心模型和运动学自行编写，不使用 Robotics Toolbox。
- 第三关节移动，其余关节旋转；不实现 P1～P4。
- 改进 DH 采用 Stanford CS223A Kinematics-2 第 6～7 页：`Rx(alpha_prev) Tx(a_prev) Rz(theta) Tz(d)`。
- 尺寸、限位全部明确标注教学假设；长度 m，函数角度 rad。
- 在用户指定的新克隆 `D:\robot` 的独立功能分支实施，提交并推送 GitHub。

## Review Focus

- 第三关节用 m，不允许当作角度转换。
- 改进 DH 固定变换在关节运动之前，不能套用标准 DH 乘法次序。
- 边界值接受，越界/非有限/错误形状拒绝，不默默截断。
- 非零工具偏置必须随末端姿态旋转；腕中心与工具点分开。
- 不同工作目录下配置文件定位稳定；自定义配置确实影响计算。

### Task 1: 模型与核心运动学

**Files:** `stanford_arm/config.json`、`model.py`、`kinematics.py`、`tests/test_kinematics.py`、`tests/test_model.py`。

**Interfaces:** `load_model(path=None) -> RobotModel`；`modified_dh(alpha, a, theta, d) -> (4,4)`；`joint_transforms(q, model) -> (6,4,4)`；`frame_transforms(q, model) -> (7,4,4)`（含世界到基座）；`forward_kinematics(q, model) -> (4,4)`（工具位姿）。

- [x] 先写测试：三个手算完整位姿；任意构型的独立几何计算；第三关节位移/旋转不变；关节限位、非法配置；各变换属于 SE(3)。
- [x] 运行 `python -m pytest -q`，确认缺少实现导致失败（47 项因模块缺失失败）。
- [x] 实现 JSON 读取、检查与改进 DH 连乘。
- [x] 在 Python 3.12 跑全套测试，预期全部通过（47 passed）。
- [x] 提交模型、算法与测试。

### Task 2: 可复现入口与文档

**Files:** `scripts/check_fk.py`、`tests/test_cli.py`、`README.md`、`docs/MODEL.md`、`docs/P0_VALIDATION.md`、`docs/REFERENCES.md`、`docs/TASKS.md`、`requirements.txt`。

**Interfaces:** `python scripts/check_fk.py [--q q1 q2 q3 q4 q5 q6] [--output outputs/p0_fk.json]`；R 输入 rad，P 输入 m；默认运行三组构型。

- [x] 先写 CLI 测试，确认脚本未实现时失败（5 failed）。
- [x] 实现打印末端矩阵及保存逐节变换、腕中心和工具点的 JSON 入口。
- [x] 完整记录 DH 表、限位、零位与参考位姿、独立验证推导、真实测试结果和限制。
- [x] 实际运行默认与自定义构型入口；重读 JSON 检查矩阵和单位；运行全部 pytest（52 passed）。
- [x] 完成一次独立代码审阅，处理实质性问题（7 项回归先失败、修复后全套 59 passed）。
- [x] 提交并推送功能分支，远端核对提交 SHA（代码修复提交 `6aaceb8` 本地与远端一致）。

## 执行记录

- 基线：新克隆仅有目录和说明，尚无算法或可运行测试；使用已有 Python 3.12.15 创建 `.venv`。
- 用户已要求自主完成，不设置设计审批停点。两种合理方案为标准 DH 与改进 DH；选择与 Stanford 原始课程讲义一致的改进 DH，避免混表。
- 参数决策：外部基座高 0.35 m，肩偏置 0.15 m，工具长 0.12 m，q3 绝对距离 [0.20, 0.90] m，均为教学参数。
- Task 1 complete：提交 `5566f98`；Python 3.12.15，47 passed。
- Task 2 初次实现及文档检查通过：52 passed，真实默认/自定义入口成功，两个 JSON 均重新打开验证；后续审阅及修复见下。
- Final review：独立审阅确认默认运动学正确；发现自定义配置改变腕平移后腕中心标签不准确。Ruling：只接受后三节 a=d=0 的当前球腕拓扑，保留可调基座、肩尺寸、工具长度和限位；代价是不支持改变腕原点的通用模型，符合 P0 范围。
- Final fix：7 项模型/CLI 回归测试先失败，再限制腕配置，跑全套验收。P1～P4、实机安全和 Ubuntu 环境未在本阶段验证，已明确记录。
- Final fix verified：`python -m pytest -q` → **59 passed**；默认三组导出再次实际运行成功。没有遗留的审阅小项。
- Task 2 complete：代码和测试已推送，远端 SHA 与本地核对一致；[PR #6](https://github.com/Ihtbfas/stanford-arm-simulation/pull/6) 已创建，关联 Issue #1，等待合并。工作目录保留在用户指定的 `D:\robot`。
