# P4 最终验收记录

## 范围与环境

2026-11-17 检查 `D:\robot`：开始时没有未提交修改，原有忽略输出保留。fetch 后将 main 快进到 P3 合并提交 **143ea17**，从中创建 **feat/p4-delivery**。已阅读 AGENTS、TASKS 与 [Issue #5](https://github.com/Ihtbfas/stanford-arm-simulation/issues/5)，并核对 main 中的本体奇异性更正。

本阶段只整理文档和交付材料。`stanford_arm/`、`scripts/`、`tests/`、`requirements.txt` 与基线没有差异；不新增机器人算法，不变更模型和现有图像。早期阶段记录中的“后续尚未实施”是历史状态，最终状态以本记录和 README 为准。

在仓库外全新创建 Python **3.12.15** venv 并安装 `requirements.txt`，实际版本：NumPy **2.5.5**、Matplotlib **3.11.2**、Pillow **12.3.0**、pytest **9.2.0**；`pip check` 为 `No broken requirements found`。运行平台为 Windows（系统 build 26100），FFmpeg/ffprobe **8.0.1**。Ubuntu、桌面交互窗口与系统播放器点击播放没有实测；本机离线导出、全片解码及解码帧目视检查已完成。

## 实际复现命令

PowerShell，工作目录为仓库根目录。下面 `$p4Python` 指向本次新环境；也可改成按 README 新建的 `.venv`，不是要求其他机器具有此绝对路径。

```powershell
cd D:\robot
$p4Python = 'C:\Users\30275\Documents\Codex\2026-11-17\agents-md-docs-tasks-md-github\work\p4_clean_venv\Scripts\python.exe'
& $p4Python scripts/check_fk.py --output outputs/p4/reproduced/p0/fk.json
& $p4Python scripts/animate.py --format mp4 --output-dir outputs/p4/reproduced/p1 --preview outputs/p4/reproduced/p1/preview.gif --keyframe outputs/p4/reproduced/p1/keyframe.png
& $p4Python scripts/plot_workspace.py --include-tool --output-dir outputs/p4/reproduced/p2
& $p4Python scripts/analyze_singularity.py --output-dir outputs/p4/reproduced/p3
& $p4Python -m pytest -q
& $p4Python -m pip check
```

各命令均退出 0。stdout/stderr 留在 `outputs/p4/logs/`。用独立的输出目录避免覆盖历史 P0～P3 文件，也没有用 `--media-dir` 覆盖 Git 中的图片。

## 数值与完整测试

| 项目 | 本次实际结果 |
|---|---|
| 完整 pytest | **157 passed, 1 warning in 15.69 s** |
| P0 | 三个代表位姿重新导出；参考腕心 `(0,0.15,0.80)`、工具点 `(0,0.15,0.92)` m |
| P1 | 480 个指令均在限位内；重算全部工具位姿/腕中心，与日志完全相同；J3 最小/最大 0.28/0.76 m |
| P2 | 3 组腕中心+1 组工具点，每组 24,000；seed=20261117；保存后每组抽查 64 行，FK 最大差 0 |
| P2 基线对照 | 新旧 NPZ 的 8 个数组逐元素完全相同，均有限 |
| P3 秩 | 正常 `(3,3,6)`、腕部 `(3,2,5)`、本体 `(2,3,5)`，依次为 Abar、C、Jbar |
| P3 FD | 19 个构型，TCP 最大归一化误差 **1.7298829035894412e-10**，腕心 **1.3542379339138609e-10** |
| P3 基线对照 | 新旧 NPZ 的 31 个数组逐元素完全相同，均有限 |

警告原文为 `RuntimeWarning: overflow encountered in dot`，来自 `tests/test_visualization.py::test_rendered_tool_axes_and_wrist_rings_use_p0_frames` 调用的 Matplotlib `mplot3d/proj3d.py:184`。这是 P3 已记录的间歇问题，测试仍通过。本阶段没有屏蔽警告、修改 P1 或声称永久修复。

报告表格与本次 `metadata.json`、`analysis.json` 核对一致。本体解释使用 main 修订：按 `e_r=[cos(q1),sin(q1),0]`、`e_t=[−sin(q1),cos(q1),0]` 定义，q2=0 时 J1/J2 的腕心速度贡献沿径向，缺失水平切向 e_t。

## 媒体检查

```powershell
ffprobe -v error -select_streams v:0 -show_entries stream=codec_name,width,height,r_frame_rate,nb_frames,duration -show_entries format=duration,size -of json outputs/p4/reproduced/p1/animation.mp4
ffmpeg -v error -i outputs/p4/reproduced/p1/animation.mp4 -f null -
```

| 文件 | 实际参数与读回 |
|---|---|
| `reproduced/p1/animation.mp4` | H.264，1280×720，20 fps，480 帧，24.000 s，3,062,375 B；FFmpeg 全片解码退出 0，无错误 |
| `reproduced/p1/preview.gif` | 720×432，120 帧，逐帧 Pillow load 成功，延时累计 12,000 ms，约 1.99 MiB |
| PNG | 本次输出与 `docs/media/` 合计 20 个 PNG 均重新打开 verify 成功 |
| Git 媒体对照 | P1 关键帧/GIF、P2 四图、P3 三图，共 9 个交付媒体与本次复现文件逐字节相同 |

完整 MP4 SHA-256：`0cd497bbe9bf84b3d67b55e0bd98d91b56971d94b48d5ad8df3befa454e5faef`。

从真实 MP4 解码帧 `0,40,80,120,160,200,248,276,340,380,420,460`，得到 `outputs/p4/decoded_contact.png`，已目视检查：底座稳定，肩与套筒连续，杆端跟随腕心；0.76/0.28 m 极值伸缩方向一致；J6 段姿态标记变化而工具点保持；协调阶段无结构断开或相机跳变。工作空间三维、三投影、伸缩对照，以及奇异姿态/趋势/谱图也已打开检查，坐标、单位和图说可读。未重新裁切 P3 或修改绘图程序。

机器可读摘要在 `outputs/p4/media_checks.json`；该文件和原始日志一并放进提交包。提交包只复制经上述检查的真实输出。

## 最终交付与使用

- [REPORT.md](REPORT.md)：模型、动画、工作空间、两类奇异性、实际数值、来源、AI 辅助说明及局限。
- [DEMO_GUIDE.md](DEMO_GUIDE.md)：约 5 分钟展示顺序、播放前检查和常见追问。
- [README](../README.md)：先看成果、整段复现命令、各阶段参数及输出位置；Ubuntu 明确标注未实测。
- `docs/media/`：保留已有真实预览和图片，不新增重复媒体。
- 本地 `outputs/p4/submit/` 与 `outputs/p4/stanford_arm_submission.zip`：报告、源代码、依赖、测试、主要图片、MP4、原始实验数据、运行日志与 SHA-256 文件清单。包内 `START_HERE.md` 为阅读入口，保留 `docs/` 与 `outputs/p1`～`p3` 相对结构，可离线查看报告图片、用本机播放器打开视频，也可重新安装依赖运行。

ZIP 不推入 Git，避免把大批媒体和中间文件写入仓库历史。提交包读回与路径检查结果记录在本地 `outputs/p4/package_checks.json`，包含实际文件数、体积与 ZIP SHA-256。GitHub 交付的是报告、提纲、验收记录和 README，并复用已经提交的精简媒体。

实际提交包含 **87 个文件，约 19 MiB**。ZIP CRC 全部读回通过，每个文件的 SHA-256 与包内 `SHA256SUMS.txt` 一致；最终 README、报告、提纲、验收记录和包入口合计 **40 个相对链接** 均存在，未指向包外。可用 `python -m zipfile -t outputs/p4/stanford_arm_submission.zip` 再检查归档完整性。完整视频和原始数据已包含；Git 克隆本身不包含本地 ZIP，可按 README 重建实验输出。

## 已知限制与引用复核

教学尺寸、理想刚体、无碰撞/动力学/控制器/硬件验证等假设不变；随机点云不是精确边界或体积。特征长度 L=0.55 m、rtol=1e-9 是分析约定，不是实机性能。仅研究两个典型机制，不能声称穷尽全部奇异情况。GIF 非默认帧率可能受 10 ms 时间量化影响，本次 10 fps 预览的时长已读回核验。

核对报告引用为 P0 的 Stanford CS223A 改进 DH 原理、P3 的 Modern Robotics 角速度与奇异性概念；引用边界保留于 [REFERENCES.md](REFERENCES.md)。代码、动作、图像和实验在本仓库中生成，P4 没有引入网络作业内容；保留 AI 辅助披露，不作查重保证。没有制作 PPT，已有报告、完整视频和课堂提纲满足本阶段交付范围。

## 独立审阅与 GitHub 交付

独立只读审阅覆盖基线 `143ea17` 到 P4 文档提交 `bcc5331`，重算本体缺失方向与三构型秩，复核数值表、CLI、引用、测试日志及提交包。结论：**可合并，Critical / Important / Minor 均无**。没有重复耗时的完整动画导出或全套测试，也没有将解码验证扩张为系统播放器、Ubuntu、硬件、全部奇异集或查重保证。

分支已推送，最终审查 PR 为 [#10](https://github.com/Ihtbfas/stanford-arm-simulation/pull/10)，保持未合并，等待用户检查。审阅后仅补本节和计划收尾记录，并刷新相同文件清单的本地提交包，再次校验归档与哈希。
