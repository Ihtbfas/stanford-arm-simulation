# Stanford Arm 运动仿真与分析

机器人学课程个人作业，关节结构为 **RRPRRR**。核心模型、DH 变换和正运动学自行编写，不依赖 Robotics Toolbox，也不复制同类作业的成品代码或报告。

**P0～P4 成果已整理：正运动学、动画、工作空间、奇异性与中文报告。** 最终交付见 [实验报告](docs/REPORT.md)、[课堂展示提纲](docs/DEMO_GUIDE.md)、[P4 验收记录](docs/P4_VALIDATION.md)。P4 保持 P0～P3 的算法、参数和测试原样，等待最终 PR 审查。

## 先看成果与完整复现

无现场讲解的提交版本见 [P5 课程作业汇总](docs/final/README.md)。其中包含 8 页可编辑 PPTX 和同版 PDF。离线 ZIP 另附完整 MP4、报告、图件和源码。

课堂建议：先看结构并播放完整视频，再看工作空间，最后讲两类奇异性。详细顺序在展示提纲中；下面各阶段章节说明原理和选项。

| 成果 | 仓库中可查看 | 本地完整结果（复现后） |
|---|---|---|
| 中文报告、讲解提纲 | `docs/REPORT.md`、`docs/DEMO_GUIDE.md` | 同左 |
| 运动动画 | [12 s、2 倍速 GIF](docs/media/p1_preview.gif)、[关键帧](docs/media/p1_keyframe.png) | `outputs/p1/animation.mp4`：24 s 原速；`initial.png`、`motion.json` |
| 工作空间 | `docs/media/p2_*.png` | `outputs/p2/`：4 张图、`metadata.json`、`workspace_samples.npz` |
| 奇异性 | `docs/media/p3_*.png` | `outputs/p3/`：姿态图、趋势、谱图、`analysis.json`、`singularity_data.npz` |
| 最终提交包 | 完整视频和 ZIP 不进入 Git | `outputs/p4/stanford_arm_submission.zip`，展开目录 `outputs/p4/submit/` |

本地交付包已整理源代码、依赖、测试、报告、展示图片、完整 MP4、原始数据与本次运行日志；入口为包内 `START_HERE.md`。Git clone 不含这个被忽略的 ZIP；克隆后可用下列命令生成等价的实验成果。P4 在新环境中使用 `outputs/p4/reproduced/p0`～`p3` 隔离复现，未覆盖早期输出，完整记录见 P4 验收。

安装下文的 Python 环境后，在仓库根目录**整段复制运行**即可复现各阶段（MP4 要先让 `ffmpeg` 出现在 PATH）：

```powershell
cd D:\robot
.\.venv\Scripts\python.exe scripts/check_fk.py --output outputs/p0/fk.json
if ($LASTEXITCODE -ne 0) { throw 'P0 failed' }
.\.venv\Scripts\python.exe scripts/animate.py --format auto --preview outputs/p1/preview.gif --keyframe outputs/p1/keyframe.png
if ($LASTEXITCODE -ne 0) { throw 'P1 failed' }
.\.venv\Scripts\python.exe scripts/plot_workspace.py --include-tool
if ($LASTEXITCODE -ne 0) { throw 'P2 failed' }
.\.venv\Scripts\python.exe scripts/analyze_singularity.py
if ($LASTEXITCODE -ne 0) { throw 'P3 failed' }
.\.venv\Scripts\python.exe -m pytest -q
if ($LASTEXITCODE -ne 0) { throw 'Tests failed' }
```

`auto` 在没有 FFmpeg 时导出完整 GIF；需要保证输出 MP4 时改用 `--format mp4`，缺少 FFmpeg 会明确报错。已有 FFmpeg 的本机完成了全片解码和帧图检查；桌面播放器/交互窗口未自动测试，课堂前按展示提纲再打开一次。

Ubuntu 对应整段命令（**尚未实测**；需 Python 3.12、venv 支持，MP4 另需 FFmpeg）：

```bash
set -e
.venv/bin/python scripts/check_fk.py --output outputs/p0/fk.json
.venv/bin/python scripts/animate.py --format auto --preview outputs/p1/preview.gif --keyframe outputs/p1/keyframe.png
.venv/bin/python scripts/plot_workspace.py --include-tool
.venv/bin/python scripts/analyze_singularity.py
.venv/bin/python -m pytest -q
```

## 模型约定

采用 Stanford CS223A [Kinematics-2 讲义](https://see.stanford.edu/materials/aiircs223a/handout3_Kinematics-2.pdf) PDF 第 6～7 页的**改进 DH**：

```text
A_i = Rx(alpha_(i-1)) Tx(a_(i-1)) Rz(theta_i) Tz(d_i)
```

列向量、右手坐标系；A_i 将第 i 坐标系中的点变换到第 i-1 坐标系。函数输入角度用 **rad**、长度用 **m**。关节向量为 `[q1,q2,q3,q4,q5,q6]`，其中 **q3 为绝对伸缩距离 d3**。

| i | 类型 | alpha_(i-1) (deg) | a_(i-1) (m) | theta_i | d_i (m) | 教学限位 |
|---|---|---:|---:|---|---|---|
| 1 | R | 0 | 0 | q1 | 0 | −170°～170° |
| 2 | R | −90 | 0 | q2 | 0.15 | −100°～100° |
| 3 | P | 90 | 0 | 0 | q3 | 0.20～0.90 m |
| 4 | R | 0 | 0 | q4 | 0 | −180°～180° |
| 5 | R | −90 | 0 | q5 | 0 | −120°～120° |
| 6 | R | 90 | 0 | q6 | 0 | −180°～180° |

外部固定基座高 0.35 m；工具沿 z6 偏置 0.12 m。**全部尺寸和限位都是本项目的教学仿真假设，不是真实 Stanford Arm 的标准参数。** 只有 DH 拓扑与坐标约定参考讲义。

唯一参数源为 [config.json](stanford_arm/config.json)，配置中角度用 deg，加载时换算为 rad，P 变量不作角度转换。坐标系、零位和独立公式见 [MODEL.md](docs/MODEL.md)。

## 安装与运行

需要 Python **3.12**。P0 使用 NumPy，P1 增加 Matplotlib 与 Pillow，测试使用 pytest。MP4 需要系统 FFmpeg；GIF 不依赖 FFmpeg。安装命令会安装全部当前 Python 依赖。

Windows PowerShell（首次安装，需 Python Launcher `py`）：

```powershell
cd D:\robot
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe scripts/check_fk.py --output outputs/p0_fk.json
.\.venv\Scripts\python.exe -m pytest -q
```

本次交付的 `D:\robot\.venv` 已使用 Python 3.12.15 建立，可直接执行最后两条。没有 `py` 时，用 Python 3.12 解释器完整路径替换 `py -3.12`，也可用已安装的 `uv venv --python 3.12 .venv`。

Ubuntu（已安装 Python 3.12 和 venv 支持）：

```bash
cd /path/to/stanford-arm-simulation
python3.12 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python scripts/check_fk.py --output outputs/p0_fk.json
.venv/bin/python -m pytest -q
```

本次只在 Windows 实测，Ubuntu 尚未实际验证。

自定义关节构型（R 用 rad，第三项用 m）：

```powershell
.\.venv\Scripts\python.exe scripts/check_fk.py --q 0 0 0.7 0 0 0 --output outputs/p0_custom.json
```

默认打印三个代表构型的 4×4 工具位姿。指定 `--output` 时还保存六个局部变换、七个世界变换（含基座）、腕中心、工具点与模型快照；省略时仅打印。`--config path/to/model.json` 可指定配置，后三节的 a 和 d 固定偏置必须保持零，工具长度只由 `tool_length_m` 调整，以保证腕中心标签准确。限位含端点，非法形状、非有限值或越界会报错，不自动截断。可以从其他目录用脚本绝对路径启动。

## P1 动画与复现

![P1 关键帧](docs/media/p1_keyframe.png)

![P1 短预览，2 倍速](docs/media/p1_preview.gif)

Windows PowerShell，在仓库根目录运行：

```powershell
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe scripts/animate.py --format auto --preview docs/media/p1_preview.gif --keyframe docs/media/p1_keyframe.png
```

`auto` 检测系统 FFmpeg：可用时写入 `outputs/p1/animation.mp4`，否则自动写 GIF。完整演示默认 **24 s、20 fps、1280×720**。短 GIF 覆盖同一套动作，**12 s、10 fps、720×432、2 倍速**，便于 GitHub 查看；它不是新的动作。导出还生成 `outputs/p1/initial.png` 与逐帧原始命令/工具位姿 `motion.json`。

不用 FFmpeg 的显式命令：

```powershell
.\.venv\Scripts\python.exe scripts/animate.py --format gif --fps 10 --width 720 --height 432
```

为控制内存与文件体积，完整 GIF 上限为宽 720 像素、10 fps；MP4 保留请求的参数。GIF 自定义帧率会受 10 ms 帧延时量化影响，需要准确时长建议使用 10 fps；交付预览的 12 s 已实际累计验证。`--duration` 缩放整套动作时长；`--output-dir` 指定结果目录。加 `--show` 可在导出后打开 Matplotlib 交互窗口，需要桌面环境。Ubuntu 用 `.venv/bin/python` 替换解释器路径；本次尚未在 Ubuntu 或交互窗口实测。

原始 24 s 分段：0～1 s 总览；1～11 s 依次独立转动 J1、J2、J4、J5、J6；11～15 s 演示 J3 从 0.43 m 伸至 0.76 m、缩至 0.28 m 后返回；15～23 s 六关节协调；23～24 s 停留。段内采用五次插值，连接处速度和加速度为零。

圆柱底座、肩部、固定套筒、细滑杆和同心腕环只是外观，位置和方向由 P0 FK 给出。球腕各轴共点；工具坐标轴、不对称色条及放大的工具方向指示让 J6 的滚转可见。红色线表示实际工具点轨迹，不代表工作空间。

实际媒体参数、检查方法和限制见 [P1 验收记录](docs/P1_VALIDATION.md)。完整视频与原始日志留在被忽略的 `outputs/p1/`；按 Issue #2 要求，仅提交短预览和关键帧。

## P2 工作空间与复现

```powershell
cd D:\robot
.\.venv\Scripts\python.exe scripts/plot_workspace.py --include-tool --media-dir docs/media
.\.venv\Scripts\python.exe -m pytest -q
```

无需新增依赖。主研究采用 P0 的**腕中心位置** `frame_transforms(q,model)[3,:3,3]`，只采样 J1～J3，后三关节固定。每组 **24,000** 个构型，固定种子 **20261117**。对比 q3 的 **[0.20,0.45]、[0.20,0.65]、[0.20,0.90] m**，各组 J1/J2 样本和 J3 单位随机数完全配对，只收窄采样窗口，不修改 P0 限位。

![P2 腕中心三个投影](docs/media/p2_wrist_projections.png)

![P2 第三关节伸缩范围对比](docs/media/p2_extension_comparison.png)

三维图、三投影、伸缩对比和工具点对照保存到 `outputs/p2/`；指定 `--media-dir` 时将 PNG 同步复制到展示目录。`workspace_samples.npz` 保存各组原始 q 与位置，`metadata.json` 保存模型快照、单位、采样范围、种子、观测极值和 FK 抽查结果。大数据文件默认不提交。

`--samples` 和 `--seed` 调整采样；`--q3-max 0.45 0.65` 指定比较上限，程序始终加入 P0 完整范围；`--output-dir` 改输出目录。`--include-tool` 另采样腕角并计算真实工具点，前三关节与腕中心样本配对；图中单独标注，不能当成同一对象。工具对照图只放大显示中心 XY 区域。

从 [P0 几何关系](docs/MODEL.md) 可知，0.15 m 的肩偏置使腕中心无法贴近竖直轴；最小/最大伸长形成球壳状距离范围，肩部角限位截去下部的一大部分。增大 J3 上限会向外、向上扩展范围，并稍微降低最低可达高度，但不会消除肩偏置形成的轴向空缺。J1 限位与正负肩角共同影响方位覆盖，不能直接画成固定 20° 扇形缺口。

点云在关节空间均匀采样，空间点密度不均匀；有限点云不提供精确边界、体积或完整位姿空间。逐项推导、实际数据和图像检查见 [P2 验收记录](docs/P2_VALIDATION.md)。

## P3 雅可比与奇异性复现

```powershell
cd D:\robot
.\.venv\Scripts\python.exe scripts/analyze_singularity.py --media-dir docs/media
.\.venv\Scripts\python.exe -m pytest -q
```

不新增依赖。以 P0 TCP 为完整雅可比参考点，速度顺序为 `[世界线速度;世界角速度]`，R/P 列按改进 DH 的 zi/oi 分别构造。另取腕中心前三关节位置矩阵 A 和末三关节角速度矩阵 C。

采用特征长度 **L=0.55 m**（P0 伸缩区间中点），同时缩放输入 q3/L 与输出 v/L。数值秩按 `sigma > 1e-9*sigma_max`；有限差分步长分别为 **1e-6 rad / 1e-6 m**，旋转部分使用 `Rdot R^T` 的世界角速度。

| 构型 | q（角 deg，第三项 m） | rank(Abar,C,Jbar) |
|---|---|---|
| 正常 | [25,40,0.55,−35,50,20] | (3,3,6) |
| 腕部奇异 | 只将 q5 改为 0 | (3,2,5) |
| 本体奇异 | 只将 q2 改为 0 | (2,3,5) |

![P3 姿态对比](docs/media/p3_pose_comparison.png)

![P3 接近奇异的数值趋势](docs/media/p3_singularity_trends.png)

默认验证 3 个代表构型和 16 个随机正常构型，并分别将 q2/q5 从正侧 20° 逼近 1e-6°；精确零角单独验证。输出位于 `outputs/p3/`：`analysis.json` 记录构型、矩阵、阈值和 FD 误差，`singularity_data.npz` 保存差分与趋势数据，三张 PNG 展示姿态、趋势和奇异值谱。`--media-dir` 复制主要 PNG 供审查。

可用 `--length-scale`、`--rtol`、`--sweep-points`、`--random-checks`、`--seed` 和 `--output-dir` 调整实验。不同 L 会改变奇异值大小，不能混用；非零角很接近候选时可能病态，但不能仅凭角度小就声称数学上已经奇异。

腕部 q5=0 时 J4/J6 轴重合；本体 q2=0 时腕中心两个位置速度列相关。它们描述当前姿态的瞬时运动能力损失，不能等同于 P2 工作空间孔内的不可达位置，也不能由关节碰到限位直接推断。完整推导、实际奇异值、FD 结果和绘图库警告记录见 [P3 验收说明](docs/P3_VALIDATION.md)。

## P0 Python 调用

```python
from stanford_arm.model import load_model
from stanford_arm.kinematics import frame_transforms, forward_kinematics

model = load_model()
q = model.reference_q                 # (0, 0, 0.45, 0, 0, 0)
frames = frame_transforms(q, model)    # (7,4,4)，世界中的 {0}～{6}
pose = forward_kinematics(q, model)    # (4,4)，工具位姿
print(pose[:3, 3])                    # 工具点 [0, 0.15, 0.92] m
print(frames[3, :3, 3])               # 腕中心 [0, 0.15, 0.80] m
```

## 文件与验收

Python 3.12.15 下三个手算位姿、200 组独立几何核对、移动轴、刚体性质及输入边界测试通过；实测命令、数据和局限见 [P0_VALIDATION.md](docs/P0_VALIDATION.md)。

| 文件 | 用途 |
|---|---|
| `stanford_arm/config.json` | 唯一模型参数源 |
| `stanford_arm/model.py` | 读取参数、单位转换和检查 |
| `stanford_arm/kinematics.py` | 改进 DH、局部/累计变换与 FK |
| `scripts/check_fk.py` | 打印和导出 P0 位姿 |
| `stanford_arm/motion.py` | P1 分段关节命令和五次平滑插值 |
| `stanford_arm/visualization.py` | 实体几何、工具姿态、轨迹和导出 |
| `scripts/animate.py` | P1 统一运行入口 |
| `stanford_arm/workspace.py` | P2 采样、P0 位置计算和保存数据抽查 |
| `stanford_arm/workspace_plots.py` | 腕中心、伸缩与工具点绘图 |
| `scripts/plot_workspace.py` | P2 统一入口和参数记录 |
| `stanford_arm/singularity.py` | P3 几何雅可比、独立 FD、归一化和秩/SVD |
| `stanford_arm/singularity_plots.py` | 复用 P1 姿态与数值图 |
| `scripts/analyze_singularity.py` | P3 固定构型与接近奇异的实验入口 |
| `tests/test_*.py` | 运动学、模型与脚本测试 |
| `docs/MODEL.md` | 参数、坐标系与独立推导 |
| `docs/P0_VALIDATION.md` | 实际验收记录 |
| `docs/P1_VALIDATION.md` | P1 媒体与几何检查记录 |
| `docs/P2_VALIDATION.md` | P2 数据、形状解释与验收记录 |
| `docs/P3_VALIDATION.md` | P3 构型、量纲、阈值、误差与物理解释 |
| `docs/REPORT.md` | 完整中文实验报告与真实结果图 |
| `docs/DEMO_GUIDE.md` | 约 5 分钟的展示顺序、讲解与追问 |
| `docs/P4_VALIDATION.md` | 干净环境复现、媒体/提交包检查与限制 |
| `docs/media/` | GitHub 可查看的动画预览与工作空间 PNG |
| `docs/REFERENCES.md` | 引用来源和使用边界 |
| `docs/TASKS.md` | P0～P4 进度 |
| `outputs/` | 本地视频、图片、关节日志，默认不提交 |

计算模型采用理想刚体运动学，不含碰撞检查、动力学或实机标定。显示外形只用于教学辨认，不代表真实机械尺寸。“合法参考构型”仅表示关节范围合法，不能据此推断安全性或非奇异性。

使用 AI 辅助实现、验证及整理文字，提交者应按课程要求披露并能独立解释实验；不承诺查重比例。历史阶段验收文档保留当时的任务状态，以本 README、REPORT 和 P4 验收记录为最终交付索引。
