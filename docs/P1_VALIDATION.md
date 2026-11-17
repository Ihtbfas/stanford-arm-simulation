# P1：运动动画与实际验收

日期：2026-11-17。依据 [Issue #2](https://github.com/Ihtbfas/stanford-arm-simulation/issues/2)（含 P0 合并后的补充说明）、`AGENTS.md` 和 `TASKS.md` P1。

## 1. 基线与实现范围

开始时 `D:\robot` 的 tracked/untracked 工作树均干净，原有 ignored 输出未删除。fetch 后将本地 main 快进到 P0 合并提交 `e797a5a`，再创建 `feat/p1-animation`。P0 基线测试 59 项通过。

P1 新增 `motion.py`、`visualization.py` 和 `scripts/animate.py`，以及对应测试。`stanford_arm/config.json`、`model.py`、`kinematics.py` 相对 main 的差异为零；轨迹、几何位置及工具姿态只调用既有 FK，没有第二套 DH 实现。没有开发工作空间、雅可比或奇异性分析。

## 2. 原创动作设计

初始命令为 q1=−35°、q2=40°、q3=0.43 m、q4=20°、q5=35°、q6=−20°。角度在此表用 deg 方便阅读，原始计算与日志用 rad，q3 始终用 m。

| 原始时间 (s) | 动作 |
|---|---|
| 0～1 | 初始结构、TCP 与工具姿态总览 |
| 1～3 | 仅 J1 去/回，幅度 +60° |
| 3～5 | 仅 J2 去/回，幅度 +25° |
| 5～7 | 仅 J4 去/回，幅度 +80° |
| 7～9 | 仅 J5 去/回，幅度 +35° |
| 9～11 | 仅 J6 去/回，幅度 +120° |
| 11～15 | 仅 J3：0.43 → 0.76 → 0.28 → 0.43 m；节点 11、12.4、13.8、15 s |
| 15～23 | 六关节协调，节点 15、17、19、21、23 s |
| 23～24 | 返回初始构型后停留，方便循环播放 |

协调段五个节点的 `[q1,q2,q3,q4,q5,q6]` 为：

```text
[-35,  40, 0.43,  20,  35, -20]
[ 25,  65, 0.62, -45,  60,  55]
[ 70,  25, 0.75,  65, -35, 130]
[-55, -35, 0.52, 110,  50, -80]
[-35,  40, 0.43,  20,  35, -20]
```

逐段使用 `s(u)=10u³−15u⁴+6u⁵`，端点速度和加速度均为零，独立去/回片段在中点也平滑停转。插值是合法端点的凸组合，整段保持关节限位。没有定义或声称满足真实机器人的速度/加速度额定值。

## 3. 显示结构与轴线

- 底座、转台、肩横轴、固定套筒、内滑杆和工具轴用低面数圆柱表示；半径、抓手宽度和腕环半径仅为显示外形。
- 关节原点直接来自 `frame_transforms`；第三轴使用 z3，肩转轴使用 z2，符合 P0 的改进 DH 约定。
- 套筒中心线从 o2 沿 z3 延伸固定 0.20 m（P0 q3 下限），内杆从套筒内部延伸至 o3。伸缩只改变内杆长度，不改变套筒长度和工具姿态。
- 球腕 o3=o4=o5=o6，三个腕环使用同一中心，分别在垂直 z4/z5/z6 的平面内。没有为“分开画关节”而增加运动学偏置或虚构连杆。
- 工具圆柱从 o6 到真实 TCP，工具坐标轴 x/y/z 直接使用工具旋转矩阵。抓手上的不对称色条和左上角放大的工具方向指示便于看清 J6。
- 固定正交相机和按物理范围设置的等比例坐标轴，整段不自动缩放。轨迹为历史 TCP 位置，单位 m；右侧显示五个角度（deg）和 q3（m）。

## 4. 实际生成命令

Windows 11，Python 3.12.15，NumPy 2.5.5，Matplotlib 3.11.2，Pillow 12.3.0，pytest 9.2.0，系统 FFmpeg 8.0.1。

```powershell
cd D:\robot
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe scripts/animate.py --format auto --preview docs/media/p1_preview.gif --keyframe docs/media/p1_keyframe.png
```

| 实际结果 | 位置 | 参数 | 大小 |
|---|---|---|---:|
| 完整 MP4 | `outputs/p1/animation.mp4` | H.264、1280×720、20 fps、480 帧、24.000 s | 3,062,375 B（2.92 MiB） |
| 短 GIF | `docs/media/p1_preview.gif` | 720×432、10 fps、120 帧、12.000 s、循环 | 2,088,145 B（1.99 MiB） |
| 关键帧 | `docs/media/p1_keyframe.png` | 原始时间 18.00 s，1280×720 | 107,115 B |
| 初始姿态 | `outputs/p1/initial.png` | 原始时间 0，1280×720 | 本地保存 |
| 原始命令 | `outputs/p1/motion.json` | 每帧 q、时间、阶段、活动关节、工具位姿、腕中心及模型快照 | 本地保存 |

预览将同一 24 s 动作按 2 倍速播放，并标有 `2x preview`。预览时间显示 0～12 s，阶段时间按原始时间缩放。完整视频与日志按仓库规则忽略；Issue #2 指定的短 GIF 和关键帧作为例外提交到 `docs/media/`。

没有 FFmpeg 时：

```powershell
.\.venv\Scripts\python.exe scripts/animate.py --format gif --fps 10 --width 720 --height 432
```

`auto` 无 FFmpeg 时也选 GIF；显式要求 MP4 但没有 FFmpeg 时会报错并提示替代命令。为控制 Pillow 帧缓存，GIF 上限宽 720 像素、10 fps。可用 `--duration` 改变整段时长，`--output-dir` 改变输出目录。

## 5. 自动测试与数值核对

实际全套 **101 passed**，包括原有 P0 的 59 项。开发时先运行新增测试，36 项轨迹/几何用例因模块缺失失败；实现后 95 项通过。6 项导出用例先因入口/格式选择缺失失败，完成后 101 项通过。

- 检查全程限位、首尾回到同一构型，以及六段独立关节命令。
- 数值检查各段节点的速度和加速度趋于零，协调段六个关节均改变。
- J3 最大/最小伸长差 0.48 m；TCP 位移与 P0 z3 轴方向一致，姿态不变。
- J6 独立片段 TCP 位移 **0 m**，工具 z 轴不变；工具 x 轴方向差的范数 **1.73205**，说明姿态确实改变。
- 对实际绘图的工具轴 Line3D 和腕环读取数据，分别核对 TCP/旋转矩阵及共同腕中心；不是仅核对 FK 缓存副本。
- 检查圆柱端盖中心与指定端点重合，零长度圆柱可省略，保存的图像尺寸正确。
- 真实子进程导出小 GIF，逐帧解码并读取原始命令 JSON；检查非法参数和缺少 FFmpeg 时的格式选择。

完整 480 帧命令的实际范围：

| 关节 | 实际最小～最大 | P0 限位 |
|---|---|---|
| J1 | −55°～70° | −170°～170° |
| J2 | −35°～65° | −100°～100° |
| J3 | 0.28～0.76 m | 0.20～0.90 m |
| J4 | −45°～110° | −180°～180° |
| J5 | −35°～70° | −120°～120° |
| J6 | −80°～130° | −180°～180° |

重新读取 `motion.json` 的全部关节命令调用 P0 FK，所得工具矩阵与导出的矩阵逐项相等，最大差 **0**。

## 6. 媒体打开与目视检查

实际执行：

```powershell
ffprobe -v error -select_streams v:0 -show_entries stream=codec_name,width,height,r_frame_rate,nb_frames,duration -show_entries format=duration,size -of json outputs/p1/animation.mp4
ffmpeg -v error -i outputs/p1/animation.mp4 -f null -
```

ffprobe 的实际参数见上表；FFmpeg 完整解码 480 帧返回 0，没有错误。Pillow 重新打开 GIF，逐帧 load 全部 120 帧，累计帧延时 **12,000 ms**，loop=0；两张交付 PNG 也已重新打开验证。

从真正的 MP4 解码帧 0、40、80、120、160、200、248、276、340、380、420、460 生成 12 帧检查图（留在 `outputs/p1/decoded_contact.png`）。已目视检查初始姿态、五个独立转动峰值、J3 的 0.76/0.28 m 极值、三个协调节点和末尾；另打开 GIF 的 J6 与伸缩帧检查。

图中底座稳定、肩部与套筒相连、杆端跟随腕中心，伸缩方向没有翻转；三个腕环始终共中心，工具轴与抓手姿态一起改变。J6 片段工具位置保持，左上角 x/y 指示明显转动。没有发现结构断开、相机跳变或帧损坏。

## 7. 局限与资料边界

显示几何面向仓库随附的 P0 教学配置，不是精细 CAD 或任意拓扑的通用渲染器。尺寸及限位仍为 P0 教学假设，没有碰撞、动力学、实机速度约束或制造意义。腕部环会视觉交叠，这是共点球腕的表示；可通过方向指示辨别滚转。

本次实测 Windows 离线导出，未在 Ubuntu 或桌面交互窗口实测。低帧率短 GIF 用于审查，课堂连续播放优先使用 MP4。P2～P4 尚未实施。

GIF 帧延时只能以 10 ms 为单位编码。自定义帧率可能使实际时长与日志中的名义时长略有不同：独立审阅用 6 fps 的六帧样例实际解码为 0.96 s，而不是 1 s。该非默认选项的小项暂不增加复杂的变帧时长编码；需要准确 GIF 时间时使用 1、2、4、5 或 10 fps。交付的 10 fps/12 s 预览不受影响，已逐帧累计验证。MP4 也不受这个 GIF 限制影响。

## 8. 独立审阅

独立审阅者检查了源码、全部测试、P0 核心文件的零差异以及 MP4 解码检查图，并重新运行全套测试（101 passed）。没有 Critical/Important 问题，结论为可提交 PR。唯一 Minor 为上面已说明的自定义 GIF 帧率时间量化，本次保留为已知限制。

审阅未判断 P2～P4、任意自定义模型渲染、硬件速度、动力学、碰撞、制造几何、Ubuntu 或桌面交互播放。这些均属于本次范围之外或已明确未验证的内容，没有据此宣称完成。

只查阅 Matplotlib 官方 [FFMpegWriter](https://matplotlib.org/stable/api/_as_gen/matplotlib.animation.FFMpegWriter.html)、[PillowWriter](https://matplotlib.org/stable/api/_as_gen/matplotlib.animation.PillowWriter.html) 和 [Poly3DCollection](https://matplotlib.org/stable/api/_as_gen/mpl_toolkits.mplot3d.art3d.Poly3DCollection.html) API 用法；轨迹、几何组织和动画代码在本项目内编写，没有使用现成 Stanford Arm 仿真工程。
