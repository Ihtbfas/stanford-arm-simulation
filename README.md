# Stanford Arm 运动仿真与分析

机器人学课程个人作业，关节结构为 **RRPRRR**。核心模型、DH 变换和正运动学自行编写，不依赖 Robotics Toolbox，也不复制同类作业的成品代码或报告。

**当前完成 P0 正运动学和 P1 三维运动动画。** P2 工作空间、P3 雅可比与奇异性、P4 完整报告尚未实施。见 [阶段任务](docs/TASKS.md)、[P0 Issue #1](https://github.com/Ihtbfas/stanford-arm-simulation/issues/1) 和 [P1 Issue #2](https://github.com/Ihtbfas/stanford-arm-simulation/issues/2)。P1 保留已合并的 P0 参数与运动学文件原样。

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
| `tests/test_*.py` | 运动学、模型与脚本测试 |
| `docs/MODEL.md` | 参数、坐标系与独立推导 |
| `docs/P0_VALIDATION.md` | 实际验收记录 |
| `docs/P1_VALIDATION.md` | P1 媒体与几何检查记录 |
| `docs/media/` | GitHub 可查看的关键帧和短 GIF |
| `docs/REFERENCES.md` | 引用来源和使用边界 |
| `docs/TASKS.md` | P0～P4 进度 |
| `outputs/` | 本地视频、图片、关节日志，默认不提交 |

计算模型采用理想刚体运动学，不含碰撞检查、动力学或实机标定。显示外形只用于教学辨认，不代表真实机械尺寸。“合法参考构型”仅表示关节范围合法，不能据此推断安全性或非奇异性。
