# Stanford Arm 运动仿真与分析

机器人学课程个人作业，关节结构为 **RRPRRR**。核心模型、DH 变换和正运动学自行编写，不依赖 Robotics Toolbox，也不复制同类作业的成品代码或报告。

**当前仅完成 P0：模型与正运动学。** P1 动画、P2 工作空间、P3 雅可比与奇异性、P4 完整报告尚未实施。见 [阶段任务](docs/TASKS.md) 和 [Issue #1](https://github.com/Ihtbfas/stanford-arm-simulation/issues/1)。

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

需要 Python **3.12**。P0 只依赖 NumPy，测试使用 pytest；不需要 SciPy、Matplotlib 或 FFmpeg。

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

## Python 调用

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
| `tests/test_*.py` | 运动学、模型与脚本测试 |
| `docs/MODEL.md` | 参数、坐标系与独立推导 |
| `docs/P0_VALIDATION.md` | 实际验收记录 |
| `docs/REFERENCES.md` | 引用来源和使用边界 |
| `docs/TASKS.md` | P0～P4 进度 |
| `outputs/` | 本地 JSON 结果，默认不提交 |

本阶段是理想刚体运动学，不含碰撞检查、机械外形、动力学或实机标定。“合法参考构型”仅表示关节范围合法，不能据此推断安全性或非奇异性。
