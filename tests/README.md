P0 测试使用真实函数和子进程，无机器人工具箱。在仓库根目录执行 `python -m pytest -q`。

- `test_kinematics.py`：三个手算位姿、200 组独立几何核对、改进 DH 次序、移动轴行为、刚体性质、关节限位与非法输入。
- `test_model.py`：配置单位、自定义参数、跨目录加载与配置边界。
- `test_cli.py`：跨目录启动真实脚本、解析 JSON、非法输入退出码。

P1 新增：

- `test_motion.py`：关节限位、独立片段、节点速度/加速度、伸缩与 J6 运动效果。
- `test_visualization.py`：圆柱端点、实际工具轴与腕环、图像导出及等比例轴。
- `test_animation_cli.py`：真实小 GIF 逐帧解码、关节日志、非法选项与 FFmpeg 缺失时的格式选择。

P2 新增：

- `test_workspace.py`：手算位置、独立几何、配对采样、伸缩两端、尾关节不变性、工具偏置范数和数据抽查。
- `test_workspace_cli.py`：真实入口、保存后 NPZ/JSON/P0 核对、图片重新打开、展示副本一致及非法参数。

P3 新增：

- `test_singularity.py`：几何与世界角速度差分、移动列/J6、解析行列式、隔离候选秩、归一化及限位边界。
- `test_singularity_cli.py`：真实实验入口、保存矩阵/趋势数据、图片重读和非法参数。

各阶段真实环境与结果见 `docs/P0_VALIDATION.md`～`docs/P3_VALIDATION.md`。P4 尚未实施。
