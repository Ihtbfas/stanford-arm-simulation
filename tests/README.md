P0 测试使用真实函数和子进程，无机器人工具箱。在仓库根目录执行 `python -m pytest -q`。

- `test_kinematics.py`：三个手算位姿、200 组独立几何核对、改进 DH 次序、移动轴行为、刚体性质、关节限位与非法输入。
- `test_model.py`：配置单位、自定义参数、跨目录加载与配置边界。
- `test_cli.py`：跨目录启动真实脚本、解析 JSON、非法输入退出码。

雅可比及奇异性测试尚未实施。环境与实测结果见 `docs/P0_VALIDATION.md`。
