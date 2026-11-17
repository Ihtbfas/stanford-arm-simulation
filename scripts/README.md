`check_fk.py` 为 P0 入口。在仓库根目录执行 `python scripts/check_fk.py --output outputs/p0_fk.json`，打印三个构型的工具位姿并导出全部坐标变换。

`--q` 接收六个值，单位为 rad、rad、m、rad、rad、rad；`--config` 可指定配置文件。

P1 入口 `animate.py`：`python scripts/animate.py --format auto --preview docs/media/p1_preview.gif --keyframe docs/media/p1_keyframe.png`。系统 FFmpeg 可用时导出 MP4，否则自动 GIF；详见根目录 README。工作空间和奇异性脚本尚未实现。
