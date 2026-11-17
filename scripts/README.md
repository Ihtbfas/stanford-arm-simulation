`check_fk.py` 为 P0 入口。在仓库根目录执行 `python scripts/check_fk.py --output outputs/p0_fk.json`，打印三个构型的工具位姿并导出全部坐标变换。

`--q` 接收六个值，单位为 rad、rad、m、rad、rad、rad；`--config` 可指定配置文件。

P1 入口 `animate.py`：`python scripts/animate.py --format auto --preview docs/media/p1_preview.gif --keyframe docs/media/p1_keyframe.png`。系统 FFmpeg 可用时导出 MP4，否则自动 GIF；详见根目录 README。

P2 入口 `plot_workspace.py`：`python scripts/plot_workspace.py --include-tool --media-dir docs/media`，默认生成四组数据、四张 PNG 和元信息。可设置 `--samples`、`--seed`、`--q3-max` 及 `--output-dir`；机器人参数仍从 P0 读取。

P3 入口 `analyze_singularity.py`：`python scripts/analyze_singularity.py --media-dir docs/media`，生成三种构型的矩阵/SVD、19 构型的差分核验、两条逼近曲线及三张主图。详细参数见根目录 README 和 `docs/P3_VALIDATION.md`。
