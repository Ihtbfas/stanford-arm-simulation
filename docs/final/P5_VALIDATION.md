# P5 验收记录

2026-11-18 从 GitHub main `6692380` 创建 `feat/p5-final-submission`。开始时工作区干净，保留既有本地输出。按 [Issue #11](https://github.com/Ihtbfas/stanford-arm-simulation/issues/11) 汇总 P1～P4 成果。Git 差异限于入口文档和 `docs/final/`，实验源码、配置、测试、报告和原始图未变。

## 文件与内容

| 项目 | 实测或核对结果 |
|---|---|
| PPTX | 8 页，16:9，6,035,742 B。PowerPoint 读到每页 10～30 个可编辑文本框。封面身份信息留空，标题、公式文字和版面形状可修改。实验图为独立图片对象。 |
| PDF | 8 页，960 × 540 pt，1,076,961 B，由同一份 PPTX 在 PowerPoint 2021 导出。 |
| 逐页检查 | 桌面 PowerPoint 16.0 build 20527 导出 8 张 1280 × 720 的 PNG，Poppler 又从交付 PDF 渲染全部 8 页。逐页查看正文、公式、图题、图例及页边界。用可编辑文字补足伸缩上限和样本半径，放大三种位形并列出最小奇异值。 |
| P2 | 采样来自既有结果。三组各 24,000 点，最大伸长 0.45、0.65、0.90 m 对应样本最大水平半径约 0.474、0.666、0.911 m。公式给出腕中心的几何下界 0.15 m。工具点样本可以更靠近轴线。 |
| P3 | 完整 TCP 雅可比秩为 6、5、5，有限差分最大归一化误差 1.730 × 10⁻¹⁰。采用 L = 0.55 m，缩放输入 q3 和输出线速度。本体奇异例中 J1、J2 的腕中心速度沿径向，缺少水平切向。 |

PPT 使用 ppt-master 的 SVG 到原生 DrawingML 导出，正文经 humanizer-zh 的精简表达规则校订。导出检查无阻塞项，8 条提示为各页部分原生对象未按逻辑组归组。留存独立图片对象和可编辑文字，图中实验数据保持原样。另通过 PowerPoint 渲染核验成稿。

## 视频

- 使用 P4 验证过的 P1 完整 MP4。ffprobe 读出 H.264、yuv420p、1280 × 720、20 fps、480 帧、24.000 s，文件 3,062,375 B。从 ZIP 解压后，FFmpeg 8.0.1 以 `-xerror` 完整解码退出 0，FFplay 8.0.1 播放到片尾并正常退出。
- 把成稿 PPTX 单独复制到无 MP4 的目录。PowerPoint 放映第 3 页，播放器识别 24,000 ms 的内嵌媒体，播放位置从 1,149 ms 增至 2,026 ms，状态为播放中。PPTX 内媒体、独立 MP4 与 P4 验收记录的 SHA-256 均为 `0cd497bbe9bf84b3d67b55e0bd98d91b56971d94b48d5ad8df3befa454e5faef`。
- PPTX 内的媒体、图片和封面跳转均走包内关系。PDF 以静态画面呈现动画。其他版本 PowerPoint、WPS、LibreOffice 和移动端未实测，可以直接查看 PDF 和独立 MP4。

## 离线包

从根目录 `START_HERE.md` 可打开 PPTX、PDF、独立 MP4 与原始报告。归档保留 `docs/media/` 原图及报告所用相对路径，也包含源码、依赖、测试与三个阶段的代表数据记录。完整 ZIP 放在 `outputs/final/stanford_arm_final_submission.zip`，展开件放在 `outputs/final/submit/`。逐文件哈希见包内 `SHA256SUMS.txt`，归档大小、CRC、解压读回与 SHA-256 结果见 `outputs/final/package_checks.json`。

ZIP 含 60 个文件，约 14.9 MiB。CRC 和路径检查通过，解压后 59 个内容文件与清单的 SHA-256 一致，检查了 64 个文档相对链接及 10 个原始图片文件。PowerPoint 打开解压所得 PPTX 并识别 8 页，PPTX 内不存在外部文件关系。

本阶段只整理和重新读取现有结果。P4 的 157 项测试及已知 Matplotlib 投影警告见 [P4 验收记录](../P4_VALIDATION.md)。模型为理想刚体运动学，点云为有限采样，奇异值用于归一化局部分析。
