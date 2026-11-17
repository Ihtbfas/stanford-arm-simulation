"""P1 统一入口：课堂动画、可选短预览、关键帧和原始关节命令。"""

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


def main():
    parser = argparse.ArgumentParser(description="P1 Stanford Arm motion animation (P0 kinematics unchanged)")
    parser.add_argument("--format", choices=("auto", "mp4", "gif"), default="auto")
    parser.add_argument("--fps", type=int, default=20)
    parser.add_argument("--duration", type=float, default=24.0, help="seconds; scales the same complete motion")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--output-dir", type=Path, default=Path("outputs/p1"))
    parser.add_argument("--preview", type=Path, help="optional 12 s, 10 fps, 720x432 GIF of the same motion at 2x speed")
    parser.add_argument("--keyframe", type=Path, help="optional PNG at native time 18 s")
    parser.add_argument("--show", action="store_true", help="play interactively after export")
    args = parser.parse_args()
    if args.width < 320 or args.height < 240 or args.width % 2 or args.height % 2:
        parser.error("width/height must be even integers, at least 320x240")
    import matplotlib
    if not args.show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from stanford_arm.model import load_model
    from stanford_arm.motion import sample_demo
    from stanford_arm.visualization import RobotScene, choose_format, export_animation

    scenes = []
    try:
        model = load_model()
        selected = choose_format(args.format)
        fps, width, height = args.fps, args.width, args.height
        # Pillow 保留帧在内存中；GIF 默认限制尺寸/帧率，避免生成巨大文件。
        if selected == "gif":
            if fps <= 0:
                parser.error("fps must be positive")
            fps = min(fps, 10)
            width = min(width, 720)
            height = max(240, round(args.height * width / args.width / 2) * 2)
        motion = sample_demo(model, fps=fps, duration=args.duration)
        scene = RobotScene(model, motion, width=width, height=height)
        scenes.append(scene)
        args.output_dir.mkdir(parents=True, exist_ok=True)
        scene.fig.savefig(args.output_dir / "initial.png", dpi=100)
        if args.keyframe:
            args.keyframe.parent.mkdir(parents=True, exist_ok=True)
            index = min(len(motion.q) - 1, round(len(motion.q) * 18 / 24))
            scene.update(index)
            scene.fig.savefig(args.keyframe, dpi=100)
        payload = {
            "q_units": ["rad", "rad", "m", "rad", "rad", "rad"],
            "fps": motion.fps, "duration_s": motion.duration, "width": width, "height": height,
            "native_duration_s": 24.0, "model": asdict(model),
            "time_s": motion.times.tolist(), "q": motion.q.tolist(), "phases": motion.phases,
            "active_joint_indices": motion.active, "tool_poses": scene.tools.tolist(),
            "wrist_centers_m": scene.frames[:, 3, :3, 3].tolist(),
        }
        (args.output_dir / "motion.json").write_text(json.dumps(payload, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        path = args.output_dir / f"animation.{selected}"
        export_animation(scene, path)
        print(f"Saved {path} ({len(motion.q)} frames, {motion.duration:g} s, {motion.fps} fps)", flush=True)
        if args.preview:
            preview_motion = sample_demo(model, fps=10, duration=12)
            preview = RobotScene(model, preview_motion, width=720, height=432)
            scenes.append(preview)
            preview.fig.text(0.975, 0.025, "2x preview", ha="right", fontsize=6, color="#677b88")
            export_animation(preview, args.preview)
            print(f"Saved short preview {args.preview} ({args.preview.stat().st_size / 1024**2:.2f} MiB)", flush=True)
        if args.show:
            from matplotlib.animation import FuncAnimation
            movie = FuncAnimation(scene.fig, scene.update, frames=len(motion.q), interval=1000 / motion.fps,
                                  blit=False, cache_frame_data=False)
            plt.show()
    except (OSError, ValueError, RuntimeError) as error:
        parser.error(str(error))
    finally:
        for scene in scenes:
            plt.close(scene.fig)


if __name__ == "__main__":
    main()
