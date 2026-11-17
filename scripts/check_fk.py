"""P0 复现入口：打印工具位姿，可将全部坐标变换保存为 JSON。"""

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys

import numpy as np

# 允许直接运行脚本，无需安装本项目，也不依赖当前工作目录。
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from stanford_arm.kinematics import forward_kinematics, frame_transforms, joint_transforms
from stanford_arm.model import load_model


def main() -> None:
    parser = argparse.ArgumentParser(description="P0 Stanford Arm modified-DH forward kinematics")
    parser.add_argument("--config", type=Path, help="custom model JSON (default: bundled config)")
    parser.add_argument("--q", nargs=6, type=float, metavar=("q1", "q2", "q3", "q4", "q5", "q6"),
                        help="R joints in rad; q3 in metres. Default: three example poses")
    parser.add_argument("--output", type=Path, help="write matrices and model snapshot to JSON")
    args = parser.parse_args()
    try:
        model = load_model(args.config)
        if args.q is not None:
            examples = [("custom", args.q)]
        else:
            examples = [
                ("vertical_reference", model.reference_q),
                ("base_and_shoulder_quarter_turn", [np.pi / 2, np.pi / 2, 0.60, 0, 0, 0]),
                ("wrist_turns_tool", [0, 0, 0.40, np.pi / 2, np.pi / 2, np.pi / 2]),
            ]
        results = []
        for name, q in examples:
            frames = frame_transforms(q, model)
            tool = forward_kinematics(q, model)
            results.append({
                "name": name, "q": list(q),
                "joint_transforms": joint_transforms(q, model).tolist(),
                "frames_world": frames.tolist(),
                "T_world_tool": tool.tolist(),
                "wrist_center_m": frames[3, :3, 3].tolist(),
                "tool_position_m": tool[:3, 3].tolist(),
            })
            print(f"\n{name}; q [rad, rad, m, rad, rad, rad] = {list(q)}")
            print("T_world_tool (translation: m):")
            print(np.array2string(tool, precision=8, suppress_small=True))
            print("wrist center [m]:", np.round(frames[3, :3, 3], 8))
            print("tool position [m]:", np.round(tool[:3, 3], 8))
        if args.output is not None:
            payload = {
                "dh_convention": "modified",
                "q_units": ["rad", "rad", "m", "rad", "rad", "rad"],
                "transform_convention": "column vectors; T_parent_child maps child into parent",
                "model_internal_units": "angles: rad; lengths: m",
                "model": asdict(model), "cases": results,
            }
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(json.dumps(payload, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
            print(f"\nSaved {len(results)} case(s) to {args.output}")
    except (OSError, ValueError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
