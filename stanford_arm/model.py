"""从唯一配置源读取 RRPRRR 模型；函数内部统一使用 rad 和 m。"""

from dataclasses import dataclass
import json
from pathlib import Path

import numpy as np


DEFAULT_CONFIG = Path(__file__).with_name("config.json")


@dataclass(frozen=True)
class Joint:
    name: str
    joint_type: str
    alpha: float  # 改进 DH 的 alpha_(i-1)
    a: float      # 改进 DH 的 a_(i-1)
    theta_offset: float
    d_offset: float
    limits: tuple[float, float]
    reference: float


@dataclass(frozen=True)
class RobotModel:
    name: str
    joints: tuple[Joint, ...]
    base_height: float
    tool_length: float

    @property
    def joint_limits(self) -> np.ndarray:
        """每行 [下限, 上限]；R 用 rad，P 用 m。"""
        return np.array([joint.limits for joint in self.joints])

    @property
    def reference_q(self) -> tuple[float, ...]:
        return tuple(joint.reference for joint in self.joints)

    @property
    def base_transform(self) -> np.ndarray:
        """世界 {W} 到 DH 基座 {0} 的位姿，只有固定高度。"""
        transform = np.eye(4)
        transform[2, 3] = self.base_height
        return transform

    @property
    def tool_transform(self) -> np.ndarray:
        """工具坐标系相对 {6} 沿 z6 平移，无额外旋转。"""
        transform = np.eye(4)
        transform[2, 3] = self.tool_length
        return transform


def load_model(path: str | Path | None = None) -> RobotModel:
    """读取教学模型。配置中的角度用 deg；只在这里换算一次。

    路径默认相对本模块，与运行目录无关。非法约定、单位或数值抛出
    ValueError；文件不存在、JSON 语法错误由标准库报告。
    """
    with Path(path if path is not None else DEFAULT_CONFIG).open(encoding="utf-8") as stream:
        data = json.load(stream)
    try:
        if data["dh_convention"] != "modified":
            raise ValueError("only modified DH is supported")
        rows = data["joints"]
        if len(rows) != 6:
            raise ValueError("exactly six joints are required")
        joints = []
        for row, expected_type in zip(rows, "RRPRRR"):
            if row["type"] != expected_type:
                raise ValueError("joint types must be RRPRRR")
            expected_unit = "deg" if expected_type == "R" else "m"
            if row["unit"] != expected_unit:
                raise ValueError(f"{row['name']}: expected unit {expected_unit}")
            limits = np.asarray(row["limits"], dtype=float)
            if limits.shape != (2,) or not np.isfinite(limits).all() or limits[0] >= limits[1]:
                raise ValueError("limits must be finite and strictly increasing")
            scale = np.pi / 180 if expected_type == "R" else 1.0
            joint = Joint(
                name=str(row["name"]), joint_type=expected_type,
                alpha=float(np.deg2rad(row["alpha_prev_deg"])), a=float(row["a_prev_m"]),
                theta_offset=float(np.deg2rad(row["theta_offset_deg"])),
                d_offset=float(row["d_offset_m"]),
                limits=(float(limits[0] * scale), float(limits[1] * scale)),
                reference=float(row["reference"]) * scale,
            )
            if not np.isfinite([joint.alpha, joint.a, joint.theta_offset, joint.d_offset, joint.reference]).all():
                raise ValueError("joint parameters must be finite")
            if not joint.limits[0] <= joint.reference <= joint.limits[1]:
                raise ValueError("reference must be within joint limits")
            joints.append(joint)
        # 当前把 frame3 原点作为腕中心。保留讲义中后三节零平移的
        # 球腕拓扑；工具长度只用外部 tool_length_m 设置，避免错标腕中心。
        if any(joint.a != 0 or joint.d_offset != 0 for joint in joints[3:]):
            raise ValueError("wrist joints 4-6 require zero a and d offsets; use tool_length_m for tool offset")
        base_height = float(data["base_height_m"])
        tool_length = float(data["tool_length_m"])
        if not np.isfinite([base_height, tool_length]).all() or min(base_height, tool_length) < 0:
            raise ValueError("base height and tool length must be finite and nonnegative")
        return RobotModel(str(data["name"]), tuple(joints), base_height, tool_length)
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError(f"invalid model configuration: {error}") from error
