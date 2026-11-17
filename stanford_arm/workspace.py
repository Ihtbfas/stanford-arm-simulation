"""P2 关节空间随机采样。位置只由既有 P0 FK 计算，不另写 DH。"""

from dataclasses import dataclass

import numpy as np

from .kinematics import forward_kinematics, frame_transforms
from .model import RobotModel


@dataclass
class WorkspaceSample:
    q: np.ndarray
    points: np.ndarray
    target: str
    seed: int
    q3_max: float


def positions(q, model: RobotModel, target: str = "wrist") -> np.ndarray:
    """输入 (N,6) 关节值，返回世界坐标中的 (N,3) 位置 [m]。

    wrist: 第 3 帧原点；tool: 含固定工具偏置的工具原点。
    每行经过 P0 的形状、有限值与原模型限位检查。
    """
    if target not in ("wrist", "tool"):
        raise ValueError("target must be wrist or tool")
    q = np.asarray(q, dtype=float)
    if q.ndim != 2 or q.shape[1] != 6 or len(q) == 0:
        raise ValueError("q must have nonempty shape (N,6)")
    if target == "wrist":
        return np.array([frame_transforms(row, model)[3, :3, 3] for row in q])
    return np.array([forward_kinematics(row, model)[:3, 3] for row in q])


def sample_workspace(model: RobotModel, count: int = 24000, seed: int = 20261117,
                     q3_max: float | None = None, target: str = "wrist") -> WorkspaceSample:
    """均匀采样关节值，不声称在笛卡尔空间均匀。

    相同 count/seed 保持前三关节的单位随机数完全相同，便于伸缩对比。
    wrist 固定后三关节；tool 另外抽取后三关节，保持前三关节配对。
    q3_max 仅收窄采样范围，不修改模型。允许等于下限的固定长度实验。
    """
    if not isinstance(count, (int, np.integer)) or isinstance(count, bool) or count <= 0:
        raise ValueError("count must be a positive integer")
    if not isinstance(seed, (int, np.integer)) or isinstance(seed, bool) or seed < 0:
        raise ValueError("seed must be a nonnegative integer")
    if target not in ("wrist", "tool"):
        raise ValueError("target must be wrist or tool")
    limits = model.joint_limits
    upper = limits[2, 1] if q3_max is None else float(q3_max)
    if not np.isfinite(upper) or not limits[2, 0] <= upper <= limits[2, 1]:
        raise ValueError("q3_max must lie within the P0 prismatic limits [m]")
    limits[2, 1] = upper
    rng = np.random.default_rng(seed)
    arm_unit = rng.random((count, 3))
    q = np.tile(model.reference_q, (count, 1))
    q[:, :3] = limits[:3, 0] + arm_unit * (limits[:3, 1] - limits[:3, 0])
    if target == "tool":
        q[:, 3:] = limits[3:, 0] + rng.random((count, 3)) * (limits[3:, 1] - limits[3:, 0])
    return WorkspaceSample(q, positions(q, model, target), target, int(seed), float(upper))


def audit_sample(sample: WorkspaceSample, model: RobotModel, checks: int = 64) -> dict:
    """全量检查形状/有限值/限位，再用固定子集重新调用 P0 FK。

    可对重新载入的 NPZ 数组使用，检测保存后点与构型错配等问题。
    这是抽查，不代表对所有未重算点逐一验证。
    """
    q, points = np.asarray(sample.q), np.asarray(sample.points)
    if q.ndim != 2 or q.shape[1] != 6 or len(q) == 0 or points.shape != (len(q), 3):
        raise ValueError("invalid sample array shapes")
    if not np.isfinite(q).all() or not np.isfinite(points).all():
        raise ValueError("sample arrays must be finite")
    limits = model.joint_limits
    if np.any(q < limits[:, 0]) or np.any(q > limits[:, 1]) or np.any(q[:, 2] > sample.q3_max):
        raise ValueError("sample exceeds joint limits")
    if not isinstance(checks, int) or checks <= 0:
        raise ValueError("checks must be a positive integer")
    count = min(checks, len(q))
    indices = np.random.default_rng(73).choice(len(q), count, replace=False)
    recomputed = positions(q[indices], model, sample.target)
    error = float(np.max(np.abs(recomputed - points[indices])))
    if error > 1e-12:
        raise ValueError(f"saved positions disagree with P0 FK: {error:g} m")
    return {"checked": count, "subset_seed": 73, "max_fk_error_m": error}
