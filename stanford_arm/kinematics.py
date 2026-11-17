"""独立实现 Craig/Stanford 改进 DH 和正运动学，不依赖机器人工具箱。"""

import numpy as np

from .model import RobotModel


def modified_dh(alpha: float, a: float, theta: float, d: float) -> np.ndarray:
    """返回 ^(i-1)T_i = Rx(alpha) Tx(a) Rz(theta) Tz(d)。

    alpha=alpha_(i-1)，a=a_(i-1)，角度 rad，长度 m。
    此矩阵将 {i} 中列向量坐标变换到 {i-1}，不能与标准 DH 混用。
    """
    if not np.isfinite([alpha, a, theta, d]).all():
        raise ValueError("DH parameters must be finite")
    ca, sa = np.cos(alpha), np.sin(alpha)
    ct, st = np.cos(theta), np.sin(theta)
    return np.array([
        [ct, -st, 0, a],
        [ca * st, ca * ct, -sa, -d * sa],
        [sa * st, sa * ct, ca, d * ca],
        [0, 0, 0, 1],
    ], dtype=float)


def joint_transforms(q, model: RobotModel) -> np.ndarray:
    """六节局部变换 (6,4,4)。q 为六维向量 [rad,rad,m,rad,rad,rad]。

    限位包含端点，越界不截断。默认模型 q3 为绝对轴向距离 d3，
    不是相对参考构型的增量，也不是旋转角。
    """
    q = np.asarray(q, dtype=float)
    if q.shape != (6,) or not np.isfinite(q).all():
        raise ValueError("q must be a finite vector of shape (6,)")
    limits = model.joint_limits
    if np.any(q < limits[:, 0]) or np.any(q > limits[:, 1]):
        raise ValueError("q exceeds joint limits (R: rad, P: m)")
    transforms = []
    for value, joint in zip(q, model.joints):
        theta = joint.theta_offset + (value if joint.joint_type == "R" else 0)
        distance = joint.d_offset + (value if joint.joint_type == "P" else 0)
        transforms.append(modified_dh(joint.alpha, joint.a, theta, distance))
    return np.array(transforms)


def frame_transforms(q, model: RobotModel) -> np.ndarray:
    """返回世界坐标中的 ^W T_0 ... ^W T_6，形状 (7,4,4)。

    每个变换的前三列是坐标轴，最后一列是原点。默认球腕的
    o3=o4=o5=o6 为腕中心，工具点另由 forward_kinematics 返回。
    """
    frames = [model.base_transform]
    for local in joint_transforms(q, model):
        frames.append(frames[-1] @ local)
    return np.array(frames)


def forward_kinematics(q, model: RobotModel) -> np.ndarray:
    """返回工具坐标系在世界中的 4×4 位姿 ^W T_tool。"""
    return frame_transforms(q, model)[-1] @ model.tool_transform
