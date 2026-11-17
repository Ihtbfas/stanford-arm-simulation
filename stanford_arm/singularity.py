"""P3 改进 DH 几何雅可比、独立 FK 差分和明确量纲的 SVD 指标。"""

import numpy as np

from .kinematics import forward_kinematics, frame_transforms
from .model import RobotModel


def _pose_at(q, model, point):
    if point=="tool":
        return forward_kinematics(q,model)
    if point=="wrist":
        frames=frame_transforms(q,model)
        pose=frames[6].copy()
        pose[:3,3]=frames[3,:3,3]
        return pose
    raise ValueError("point must be tool or wrist")


def geometric_jacobian(q, model: RobotModel, point: str = "tool") -> np.ndarray:
    """世界表达的 [参考点线速度;角速度] = J qdot，形状 (6,6)。

    改进 DH 的关节 i 轴为 zi，oi 在该轴线上（数组 i+1）。
    point='wrist' 仅移动速度参考点到腕中心，姿态仍取第 6 帧。
    默认 point='tool' 与 P0 TCP 位姿完全一致。
    """
    frames=frame_transforms(q,model)  # 复用 P0 输入/限位检查。
    p=_pose_at(q,model,point)[:3,3]
    J=np.zeros((6,6))
    for i,joint in enumerate(model.joints):
        axis=frames[i+1,:3,2]
        origin=frames[i+1,:3,3]
        if joint.joint_type=="R":
            J[:3,i]=np.cross(axis,p-origin)
            J[3:,i]=axis
        else:
            J[:3,i]=axis
            # 移动关节不引起角速度，下半列保持零。
    return J


def finite_difference_jacobian(q, model: RobotModel, point: str = "tool",
                               h_rotation: float = 1e-6, h_prismatic: float = 1e-6) -> np.ndarray:
    """仅调用 P0 FK 的中心差分；步长分别以 rad 和 m 给出。

    Rdot R^T 为世界角速度的反对称矩阵；R^T Rdot 则是工具表达，不能混用。
    只在两侧扰动均合法时计算，不默默裁剪到限位或换成单边差分。
    """
    if not np.isfinite([h_rotation,h_prismatic]).all() or min(h_rotation,h_prismatic)<=0:
        raise ValueError("finite difference steps must be finite and positive")
    q=np.asarray(q,dtype=float)
    pose=_pose_at(q,model,point)
    R=pose[:3,:3]
    J=np.zeros((6,6))
    limits=model.joint_limits
    for i,joint in enumerate(model.joints):
        step=h_prismatic if joint.joint_type=="P" else h_rotation
        if q[i]-step<limits[i,0] or q[i]+step>limits[i,1]:
            raise ValueError("central difference requires margin from joint limits")
        plus,minus=q.copy(),q.copy()
        plus[i]+=step; minus[i]-=step
        Tp,Tm=_pose_at(plus,model,point),_pose_at(minus,model,point)
        J[:3,i]=(Tp[:3,3]-Tm[:3,3])/(2*step)
        Rdot=(Tp[:3,:3]-Tm[:3,:3])/(2*step)
        omega=Rdot@R.T
        omega=0.5*(omega-omega.T)
        J[3:,i]=[omega[2,1],omega[0,2],omega[1,0]]
    return J


def normalize_jacobian(J, length_scale: float) -> np.ndarray:
    """Jbar=diag(I/L,I) J diag(1,1,L,1,1,1)。

    输入坐标 x=[q1,q2,q3/L,q4,q5,q6]；输出 [v/L;omega]。
    同时缩放移动关节输入，不能只除线速度行而忽略 R/P 混合列。
    """
    if not np.isfinite(length_scale) or length_scale<=0:
        raise ValueError("length_scale must be finite and positive [m]")
    J=np.asarray(J,dtype=float)
    if J.shape!=(6,6) or not np.isfinite(J).all():
        raise ValueError("J must be a finite (6,6) matrix")
    result=J.copy()
    result[:3,:]/=length_scale
    result[:,2]*=length_scale
    return result


def normalized_blocks(q, model: RobotModel, length_scale: float) -> dict[str,np.ndarray]:
    """本体 Abar、腕角速度 C、完整 TCP Jbar；三者均无长度量纲。"""
    tool=geometric_jacobian(q,model,"tool")
    wrist=geometric_jacobian(q,model,"wrist")
    full=normalize_jacobian(tool,length_scale)
    arm=wrist[:3,:3].copy()/length_scale
    arm[:,2]*=length_scale
    return {"arm_position":arm,"wrist_rotation":tool[3:,3:].copy(),"tcp":full}


def matrix_metrics(matrix, rtol: float = 1e-9) -> dict:
    """数值秩按 sigma>rtol*sigma_max；零矩阵的比值定义为 0。

    阈值只是可复现的数值判据，不把低于阈值的非零角度声称为数学奇异。
    """
    if not np.isfinite(rtol) or not 0<rtol<1:
        raise ValueError("rtol must be finite and within (0,1)")
    matrix=np.asarray(matrix,dtype=float)
    if matrix.ndim!=2 or min(matrix.shape)==0 or not np.isfinite(matrix).all():
        raise ValueError("matrix must be a finite nonempty 2D array")
    values=np.linalg.svd(matrix,compute_uv=False)
    tolerance=float(rtol*values[0])
    return {"singular_values":values.tolist(),"rank":int(np.count_nonzero(values>tolerance)),
            "tolerance":tolerance,"sigma_min":float(values[-1]),
            "ratio":float(values[-1]/values[0]) if values[0]>0 else 0.0}
