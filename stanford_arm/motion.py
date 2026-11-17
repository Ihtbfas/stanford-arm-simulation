"""P1 原创课堂演示命令。只插值关节，不包含新的运动学实现。"""

from dataclasses import dataclass

import numpy as np

from .model import RobotModel


NATIVE_DURATION = 24.0


@dataclass
class DemoMotion:
    times: np.ndarray
    q: np.ndarray
    phases: tuple[str, ...]
    active: tuple[tuple[int, ...], ...]
    fps: int
    duration: float


def _pose(angles_deg, distance):
    """五个角转换为 rad，第三关节始终保留 m。"""
    a = np.deg2rad(angles_deg)
    return np.array([a[0], a[1], distance, a[2], a[3], a[4]])


def _blend(u):
    # 五次 smoothstep：端点位置固定，速度与加速度均为零。
    return u**3 * (10 + u * (-15 + 6 * u))


def demo_state(native_time: float) -> tuple[np.ndarray, str, tuple[int, ...]]:
    """原始 24 s 时间轴上的 (q, 阶段, 活动关节下标)。"""
    if not np.isfinite(native_time) or not 0 <= native_time <= NATIVE_DURATION:
        raise ValueError("native time must be finite and within [0, 24]")
    home = _pose([-35, 40, 20, 35, -20], 0.43)
    if native_time < 1:
        return home, "Overview", ()
    # 依次独立演示五个 R 关节；每段去/回各 1 s。
    for start, index, amplitude_deg in [(1, 0, 60), (3, 1, 25), (5, 3, 80), (7, 4, 35), (9, 5, 120)]:
        if start <= native_time < start + 2:
            u = native_time - start
            envelope = _blend(u) if u <= 1 else 1 - _blend(u - 1)
            q = home.copy()
            q[index] += np.deg2rad(amplitude_deg) * envelope
            return q, f"Isolated J{index + 1}", (index,)
    if native_time < 15:
        times = [11, 12.4, 13.8, 15]
        distances = [0.43, 0.76, 0.28, 0.43]
        for i in range(3):
            if native_time <= times[i + 1]:
                u = (native_time - times[i]) / (times[i + 1] - times[i])
                q = home.copy()
                q[2] = distances[i] + _blend(u) * (distances[i + 1] - distances[i])
                return q, "J3 extension", (2,)
    if native_time < 23:
        waypoints = [
            home,
            _pose([25, 65, -45, 60, 55], 0.62),
            _pose([70, 25, 65, -35, 130], 0.75),
            _pose([-55, -35, 110, 50, -80], 0.52),
            home,
        ]
        i = min(int((native_time - 15) // 2), 3)
        u = (native_time - (15 + 2 * i)) / 2
        q = waypoints[i] + _blend(u) * (waypoints[i + 1] - waypoints[i])
        return q, "Coordinated", tuple(range(6))
    return home, "Hold / reset", ()


def sample_demo(model: RobotModel, fps: int = 20, duration: float = 24.0) -> DemoMotion:
    """均匀采样同一段动作；duration 改变播放速度，不改变关节路径。

    不重复闭环终点，视频帧数为 round(fps*duration)，实际时长为帧数/fps。
    """
    if not isinstance(fps, int) or isinstance(fps, bool) or fps <= 0:
        raise ValueError("fps must be a positive integer")
    if not np.isfinite(duration) or duration <= 0 or round(fps * duration) < 2:
        raise ValueError("duration must be finite, positive and contain at least two frames")
    count = round(fps * duration)
    actual_duration = count / fps
    times = np.arange(count) / fps
    states = [demo_state(time * NATIVE_DURATION / actual_duration) for time in times]
    q = np.array([state[0] for state in states])
    limits = model.joint_limits
    if not np.isfinite(q).all() or np.any(q < limits[:, 0]) or np.any(q > limits[:, 1]):
        raise ValueError("demo commands exceed the supplied model joint limits")
    return DemoMotion(times, q, tuple(s[1] for s in states), tuple(s[2] for s in states), fps, actual_duration)
