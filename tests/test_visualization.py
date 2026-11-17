"""测试实际绘图 artists 的工具坐标轴和腕环，不只测试 FK 数据副本。"""

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pytest

from stanford_arm.model import load_model
from stanford_arm.kinematics import forward_kinematics, frame_transforms


def test_cylinder_caps_remain_at_the_requested_endpoints():
    from stanford_arm.visualization import cylinder_faces

    start, end = np.array([0.2, -0.1, 0.3]), np.array([-0.3, 0.6, 0.8])
    faces = cylinder_faces(start, end, 0.04)
    np.testing.assert_allclose(np.mean(faces[-2], axis=0), start, atol=1e-14)
    np.testing.assert_allclose(np.mean(faces[-1], axis=0), end, atol=1e-14)
    for cap in faces[-2:]:
        assert np.allclose(np.linalg.norm(cap - np.mean(cap, axis=0), axis=1), 0.04)


def test_zero_length_display_cylinder_is_omitted():
    from stanford_arm.visualization import cylinder_faces

    assert cylinder_faces([0, 0, 0], [0, 0, 0], 0.02) == []


def test_rendered_tool_axes_and_wrist_rings_use_p0_frames(tmp_path):
    from stanford_arm.motion import sample_demo
    from stanford_arm.visualization import RobotScene

    model = load_model()
    motion = sample_demo(model, fps=4)
    scene = RobotScene(model, motion, width=640, height=400)
    try:
        for native_time in [0, 10, 12.5, 14, 18]:
            index = int(native_time * 4)
            scene.update(index)
            frames = frame_transforms(motion.q[index], model)
            tool = forward_kinematics(motion.q[index], model)
            for axis, artist in enumerate(scene.tool_axes):
                points = np.array(artist.get_data_3d()).T
                np.testing.assert_allclose(points[0], tool[:3, 3], atol=1e-14)
                np.testing.assert_allclose(points[-1], tool[:3, 3] + scene.axis_length * tool[:3, axis], atol=1e-14)
            for ring, frame in zip(scene.wrist_rings, frames[4:7]):
                points = np.array(ring.get_data_3d()).T[:-1]
                np.testing.assert_allclose(points.mean(axis=0), frames[3, :3, 3], atol=1e-14)
                np.testing.assert_allclose((points - frames[3, :3, 3]) @ frame[:3, 2], 0, atol=1e-14)
        path = tmp_path / "frame.png"
        scene.fig.savefig(path)
        from PIL import Image
        with Image.open(path) as image:
            assert image.size == (640, 400)
        # 所有帧使用同一固定相机和各向同性物理比例。
        ranges = np.array([np.diff(scene.ax.get_xlim3d())[0], np.diff(scene.ax.get_ylim3d())[0], np.diff(scene.ax.get_zlim3d())[0]])
        np.testing.assert_allclose(scene.ax.get_box_aspect() / ranges, np.repeat(scene.ax.get_box_aspect()[0] / ranges[0], 3))
    finally:
        plt.close(scene.fig)
