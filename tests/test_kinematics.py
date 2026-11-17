"""用手算位姿和独立的轴角几何核对 DH 连乘，不调用第三方机器人模型。"""

import numpy as np
import pytest


def load_modules():
    # 放在函数内，使尚未实现模块时也能明确看到用例失败。
    from stanford_arm import kinematics, model

    return kinematics, model.load_model()


@pytest.mark.parametrize(
    "q, expected",
    [
        ([0, 0, 0.45, 0, 0, 0],
         [[1, 0, 0, 0], [0, 1, 0, 0.15], [0, 0, 1, 0.92], [0, 0, 0, 1]]),
        ([np.pi / 2, np.pi / 2, 0.60, 0, 0, 0],
         [[0, -1, 0, -0.15], [0, 0, 1, 0.72], [-1, 0, 0, 0.35], [0, 0, 0, 1]]),
        ([0, 0, 0.40, np.pi / 2, np.pi / 2, np.pi / 2],
         [[-1, 0, 0, 0], [0, 0, 1, 0.27], [0, 1, 0, 0.75], [0, 0, 0, 1]]),
    ],
    ids=["vertical_reference", "base_and_shoulder_quarter_turn", "wrist_turns_tool"],
)
def test_hand_calculated_tool_poses(q, expected):
    kin, robot = load_modules()
    np.testing.assert_allclose(kin.forward_kinematics(q, robot), expected, atol=1e-14, rtol=0)


def test_modified_dh_applies_fixed_twist_before_joint_motion():
    kin, _ = load_modules()
    # Rx(90) Tx(2) Rz(90) Tz(3)，与标准 DH 的次序不同。
    expected = [[0, -1, 0, 2], [0, 0, -1, -3], [1, 0, 0, 0], [0, 0, 0, 1]]
    np.testing.assert_allclose(
        kin.modified_dh(np.pi / 2, 2, np.pi / 2, 3), expected, atol=1e-14, rtol=0
    )


def rotation_z(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rotation_y(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def test_fk_matches_independent_geometry_at_200_configurations():
    kin, robot = load_modules()
    rng = np.random.default_rng(723)
    for q in rng.uniform(robot.joint_limits[:, 0], robot.joint_limits[:, 1], (200, 6)):
        q1, q2, distance, q4, q5, q6 = q
        # 独立模型：绕世界 z 的转台、绕肩部 y 的俯仰、z-y-z 球腕。
        rotation = rotation_z(q1) @ rotation_y(q2) @ rotation_z(q4) @ rotation_y(q5) @ rotation_z(q6)
        wrist = np.array([
            distance * np.cos(q1) * np.sin(q2) - 0.15 * np.sin(q1),
            distance * np.sin(q1) * np.sin(q2) + 0.15 * np.cos(q1),
            0.35 + distance * np.cos(q2),
        ])
        frames = kin.frame_transforms(q, robot)
        tool = kin.forward_kinematics(q, robot)
        np.testing.assert_allclose(tool[:3, :3], rotation, atol=1e-14, rtol=0)
        np.testing.assert_allclose(frames[3:7, :3, 3], np.tile(wrist, (4, 1)), atol=1e-14, rtol=0)
        np.testing.assert_allclose(tool[:3, 3], wrist + 0.12 * rotation[:, 2], atol=1e-14, rtol=0)


def test_prismatic_joint_moves_along_local_axis_without_rotation():
    kin, robot = load_modules()
    q = np.array([0.40, -0.70, 0.35, 0.60, -0.50, 0.20])
    frames = kin.frame_transforms(q, robot)
    start = kin.forward_kinematics(q, robot)
    q[2] += 0.20
    end = kin.forward_kinematics(q, robot)
    # 改进 DH 的第三轴为固定 Rx(+90) 之后的 z3，不能误用 z2。
    direction = [np.cos(0.40) * np.sin(-0.70), np.sin(0.40) * np.sin(-0.70), np.cos(-0.70)]
    np.testing.assert_allclose(frames[3, :3, 2], direction, atol=1e-14)
    np.testing.assert_allclose(end[:3, 3] - start[:3, 3], 0.20 * np.array(direction), atol=1e-14)
    np.testing.assert_allclose(end[:3, :3], start[:3, :3], atol=1e-14)


def test_frame_chain_and_rigid_transform_properties():
    kin, robot = load_modules()
    q = [0.4, -0.7, 0.5, 0.6, -0.5, 0.2]
    local = kin.joint_transforms(q, robot)
    frames = kin.frame_transforms(q, robot)
    assert local.shape == (6, 4, 4)
    assert frames.shape == (7, 4, 4)
    np.testing.assert_allclose(frames[0], robot.base_transform)
    for i in range(6):
        np.testing.assert_allclose(frames[i + 1], frames[i] @ local[i], atol=1e-14)
    for transform in [*local, *frames, kin.forward_kinematics(q, robot)]:
        np.testing.assert_array_equal(transform[3], [0, 0, 0, 1])
        np.testing.assert_allclose(transform[:3, :3].T @ transform[:3, :3], np.eye(3), atol=1e-14)
        assert np.linalg.det(transform[:3, :3]) == pytest.approx(1, abs=1e-14)


@pytest.mark.parametrize("index", [0, 1, 3, 4, 5])
def test_every_revolute_joint_changes_orientation(index):
    kin, robot = load_modules()
    q = np.array([0.4, -0.7, 0.5, 0.6, -0.5, 0.2])
    start = kin.forward_kinematics(q, robot)
    q[index] += 0.1
    assert not np.allclose(start[:3, :3], kin.forward_kinematics(q, robot)[:3, :3])


@pytest.mark.parametrize("side", [0, 1])
def test_inclusive_joint_limit_boundaries(side):
    kin, robot = load_modules()
    assert np.isfinite(kin.forward_kinematics(robot.joint_limits[:, side], robot)).all()


@pytest.mark.parametrize("index", range(6))
@pytest.mark.parametrize("side,delta", [(0, -1e-8), (1, 1e-8)])
def test_out_of_range_joint_rejected(index, side, delta):
    kin, robot = load_modules()
    q = np.array(robot.reference_q)
    q[index] = robot.joint_limits[index, side] + delta
    with pytest.raises(ValueError, match="limit"):
        kin.forward_kinematics(q, robot)


@pytest.mark.parametrize("q", [[], [0] * 5, [0] * 7, [[0] * 6], [0, 0, np.nan, 0, 0, 0], [0, 0, np.inf, 0, 0, 0]])
def test_malformed_joint_vector_rejected(q):
    kin, robot = load_modules()
    with pytest.raises(ValueError):
        kin.forward_kinematics(q, robot)


@pytest.mark.parametrize("values", [(np.nan, 0, 0, 0), (0, np.inf, 0, 0), (0, 0, -np.inf, 0), (0, 0, 0, np.nan)])
def test_nonfinite_dh_parameters_rejected(values):
    kin, _ = load_modules()
    with pytest.raises(ValueError):
        kin.modified_dh(*values)
