"""检查原创分段运动的限位、独立性与平滑性，并复用 P0 核对运动效果。"""

import numpy as np
import pytest

from stanford_arm.model import load_model
from stanford_arm.kinematics import forward_kinematics, frame_transforms


def test_demo_stays_in_limits_and_returns_to_start():
    from stanford_arm.motion import sample_demo

    model = load_model()
    motion = sample_demo(model)
    assert motion.q.shape == (480, 6)
    assert motion.times.shape == (480,)
    assert np.isfinite(motion.q).all()
    assert np.all(motion.q >= model.joint_limits[:, 0])
    assert np.all(motion.q <= model.joint_limits[:, 1])
    np.testing.assert_allclose(motion.q[-1], motion.q[0], atol=1e-14)
    assert len(motion.phases) == len(motion.active) == len(motion.times)


@pytest.mark.parametrize("time,index", [(2, 0), (4, 1), (6, 3), (8, 4), (10, 5), (12.4, 2)])
def test_isolated_stage_only_changes_one_joint(time, index):
    from stanford_arm.motion import demo_state

    start, _, _ = demo_state(0)
    q, phase, active = demo_state(time)
    assert active == (index,)
    changed = np.flatnonzero(np.abs(q - start) > 1e-10)
    np.testing.assert_array_equal(changed, [index])
    assert phase


@pytest.mark.parametrize("knot", [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12.4, 13.8, 15, 17, 19, 21, 23])
def test_segment_joins_have_zero_speed_and_acceleration(knot):
    from stanford_arm.motion import demo_state

    h = 1e-4
    before = demo_state(knot - h)[0]
    at = demo_state(knot)[0]
    after = demo_state(knot + h)[0]
    assert np.max(np.abs(after - before) / (2 * h)) < 1e-3
    assert np.max(np.abs(after - 2 * at + before) / h**2) < 0.05


def test_coordination_changes_all_six_joints():
    from stanford_arm.motion import demo_state

    first = demo_state(15)[0]
    q, _, active = demo_state(16)
    assert active == tuple(range(6))
    assert np.all(np.abs(q - first) > 0.01)


def test_extension_follows_p0_axis_and_wrist_center():
    from stanford_arm.motion import demo_state

    model = load_model()
    low = demo_state(13.8)[0]
    high = demo_state(12.4)[0]
    assert low[2] == pytest.approx(0.28)
    assert high[2] == pytest.approx(0.76)
    frames = frame_transforms(low, model)
    low_tool = forward_kinematics(low, model)
    high_tool = forward_kinematics(high, model)
    np.testing.assert_allclose(high_tool[:3, 3] - low_tool[:3, 3], 0.48 * frames[3, :3, 2], atol=1e-14)
    np.testing.assert_allclose(low_tool[:3, :3], high_tool[:3, :3], atol=1e-14)


def test_j6_moves_orientation_and_keeps_tool_position():
    from stanford_arm.motion import demo_state

    model = load_model()
    first = forward_kinematics(demo_state(9)[0], model)
    turned = forward_kinematics(demo_state(10)[0], model)
    np.testing.assert_allclose(first[:3, 3], turned[:3, 3], atol=1e-14)
    np.testing.assert_allclose(first[:3, 2], turned[:3, 2], atol=1e-14)
    assert np.linalg.norm(first[:3, 0] - turned[:3, 0]) > 1


@pytest.mark.parametrize("fps,duration", [(0, 24), (-1, 24), (20, 0), (20, float('nan')), (20, -1)])
def test_invalid_sampling_arguments_rejected(fps, duration):
    from stanford_arm.motion import sample_demo

    with pytest.raises(ValueError):
        sample_demo(load_model(), fps=fps, duration=duration)
