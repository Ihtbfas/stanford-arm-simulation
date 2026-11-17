"""P2 对照手算/几何关系和 P0，并检查比较实验确实只改变 q3 范围。"""

from dataclasses import replace

import numpy as np
import pytest

from stanford_arm.kinematics import frame_transforms, forward_kinematics
from stanford_arm.model import load_model


@pytest.mark.parametrize("q,expected", [
    ([0,0,0.2,0,0,0], [0,0.15,0.55]),
    ([0,0,0.9,0,0,0], [0,0.15,1.25]),
    ([np.pi/2,np.pi/2,0.9,0,0,0], [-0.15,0.9,0.35]),
    ([0,-np.pi/2,0.2,0,0,0], [-0.2,0.15,0.35]),
])
def test_hand_calculated_wrist_positions(q, expected):
    from stanford_arm.workspace import positions

    np.testing.assert_allclose(positions([q], load_model(), "wrist")[0], expected, atol=1e-14)


def test_reproducible_sampling_and_independent_geometry():
    from stanford_arm.workspace import sample_workspace

    model = load_model()
    sample = sample_workspace(model, count=128, seed=723)
    again = sample_workspace(model, count=128, seed=723)
    np.testing.assert_array_equal(sample.q, again.q)
    np.testing.assert_array_equal(sample.points, again.points)
    assert sample.points.shape == (128,3)
    assert np.isfinite(sample.points).all()
    assert np.all(sample.q >= model.joint_limits[:,0])
    assert np.all(sample.q <= model.joint_limits[:,1])
    np.testing.assert_array_equal(sample.q[:,3:], np.tile(model.reference_q[3:], (128,1)))
    q1,q2,d = sample.q[:,:3].T
    expected = np.column_stack([
        d*np.cos(q1)*np.sin(q2)-0.15*np.sin(q1),
        d*np.sin(q1)*np.sin(q2)+0.15*np.cos(q1),
        0.35+d*np.cos(q2),
    ])
    np.testing.assert_allclose(sample.points, expected, atol=1e-14)
    # 独立必要关系：肩偏置导致水平轴线外的空缺；球心取 (0,0,h)。
    assert np.all(np.linalg.norm(sample.points[:,:2],axis=1) >= 0.15-1e-14)
    np.testing.assert_allclose(np.linalg.norm(sample.points-[0,0,0.35],axis=1)**2, 0.15**2+d**2, atol=1e-14)


def test_extension_comparison_preserves_angles_and_random_fractions():
    from stanford_arm.workspace import sample_workspace

    model = load_model()
    small = sample_workspace(model, count=80, seed=42, q3_max=0.45)
    large = sample_workspace(model, count=80, seed=42, q3_max=0.9)
    np.testing.assert_array_equal(small.q[:,:2], large.q[:,:2])
    np.testing.assert_array_equal(small.q[:,3:], large.q[:,3:])
    np.testing.assert_allclose((small.q[:,2]-0.2)/0.25, (large.q[:,2]-0.2)/0.7, atol=1e-14)
    assert np.all(np.linalg.norm(large.points-[0,0,0.35],axis=1) >= np.linalg.norm(small.points-[0,0,0.35],axis=1))


def test_zero_width_prismatic_interval_is_a_valid_fixed_length_control():
    from stanford_arm.workspace import sample_workspace

    sample = sample_workspace(load_model(), count=20, seed=42, q3_max=0.2)
    np.testing.assert_array_equal(sample.q[:,2], np.repeat(0.2,20))


def test_wrist_tail_invariance_and_paired_tool_offset():
    from stanford_arm.workspace import sample_workspace, positions

    model = load_model()
    wrist = sample_workspace(model, count=80, seed=22)
    tool = sample_workspace(model, count=80, seed=22, target="tool")
    np.testing.assert_array_equal(wrist.q[:,:3], tool.q[:,:3])
    np.testing.assert_allclose(positions(tool.q,model,"wrist"), wrist.points, atol=1e-14)
    np.testing.assert_allclose(np.linalg.norm(tool.points-wrist.points,axis=1), 0.12, atol=1e-14)
    for i in [0, 30, 79]:
        np.testing.assert_allclose(tool.points[i], forward_kinematics(tool.q[i],model)[:3,3], atol=1e-14)


def test_prismatic_extremes_follow_same_axis_as_p1():
    from stanford_arm.workspace import positions

    model = load_model()
    q = np.array([0.4,-0.7,0.2,0.6,-0.5,0.2])
    extended = q.copy(); extended[2] = 0.9
    points = positions([q,extended],model,"wrist")
    np.testing.assert_allclose(points[1]-points[0],0.7*frame_transforms(q,model)[3,:3,2],atol=1e-14)


def test_audit_recomputes_fk_and_detects_corrupted_saved_point():
    from stanford_arm.workspace import sample_workspace, audit_sample

    model = load_model()
    sample = sample_workspace(model,count=20,seed=3)
    result = audit_sample(sample,model,checks=20)
    assert result["checked"] == 20
    assert result["max_fk_error_m"] == 0
    bad = sample.points.copy(); bad[5,0] += 0.01
    with pytest.raises(ValueError,match="FK"):
        audit_sample(replace(sample,points=bad),model,checks=20)


@pytest.mark.parametrize("kwargs", [{"count":0},{"count":-1},{"count":2.5},{"q3_max":0.1},{"q3_max":1.0},{"q3_max":float('nan')},{"target":"tcp_typo"}])
def test_invalid_sampling_arguments_rejected(kwargs):
    from stanford_arm.workspace import sample_workspace

    args = dict(count=5,seed=0); args.update(kwargs)
    with pytest.raises(ValueError):
        sample_workspace(load_model(),**args)
