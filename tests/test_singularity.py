"""P3 几何列与独立 FK 差分、解析关系和数值秩核对。"""

import numpy as np
import pytest

from stanford_arm.model import load_model
from stanford_arm.kinematics import frame_transforms, forward_kinematics


def normal_q():
    a = np.deg2rad([25,40,-35,50,20])
    return np.array([a[0],a[1],0.55,a[2],a[3],a[4]])


@pytest.mark.parametrize("q", [normal_q(),np.array([0.4,-0.7,0.35,0.6,-0.5,0.2]),np.array([-0.3,0.5,0.65,-0.4,0.6,-0.2])])
@pytest.mark.parametrize("point",["tool","wrist"])
def test_geometric_jacobian_matches_independent_fk_difference(q,point):
    from stanford_arm.singularity import geometric_jacobian,finite_difference_jacobian

    model=load_model()
    analytic=geometric_jacobian(q,model,point=point)
    numerical=finite_difference_jacobian(q,model,point=point)
    assert analytic.shape==(6,6)
    np.testing.assert_allclose(analytic,numerical,atol=2e-8,rtol=0)


def test_prismatic_and_sixth_joint_columns_use_correct_world_axes():
    from stanford_arm.singularity import geometric_jacobian

    model=load_model(); q=normal_q()
    frames=frame_transforms(q,model); tool=forward_kinematics(q,model)
    J=geometric_jacobian(q,model)
    np.testing.assert_allclose(J[:3,2],frames[3,:3,2],atol=1e-14)
    np.testing.assert_array_equal(J[3:,2],np.zeros(3))
    np.testing.assert_allclose(J[:3,5],0,atol=1e-14)
    np.testing.assert_allclose(J[3:,5],tool[:3,2],atol=1e-14)


@pytest.mark.parametrize("kind,ranks",[("normal",[3,3,6]),("wrist",[3,2,5]),("arm",[2,3,5])])
def test_isolated_candidate_rank_losses(kind,ranks):
    from stanford_arm.singularity import normalized_blocks,matrix_metrics

    q=normal_q()
    if kind=="wrist": q[4]=0
    if kind=="arm": q[1]=0
    blocks=normalized_blocks(q,load_model(),0.55)
    actual=[matrix_metrics(blocks[name])["rank"] for name in ["arm_position","wrist_rotation","tcp"]]
    assert actual==ranks


def test_wrist_singularity_has_identical_fourth_and_sixth_columns():
    from stanford_arm.singularity import geometric_jacobian

    q=normal_q(); q[4]=0
    J=geometric_jacobian(q,load_model())
    np.testing.assert_allclose(J[:,3],J[:,5],atol=1e-14)


@pytest.mark.parametrize("q2,q5",[(0.4,0.5),(-0.7,-0.6),(0,0.5),(0.4,0)])
def test_normalized_determinants_match_independent_geometric_relations(q2,q5):
    from stanford_arm.singularity import normalized_blocks

    q=normal_q(); q[1]=q2; q[4]=q5
    blocks=normalized_blocks(q,load_model(),0.55)
    assert np.linalg.det(blocks["arm_position"])==pytest.approx(-(q[2]/0.55)**2*np.sin(q2),abs=1e-14)
    assert np.linalg.det(blocks["wrist_rotation"])==pytest.approx(-np.sin(q5),abs=1e-14)
    assert np.linalg.det(blocks["tcp"])==pytest.approx((q[2]/0.55)**2*np.sin(q2)*np.sin(q5),abs=1e-14)


def test_normalization_scales_input_prismatic_coordinate_and_output_velocity():
    from stanford_arm.singularity import geometric_jacobian,normalize_jacobian

    model=load_model(); J=geometric_jacobian(normal_q(),model); L=0.55
    scaled=normalize_jacobian(J,L)
    np.testing.assert_allclose(scaled[:3,0],J[:3,0]/L)
    np.testing.assert_allclose(scaled[:3,2],J[:3,2])
    np.testing.assert_array_equal(scaled[3:,3:],J[3:,3:])


@pytest.mark.parametrize("length",[0.3,0.55,1.0])
def test_length_scale_does_not_change_candidate_ranks(length):
    from stanford_arm.singularity import normalized_blocks,matrix_metrics

    q=normal_q(); q[1]=0
    blocks=normalized_blocks(q,load_model(),length)
    assert matrix_metrics(blocks["tcp"])["rank"]==5


def test_joint_limit_is_not_automatically_a_singularity_but_fd_requires_margin():
    from stanford_arm.singularity import normalized_blocks,matrix_metrics,finite_difference_jacobian

    model=load_model(); q=normal_q(); q[0]=model.joint_limits[0,1]
    assert matrix_metrics(normalized_blocks(q,model,0.55)["tcp"])["rank"]==6
    with pytest.raises(ValueError,match="central"):
        finite_difference_jacobian(q,model)


@pytest.mark.parametrize("length",[0,-1,float('nan'),float('inf')])
def test_invalid_length_scale_rejected(length):
    from stanford_arm.singularity import normalize_jacobian

    with pytest.raises(ValueError): normalize_jacobian(np.eye(6),length)


def test_zero_matrix_metrics_are_finite_and_rank_zero():
    from stanford_arm.singularity import matrix_metrics

    result=matrix_metrics(np.zeros((3,3)))
    assert result["rank"]==0 and result["ratio"]==0
    assert result["tolerance"]==0


@pytest.mark.parametrize("rtol",[0,-1,float('nan'),1.0])
def test_invalid_rank_tolerance_rejected(rtol):
    from stanford_arm.singularity import matrix_metrics

    with pytest.raises(ValueError): matrix_metrics(np.eye(3),rtol=rtol)
