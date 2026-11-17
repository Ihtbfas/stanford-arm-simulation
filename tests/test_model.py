"""模型配置的单位、边界和更改是否真正进入计算。"""

import json
from pathlib import Path

import numpy as np
import pytest


CONFIG = Path(__file__).resolve().parents[1] / "stanford_arm" / "config.json"


def test_joint_types_units_and_reference_are_consistent():
    from stanford_arm.model import load_model

    robot = load_model()
    assert [joint.joint_type for joint in robot.joints] == list("RRPRRR")
    assert robot.joint_limits.shape == (6, 2)
    # 防止第三关节错误地进行 deg2rad。
    np.testing.assert_allclose(robot.joint_limits[2], [0.20, 0.90], atol=0, rtol=0)
    assert robot.joint_limits[0, 1] == pytest.approx(np.deg2rad(170))
    assert robot.reference_q[2] == 0.45


def test_default_config_is_not_relative_to_working_directory(tmp_path, monkeypatch):
    from stanford_arm.model import load_model
    from stanford_arm.kinematics import forward_kinematics

    monkeypatch.chdir(tmp_path)
    robot = load_model()
    np.testing.assert_allclose(forward_kinematics(robot.reference_q, robot)[:3, 3], [0, 0.15, 0.92], atol=1e-14)


def test_custom_dimensions_are_used_and_tool_offset_rotates(tmp_path):
    from stanford_arm.model import load_model
    from stanford_arm.kinematics import forward_kinematics, frame_transforms

    data = json.loads(CONFIG.read_text(encoding="utf-8"))
    data["base_height_m"] = 0.6
    data["tool_length_m"] = 0.25
    data["joints"][1]["d_offset_m"] = 0.2
    path = tmp_path / "custom.json"
    path.write_text(json.dumps(data), encoding="utf-8")
    robot = load_model(path)
    q = [0, 0, 0.4, 0, np.pi / 2, 0]
    np.testing.assert_allclose(frame_transforms(q, robot)[3, :3, 3], [0, 0.2, 1.0], atol=1e-14)
    np.testing.assert_allclose(forward_kinematics(q, robot)[:3, 3], [0.25, 0.2, 1.0], atol=1e-14)


@pytest.mark.parametrize("problem", ["convention", "joint_count", "joint_type", "unit", "reversed_limits", "reference", "nonfinite", "negative_tool"])
def test_invalid_configuration_rejected(tmp_path, problem):
    from stanford_arm.model import load_model

    data = json.loads(CONFIG.read_text(encoding="utf-8"))
    if problem == "convention":
        data["dh_convention"] = "standard"
    elif problem == "joint_count":
        data["joints"].pop()
    elif problem == "joint_type":
        data["joints"][2]["type"] = "R"
    elif problem == "unit":
        data["joints"][2]["unit"] = "deg"
    elif problem == "reversed_limits":
        data["joints"][0]["limits"] = [10, -10]
    elif problem == "reference":
        data["joints"][2]["reference"] = 2.0
    elif problem == "nonfinite":
        data["joints"][0]["alpha_prev_deg"] = float("nan")
    else:
        data["tool_length_m"] = -0.1
    path = tmp_path / "invalid.json"
    path.write_text(json.dumps(data), encoding="utf-8")
    with pytest.raises(ValueError):
        load_model(path)


@pytest.mark.parametrize("index", [3, 4, 5])
@pytest.mark.parametrize("field", ["a_prev_m", "d_offset_m"])
def test_displaced_wrist_configuration_rejected(tmp_path, index, field):
    from stanford_arm.model import load_model

    data = json.loads(CONFIG.read_text(encoding="utf-8"))
    data["joints"][index][field] = 0.1
    path = tmp_path / "displaced_wrist.json"
    path.write_text(json.dumps(data), encoding="utf-8")
    # P0 把 frame3 导出为腕中心，只接受后三节原点重合的球腕。
    with pytest.raises(ValueError, match="wrist"):
        load_model(path)
