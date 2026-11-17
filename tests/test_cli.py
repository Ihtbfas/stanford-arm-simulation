"""直接启动真正的脚本，检查跨目录运行、导出和非法输入。"""

import json
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest


SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "check_fk.py"


def test_cli_exports_three_reproducible_poses_from_another_directory(tmp_path):
    output = tmp_path / "results" / "p0_fk.json"
    result = subprocess.run(
        [sys.executable, str(SCRIPT), "--output", str(output)],
        cwd=tmp_path, capture_output=True, text=True, encoding="utf-8", check=False,
    )
    assert result.returncode == 0, result.stderr
    assert "T_world_tool" in result.stdout
    data = json.loads(output.read_text(encoding="utf-8"))
    assert data["q_units"] == ["rad", "rad", "m", "rad", "rad", "rad"]
    assert data["dh_convention"] == "modified"
    assert len(data["cases"]) == 3
    for case in data["cases"]:
        assert np.array(case["joint_transforms"]).shape == (6, 4, 4)
        assert np.array(case["frames_world"]).shape == (7, 4, 4)
        assert np.isfinite(case["T_world_tool"]).all()
    np.testing.assert_allclose(data["cases"][0]["tool_position_m"], [0, 0.15, 0.92], atol=1e-14)
    np.testing.assert_allclose(data["cases"][1]["tool_position_m"], [-0.15, 0.72, 0.35], atol=1e-14)
    np.testing.assert_allclose(data["cases"][2]["tool_position_m"], [0, 0.27, 0.75], atol=1e-14)


def test_cli_custom_q_preserves_prismatic_metres(tmp_path):
    output = tmp_path / "custom.json"
    result = subprocess.run(
        [sys.executable, str(SCRIPT), "--q", "0", "0", "0.7", "0", "0", "0", "--output", str(output)],
        cwd=tmp_path, capture_output=True, text=True, encoding="utf-8", check=False,
    )
    assert result.returncode == 0, result.stderr
    data = json.loads(output.read_text(encoding="utf-8"))
    assert len(data["cases"]) == 1
    np.testing.assert_allclose(data["cases"][0]["tool_position_m"], [0, 0.15, 1.17], atol=1e-14)


@pytest.mark.parametrize("distance", ["0.1", "nan", "inf"])
def test_cli_rejects_invalid_q_without_writing_results(tmp_path, distance):
    output = tmp_path / "invalid.json"
    result = subprocess.run(
        [sys.executable, str(SCRIPT), "--q", "0", "0", distance, "0", "0", "0", "--output", str(output)],
        cwd=tmp_path, capture_output=True, text=True, encoding="utf-8", check=False,
    )
    assert result.returncode == 2
    assert "error:" in result.stderr
    assert not output.exists()


def test_cli_rejects_config_that_would_mislabel_wrist_center(tmp_path):
    source = SCRIPT.parents[1] / "stanford_arm" / "config.json"
    data = json.loads(source.read_text(encoding="utf-8"))
    data["joints"][3]["d_offset_m"] = 0.1
    config = tmp_path / "displaced_wrist.json"
    config.write_text(json.dumps(data), encoding="utf-8")
    output = tmp_path / "invalid.json"
    result = subprocess.run(
        [sys.executable, str(SCRIPT), "--config", str(config), "--q", "0", "0", "0.45", "0", "0", "0", "--output", str(output)],
        cwd=tmp_path, capture_output=True, text=True, encoding="utf-8", check=False,
    )
    assert result.returncode == 2
    assert "wrist" in result.stderr
    assert not output.exists()
