"""从真实入口重读 NPZ、JSON 和图片，验证图像交付可复现。"""

import json
from pathlib import Path
import subprocess
import sys

import numpy as np
from PIL import Image, ImageStat
import pytest

from stanford_arm.model import load_model
from stanford_arm.kinematics import frame_transforms, forward_kinematics


SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "plot_workspace.py"


def test_cli_writes_reopenable_data_figures_and_metadata(tmp_path):
    output = tmp_path / "results"
    media = tmp_path / "media"
    result = subprocess.run(
        [sys.executable,str(SCRIPT),"--samples","64","--seed","42","--q3-max","0.4","0.6",
         "--include-tool","--output-dir",str(output),"--media-dir",str(media)],
        cwd=tmp_path,capture_output=True,text=True,encoding="utf-8",check=False,
    )
    assert result.returncode == 0, result.stderr
    metadata = json.loads((output/"metadata.json").read_text(encoding="utf-8"))
    assert metadata["samples_per_case"] == 64
    assert metadata["seed"] == 42
    assert metadata["q_units"] == ["rad","rad","m","rad","rad","rad"]
    assert metadata["q3_max_values_m"] == [0.4,0.6,0.9]
    assert len(metadata["cases"]) == 4
    model = load_model()
    with np.load(output/"workspace_samples.npz",allow_pickle=False) as data:
        for case in metadata["cases"]:
            q, points = data[case["key"]+"_q"], data[case["key"]+"_points"]
            assert q.shape == (64,6) and points.shape == (64,3)
            assert case["audit"]["max_fk_error_m"] == 0
            for index in [0,30,63]:
                expected = frame_transforms(q[index],model)[3,:3,3] if case["target"]=="wrist" else forward_kinematics(q[index],model)[:3,3]
                np.testing.assert_allclose(points[index],expected,atol=1e-14)
        np.testing.assert_array_equal(data["wrist_0_q"][:,:2],data["wrist_2_q"][:,:2])
        np.testing.assert_array_equal(data["wrist_2_q"][:,:3],data["tool_q"][:,:3])
    assert len(metadata["figures"]) == 4
    for name in metadata["figures"]:
        assert (output/name).read_bytes() == (media/name).read_bytes()
        with Image.open(output/name) as image:
            assert image.width >= 1000 and image.height >= 600
            image.verify()
        with Image.open(output/name) as image:
            assert max(ImageStat.Stat(image.convert("RGB")).stddev) > 10


@pytest.mark.parametrize("arguments", [["--samples","0"],["--seed","-1"],["--q3-max","1.0"],["--q3-max","nan"]])
def test_invalid_cli_parameters_fail_before_output(tmp_path,arguments):
    result = subprocess.run(
        [sys.executable,str(SCRIPT),"--output-dir",str(tmp_path),*arguments],
        cwd=tmp_path,capture_output=True,text=True,encoding="utf-8",check=False,
    )
    assert result.returncode == 2
    assert "error:" in result.stderr
    assert not (tmp_path/"metadata.json").exists()
