"""实际执行 P3 实验，重读数值和图像，防止只写理论或假图。"""

import json
from pathlib import Path
import subprocess
import sys

import numpy as np
from PIL import Image
import pytest

from stanford_arm.model import load_model
from stanford_arm.singularity import geometric_jacobian


SCRIPT=Path(__file__).resolve().parents[1]/"scripts"/"analyze_singularity.py"


def test_cli_exports_candidate_ranks_finite_difference_sweeps_and_images(tmp_path):
    output=tmp_path/"results"; media=tmp_path/"media"
    result=subprocess.run(
        [sys.executable,str(SCRIPT),"--sweep-points","12","--random-checks","2","--output-dir",str(output),"--media-dir",str(media)],
        cwd=tmp_path,capture_output=True,text=True,encoding="utf-8",check=False,
    )
    assert result.returncode==0,result.stderr
    data=json.loads((output/"analysis.json").read_text(encoding="utf-8"))
    assert data["length_scale_m"]==pytest.approx(0.55)
    assert data["rank_rtol"]==1e-9
    assert data["fd"]["checked_configurations"]==5
    assert data["fd"]["max_normalized_error"]<1e-7
    assert data["fd"]["max_normalized_wrist_error"]<1e-7
    ranks=[[case["metrics"][name]["rank"] for name in ["arm_position","wrist_rotation","tcp"]] for case in data["cases"]]
    assert ranks==[[3,3,6],[3,2,5],[2,3,5]]
    with np.load(output/"singularity_data.npz",allow_pickle=False) as saved:
        assert saved["angles_deg"].shape==(12,)
        for name in ["normal","wrist","arm"]:
            np.testing.assert_allclose(saved["J_"+name],geometric_jacobian(saved["q_"+name],load_model()),atol=1e-14)
        assert saved["q2_tcp_ratio"][-1]<saved["q2_tcp_ratio"][0]
        assert saved["q5_wrist_rotation_ratio"][-1]<saved["q5_wrist_rotation_ratio"][0]
        for name in saved.files:
            assert np.isfinite(saved[name]).all()
    assert len(data["figures"])==3
    for name in data["figures"]:
        assert (output/name).read_bytes()==(media/name).read_bytes()
        with Image.open(output/name) as image:
            assert image.width>=1000 and image.height>=600
            image.verify()


@pytest.mark.parametrize("args",[["--length-scale","0"],["--rtol","nan"],["--sweep-points","1"],["--random-checks","-1"]])
def test_invalid_analysis_parameters_fail_before_results(tmp_path,args):
    result=subprocess.run(
        [sys.executable,str(SCRIPT),"--output-dir",str(tmp_path),*args],
        cwd=tmp_path,capture_output=True,text=True,encoding="utf-8",check=False,
    )
    assert result.returncode==2
    assert "error:" in result.stderr
    assert not (tmp_path/"analysis.json").exists()
