"""真实短 GIF 导出、逐帧解码及缺少 FFmpeg 时的格式选择。"""

import json
from pathlib import Path
import subprocess
import sys

import matplotlib
import numpy as np
from PIL import Image, ImageSequence
import pytest


SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "animate.py"


def test_cli_writes_decodable_gif_and_original_commands(tmp_path):
    result = subprocess.run(
        [sys.executable, str(SCRIPT), "--format", "gif", "--fps", "4", "--duration", "1", "--width", "480", "--height", "360", "--output-dir", str(tmp_path)],
        cwd=tmp_path, capture_output=True, text=True, encoding="utf-8", check=False,
    )
    assert result.returncode == 0, result.stderr
    with Image.open(tmp_path / "animation.gif") as image:
        frames = [np.array(frame.convert("RGB")) for frame in ImageSequence.Iterator(image)]
        assert len(frames) == 4
        assert image.size == (480, 360)
        assert np.any(frames[0] != frames[-1])
    data = json.loads((tmp_path / "motion.json").read_text(encoding="utf-8"))
    assert data["q_units"] == ["rad", "rad", "m", "rad", "rad", "rad"]
    assert data["fps"] == 4
    assert len(data["q"]) == 4
    assert np.array(data["tool_poses"]).shape == (4, 4, 4)
    with Image.open(tmp_path / "initial.png") as image:
        image.verify()


def test_auto_selects_gif_when_ffmpeg_is_absent():
    from stanford_arm.visualization import choose_format

    with matplotlib.rc_context({"animation.ffmpeg_path": "this-ffmpeg-does-not-exist"}):
        assert choose_format("auto") == "gif"
        assert choose_format("gif") == "gif"
        with pytest.raises(RuntimeError, match="FFmpeg"):
            choose_format("mp4")


@pytest.mark.parametrize("args", [["--fps", "0"], ["--duration", "nan"], ["--width", "-1"], ["--height", "0"]])
def test_invalid_animation_options_rejected(tmp_path, args):
    result = subprocess.run(
        [sys.executable, str(SCRIPT), "--format", "gif", "--output-dir", str(tmp_path), *args],
        cwd=tmp_path, capture_output=True, text=True, encoding="utf-8", check=False,
    )
    assert result.returncode == 2
    assert "error:" in result.stderr
    assert not (tmp_path / "animation.gif").exists()
