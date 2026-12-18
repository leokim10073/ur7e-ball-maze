import json
import os

import pytest

import build_frame

HAVE_BAGS = os.path.isdir(os.path.expanduser("~/Downloads/20261209"))


@pytest.mark.skipif(not HAVE_BAGS, reason="12/09 bags not on this machine")
def test_frame_json_schema(tmp_path):
    build_frame.main(out_dir=str(tmp_path))
    f = json.load(open(tmp_path / "frame.json"))
    for k in ("run", "t", "s", "size", "markers_px", "ball_px", "ball", "route_px", "cmd_deg", "state_deg",
              "others", "lag"):
        assert k in f, k
    assert f["size"] == [1280, 720]
    assert len(f["markers_px"]) == 4
    assert len(f["lag"]["t"]) > 100
    assert sorted(f["others"]) == ["lqr", "mpc"]
    assert 0.82 <= f["s"] <= 1.07
    assert (tmp_path / "raw.jpg").read_bytes()[:2] == b"\xff\xd8"


@pytest.mark.skipif(not HAVE_BAGS, reason="12/09 bags not on this machine")
def test_ball_px_inside_image(tmp_path):
    build_frame.main(out_dir=str(tmp_path))
    f = json.load(open(tmp_path / "frame.json"))
    x, y = f["ball_px"]
    assert 0 < x < 1280 and 0 < y < 720


@pytest.mark.skipif(not HAVE_BAGS, reason="12/09 bags not on this machine")
def test_arrow_lengths_follow_command_size(tmp_path):
    import numpy as np
    build_frame.main(out_dir=str(tmp_path))
    f = json.load(open(tmp_path / "frame.json"))
    cmds = {"pid": f["cmd_deg"], "lqr": f["others"]["lqr"]["cmd_deg"], "mpc": f["others"]["mpc"]["cmd_deg"]}
    lengths = {c: np.linalg.norm(np.subtract(*f["arrows_px"][c][::-1])) for c in cmds}
    for c in ("lqr", "mpc"):
        ratio = lengths[c] / lengths["pid"]
        assert abs(ratio - np.linalg.norm(cmds[c]) / np.linalg.norm(cmds["pid"])) < 0.05
    for a in f["arrows_px"].values():
        assert np.allclose(a[0], f["ball_px"], atol=0.5)
