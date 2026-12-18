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
