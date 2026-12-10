"""record.sh: which topics go into the bag (ros2 stubbed)."""
import os
import stat
import subprocess
from pathlib import Path

SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "record.sh"
NEW = ["/forward_velocity_controller/commands", "/speed_scaling_state_broadcaster/speed_scaling"]


def _run(tmp_path, topics):
    bin_ = tmp_path / "bin"
    bin_.mkdir()
    stub = bin_ / "ros2"
    stub.write_text("#!/bin/bash\n"
                    "if [ \"$1 $2\" = \"topic list\" ]; then printf '%s\\n' " + " ".join(topics) + "; exit 0; fi\n"
                    "echo \"$@\"\n")
    stub.chmod(stub.stat().st_mode | stat.S_IEXEC)
    env = dict(os.environ, PATH=f"{bin_}:{os.environ['PATH']}")
    out = subprocess.run(["bash", str(SCRIPT), "t"], cwd=tmp_path, env=env, capture_output=True, text=True, check=True)
    return out.stdout.strip().splitlines()[-1].split()


def test_record_includes_velocity_commands_when_present(tmp_path):
    args = _run(tmp_path, ["/camera/image_raw/compressed", "/joint_states"] + NEW)
    for t in NEW:
        assert t in args


def test_record_leaves_them_out_when_absent(tmp_path):
    args = _run(tmp_path, ["/camera/image_raw/compressed", "/joint_states"])
    for t in NEW:
        assert t not in args
