"""config/fastdds_sim.xml: the Fast DDS profile the sim launches use, so the camera's 1280x720 images
reach the ball tracker over shared memory at the full rate (the default 0.5 MB segment drops them)."""

import xml.etree.ElementTree as ET
from pathlib import Path

PROFILE = Path(__file__).resolve().parents[1] / "config" / "fastdds_sim.xml"
NS = {"f": "http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"}
IMAGE_BYTES = 1280 * 720 * 3
DEPTH_BYTES = 1280 * 720 * 4  # the plugin also publishes a float depth image


def test_profile_is_the_default_participant_profile():
    root = ET.parse(PROFILE).getroot()
    p = root.find("f:participant", NS)
    assert p.get("is_default_profile") == "true"
    used = [t.text for t in p.findall("f:rtps/f:userTransports/f:transport_id", NS)]
    kinds = {d.find("f:transport_id", NS).text: d.find("f:type", NS).text
             for d in root.findall("f:transport_descriptors/f:transport_descriptor", NS)}
    assert sorted(kinds[t] for t in used) == ["SHM", "UDPv4"]  # UDP kept for other hosts and tools
    assert p.find("f:rtps/f:useBuiltinTransports", NS).text == "false"


def test_shared_memory_segment_holds_several_frames():
    root = ET.parse(PROFILE).getroot()
    shm = [d for d in root.findall("f:transport_descriptors/f:transport_descriptor", NS)
           if d.find("f:type", NS).text == "SHM"]
    assert len(shm) == 1
    assert int(shm[0].find("f:segment_size", NS).text) >= 4 * (IMAGE_BYTES + DEPTH_BYTES)
