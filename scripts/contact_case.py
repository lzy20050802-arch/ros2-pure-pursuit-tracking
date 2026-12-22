"""Repeat the default S-turn with a full cylindrical contact surface."""

import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

from benchmark import read_trace, score

prefix = Path(
    subprocess.check_output(["ros2", "pkg", "prefix", "drive_lab"], text=True).strip()
)
world = ET.parse(prefix / "share/drive_lab/worlds/drive.sdf")
wheels = world.findall(".//collision[@name='tread']/geometry/sphere")
if len(wheels) != 2:
    raise ValueError("Expected two wheel contact proxies")
for node in wheels:
    node.tag = "cylinder"
    ET.SubElement(node, "length").text = "0.04"
out = Path("runs")
out.mkdir(exist_ok=True)
variant, trace = out / "cylinder.sdf", out / "cylinder.csv"
world.write(variant)
subprocess.run(
    [prefix / "lib/drive_lab/gz_trial", variant.resolve(), trace], check=True
)
print(score(read_trace(trace)))
