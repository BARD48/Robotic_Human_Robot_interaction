"""Used by opt-apply.sh inside duckiebot-interface: turn off the ROS nodes the HRI project does not use.

Wraps their <include> in <group if="$(optenv HRI_DT_EXTRAS false)">, so they start again when the
container is run with HRI_DT_EXTRAS=true, and opt-revert.sh restores the original file.
    python3 opt_patch_launch.py /code/.../all_drivers.launch
"""
import re
import sys
import xml.etree.ElementTree as ET

NODES = (
    "display_renderers)/launch/health_renderer_node.launch",      # battery/CPU page: needs device-health
    "display_renderers)/launch/robot_info_renderer_node.launch",  # hostname / firmware page
    "robot_http_api)/launch/robot_http_api_node.launch",          # Duckietown dashboard API
)
GROUP_OPEN = '<group if="$(optenv HRI_DT_EXTRAS false)">'


def patch(text):
    if "HRI_DT_EXTRAS" in text:
        return text, 0
    n_total = 0
    for name in NODES:
        pat = re.compile(r'(<include file="\$\(find ' + re.escape(name) + r'">.*?</include>)', re.S)
        text, n = pat.subn(lambda m: GROUP_OPEN + m.group(1) + "</group>", text, count=1)
        if n != 1:
            raise SystemExit("not found: " + name)
        n_total += n
    ET.fromstring(text)  # still valid XML
    return text, n_total


if __name__ == "__main__":
    path = sys.argv[1]
    with open(path) as f:
        text, n = patch(f.read())
    if n:
        with open(path, "w") as f:
            f.write(text)
    print(f"{n} node(s) turned off")
