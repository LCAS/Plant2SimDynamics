#!/usr/bin/env python3
"""Check a sustained two-pad pinch through the Gazebo Classic plugin."""

import os
from pathlib import Path
import select
import socket
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

from run_probe import child, make_world
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from vx300s_plant import PAD_PLUGIN_DIR, PAD_PLUGIN_SOURCE, load_pad_regions


def make_pinch_world(path, config, different_stems=False):
    make_world(path, config)
    tree = ET.parse(path)
    world = tree.getroot().find("world")
    robot = world.find("model[@name='robot_description']")
    robot.find("static").text = "true"
    frame = child(robot, "link", name="fingers_link")
    inertial = child(frame, "inertial")
    child(inertial, "mass", 1)
    inertia = child(inertial, "inertia")
    for key in ("ixx", "iyy", "izz"):
        child(inertia, key, 0.01)
    anchor = child(robot, "joint", name="world_to_fingers", type="fixed")
    child(anchor, "parent", "world")
    child(anchor, "child", "fingers_link")
    for side in ("left", "right"):
        finger = robot.find(f"link[@name='{side}_finger_link']")
        finger_inertial = child(finger, "inertial")
        child(finger_inertial, "mass", 0.05)
        finger_inertia = child(finger_inertial, "inertia")
        for key in ("ixx", "iyy", "izz"):
            child(finger_inertia, key, 0.0001)
        joint = child(robot, "joint", name=side + "_finger", type="prismatic")
        child(joint, "parent", "fingers_link")
        child(joint, "child", side + "_finger_link")
        axis = child(joint, "axis")
        child(axis, "xyz", "0 1 0")
        limit = child(axis, "limit")
        child(limit, "lower", -0.0001)
        child(limit, "upper", 0.0001)

    stem = world.find("model[@name='test_stem']")
    if different_stems:
        stem.find("link[@name='stem']/pose").text = "0.045 0.002 0 0 0 0"
    root = child(stem, "link", name="root")
    child(root, "pose", "0.045 0 0.1 0 0 0")
    root_inertial = child(root, "inertial")
    child(root_inertial, "mass", 1)
    root_inertia = child(root_inertial, "inertia")
    for key in ("ixx", "iyy", "izz"):
        child(root_inertia, key, 0.01)
    root_anchor = child(stem, "joint", name="world_to_root", type="fixed")
    child(root_anchor, "parent", "world")
    child(root_anchor, "child", "root")
    stem_anchor = child(stem, "joint", name="root_to_stem", type="fixed")
    child(stem_anchor, "parent", "root")
    child(stem_anchor, "child", "stem")
    geometry = stem.find("link[@name='stem']/collision/geometry")
    geometry.clear()
    box = child(geometry, "box")
    child(box, "size", "0.003 0.003 0.014" if different_stems
          else "0.003 0.006 0.014")
    if different_stems:
        stem2 = child(stem, "link", name="stem2")
        child(stem2, "pose", "0.045 -0.002 0 0 0 0")
        stem2_inertial = child(stem2, "inertial")
        child(stem2_inertial, "mass", 0.01)
        stem2_inertia = child(stem2_inertial, "inertia")
        for key in ("ixx", "iyy", "izz"):
            child(stem2_inertia, key, 0.00001)
        stem2_collision = child(stem2, "collision", name="stem2_collision")
        stem2_box = child(child(stem2_collision, "geometry"), "box")
        child(stem2_box, "size", "0.003 0.003 0.014")
        stem2_anchor = child(stem, "joint", name="root_to_stem2", type="fixed")
        child(stem2_anchor, "parent", "root")
        child(stem2_anchor, "child", "stem2")

    plugin = world.find("plugin[@name='vx300s_pad_contacts']")
    pinch = child(plugin, "pinch")
    child(pinch, "plant_model", "test_stem")
    child(pinch, "stem_links", "stem stem2" if different_stems else "stem")
    for key, value in config["pinch_classifier"].items():
        child(pinch, key, value)
    child(pinch, "harvest_dynamics", "true")
    tree.write(path, encoding="utf-8", xml_declaration=True)


def run_case(config, different_stems):
    with tempfile.TemporaryDirectory(prefix="vx300s_pinch_probe_") as directory:
        world_path = Path(directory) / "pinch.world"
        make_pinch_world(world_path, config, different_stems)
        with socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            port = sock.getsockname()[1]
        env = os.environ.copy()
        env["GAZEBO_PLUGIN_PATH"] = str(PAD_PLUGIN_DIR) + os.pathsep + env.get("GAZEBO_PLUGIN_PATH", "")
        env["GAZEBO_MASTER_URI"] = f"http://127.0.0.1:{port}"
        env.setdefault("QT_QPA_PLATFORM", "offscreen")
        proc = subprocess.Popen(["gzserver", "--verbose", str(world_path)], env=env,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                text=True, bufsize=1)
        assert proc.stdout is not None
        accepted = False
        harvested = False
        different_rejected = False
        rejection_time = None
        output = []
        try:
            deadline = time.monotonic() + 30
            while time.monotonic() < deadline:
                ready, _, _ = select.select([proc.stdout], [], [], 0.5)
                if ready:
                    line = proc.stdout.readline()
                    if not line:
                        break
                    output.append(line.rstrip())
                    if "VX300S_PINCH_" in line:
                        print(line, end="")
                    if "VX300S_PINCH_ACCEPT target=stem" in line:
                        accepted = True
                        if not different_stems:
                            if harvested:
                                break
                    if "VX300S_HARVEST_COMPLETE target=stem" in line:
                        harvested = True
                        if accepted and not different_stems:
                            break
                    if "reason=different_stems" in line:
                        different_rejected = True
                        if rejection_time is None:
                            rejection_time = time.monotonic()
                    if (different_stems and rejection_time is not None and
                            time.monotonic() - rejection_time > 1.5):
                        break
                elif proc.poll() is not None:
                    break
        finally:
            proc.terminate()
            try:
                proc.communicate(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.communicate()
        if (not different_stems and (not accepted or not harvested)) or (
            different_stems and (accepted or not different_rejected)
        ):
            print(f"Unexpected pinch result (gzserver exit {proc.returncode}). Recent output:",
                  file=sys.stderr)
            print("\n".join(output[-25:]), file=sys.stderr)
            return 1
        print("VX300S_PINCH_PROBE_PASS " + (
            "different stems rejected" if different_stems
            else "pinch detached and attached stem"
        ))
        return 0


def main():
    config = load_pad_regions()
    subprocess.run(["cmake", "-S", str(PAD_PLUGIN_SOURCE), "-B", str(PAD_PLUGIN_DIR),
                    "-Wno-dev"], check=True, stdout=subprocess.DEVNULL)
    subprocess.run(["cmake", "--build", str(PAD_PLUGIN_DIR), "-j", "2"], check=True,
                   stdout=subprocess.DEVNULL)
    if run_case(config, False):
        return 1
    return run_case(config, True)


if __name__ == "__main__":
    sys.exit(main())
