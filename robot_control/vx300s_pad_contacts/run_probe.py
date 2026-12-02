#!/usr/bin/env python3
"""Exercise both CAD pad regions against a small stem in headless Gazebo."""

import os
from pathlib import Path
import select
import socket
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from vx300s_plant import PAD_PLUGIN_DIR, PAD_PLUGIN_SOURCE, ROOT, load_pad_regions


def child(parent, tag, value=None, **attributes):
    element = ET.SubElement(parent, tag, **attributes)
    if value is not None:
        element.text = str(value)
    return element


def make_world(path, config, side_contact=False):
    sdf = ET.Element("sdf", version="1.6")
    world = child(sdf, "world", name="pad_contact_probe")
    child(world, "gravity", "0 0 0")
    physics = child(world, "physics", type="ode")
    child(physics, "max_step_size", "0.001")
    child(physics, "real_time_update_rate", "0")
    robot = child(world, "model", name=config["robot_model"])
    child(robot, "static", "true")
    for side, y, rpy, origin_y in (
        ("left", 0.021, "1.57079632679 -3.14159265359 1.57079632679", -0.0575),
        ("right", -0.021, "-1.57079632679 3.14159265359 -1.57079632679", 0.0575),
    ):
        link = child(robot, "link", name=side + "_finger_link")
        child(link, "pose", f"0 {y} 0 0 0 0")
        collision = child(link, "collision", name="finger_collision")
        child(collision, "pose", f"-0.0404 {origin_y} 0 {rpy}")
        geometry = child(collision, "geometry")
        mesh = child(geometry, "mesh")
        asset = ROOT / f"robot_control/assets/vx300s_fingers/gripper_finger_cad_{side}.stl"
        child(mesh, "uri", asset.as_uri())
        child(mesh, "scale", "0.001 0.001 0.001")
    stem = child(world, "model", name="test_stem")
    link = child(stem, "link", name="stem")
    child(link, "pose", "0.045 0.0025 0.013 0 0 0" if side_contact
          else "0.045 0 0 0 0 0")
    inertial = child(link, "inertial")
    child(inertial, "mass", "0.01")
    inertia = child(inertial, "inertia")
    for key in ("ixx", "iyy", "izz"):
        child(inertia, key, "0.00001")
    collision = child(link, "collision", name="stem_collision")
    geometry = child(collision, "geometry")
    if side_contact:
        sphere = child(geometry, "sphere")
        child(sphere, "radius", "0.003")
    else:
        cylinder = child(geometry, "cylinder")
        child(cylinder, "radius", "0.003")
        child(cylinder, "length", "0.014")
    plugin = child(world, "plugin", name="vx300s_pad_contacts",
                   filename="libvx300s_pad_contacts.so")
    child(plugin, "robot_model", config["robot_model"])
    for side in ("left", "right"):
        pad = child(plugin, "pad")
        child(pad, "side", side)
        for key in ("link_suffix", "x_min", "x_max", "y_plane", "y_tolerance",
                    "z_min", "z_max"):
            child(pad, key, config["pads"][side][key])
    ET.ElementTree(sdf).write(path, encoding="utf-8", xml_declaration=True)


def run_case(config, side_contact):
    with tempfile.TemporaryDirectory(prefix="vx300s_pad_probe_") as directory:
        world_path = Path(directory) / "probe.world"
        make_world(world_path, config, side_contact)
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
        seen = set()
        rejected = set()
        first_rejection_time = None
        lines = []
        try:
            deadline = time.monotonic() + 30
            while time.monotonic() < deadline and (
                first_rejection_time is None or time.monotonic() < first_rejection_time + 1.5
                if side_contact else seen != {"left", "right"}
            ):
                ready, _, _ = select.select([proc.stdout], [], [], 0.5)
                if ready:
                    line = proc.stdout.readline()
                    if not line:
                        break
                    lines.append(line.rstrip())
                    if "VX300S_PAD_" in line:
                        print(line, end="")
                    for side in ("left", "right"):
                        if f"VX300S_PAD_CONTACT side={side}" in line:
                            seen.add(side)
                        if f"VX300S_PAD_REJECTED side={side}" in line:
                            rejected.add(side)
                            if side_contact and side == "left" and first_rejection_time is None:
                                first_rejection_time = time.monotonic()
                elif proc.poll() is not None:
                    break
        finally:
            proc.terminate()
            try:
                proc.communicate(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.communicate()
        if (side_contact and ("left" not in rejected or seen)) or (
            not side_contact and seen != {"left", "right"}
        ):
            print("Unexpected pad contact result. Recent Gazebo output:", file=sys.stderr)
            print("\n".join(lines[-25:]), file=sys.stderr)
            return 1
        print("VX300S_PAD_PROBE_PASS " + (
            "side contact rejected" if side_contact else "both inner regions reported contact"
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
