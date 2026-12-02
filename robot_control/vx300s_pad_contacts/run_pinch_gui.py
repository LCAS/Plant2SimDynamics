#!/usr/bin/env python3
"""Open the CAD finger pinch-classifier fixture in Gazebo Classic GUI."""

import os
from pathlib import Path
import socket
import subprocess
import sys
import xml.etree.ElementTree as ET

from run_pinch_probe import make_pinch_world
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from vx300s_plant import PAD_PLUGIN_DIR, PAD_PLUGIN_SOURCE, load_pad_regions


ROOT = Path(__file__).resolve().parents[2]
WORLD_PATH = Path("/tmp/plant2sim_vx300s_pinch_inspection.world")


def add_visual(link, name, geometry, material):
    visual = ET.SubElement(link, "visual", name=name)
    ET.SubElement(visual, "geometry").append(geometry)
    mat = ET.SubElement(visual, "material")
    ET.SubElement(mat, "ambient").text = material
    ET.SubElement(mat, "diffuse").text = material


def add_gui_visuals(world):
    for uri in ("model://sun", "model://ground_plane"):
        include = ET.SubElement(world, "include")
        ET.SubElement(include, "uri").text = uri
    gui = ET.SubElement(world, "gui")
    camera = ET.SubElement(gui, "camera", name="user_camera")
    ET.SubElement(camera, "pose").text = "0.32 -0.38 0.28 0 0.32 0.82"
    ET.SubElement(camera, "view_controller").text = "orbit"

    robot = world.find("model[@name='robot_description']")
    for side in ("left", "right"):
        link = robot.find(f"link[@name='{side}_finger_link']")
        # Keep the CAD mesh visible, but use stable box pad contacts in this
        # inspection fixture so ODE mesh edge forces do not dominate the demo.
        collision = link.find("collision")
        collision.find("pose").text = (
            "0.0475 -0.0185 0 0 0 0" if side == "left"
            else "0.0475 0.0185 0 0 0 0"
        )
        collision_geometry = collision.find("geometry")
        collision_geometry.clear()
        pad_box = ET.SubElement(collision_geometry, "box")
        ET.SubElement(pad_box, "size").text = "0.025 0.003 0.014"
        visual = ET.SubElement(link, "visual", name=f"{side}_cad_visual")
        ET.SubElement(visual, "pose").text = link.findtext("collision/pose")
        geometry = ET.SubElement(visual, "geometry")
        mesh = ET.SubElement(geometry, "mesh")
        asset = ROOT / f"robot_control/assets/vx300s_fingers/gripper_finger_cad_{side}.stl"
        ET.SubElement(mesh, "uri").text = asset.as_uri()
        ET.SubElement(mesh, "scale").text = "0.001 0.001 0.001"
        material = ET.SubElement(visual, "material")
        color = "0.2 0.65 0.9 1" if side == "left" else "0.9 0.25 0.55 1"
        ET.SubElement(material, "ambient").text = color
        ET.SubElement(material, "diffuse").text = color

    stem = world.find("model[@name='test_stem']")
    root = stem.find("link[@name='root']")
    root_visual = ET.SubElement(root, "visual", name="root_visual")
    root_geometry = ET.SubElement(root_visual, "geometry")
    root_box = ET.SubElement(root_geometry, "box")
    ET.SubElement(root_box, "size").text = "0.008 0.008 0.04"
    root_material = ET.SubElement(root_visual, "material")
    ET.SubElement(root_material, "ambient").text = "0.45 0.25 0.1 1"
    ET.SubElement(root_material, "diffuse").text = "0.45 0.25 0.1 1"

    link = stem.find("link[@name='stem']")
    visual = ET.SubElement(link, "visual", name="stem_visual")
    geometry = ET.SubElement(visual, "geometry")
    box = ET.SubElement(geometry, "box")
    ET.SubElement(box, "size").text = "0.003 0.006 0.014"
    material = ET.SubElement(visual, "material")
    ET.SubElement(material, "ambient").text = "0.8 0.9 0.12 1"
    ET.SubElement(material, "diffuse").text = "0.8 0.9 0.12 1"


def main():
    config = load_pad_regions()
    subprocess.run(["cmake", "-S", str(PAD_PLUGIN_SOURCE), "-B", str(PAD_PLUGIN_DIR),
                    "-Wno-dev"], check=True)
    subprocess.run(["cmake", "--build", str(PAD_PLUGIN_DIR), "-j", "2"], check=True)
    make_pinch_world(WORLD_PATH, config)
    tree = ET.parse(WORLD_PATH)
    world = tree.getroot().find("world")
    physics = world.find("physics")
    ET.SubElement(physics, "real_time_update_rate").text = "500"
    add_gui_visuals(world)
    tree.write(WORLD_PATH, encoding="utf-8", xml_declaration=True)

    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    env = os.environ.copy()
    env["GAZEBO_PLUGIN_PATH"] = str(PAD_PLUGIN_DIR) + os.pathsep + env.get("GAZEBO_PLUGIN_PATH", "")
    env["GAZEBO_MASTER_URI"] = f"http://127.0.0.1:{port}"
    env["GAZEBO_MODEL_PATH"] = os.pathsep.join(filter(None, [
        "/usr/share/gazebo-11/models", env.get("GAZEBO_MODEL_PATH", "")]))
    env["GAZEBO_RESOURCE_PATH"] = os.pathsep.join(filter(None, [
        "/usr/share/gazebo-11", env.get("GAZEBO_RESOURCE_PATH", "")]))
    print(f"Inspection world: {WORLD_PATH}", flush=True)
    print("Gazebo starts paused; press Play. Watch for VX300S_PINCH_ACCEPT in this terminal.",
          flush=True)
    os.execvpe("gazebo", ["gazebo", "--pause", "--verbose", str(WORLD_PATH)], env)


if __name__ == "__main__":
    main()
