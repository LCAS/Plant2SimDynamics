#!/usr/bin/env python3
"""Launch the official Interbotix VX300S MoveIt stack beside a generated plant."""

import argparse
from collections import Counter
import fcntl
import hashlib
import json
import os
import re
import secrets
import signal
import socket
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

from vx300s_gripper_config import ensure_gripper_config
from vx300s_finger_config import ensure_finger_config


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_WORLD = ROOT / "str_dyn_gen/models_out/plant_seed42/plant_seed42_gz.world"
PLUGIN_DIR = ROOT / "str_dyn_gen/delayed_self_collision/build"
PAD_PLUGIN_DIR = Path("/tmp/plant2sim-vx300s-pad-contacts-build")
PAD_PLUGIN_SOURCE = ROOT / "robot_control/vx300s_pad_contacts"
PAD_REGIONS = ROOT / "robot_control/vx300s_pad_regions.json"
SESSION_DIR = ROOT / "robot_control/interbotix_ws"


def package_share(package):
    result = subprocess.run(
        ["ros2", "pkg", "prefix", package], capture_output=True, text=True
    )
    if result.returncode:
        raise RuntimeError(
            f"ROS package {package} is missing. Source the Interbotix Humble overlay "
            "before running this launcher."
        )
    return Path(result.stdout.strip()) / "share" / package


def load_pad_regions():
    config = json.loads(PAD_REGIONS.read_text(encoding="utf-8"))
    manifest = json.loads(
        (ROOT / "robot_control/assets/vx300s_fingers/manifest.json").read_text(encoding="utf-8")
    )
    if config["source_step"] != manifest["source_step"]:
        raise ValueError("Pad regions were defined for a different STEP assembly")
    for side in ("left", "right"):
        pad = config["pads"][side]
        mesh = ROOT / f"robot_control/assets/vx300s_fingers/gripper_finger_cad_{side}.stl"
        digest = hashlib.sha256(mesh.read_bytes()).hexdigest()
        if digest != pad["mesh_sha256"] or digest != manifest["fingers"][side]["mesh_sha256"]:
            raise ValueError(f"{side} pad region does not match the committed finger mesh")
    return config


def harvestable_stem_links(model):
    """Conservatively identify generated stem boxes with a parent joint."""
    children = Counter(joint.findtext("child") for joint in model.findall("joint"))
    stems = [
        link.get("name") for link in model.findall("link")
        if children[link.get("name")] == 1
        and re.fullmatch(r"\d+l\d+(?:f\d+)*", link.get("name", ""))
        and link.find("collision/geometry/box") is not None
    ]
    if not stems:
        raise ValueError(f"No harvestable generated stem links in {model.get('name')}")
    return stems


def prepare_world(source, target, x, y, yaw, show_in_rviz, pad_contacts=False,
                  harvest_dynamics=False):
    tree = ET.parse(source)
    world = tree.getroot().find("world")
    if world is None:
        raise ValueError(f"No SDF world in {source}")
    model_file = source.parent / "model.sdf"
    if not model_file.is_file():
        raise ValueError(f"Expected the generated plant model beside {source}: {model_file}")
    model = ET.parse(model_file).getroot().find("model")
    if model is None or not model.get("name"):
        raise ValueError(f"No plant model name in {model_file}")
    plant_name = model.get("name")
    plant = next(
        (item for item in world.findall("include")
         if item.findtext("uri") == f"model://{plant_name}"), None
    )
    if plant is None:
        raise ValueError(f"World does not include {plant_name}: {source}")
    existing = [float(number) for number in (plant.findtext("pose") or "0 0 0 0 0 0").split()]
    if len(existing) != 6:
        raise ValueError("Plant include pose must have six values")
    pose = [x, y, existing[2], existing[3], existing[4], yaw]
    plant.find("pose").text = " ".join(str(number) for number in pose)

    if show_in_rviz:
        state = ET.SubElement(world, "plugin", name="gazebo_ros_state", filename="libgazebo_ros_state.so")
        ET.SubElement(state, "update_rate").text = "10"
    if pad_contacts:
        config = load_pad_regions()
        plugin = ET.SubElement(world, "plugin", name="vx300s_pad_contacts",
                               filename="libvx300s_pad_contacts.so")
        ET.SubElement(plugin, "robot_model").text = config["robot_model"]
        for side in ("left", "right"):
            pad = ET.SubElement(plugin, "pad")
            ET.SubElement(pad, "side").text = side
            for key in ("link_suffix", "x_min", "x_max", "y_plane", "y_tolerance",
                        "z_min", "z_max"):
                ET.SubElement(pad, key).text = str(config["pads"][side][key])
        pinch = ET.SubElement(plugin, "pinch")
        ET.SubElement(pinch, "plant_model").text = plant_name
        ET.SubElement(pinch, "stem_links").text = " ".join(harvestable_stem_links(model))
        for key, value in config["pinch_classifier"].items():
            ET.SubElement(pinch, key).text = str(value)
        if harvest_dynamics:
            ET.SubElement(pinch, "harvest_dynamics").text = "true"
    tree.write(target, encoding="utf-8", xml_declaration=True)
    return model_file, " ".join(str(number) for number in pose)


def prepare_rviz(source, target):
    config = source.read_text(encoding="utf-8")
    anchor = "  Enabled: true\n  Global Options:\n"
    if anchor not in config:
        raise ValueError(f"Cannot add plant display to RViz config: {source}")
    display = (
        "    - Class: rviz_default_plugins/MarkerArray\n"
        "      Enabled: true\n"
        "      Name: Plant visuals\n"
        "      Topic:\n"
        "        Depth: 1\n"
        "        Durability Policy: Transient Local\n"
        "        History Policy: Keep Last\n"
        "        Reliability Policy: Reliable\n"
        "        Value: /plant_visuals\n"
        "      Value: true\n"
    )
    target.write_text(config.replace(anchor, display + anchor, 1), encoding="utf-8")


def stop_process_group(process, timeout=15):
    """Stop a ROS launch and any Gazebo children it left behind."""
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            pass
    # A launch process can exit while gzserver remains in its process group.
    try:
        os.killpg(process.pid, signal.SIGTERM)
    except ProcessLookupError:
        pass
    if process.poll() is None:
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plant-world", type=Path, default=DEFAULT_WORLD)
    parser.add_argument("--plant-x", type=float, default=0.55, help="plant X in robot/world frame, meters")
    parser.add_argument("--plant-y", type=float, default=0.0, help="plant Y in robot/world frame, meters")
    parser.add_argument("--plant-yaw", type=float, default=0.0, help="plant yaw in radians")
    parser.add_argument("--no-rviz", action="store_true")
    parser.add_argument("--no-gazebo-gui", action="store_true")
    parser.add_argument("--pad-contacts", action="store_true",
                        help="probe contacts on the CAD fingers' inner gripping regions")
    parser.add_argument("--harvest-dynamics", action="store_true",
                        help="detach and attach a stem after a valid sustained pinch")
    parser.add_argument("--prepare-only", action="store_true", help="validate and write a preview world, without launching ROS")
    args = parser.parse_args()
    source = args.plant_world.expanduser().resolve()
    if not source.is_file() or not source.name.endswith("_gz.world"):
        parser.error(f"Select an existing generated *_gz.world: {source}")
    if "libdelayed_plant_self_collision.so" in source.read_text(encoding="utf-8"):
        if not (PLUGIN_DIR / "libdelayed_plant_self_collision.so").is_file():
            parser.error(f"Build the plant collision plugin in {PLUGIN_DIR} first")

    if args.harvest_dynamics:
        args.pad_contacts = True
    SESSION_DIR.mkdir(parents=True, exist_ok=True)
    lock_name = "vx300s.harvest-demo.lock" if args.harvest_dynamics else "vx300s.launch.lock"
    lock_file = (SESSION_DIR / lock_name).open("a+")
    try:
        fcntl.flock(lock_file, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        lock_file.seek(0)
        active = lock_file.read().strip()
        raise RuntimeError(f"A ViperX plant launch is already running ({active}). Stop it before starting another.")
    lock_file.seek(0)
    lock_file.truncate()
    lock_file.write(f"pid {os.getpid()}")
    lock_file.flush()

    def run(directory):
        world_path = directory / "vx300s_plant.world"
        model_file, pose = prepare_world(
            source, world_path, args.plant_x, args.plant_y, args.plant_yaw,
            not args.no_rviz, args.pad_contacts, args.harvest_dynamics
        )
        if args.prepare_only:
            print(f"Prepared {world_path}; plant {model_file} at {pose}")
            return 0

        moveit_share = package_share("interbotix_xsarm_moveit")
        package_share("interbotix_xsarm_sim")
        if ensure_gripper_config(moveit_share):
            print("Corrected VX300S MoveIt gripper group and controller mapping", flush=True)
        description_share = package_share("interbotix_xsarm_descriptions")
        if ensure_finger_config(
            description_share,
            show_pad_regions=args.pad_contacts,
            close_gap=True,
        ):
            print("Installed VX300S CAD fingers with zero-gap simulated closure", flush=True)
        if args.pad_contacts:
            subprocess.run(["cmake", "-S", str(PAD_PLUGIN_SOURCE), "-B",
                            str(PAD_PLUGIN_DIR), "-Wno-dev"], check=True)
            subprocess.run(["cmake", "--build", str(PAD_PLUGIN_DIR), "-j", "2"], check=True)
        rviz_path = directory / "vx300s_plant.rviz"
        if not args.no_rviz:
            prepare_rviz(moveit_share / "rviz/xsarm_moveit.rviz", rviz_path)
        env = os.environ.copy()
        # Other plant/robot sessions may already be running on this machine.
        # Keep this Gazebo and ROS graph separate unless the caller sets a domain.
        env.setdefault("ROS_DOMAIN_ID", str(120 + secrets.randbelow(100)))
        if "GAZEBO_MASTER_URI" not in env:
            with socket.socket() as listener:
                listener.bind(("127.0.0.1", 0))
                env["GAZEBO_MASTER_URI"] = f"http://127.0.0.1:{listener.getsockname()[1]}"
        # The upstream sim launch appends its own model paths directly to this
        # variable. A trailing separator keeps that addition separate.
        env["GAZEBO_MODEL_PATH"] = os.pathsep.join(
            filter(None, (str(source.parent.parent), env.get("GAZEBO_MODEL_PATH")))
        ) + os.pathsep
        env["GAZEBO_PLUGIN_PATH"] = os.pathsep.join(
            filter(None, (str(PLUGIN_DIR),
                          str(PAD_PLUGIN_DIR) if args.pad_contacts else "",
                          env.get("GAZEBO_PLUGIN_PATH")))
        )
        # Interbotix's environment hook can replace Gazebo's stock resources.
        # Keep the standard OGRE materials available to gzclient.
        env["GAZEBO_RESOURCE_PATH"] = os.pathsep.join(
            filter(None, ("/usr/share/gazebo-11", env.get("GAZEBO_RESOURCE_PATH")))
        )
        command = [
            "ros2", "launch", "interbotix_xsarm_moveit", "xsarm_moveit.launch.py",
            "robot_model:=vx300s", "hardware_type:=gz_classic", "use_world_frame:=true",
            f"world_filepath:={world_path}",
            f"use_moveit_rviz:={'false' if args.no_rviz else 'true'}",
            f"use_gazebo_gui:={'false' if args.no_gazebo_gui else 'true'}",
        ]
        if not args.no_rviz:
            command.append(f"rviz_config_file:={rviz_path}")
        session_file = SESSION_DIR / (
            f"vx300s_harvest_demo_{os.getpid()}.env" if args.harvest_dynamics
            else "vx300s_session.env"
        )
        session_file.write_text(
            f"export ROS_DOMAIN_ID={env['ROS_DOMAIN_ID']}\n"
            f"export GAZEBO_MASTER_URI={env['GAZEBO_MASTER_URI']}\n",
            encoding="utf-8",
        )
        print(
            f"Plant {model_file} at {pose}; starting official vx300s Gazebo + MoveIt stack\n"
            f"ROS_DOMAIN_ID={env['ROS_DOMAIN_ID']} GAZEBO_MASTER_URI={env['GAZEBO_MASTER_URI']}\n"
            f"For a second terminal: source {session_file}", flush=True,
        )
        launch = subprocess.Popen(command, env=env, start_new_session=True)
        markers = None
        try:
            if not args.no_rviz:
                markers = subprocess.Popen(
                    [sys.executable, str(ROOT / "robot_control/plant_rviz_markers.py"),
                     str(model_file), pose], env=env, start_new_session=True
                )
            return launch.wait()
        except KeyboardInterrupt:
            return 130
        finally:
            if markers and markers.poll() is None:
                stop_process_group(markers, timeout=5)
            stop_process_group(launch)
            session_file.unlink(missing_ok=True)

    if args.prepare_only:
        # Keep the generated preview world so it can be inspected by text tools.
        directory = Path(tempfile.mkdtemp(prefix="vx300s_plant_preview_"))
        return run(directory)
    with tempfile.TemporaryDirectory(prefix="vx300s_plant_") as directory:
        return run(Path(directory))


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError, RuntimeError) as error:
        print(f"vx300s_plant: {error}", file=sys.stderr)
        sys.exit(1)
