"""Install the committed VX300S finger meshes into a local Interbotix overlay."""

import hashlib
import json
import re
import shutil
from pathlib import Path


ASSETS = Path(__file__).resolve().parent / "assets/vx300s_fingers"
STOCK_MESH = "${mesh_directory}/gripper_finger.stl"


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _inertial_body(finger: dict) -> str:
    origin = finger["origin"]
    inertia = finger["inertia"]
    return (
        f'\n            <origin rpy="{origin["rpy"]}" xyz="{origin["xyz"]}"/>'
        f'\n            <mass value="{finger["mass"]}"/>'
        f'\n            <inertia ixx="{inertia["ixx"]}" iyy="{inertia["iyy"]}"'
        f' izz="{inertia["izz"]}" ixy="{inertia["ixy"]}"'
        f' ixz="{inertia["ixz"]}" iyz="{inertia["iyz"]}"/>'
        '\n          '
    )


def ensure_finger_config(description_share: Path) -> bool:
    """Apply committed geometry and mass properties to a writable ROS overlay."""
    manifest = json.loads((ASSETS / "manifest.json").read_text(encoding="utf-8"))
    xacro = description_share / "urdf/vx300s.urdf.xacro"
    mesh_dir = description_share / "meshes/vx300s_meshes"
    if not xacro.is_file() or not mesh_dir.is_dir():
        raise RuntimeError(f"Missing VX300S description in {description_share}")

    current = xacro.read_text(encoding="utf-8")
    custom = {
        side: f"${{mesh_directory}}/gripper_finger_cad_{side}.stl"
        for side in ("left", "right")
    }
    if current.count(STOCK_MESH) == 4:
        updated = current.replace(STOCK_MESH, custom["left"], 2)
        updated = updated.replace(STOCK_MESH, custom["right"], 2)
    elif all(current.count(path) == 2 for path in custom.values()):
        updated = current
    else:
        raise RuntimeError(f"Unexpected VX300S finger mesh references in {xacro}")

    for side in ("left", "right"):
        pattern = rf'(<link name="\$\(arg robot_name\)/{side}_finger_link">.*?<inertial>).*?(</inertial>)'
        body = _inertial_body(manifest["fingers"][side])
        updated, count = re.subn(
            pattern, lambda match: match.group(1) + body + match.group(2),
            updated, count=1, flags=re.DOTALL,
        )
        if count != 1:
            raise RuntimeError(f"Cannot locate {side} finger inertia in {xacro}")

    changed = False
    for side in ("left", "right"):
        source = ASSETS / f"gripper_finger_cad_{side}.stl"
        target = mesh_dir / source.name
        expected = manifest["fingers"][side]["mesh_sha256"]
        if _sha256(source) != expected:
            raise RuntimeError(f"Committed {side} finger mesh differs from its manifest")
        if not target.is_file() or _sha256(target) != expected:
            shutil.copy2(source, target)
            changed = True

    if updated != current:
        backup = xacro.with_name(xacro.name + ".plant2sim-original")
        if not backup.exists():
            backup.write_text(current, encoding="utf-8")
        xacro.write_text(updated, encoding="utf-8")
        changed = True
    return changed
