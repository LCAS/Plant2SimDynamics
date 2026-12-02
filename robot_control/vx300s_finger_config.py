"""Install the committed VX300S finger meshes into a local Interbotix overlay."""

import hashlib
import json
import re
import shutil
from pathlib import Path


ASSETS = Path(__file__).resolve().parent / "assets/vx300s_fingers"
STOCK_MESH = "${mesh_directory}/gripper_finger.stl"
PAD_REGIONS = Path(__file__).resolve().parent / "vx300s_pad_regions.json"
# The exported CAD inner faces are about 9 mm apart at the stock simulated
# closed limit. Moving each jaw inward by half that gap makes those faces meet.
# This override is deliberately opt-in so CAD export and non-simulation use
# retain the official VX300S travel limit.
SIM_CLOSED_FINGER_LIMIT = 0.0165
PAD_VISUAL_PATTERN = re.compile(
    r"\s*<!-- Plant2Sim pad overlay (?:left|right) -->.*?"
    r"<!-- /Plant2Sim pad overlay -->", re.DOTALL
)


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


def _pad_visual(side: str, pad: dict) -> str:
    x_size = pad["x_max"] - pad["x_min"]
    z_size = pad["z_max"] - pad["z_min"]
    x_center = (pad["x_max"] + pad["x_min"]) / 2
    z_center = (pad["z_max"] + pad["z_min"]) / 2
    # Put the visual-only sheet just outside the CAD face, toward the gap.
    y_center = pad["y_plane"] + (-0.00025 if side == "left" else 0.00025)
    color = "0.1 1 0.2 0.8" if side == "left" else "1 0.1 0.7 0.8"
    return (
        f'\n          <!-- Plant2Sim pad overlay {side} -->'
        f'\n          <visual name="plant2sim_{side}_contact_region">'
        f'\n            <origin rpy="0 0 0" xyz="{x_center} {y_center} {z_center}"/>'
        f'\n            <geometry><box size="{x_size} 0.0004 {z_size}"/></geometry>'
        f'\n            <material name="plant2sim_{side}_pad_color">'
        f'\n              <color rgba="{color}"/>'
        f'\n            </material>'
        f'\n          </visual>'
        f'\n          <!-- /Plant2Sim pad overlay -->'
    )


def ensure_finger_config(
    description_share: Path,
    show_pad_regions: bool = False,
    close_gap: bool = False,
) -> bool:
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

    updated = PAD_VISUAL_PATTERN.sub("", updated)
    if close_gap:
        limit_pattern = re.compile(
            r'(<xacro:property name="finger_limit_lower"\s+value=")([^\"]+)("/>)'
        )
        matches = list(limit_pattern.finditer(updated))
        if len(matches) != 1:
            raise RuntimeError(f"Cannot locate VX300S closed finger limit in {xacro}")
        current_limit = float(matches[0].group(2))
        if abs(current_limit - 0.021) < 1e-9:
            updated = limit_pattern.sub(
                rf'\g<1>{SIM_CLOSED_FINGER_LIMIT:.4f}\g<3>', updated, count=1
            )
        elif abs(current_limit - SIM_CLOSED_FINGER_LIMIT) >= 1e-9:
            raise RuntimeError(
                f"Unexpected VX300S closed finger limit {current_limit} in {xacro}"
            )
    if show_pad_regions:
        regions = json.loads(PAD_REGIONS.read_text(encoding="utf-8"))["pads"]
        for side in ("left", "right"):
            anchor = f'<link name="$(arg robot_name)/{side}_finger_link">'
            if updated.count(anchor) != 1:
                raise RuntimeError(f"Cannot locate {side} finger link for pad overlay")
            updated = updated.replace(anchor, anchor + _pad_visual(side, regions[side]), 1)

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
