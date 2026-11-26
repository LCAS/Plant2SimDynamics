#!/usr/bin/env python3
"""Export the two moving finger assemblies from VXA-300 STEP for the VX300S URDF.

The positive-X carriage carries a stock-sized finger. The negative-X carriage
carries a finger exported as a surface COMPOUND, a thin blade, and two screws
as a STEP subassembly named "Сборка".
The stock VX300S URDF calls those sides left_finger and right_finger. The
transforms put each CAD solid into the existing STL frame; joint frames and
limits do not change.
"""

import argparse
import hashlib
import json
import math
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

from vx300s_finger_config import ASSETS, ensure_finger_config

try:
    import gmsh
except ImportError as error:
    raise SystemExit("Install the Python gmsh package before exporting STEP geometry") from error


ROOT = Path(__file__).resolve().parent
DESCRIPTION = (
    ROOT / "interbotix_ws/src/interbotix_ros_manipulators/interbotix_ros_xsarms/"
    "interbotix_xsarm_descriptions"
)
XACRO = DESCRIPTION / "urdf/vx300s.urdf.xacro"


def select_fingers(step_path):
    gmsh.model.add("vx300s_cad")
    gmsh.model.occ.importShapes(str(step_path))
    gmsh.model.occ.synchronize()
    matches = {"stock_finger": [], "left_carriage": [],
               "right_carriage": [], "blade": [], "screws": []}
    for dim, tag in gmsh.model.getEntities(3):
        x0, y0, z0, x1, y1, z1 = gmsh.model.getBoundingBox(dim, tag)
        dx, dy, dz = x1 - x0, y1 - y0, z1 - z0
        if x0 > 30 and dy > 70 and 15 < dx < 30 and dz > 50:
            matches["stock_finger"].append(tag)
        if x0 > 30 and 4 < dx < 6 and 50 < dy < 60 and 20 < dz < 25:
            matches["left_carriage"].append(tag)
        if x1 < -30 and 4 < dx < 6 and 50 < dy < 60 and 20 < dz < 25:
            matches["right_carriage"].append(tag)
        if x1 < -30 and 30 < dy < 50 and dz < 2 and 10 < dx < 20:
            matches["blade"].append(tag)
        if x1 < -30 and "Hexagon socket head cap screw" in gmsh.model.getEntityName(dim, tag):
            matches["screws"].append(tag)
    for part, tags in matches.items():
        if part == "screws":
            if len(tags) != 2:
                raise ValueError(f"Expected two blade screws in the STEP assembly; found {tags}")
            continue
        if len(tags) != 1:
            raise ValueError(f"Expected one {part} in the STEP assembly; found {tags}")
    return {
        "left": [("stock_finger", matches["stock_finger"][0]),
                 ("carriage", matches["left_carriage"][0])],
        "right": [("carriage", matches["right_carriage"][0]),
                  ("blade", matches["blade"][0]),
                  *[("screw", tag) for tag in matches["screws"]]],
    }


def to_stl_frame(side, x, y, z):
    # Millimetres. Derived from the stock finger and gripper bar CAD alignment.
    if side == "left":
        return -x - 4.5, 426.75 - z, -y - 457.79
    return x - 4.5, z - 426.75, -y - 457.79


def mesh_triangles():
    node_tags, coordinates, _ = gmsh.model.mesh.getNodes()
    points = {
        int(tag): tuple(coordinates[3 * i:3 * i + 3])
        for i, tag in enumerate(node_tags)
    }
    _, triangle_nodes = gmsh.model.mesh.getElementsByType(2)
    return [
        tuple(points[int(tag)] for tag in triangle_nodes[i:i + 3])
        for i in range(0, len(triangle_nodes), 3)
    ]


def triangles_for_solids(step_path, solid_tags, side):
    gmsh.clear()
    gmsh.model.add(f"vx300s_{side}")
    gmsh.model.occ.importShapes(str(step_path))
    gmsh.model.occ.synchronize()
    gmsh.model.occ.remove(
        [(3, tag) for _, tag in gmsh.model.getEntities(3) if tag not in solid_tags],
        recursive=True,
    )
    gmsh.model.occ.synchronize()
    gmsh.option.setNumber("Mesh.MeshSizeMin", 0.6)
    gmsh.option.setNumber("Mesh.MeshSizeMax", 2.0)
    gmsh.option.setNumber("Mesh.ElementOrder", 1)
    gmsh.model.mesh.generate(2)
    triangles = mesh_triangles()
    if not triangles:
        raise ValueError(f"No triangles generated for {side} finger")
    return [
        tuple(to_stl_frame(side, *vertex) for vertex in triangle)
        for triangle in triangles
    ]


def triangles_for_compound(step_path):
    """Get the unsewn finger shell omitted by Gmsh's solid-only STEP import."""
    gmsh.clear()
    gmsh.model.add("vx300s_compound_finger")
    gmsh.model.occ.importShapes(str(step_path), highestDimOnly=False)
    gmsh.model.occ.synchronize()
    solids = gmsh.model.getEntities(3)
    solid_faces = {
        tag for dim, tag in gmsh.model.getBoundary(solids, oriented=False, recursive=False)
        if dim == 2
    }
    free_faces = {
        tag for dim, tag in gmsh.model.getEntities(2) if tag not in solid_faces
    }
    if len(free_faces) < 50:
        raise ValueError(f"Expected the blade-side finger COMPOUND; found {len(free_faces)} free faces")
    bounds = [gmsh.model.getBoundingBox(2, tag) for tag in free_faces]
    if not (max(box[3] for box in bounds) < -30 and
            min(box[0] for box in bounds) < -55 and
            min(box[1] for box in bounds) < -560):
        raise ValueError("Free STEP surfaces do not match the blade-side finger COMPOUND")
    gmsh.model.occ.remove(solids, recursive=True)
    gmsh.model.occ.synchronize()
    remaining = {tag for dim, tag in gmsh.model.getEntities(2)}
    if remaining != free_faces:
        raise ValueError("Could not isolate the finger COMPOUND surfaces")
    gmsh.option.setNumber("Mesh.MeshSizeMin", 0.6)
    gmsh.option.setNumber("Mesh.MeshSizeMax", 2.0)
    gmsh.option.setNumber("Mesh.ElementOrder", 1)
    gmsh.model.mesh.generate(2)
    return mesh_triangles(), len(free_faces)


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def shell_mass_properties(triangles):
    """Volume, center, and center inertia from an oriented closed surface mesh."""
    volume = 0.0
    first = [0.0] * 3
    second = [[0.0] * 3 for _ in range(3)]
    for a, b, c in triangles:
        tetra = sum(a[i] * cross(b, c)[i] for i in range(3)) / 6
        volume += tetra
        sums = [a[i] + b[i] + c[i] for i in range(3)]
        for i in range(3):
            first[i] += tetra * sums[i] / 4
            for j in range(3):
                second[i][j] += tetra * (
                    a[i] * a[j] + b[i] * b[j] + c[i] * c[j] + sums[i] * sums[j]
                ) / 20
    if not 20000 < volume < 40000:
        raise ValueError(f"Finger COMPOUND surface has unexpected volume: {volume:.1f} mm^3")
    center = tuple(value / volume for value in first)
    center_squared = sum(value * value for value in center)
    trace = sum(second[i][i] for i in range(3))
    inertia = [
        [((trace if i == j else 0) - second[i][j] -
          volume * ((center_squared if i == j else 0) - center[i] * center[j]))
         for j in range(3)]
        for i in range(3)
    ]
    return volume, center, [value for row in inertia for value in row]


def write_stl(path, triangles):
    volume = sum(
        sum(p * q for p, q in zip(a, cross(b, c))) / 6
        for a, b, c in triangles
    )
    if volume < 0:
        triangles = [(a, c, b) for a, b, c in triangles]
        volume = -volume
    if volume <= 0:
        raise ValueError(f"Exported mesh has no volume: {path}")
    with path.open("wb") as output:
        output.write(b"VXA-300 CAD finger".ljust(80, b"\0"))
        output.write(struct.pack("<I", len(triangles)))
        for a, b, c in triangles:
            ab = tuple(b[i] - a[i] for i in range(3))
            ac = tuple(c[i] - a[i] for i in range(3))
            normal = cross(ab, ac)
            length = math.sqrt(sum(value * value for value in normal))
            normal = tuple(value / length for value in normal) if length else (0, 0, 0)
            output.write(struct.pack("<12fH", *normal, *a, *b, *c, 0))
    return volume


def assembly_inertial(components, side, plastic_density, blade_density, screw_density,
                      solid_properties, compound_properties):
    pieces = []
    component_properties = [(kind, solid_properties[tag]) for kind, tag in components]
    if side == "right":
        component_properties.append(("compound", compound_properties))
    for kind, (volume, (cx, cy, cz), inertia) in component_properties:
        density = (blade_density if kind == "blade" else
                   screw_density if kind == "screw" else plastic_density)
        mass = volume * density * 1e-9  # CAD mm^3 -> m^3
        factor = density * 1e-15  # CAD mm^5 -> kg m^2
        offset_y = -53 if side == "left" else 53
        position = ((-cy - 498.19) / 1000, (cx + offset_y) / 1000,
                    (cz - 426.75) / 1000)
        # CAD to finger link is a +90 degree rotation about Z.
        tensor = [
            [inertia[4] * factor, -inertia[1] * factor, -inertia[5] * factor],
            [-inertia[1] * factor, inertia[0] * factor, inertia[2] * factor],
            [-inertia[5] * factor, inertia[2] * factor, inertia[8] * factor],
        ]
        pieces.append((mass, position, tensor))
    mass = sum(piece[0] for piece in pieces)
    center = tuple(sum(item_mass * position[i] for item_mass, position, _ in pieces) / mass
                   for i in range(3))
    total = [[0.0] * 3 for _ in range(3)]
    for item_mass, position, tensor in pieces:
        delta = [position[i] - center[i] for i in range(3)]
        squared_distance = sum(value * value for value in delta)
        for i in range(3):
            for j in range(3):
                total[i][j] += (tensor[i][j] + item_mass *
                                ((squared_distance if i == j else 0) - delta[i] * delta[j]))
    x, y, z = center
    ixx, iyy, izz = total[0][0], total[1][1], total[2][2]
    ixy, ixz, iyz = total[0][1], total[0][2], total[1][2]
    block = (
        "\n            <origin rpy=\"0 0 0\" xyz=\"{x:.9g} {y:.9g} {z:.9g}\"/>"
        "\n            <mass value=\"{mass:.9g}\"/>"
        "\n            <inertia ixx=\"{ixx:.9g}\" iyy=\"{iyy:.9g}\" izz=\"{izz:.9g}\""
        " ixy=\"{ixy:.9g}\" ixz=\"{ixz:.9g}\" iyz=\"{iyz:.9g}\"/>"
        "\n          "
    ).format(x=x, y=y, z=z, mass=mass, ixx=ixx, iyy=iyy, izz=izz,
             ixy=ixy, ixz=ixz, iyz=iyz)
    return block, mass


def write_manifest(step_path, inertials):
    manifest = {
        "source_step": step_path.name,
        "source_step_sha256": hashlib.sha256(step_path.read_bytes()).hexdigest(),
        "fingers": {},
    }
    for side, (block, _) in inertials.items():
        inertial = ET.fromstring(f"<inertial>{block}</inertial>")
        mesh = ASSETS / f"gripper_finger_cad_{side}.stl"
        manifest["fingers"][side] = {
            "origin": inertial.find("origin").attrib,
            "mass": inertial.find("mass").get("value"),
            "inertia": inertial.find("inertia").attrib,
            "mesh_sha256": hashlib.sha256(mesh.read_bytes()).hexdigest(),
        }
    (ASSETS / "manifest.json").write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("step", type=Path, help="updated VXA-300 STEP assembly")
    parser.add_argument("--custom-finger-density", type=float,
                        help="blade density in kg/m^3; defaults to the stock finger's effective density")
    parser.add_argument("--screw-density", type=float, default=7800,
                        help="blade screw density in kg/m^3 (default: 7800)")
    args = parser.parse_args()
    step_path = args.step.expanduser().resolve()
    if not step_path.is_file():
        parser.error(f"STEP file does not exist: {step_path}")
    if not XACRO.is_file():
        parser.error(f"Local Interbotix description is missing: {XACRO}")
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.option.setNumber("Geometry.OCCImportLabels", 1)
    try:
        fingers = select_fingers(step_path)
        solid_properties = {
            tag: (gmsh.model.occ.getMass(3, tag),
                  gmsh.model.occ.getCenterOfMass(3, tag),
                  list(gmsh.model.occ.getMatrixOfInertia(3, tag)))
            for components in fingers.values() for _, tag in components
        }
        stock_volume = gmsh.model.occ.getMass(3, fingers["left"][0][1])
        plastic_density = 0.034796 / stock_volume * 1e9
        blade_density = (
            args.custom_finger_density if args.custom_finger_density is not None
            else plastic_density
        )
        if blade_density <= 0 or args.screw_density <= 0:
            parser.error("material densities must be positive")
        compound_triangles, compound_faces = triangles_for_compound(step_path)
        compound_properties = shell_mass_properties(compound_triangles)
        print(f"blade-side COMPOUND: {compound_faces} faces, "
              f"{len(compound_triangles)} triangles, "
              f"{compound_properties[0]:.1f} mm^3")
        inertials = {
            side: assembly_inertial(components, side, plastic_density,
                                    blade_density, args.screw_density,
                                    solid_properties, compound_properties)
            for side, components in fingers.items()
        }
        ASSETS.mkdir(parents=True, exist_ok=True)
        for side, components in fingers.items():
            triangles = triangles_for_solids(step_path, {tag for _, tag in components}, side)
            if side == "right":
                triangles.extend(
                    tuple(to_stl_frame(side, *vertex) for vertex in triangle)
                    for triangle in compound_triangles
                )
            target = ASSETS / f"gripper_finger_cad_{side}.stl"
            volume = write_stl(target, triangles)
            print(f"{side}: {len(triangles)} triangles, {volume:.1f} mm^3 -> {target}")
        write_manifest(step_path, inertials)
        ensure_finger_config(DESCRIPTION)
        installed = ROOT / "interbotix_ws/install/interbotix_xsarm_descriptions/share/interbotix_xsarm_descriptions"
        if installed.is_dir():
            ensure_finger_config(installed)
        print(f"Updated finger assets; plastic density {plastic_density:.1f} kg/m^3, "
              f"blade density {blade_density:.1f} kg/m^3, "
              f"masses left {inertials['left'][1]:.6g} kg, right {inertials['right'][1]:.6g} kg")
    finally:
        gmsh.finalize()


if __name__ == "__main__":
    main()
