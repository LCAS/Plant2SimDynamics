"""Build a Gazebo Classic world from mesh/ripeness pairs in a berry library.

Example:
    python3 create_ripeness_library_scene.py 12 \
      --library-dir str_bl_gen/ripeness_library \
      --output-dir str_dyn_gen/models_out/library_scene --seed 42
"""

from __future__ import annotations

import argparse
import json
import random
import re
import shutil
from pathlib import Path
from xml.etree import ElementTree as ET


def find_pairs(library: Path) -> list[dict[str, str]]:
    meshes = sorted((library / "meshes").glob("*.obj"))
    pairs = []
    for texture_dir in sorted(library.glob("ripeness*textures")):
        match = re.fullmatch(r"ripeness(.+)textures", texture_dir.name)
        if not match:
            continue
        ripeness = match.group(1)
        for texture in sorted(texture_dir.glob("*.png")):
            mesh = library / "meshes" / f"{texture.stem}.obj"
            material = mesh.with_suffix(".mtl")
            if mesh in meshes and material.is_file():
                pairs.append({"seed": texture.stem, "ripeness": ripeness,
                              "mesh": str(mesh), "material": str(material),
                              "texture": str(texture)})
    return pairs


def add_model(world: ET.Element, name: str, pose: str, mesh_path: Path,
              scale: float) -> None:
    model = ET.SubElement(world, "model", name=name)
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = pose
    link = ET.SubElement(model, "link", name="berry")
    visual = ET.SubElement(link, "visual", name="berry_visual")
    ET.SubElement(visual, "pose").text = "0 0 -0.029 0 3.141593 0"
    mesh = ET.SubElement(ET.SubElement(visual, "geometry"), "mesh")
    ET.SubElement(mesh, "uri").text = str(mesh_path)
    ET.SubElement(mesh, "scale").text = f"{scale:.9g} {scale:.9g} {scale:.9g}"


def make_world(name: str, selected: list[dict[str, str]], assets: Path,
               columns: int, spacing: float, scale: float) -> ET.Element:
    sdf = ET.Element("sdf", version="1.6")
    world = ET.SubElement(sdf, "world", name=name)
    ET.SubElement(world, "gravity").text = "0 0 -9.8"
    light = ET.SubElement(world, "light", name="sun", type="directional")
    for tag, value in (("direction", "-0.5 0.2 -1"),
                       ("diffuse", "0.9 0.9 0.9 1"),
                       ("specular", "0.2 0.2 0.2 1")):
        ET.SubElement(light, tag).text = value

    rows = (len(selected) + columns - 1) // columns
    for index, pair in enumerate(selected):
        row, col = divmod(index, columns)
        x = (col - (min(columns, len(selected)) - 1) / 2) * spacing
        y = (row - (rows - 1) / 2) * spacing
        folder = assets / f"berry_{index + 1:03d}"
        folder.mkdir(parents=True, exist_ok=True)
        mesh_path = folder / f"{pair['seed']}.obj"
        material_path = folder / f"{pair['seed']}.mtl"
        shutil.copy2(pair["mesh"], mesh_path)
        shutil.copy2(pair["texture"], folder / f"{pair['seed']}.png")
        material_text = Path(pair["material"]).read_text(encoding="utf-8")
        material_text = re.sub(r"(?m)^\s*map_Kd\s+.*$", f"map_Kd {pair['seed']}.png", material_text)
        material_path.write_text(material_text, encoding="utf-8")
        name = f"berry_{index + 1:03d}_seed_{pair['seed']}_ripeness_{pair['ripeness']}"
        add_model(world, name, f"{x:.4f} {y:.4f} 0.16 0 0 0", mesh_path, scale)

        base = ET.SubElement(world, "model", name=f"base_{index + 1:03d}")
        ET.SubElement(base, "static").text = "true"
        ET.SubElement(base, "pose").text = f"{x:.4f} {y:.4f} 0.015 0 0 0"
        link = ET.SubElement(base, "link", name="base_link")
        visual = ET.SubElement(link, "visual", name="visual")
        cylinder = ET.SubElement(ET.SubElement(visual, "geometry"), "cylinder")
        ET.SubElement(cylinder, "radius").text = "0.085"
        ET.SubElement(cylinder, "length").text = "0.02"
        material = ET.SubElement(visual, "material")
        ET.SubElement(material, "ambient").text = "0.25 0.25 0.25 1"
        ET.SubElement(material, "diffuse").text = "0.25 0.25 0.25 1"

    ground = ET.SubElement(world, "model", name="ground")
    ET.SubElement(ground, "static").text = "true"
    link = ET.SubElement(ground, "link", name="ground_link")
    for kind in ("collision", "visual"):
        element = ET.SubElement(link, kind, name=kind)
        plane = ET.SubElement(ET.SubElement(element, "geometry"), "plane")
        ET.SubElement(plane, "normal").text = "0 0 1"
        ET.SubElement(plane, "size").text = "5 5"
    return sdf


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("count", type=int, nargs="?",
                        help="optional number of pairs to sample; omit to include all")
    parser.add_argument("--library-dir", type=Path, required=True,
                        help="library with meshes/ and ripeness*textures/ folders")
    parser.add_argument("--output-dir", type=Path, required=True,
                        help="new output directory for world and copied assets")
    parser.add_argument("--seed", type=int, default=42, help="repeatable pair sampling seed")
    parser.add_argument("--columns", type=int, default=5, help="berries per scene row")
    parser.add_argument("--spacing", type=float, default=0.24, help="spacing in metres")
    parser.add_argument("--scale", type=float, default=2.069622087, help="uniform mesh scale")
    args = parser.parse_args()
    if ((args.count is not None and args.count < 1) or args.columns < 1
            or args.spacing <= 0 or args.scale <= 0):
        parser.error("count, columns, spacing, and scale must be positive")

    library = args.library_dir.resolve()
    pairs = find_pairs(library)
    if not pairs:
        parser.error(f"No complete mesh/ripeness pairs found in {library}")
    output = args.output_dir.resolve()
    world_path = output / f"{output.name}.world"
    if world_path.exists():
        parser.error(f"World already exists: {world_path}; choose a new output directory")
    output.mkdir(parents=True, exist_ok=True)

    count = min(args.count, len(pairs)) if args.count is not None else len(pairs)
    selected = random.Random(args.seed).sample(pairs, count) if args.count is not None else pairs
    assets = output / "assets"
    sdf = make_world(output.name, selected, assets, args.columns,
                     args.spacing, args.scale)
    ET.indent(sdf, space="  ")
    ET.ElementTree(sdf).write(world_path, encoding="utf-8", xml_declaration=True)
    (output / "selection.json").write_text(json.dumps(selected, indent=2) + "\n", encoding="utf-8")
    print(f"Created {len(selected)} berries from {len(pairs)} available mesh/ripeness pairs")
    print(f"World: {world_path}")


if __name__ == "__main__":
    main()
