"""Generate Blender strawberry meshes into Plant2SimDynamics/str_bl_gen.

Example:
    python3 generate_blender_strawberries.py --count 15 --seed 42
"""

import argparse
import json
from pathlib import Path
import random
import os
import shutil
import subprocess
import sys
import tempfile

from str_dyn_gen.blender_assets import load_berries


ROOT = Path(__file__).resolve().parent
DEFAULT_GENERATOR = ROOT.parent / "synt_strawberry_picker" / "batch_generate_strawberries.py"
DEFAULT_OUTPUT = ROOT / "str_bl_gen" / "meshes" / "strawberry_plant" / "meshes" / "strawberries"
LOCAL_BLENDER = Path("/tmp/blender-4.3.2-linux-x64/blender")


def find_blender(requested):
    candidates = [requested, os.environ.get("BLENDER_EXE"), shutil.which("blender"),
                  str(LOCAL_BLENDER) if LOCAL_BLENDER.is_file() else None]
    for candidate in candidates:
        if not candidate:
            continue
        resolved = shutil.which(candidate) or (candidate if Path(candidate).is_file() else None)
        if resolved:
            return str(Path(resolved).resolve())
    raise FileNotFoundError(
        "Blender was not found. Install Blender 4.3.x, put it on PATH, set BLENDER_EXE, "
        "or pass --blender /path/to/blender."
    )


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--count", type=int, required=True, help="number of berries to generate")
    parser.add_argument("--seed", type=int, default=42, help="seed for repeatable variants")
    parser.add_argument("--blender", help="Blender executable or path (also checks BLENDER_EXE and PATH)")
    parser.add_argument("--generator", type=Path, default=DEFAULT_GENERATOR,
                        help="batch_generate_strawberries.py path")
    parser.add_argument("--blend", type=Path, help="source .blend file (uses generator default if omitted)")
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT,
                        help="output folder (default: str_bl_gen/.../strawberries)")
    parser.add_argument("--max-faces", type=int, default=12000,
                        help="triangle cap per berry (default: 12000)")
    parser.add_argument("--texture-resolution", type=int, default=2048,
                        help="square PNG texture size (default: 2048)")
    parser.add_argument("--yellow-range", type=float, nargs=2, default=(40.0, 100.0),
                        metavar=("MIN", "MAX"), help="yellow-gradient/ripeness range")
    parser.add_argument("--yellow-values", type=float, nargs="+",
                        help="bake these ripeness values for one shared shape seed")
    parser.add_argument("--overwrite", action="store_true", help="replace matching existing outputs")
    args = parser.parse_args()
    if args.count < 1:
        parser.error("--count must be at least 1")
    if args.yellow_range[0] > args.yellow_range[1]:
        parser.error("--yellow-range minimum must not exceed maximum")
    if args.yellow_values is not None and args.count != 1:
        parser.error("--yellow-values requires --count 1")
    if args.max_faces < 4:
        parser.error("--max-faces must be at least 4")
    if args.texture_resolution < 16:
        parser.error("--texture-resolution must be at least 16")
    if not args.generator.is_file():
        parser.error(f"Blender generator not found: {args.generator}")
    try:
        args.blender = find_blender(args.blender)
    except FileNotFoundError as error:
        parser.error(str(error))
    args.generator = args.generator.resolve()
    args.output_dir = args.output_dir.resolve()
    if args.blend:
        args.blend = args.blend.resolve()
        if not args.blend.is_file():
            parser.error(f"Source blend not found: {args.blend}")
    return args


def shift_berry_top_to_origin(output_dir):
    """Recenter berry OBJ vertices on Z only, placing each mesh's pedicel pole at z=0."""
    manifest_path = output_dir / "manifest.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    for record in manifest["meshes"]:
        if record.get("part") == "leaves":
            continue
        mesh_path = output_dir / record["file"]
        lines = mesh_path.read_text(encoding="utf-8").splitlines()
        vertices = [line.split() for line in lines if line.startswith("v ")]
        if not vertices:
            raise ValueError(f"No vertices in generated berry: {mesh_path}")
        top_z = max(float(fields[3]) for fields in vertices)
        shifted = []
        for line in lines:
            if line.startswith("v "):
                fields = line.split()
                fields[3] = f"{float(fields[3]) - top_z:.9g}"
                line = " ".join(fields)
            shifted.append(line)
        mesh_path.write_text("\n".join(shifted) + "\n", encoding="utf-8")

def main():
    args = parse_args()
    rng = random.Random(args.seed)
    variants = []
    for index in range(1, len(args.yellow_values) + 1 if args.yellow_values else args.count + 1):
        if args.yellow_values and index > 1:
            parameters = dict(variants[0]["parameters"])
            parameters["Material/Down yellow color fac"] = args.yellow_values[index - 1]
        else:
            parameters = {
                "Divots/Seed": rng.randrange(0, 2**31 - 1),
                "Noise shape/W": round(rng.uniform(0.0, 100.0), 6),
                "Main/Scale all": 1.12,
                "Main/Subdivide": 6,
                "Leaves/On\\off leaves": False,
                "Material/Down yellow color fac": (args.yellow_values[0] if args.yellow_values
                                                   else round(rng.uniform(*args.yellow_range), 6)),
            }
        variants.append({
            "name": f"berry_{index:04d}",
            "parameters": parameters,
        })

    args.output_dir.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="strawberry_variants_") as tmp:
        config = Path(tmp) / "variants.json"
        config.write_text(json.dumps({"variants": variants}, indent=2), encoding="utf-8")
        command = [sys.executable, str(args.generator), "--blender", args.blender,
                   "--config", str(config), "--output-dir", str(args.output_dir),
                   "--max-faces", str(args.max_faces), "--bake-textures",
                   "--texture-resolution", str(args.texture_resolution)]
        if args.blend:
            command.extend(["--blend", str(args.blend)])
        if args.overwrite:
            command.append("--overwrite")
        subprocess.run(command, check=True)

    # Put the physical top of each generated berry at its OBJ origin on Z.
    shift_berry_top_to_origin(args.output_dir)

    # Verify the same asset contract used by the whole-plant generator.
    assets = load_berries(args.output_dir, args.output_dir)
    if len(assets) != len(variants):
        raise ValueError(f"Expected {len(variants)} berries, got {len(assets)}")

    print(f"Generated {len(variants)} berries in {args.output_dir}")


if __name__ == "__main__":
    main()
