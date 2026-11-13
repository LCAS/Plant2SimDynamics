"""Store original-generator berry meshes with ripeness-specific textures.

Geometry, baking, and origin adjustment all run through
``generate_blender_strawberries.py``. This module only organizes its outputs.
"""

from __future__ import annotations

import json
import math
import re
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_WRAPPER = ROOT / "generate_blender_strawberries.py"
DEFAULT_GENERATOR = ROOT.parent / "synt_strawberry_picker" / "batch_generate_strawberries.py"


def _ripeness_key(ripeness: int | float) -> str:
    value = float(ripeness)
    if not math.isfinite(value):
        raise ValueError("ripeness must be finite")
    return str(int(value)) if value.is_integer() else str(value).replace(".", "p")


def ripeness_texture_dir(library_dir: str | Path, ripeness: int | float) -> Path:
    return Path(library_dir) / f"ripeness{_ripeness_key(ripeness)}textures"


def _geometry_lines(path: Path) -> list[str]:
    """Compare mesh data while ignoring export-specific filenames and object names."""
    return [line for line in path.read_text(encoding="utf-8").splitlines()
            if not line.startswith(("mtllib ", "o "))]


def generate_berry_variant(
    library_dir: str | Path,
    seed: str,
    ripeness: int | float,
    *,
    shape_seed: int,
    shape_parameters: dict | None = None,
    blender: str = "blender",
    generator: str | Path = DEFAULT_GENERATOR,
    blend: str | Path | None = None,
    texture_resolution: int = 2048,
    max_faces: int = 12000,
    overwrite_texture: bool = False,
    log_callback=None,
) -> dict[str, Path]:
    """Run the original wrapper, keeping one OBJ/MTL and one PNG per ripeness.

    The same shape seed must yield identical geometry at every ripeness.
    A mismatch raises an error instead of pairing a texture with wrong UVs.
    """
    if not seed or not all(c.isalnum() or c in "_-" for c in seed):
        raise ValueError("seed must contain only letters, digits, '_' or '-'")
    if shape_parameters:
        raise ValueError("shape_parameters are unsupported by the original batch wrapper")
    root = Path(library_dir).resolve()
    mesh_path = root / "meshes" / f"{seed}.obj"
    material_path = mesh_path.with_suffix(".mtl")
    metadata_path = mesh_path.with_suffix(".json")
    texture_path = ripeness_texture_dir(root, ripeness) / f"{seed}.png"
    metadata = {"shape_seed": int(shape_seed), "max_faces": int(max_faces),
                "texture_resolution": int(texture_resolution),
                "scale_policy": "fixed_1.12",
                "generator": str(Path(generator).resolve()),
                "blend": str(Path(blend).resolve()) if blend is not None else None,
                "blender": blender}
    if metadata_path.is_file():
        existing = json.loads(metadata_path.read_text(encoding="utf-8"))
        existing.setdefault("blender", "blender")
        if existing != metadata:
            raise ValueError(f"Geometry settings differ for {seed}; use a new library directory")
    if (metadata_path.is_file() and texture_path.is_file() and mesh_path.is_file()
            and material_path.is_file() and not overwrite_texture):
        if log_callback:
            log_callback(f'Reusing existing {seed} texture for ripeness {ripeness}')
        return {"mesh": mesh_path, "material": material_path, "texture": texture_path}

    with tempfile.TemporaryDirectory(prefix="berry_ripeness_") as tmp:
        output = Path(tmp)
        command = [sys.executable, str(DEFAULT_WRAPPER), "--count", "1", "--seed", str(shape_seed),
                   "--yellow-range", str(float(ripeness)), str(float(ripeness)),
                   "--output-dir", str(output), "--blender", blender,
                   "--generator", str(generator), "--max-faces", str(max_faces),
                   "--texture-resolution", str(texture_resolution)]
        if blend is not None:
            command.extend(["--blend", str(blend)])
        if log_callback:
            recent = []
            with subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                  text=True, bufsize=1, errors='replace') as process:
                for line in process.stdout:
                    clean = line.rstrip('\r\n').replace('\r', '')
                    recent.append(clean)
                    if len(recent) > 200:
                        recent.pop(0)
                    log_callback(clean)
                returncode = process.wait()
            if returncode:
                raise subprocess.CalledProcessError(returncode, command, output='\n'.join(recent))
        else:
            completed = subprocess.run(command, capture_output=True, text=True)
            if completed.returncode:
                if completed.stdout:
                    print(completed.stdout, file=sys.stderr, end="")
                if completed.stderr:
                    print(completed.stderr, file=sys.stderr, end="")
                raise subprocess.CalledProcessError(completed.returncode, command,
                                                    output=completed.stdout, stderr=completed.stderr)

        manifest = json.loads((output / "manifest.json").read_text(encoding="utf-8"))
        records = [record for record in manifest["meshes"] if record.get("part") != "leaves"]
        if len(records) != 1 or not records[0].get("texture"):
            raise ValueError("Original generator did not export one textured berry")
        record = records[0]
        source_obj = output / record["file"]
        source_mtl = source_obj.with_suffix(".mtl")
        source_texture = output / record["texture"]
        if not all(path.is_file() for path in (source_obj, source_mtl, source_texture)):
            raise FileNotFoundError("Original generator exported an incomplete OBJ/MTL/PNG set")
        if mesh_path.exists():
            if _geometry_lines(mesh_path) != _geometry_lines(source_obj):
                raise ValueError(f"Existing mesh {mesh_path} has different geometry; use a new seed/library")
        else:
            mesh_path.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source_obj, mesh_path)
            obj_text = mesh_path.read_text(encoding="utf-8")
            mesh_path.write_text(obj_text.replace(f"mtllib {source_mtl.name}",
                                                  f"mtllib {material_path.name}", 1), encoding="utf-8")
        if not material_path.is_file():
            shutil.copy2(source_mtl, material_path)
        metadata_path.write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")
        texture_path.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source_texture, texture_path)

    return {"mesh": mesh_path, "material": material_path, "texture": texture_path}


def generate_berry_variants(
    library_dir: str | Path, seed: str, ripeness_values: list[float], *,
    shape_seed: int, blender: str = "blender", generator: str | Path = DEFAULT_GENERATOR,
    blend: str | Path | None = None, texture_resolution: int = 2048,
    max_faces: int = 12000, log_callback=None, progress_callback=None,
) -> list[dict[str, Path]]:
    """Bake all missing textures for one shape in a single Blender process."""
    if not seed or not all(c.isalnum() or c in "_-" for c in seed):
        raise ValueError("seed must contain only letters, digits, '_' or '-'")
    if not ripeness_values or len({_ripeness_key(v) for v in ripeness_values}) != len(ripeness_values):
        raise ValueError("ripeness values must be nonempty and unique")
    root = Path(library_dir).resolve()
    mesh_path = root / "meshes" / f"{seed}.obj"
    material_path = mesh_path.with_suffix(".mtl")
    metadata_path = mesh_path.with_suffix(".json")
    metadata = {"shape_seed": int(shape_seed), "max_faces": int(max_faces),
                "texture_resolution": int(texture_resolution), "scale_policy": "fixed_1.12",
                "generator": str(Path(generator).resolve()),
                "blend": str(Path(blend).resolve()) if blend is not None else None,
                "blender": blender}
    if metadata_path.is_file():
        existing = json.loads(metadata_path.read_text(encoding="utf-8"))
        existing.setdefault("blender", "blender")
        if existing != metadata:
            raise ValueError(f"Geometry settings differ for {seed}; use a new library directory")
    elif mesh_path.exists() or material_path.exists():
        raise ValueError(f"Unverified mesh exists for {seed}; use a new library directory")
    paths = [ripeness_texture_dir(root, value) / f"{seed}.png" for value in ripeness_values]
    missing = [(value, path) for value, path in zip(ripeness_values, paths)
               if not (metadata_path.is_file() and mesh_path.is_file()
                       and material_path.is_file() and path.is_file())]
    for value, path in zip(ripeness_values, paths):
        if path.is_file() and (value, path) not in missing and progress_callback:
            progress_callback("start", value)
            progress_callback("done", value)
    if not missing:
        return [{"mesh": mesh_path, "material": material_path, "texture": path} for path in paths]

    with tempfile.TemporaryDirectory(prefix="berry_ripeness_batch_") as tmp:
        output = Path(tmp)
        command = [sys.executable, str(DEFAULT_WRAPPER), "--count", "1", "--seed", str(shape_seed),
                   "--yellow-values", *(str(float(value)) for value, _ in missing),
                   "--output-dir", str(output), "--blender", blender,
                   "--generator", str(generator), "--max-faces", str(max_faces),
                   "--texture-resolution", str(texture_resolution)]
        if blend is not None:
            command.extend(["--blend", str(blend)])
        recent = []
        with subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                              text=True, bufsize=1, errors="replace") as process:
            for line in process.stdout:
                clean = line.rstrip("\r\n").replace("\r", "")
                recent.append(clean)
                if len(recent) > 200:
                    recent.pop(0)
                started = re.match(r"^\[berry_(\d+)\] applying parameters", clean)
                finished = re.match(r"^\[berry_(\d+)\] \d+ vertices,", clean)
                if started and progress_callback:
                    progress_callback("start", missing[int(started.group(1)) - 1][0])
                if log_callback:
                    log_callback(clean)
                if finished and progress_callback:
                    progress_callback("done", missing[int(finished.group(1)) - 1][0])
            returncode = process.wait()
        if returncode:
            raise subprocess.CalledProcessError(returncode, command, output="\n".join(recent))

        manifest = json.loads((output / "manifest.json").read_text(encoding="utf-8"))
        records = [record for record in manifest["meshes"] if record.get("part") != "leaves"]
        if len(records) != len(missing):
            raise ValueError(f"Original generator exported {len(records)} berries; expected {len(missing)}")
        sources = []
        for record in records:
            source_obj = output / record["file"]
            source_mtl = source_obj.with_suffix(".mtl")
            source_texture = output / record["texture"]
            if not all(p.is_file() for p in (source_obj, source_mtl, source_texture)):
                raise FileNotFoundError("Original generator exported an incomplete OBJ/MTL/PNG set")
            if mesh_path.is_file() and _geometry_lines(mesh_path) != _geometry_lines(source_obj):
                raise ValueError(f"Existing mesh {mesh_path} has different geometry")
            sources.append((source_obj, source_mtl, source_texture))
        reference = _geometry_lines(sources[0][0])
        if any(_geometry_lines(source_obj) != reference for source_obj, _, _ in sources[1:]):
            raise ValueError(f"Ripeness variants for {seed} produced different geometry")
        if not mesh_path.is_file():
            mesh_path.parent.mkdir(parents=True, exist_ok=True)
            source_obj, source_mtl, _ = sources[0]
            shutil.copy2(source_obj, mesh_path)
            mesh_path.write_text(mesh_path.read_text(encoding="utf-8").replace(
                f"mtllib {source_mtl.name}", f"mtllib {material_path.name}", 1), encoding="utf-8")
        if not material_path.is_file():
            shutil.copy2(sources[0][1], material_path)
        for (_, _, source_texture), (_, texture_path) in zip(sources, missing):
            texture_path.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source_texture, texture_path)
        metadata_path.write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")
    return [{"mesh": mesh_path, "material": material_path, "texture": path} for path in paths]


def generate_missing_texture(library_dir: str | Path, seed: str, ripeness: int | float) -> Path:
    """Bake a missing ripeness PNG from the stored geometry settings."""
    root = Path(library_dir).resolve()
    metadata_path = root / "meshes" / f"{seed}.json"
    if not metadata_path.is_file():
        raise ValueError(f"Missing shape-seed metadata for {seed}; regenerate this library with generate_ripeness_library.py")
    settings = json.loads(metadata_path.read_text(encoding="utf-8"))
    return generate_berry_variant(
        root, seed, ripeness, shape_seed=settings["shape_seed"],
        max_faces=settings["max_faces"], texture_resolution=settings["texture_resolution"],
        generator=settings["generator"], blend=settings["blend"],
        blender=settings.get("blender", "blender"))["texture"]
