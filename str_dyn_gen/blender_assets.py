"""Load the textured, Z-up / tip-down OBJ batches produced by Blender."""
from dataclasses import dataclass
import json
import math
from pathlib import Path
import shutil


@dataclass(frozen=True)
class BerryAsset:
    path: Path
    low: tuple
    high: tuple
    attachment: tuple

    def fit(self, diameter):
        """Scale the berry and align its mesh pedicel point with the stem endpoint."""
        scale = diameter / max(self.high[i] - self.low[i] for i in (0, 1))
        # Blender OBJ's minimum-Z pole is the pedicel end; turn the berry
        # over so its body hangs below the stem.
        anchor = self.attachment
        # For a 180-degree X rotation, R(anchor)=(x,-y,-z). Translate
        # that exact mesh point to the fruit link origin (stem endpoint).
        offset = (-anchor[0] * scale, anchor[1] * scale,
                  anchor[2] * scale)
        pose = ' '.join(map(str, offset)) + ' 3.141593 0 0'
        return scale, pose


def local_file(root, relative):
    path = (root / relative).resolve()
    if not path.is_relative_to(root.resolve()) or not path.is_file():
        raise ValueError(f'Missing or external strawberry asset: {relative}')
    return path


def load_berries(directory, destination):
    """Validate a batch and copy its OBJ/MTL/PNG dependencies into the model.

    The manifest is authoritative, so stale OBJ files from older batches are
    never sampled. Leaves-only records are excluded. Berries must be baked.
    """
    root = Path(directory).resolve()
    manifest = json.loads((root / 'manifest.json').read_text(encoding='utf-8'))
    assets, files = [], set()
    for record in manifest['meshes']:
        if record.get('part') == 'leaves':
            continue
        path = local_file(root, record['file'])
        if path.suffix.lower() != '.obj':
            raise ValueError(f'Expected OBJ strawberry: {path}')
        low, high = [math.inf] * 3, [-math.inf] * 3
        vertices = []
        materials = []
        for line in path.read_text(encoding='utf-8').splitlines():
            fields = line.split()
            if not fields:
                continue
            if fields[0] == 'v':
                xyz = list(map(float, fields[1:4]))
                if len(xyz) != 3 or not all(map(math.isfinite, xyz)):
                    raise ValueError(f'Invalid vertex: {path}')
                vertices.append(xyz)
                low = [min(a, b) for a, b in zip(low, xyz)]
                high = [max(a, b) for a, b in zip(high, xyz)]
            elif fields[0] == 'mtllib':
                materials.append(local_file(root, path.parent.relative_to(root) / line.strip()[7:].strip()))
        if not all(math.isfinite(a) and b > a for a, b in zip(low, high)):
            raise ValueError(f'Empty or flat strawberry: {path}')
        if not materials:
            raise ValueError(f'Strawberry OBJ must reference an MTL material: {path}')
        texture = local_file(root, record['texture']) if record.get('texture') else None
        mapped_textures = set()
        for material in materials:
            for line in material.read_text(encoding='utf-8').splitlines():
                if line.strip().startswith('map_Kd '):
                    mapped_textures.add(local_file(root, material.parent.relative_to(root) / line.strip()[7:].strip()))
        if texture is not None and texture not in mapped_textures:
            raise ValueError(f'MTL does not reference baked texture: {path}')
        files.update([path, *materials, *mapped_textures])
        if texture is not None:
            files.add(texture)
        # The OBJ origin is arbitrary. Find the actual low-Z pole (the
        # pedicel end in these Blender exports) and average vertices in a
        # thin cap to estimate its physical center rather than bbox center.
        cap = low[2] + (high[2] - low[2]) * 0.01
        pole = [v for v in vertices if v[2] <= cap]
        attachment = tuple(sum(v[i] for v in pole) / len(pole) for i in range(3))
        assets.append(BerryAsset(Path(destination).resolve() / path.relative_to(root),
                                 tuple(low), tuple(high), attachment))
    if not assets:
        raise ValueError(f'No strawberry bodies in {root / "manifest.json"}')
    for source in sorted(files):
        target = Path(destination).resolve() / source.relative_to(root)
        target.parent.mkdir(parents=True, exist_ok=True)
        if source != target:
            shutil.copy2(source, target)
    base_texture = root.parent.parent / 'Strawberry' / 'Strawberry' / 'Textures' / 'Strawberry.Base_color.png'
    if base_texture.is_file():
        for mtl in (Path(destination).resolve()).rglob('*.mtl'):
            content = mtl.read_text(encoding='utf-8', errors='replace')
            if 'map_Kd ' not in content:
                texture_target = mtl.parent / 'strawberry_base_color.png'
                shutil.copy2(base_texture, texture_target)
                mtl.write_text(content.rstrip() + f'\nmap_Kd {texture_target.name}\n', encoding='utf-8')
    return assets
