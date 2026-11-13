"""Select fruit meshes and textures within each branch's ripeness interval."""

from dataclasses import dataclass
from pathlib import Path

try:
    from .berry_ripeness_library import _ripeness_key, generate_missing_texture
    from .blender_assets import BerryAsset, load_ripeness_library
except ImportError:  # plant generator is also run directly as a script
    from berry_ripeness_library import _ripeness_key, generate_missing_texture
    from blender_assets import BerryAsset, load_ripeness_library


@dataclass(frozen=True)
class BerrySelection:
    asset: BerryAsset
    ripeness: str


class RipenessBerrySelector:
    def __init__(self, library_dir, destination, rng):
        self.library_dir = Path(library_dir).resolve()
        self.destination = Path(destination).resolve()
        self.rng = rng
        self.assets = load_ripeness_library(self.library_dir, self.destination)
        self.by_ripeness = {}
        for asset in self.assets:
            value = asset.path.parent.name.rsplit('__ripeness', 1)[1].removesuffix('textures')
            self.by_ripeness.setdefault(value, []).append(asset)
        for pool in self.by_ripeness.values():
            rng.shuffle(pool)
        self.positions = {value: 0 for value in self.by_ripeness}

    def select(self, branch_range, step=2):
        low, high = branch_range
        if low == high:
            ripeness = low
        else:
            choices = list(range(low, high + 1, step))
            ripeness = self.rng.choice(choices)
        key = _ripeness_key(ripeness)
        if key not in self.by_ripeness:
            seeds = sorted((self.library_dir / 'meshes').glob('*.obj'))
            if not seeds:
                raise ValueError(f'No shared berry meshes in {self.library_dir}')
            seed = self.rng.choice(seeds).stem
            generate_missing_texture(self.library_dir, seed, ripeness)
            pool = load_ripeness_library(self.library_dir, self.destination, key)
            self.rng.shuffle(pool)
            self.by_ripeness[key] = pool
            self.positions[key] = 0
            self.assets.extend(pool)
        pool = self.by_ripeness[key]
        position = self.positions[key]
        if position >= len(pool):
            self.rng.shuffle(pool)
            position = 0
        self.positions[key] = position + 1
        return BerrySelection(pool[position], key)
