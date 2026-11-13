import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from str_dyn_gen.blender_assets import load_berries, load_ripeness_library
from generate_ripeness_library import ripeness_values


class BlenderIntegration(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.batch = self.root / 'batch'
        self.batch.mkdir()
        (self.batch / 'berry.obj').write_text(
            'mtllib berry.mtl\nv 9 19 28\nv 11 19 28\nv 10 21 28\nv 10 20 32\n'
            'usemtl berry\nf 1 3 2\nf 1 2 4\nf 2 3 4\nf 3 1 4\n')
        (self.batch / 'berry.mtl').write_text('newmtl berry\nmap_Kd berry.png\n')
        # Loader checks file references; rendering is tested separately with real assets.
        (self.batch / 'berry.png').write_bytes(b'fixture')
        (self.batch / 'manifest.json').write_text(json.dumps({'meshes': [
            {'file': 'berry.obj', 'texture': 'berry.png', 'part': 'all'}]}))

    def test_fit_and_copy(self):
        asset, = load_berries(self.batch, self.root / 'copied')
        scale, pose = asset.fit(.04)
        self.assertAlmostEqual(scale, .02)
        self.assertEqual(list(map(float, pose.split()[:3])), [0.0, 0.0, -0.029])
        self.assertTrue(asset.path.with_suffix('.png').exists())

    def test_missing_texture_rejected(self):
        (self.batch / 'berry.png').unlink()
        with self.assertRaises(ValueError):
            load_berries(self.batch, self.root / 'copied')

    def test_manifest_excludes_stale_files_and_leaves(self):
        manifest = json.loads((self.batch / 'manifest.json').read_text())
        manifest['meshes'].append({'part': 'leaves', 'file': 'unused.obj'})
        (self.batch / 'manifest.json').write_text(json.dumps(manifest))
        (self.batch / 'stale.obj').write_text('invalid old output')
        self.assertEqual(len(load_berries(self.batch, self.root / 'copied')), 1)

    def test_optimized_library_pairs_unique_mesh_with_each_texture(self):
        library = self.root / 'library'
        (library / 'meshes').mkdir(parents=True)
        (library / 'meshes' / 'seed1.obj').write_text(
            'v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 2\nusemtl berry\nf 1 2 3\n')
        for ripeness in (40, 60):
            folder = library / f'ripeness{ripeness}textures'
            folder.mkdir()
            (folder / 'seed1.png').write_bytes(b'fixture')
        assets = load_ripeness_library(library, self.root / 'model_assets')
        self.assertEqual(len(assets), 2)
        self.assertEqual(len({asset.path.parent for asset in assets}), 2)
        self.assertTrue(all(asset.path.is_file() for asset in assets))
        self.assertTrue(all(asset.path.with_suffix('.mtl').is_file() for asset in assets))

    def test_ripeness_range_generation(self):
        self.assertEqual(ripeness_values(40, 60, 10), [40, 50, 60])
        with self.assertRaises(ValueError):
            ripeness_values(60, 40, 10)

    def test_auto_fallback_and_explicit_missing_batch(self):
        command = [sys.executable, str(ROOT / 'str_dyn_gen/str_dyn_gen_beta_3.2.0.py'),
                   '--name', 'missing', '--output-dir', str(self.root), '--seed', '42',
                   '--strawberry-dir', str(self.root / 'absent')]
        subprocess.run(command, check=True, capture_output=True)
        tree = ET.parse(self.root / 'missing/model.sdf')
        self.assertFalse(any(el.text.endswith('.obj') for el in tree.findall('.//mesh/uri')))
        result = subprocess.run(command + ['--strawberry-source', 'blender'], capture_output=True, text=True)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('Cannot load Blender strawberries', result.stderr)

    def test_complete_plant(self):
        for mode in ('blender', 'legacy'):
            command = [sys.executable, str(ROOT / 'str_dyn_gen/str_dyn_gen_beta_3.2.0.py'),
                       '--name', mode, '--output-dir', str(self.root), '--seed', '42',
                       '--strawberry-source', mode, '--strawberry-dir', str(self.batch)]
            if mode == 'blender':
                command += ['--green-strawberry-dir', str(self.batch)]
            subprocess.run(command, check=True, capture_output=True, text=True)
            folder = self.root / mode
            tree = ET.parse(folder / 'model.sdf')
            bodies = [link for link in tree.findall('.//link')
                      if link.findtext('visual/geometry/mesh/uri', '').endswith('.obj')]
            self.assertEqual(bool(bodies), mode == 'blender')
            for link in bodies:
                uri = link.findtext('visual/geometry/mesh/uri')
                self.assertTrue(Path(uri).is_file())
                self.assertEqual(uri, link.findtext('collision/geometry/mesh/uri'))
                self.assertEqual(link.findtext('visual/pose'), link.findtext('collision/pose'))
                self.assertEqual(link.findtext('visual/geometry/mesh/scale'),
                                 link.findtext('collision/geometry/mesh/scale'))
                self.assertIsNotNone(link.find("visual[@name='visual_2']"))
            for name in ('model.config', f'{mode}_gz.world', f'{mode}_ign.sdf'):
                ET.parse(folder / name)
            first = (folder / 'model.sdf').read_bytes()
            subprocess.run(command, check=True, capture_output=True)
            self.assertEqual(first, (folder / 'model.sdf').read_bytes())

    def test_complete_plant_from_ripeness_library(self):
        library = self.root / 'library'
        (library / 'meshes').mkdir(parents=True)
        (library / 'meshes' / 'seed1.obj').write_text(
            'v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 2\nusemtl berry\nf 1 2 3\n')
        for ripeness in (40, 60):
            folder = library / f'ripeness{ripeness}textures'
            folder.mkdir()
            (folder / 'seed1.png').write_bytes(b'fixture')
        command = [sys.executable, str(ROOT / 'str_dyn_gen/str_dyn_gen_beta_3.2.0.py'),
                   '--name', 'library_plant', '--output-dir', str(self.root), '--seed', '42',
                   '--ripeness-library-dir', str(library)]
        subprocess.run(command, check=True, capture_output=True, text=True)
        tree = ET.parse(self.root / 'library_plant/model.sdf')
        bodies = [link for link in tree.findall('.//link')
                  if link.findtext('visual/geometry/mesh/uri', '').endswith('.obj')]
        self.assertTrue(bodies)
        self.assertTrue(all('__ripeness' in link.findtext('visual/geometry/mesh/uri')
                            for link in bodies))


if __name__ == '__main__':
    unittest.main()
