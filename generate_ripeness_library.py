"""Generate shared berry meshes and baked textures across a ripeness range."""

import argparse
import os
from pathlib import Path
import random
import shutil
import sys
import textwrap

from str_dyn_gen.berry_ripeness_library import generate_berry_variants


class ProgressDisplay:
    """Two progress bars with the current Blender export's live log beneath."""

    def __init__(self, seed_total: int, texture_total: int):
        self.seed_total = seed_total
        self.texture_total = texture_total
        self.seed_done = 0
        self.texture_done = 0
        self.seed_name = 'Textures'
        self.shape_seed = None
        self.ripeness = None
        self.logs = []
        self.interactive = sys.stdout.isatty()
        self.color = self.interactive and 'NO_COLOR' not in os.environ
        self.closed = False
        if self.interactive:
            sys.stdout.write('\033[?1049h\033[?25l')
            self.render()
        else:
            print(self.bar('Mesh seeds', 0, seed_total))

    def bar(self, label: str, current: int, total: int, width: int = 24) -> str:
        filled = round(width * current / total) if total else width
        bar = '#' * filled + '-' * (width - filled)
        if self.color:
            hue = '\033[32m' if current == total else '\033[36m'
            bar = f'{hue}{bar}\033[0m'
        return f'{label:<22} [{bar}] {current}/{total}'

    def start_texture(self, seed_index: int, seed_name: str, shape_seed: int,
                      texture_index: int, ripeness: float):
        self.seed_done = seed_index - 1
        self.texture_done = texture_index - 1
        self.seed_name = seed_name
        self.shape_seed = shape_seed
        self.ripeness = ripeness
        self.logs.clear()
        if self.interactive:
            self.render()
        else:
            print(f'\n{seed_name}: shape seed {shape_seed}, ripeness {ripeness}', flush=True)
            print(self.bar('Mesh seeds', self.seed_done, self.seed_total))
            print(self.bar(f'{seed_name} textures', self.texture_done, self.texture_total))

    def log(self, line: str):
        if self.interactive:
            self.logs.append(line)
            self.render()
        else:
            print(line, flush=True)

    def finish_texture(self, texture_index: int):
        self.texture_done = texture_index
        if self.interactive:
            self.render()
        else:
            print(self.bar(f'{self.seed_name} textures', self.texture_done, self.texture_total), flush=True)

    def finish_seed(self, seed_index: int):
        self.seed_done = seed_index
        if self.interactive:
            self.render()
        else:
            print(self.bar('Mesh seeds', self.seed_done, self.seed_total), flush=True)

    def _log_color(self, line: str) -> str:
        if not self.color:
            return line
        if 'Error' in line or 'Traceback' in line or 'error:' in line.lower():
            return f'\033[31m{line}\033[0m'
        if line.startswith('Resolved texture'):
            return f'\033[2m{line}\033[0m'
        if line.startswith('Info:'):
            return f'\033[33m{line}\033[0m'
        if line.startswith(('Blender quit', 'Generated 1 berries')):
            return f'\033[32m{line}\033[0m'
        return line

    def render(self):
        if not self.interactive:
            return
        columns, rows = shutil.get_terminal_size((100, 30))
        bar_width = max(8, min(24, columns - 42))
        header = f'{self.seed_name} | shape seed {self.shape_seed} | ripeness {self.ripeness}'
        if self.color:
            header = f'\033[35m{header}\033[0m'
        log_lines = []
        for line in self.logs:
            parts = textwrap.wrap(line, width=max(20, columns - 1),
                                  break_long_words=True, break_on_hyphens=False) or ['']
            log_lines.extend(parts)
        visible = log_lines[-max(1, rows - 5):]
        content = [self.bar('Mesh seeds', self.seed_done, self.seed_total, bar_width),
                   self.bar(f'{self.seed_name} textures', self.texture_done,
                            self.texture_total, bar_width), header, '',
                   *(self._log_color(line) for line in visible)]
        sys.stdout.write('\033[H\033[J' + '\n'.join(content))
        sys.stdout.flush()

    def close(self):
        if self.interactive and not self.closed:
            sys.stdout.write('\033[?25h\033[?1049l')
            sys.stdout.flush()
        self.closed = True


def ripeness_values(start: float, stop: float, step: float) -> list[float]:
    if step <= 0 or stop < start:
        raise ValueError('ripeness range requires stop >= start and step > 0')
    values, value = [], start
    while value <= stop + step * 1e-9:
        values.append(round(value, 6))
        value += step
    return values


def generate_library(library_dir: Path, seeds: int, values: list[float], seed: int,
                     **generator_options):
    if seeds < 1:
        raise ValueError('seeds must be at least 1')
    rng = random.Random(seed)
    results = []
    display = ProgressDisplay(seeds, len(values))
    try:
        for index in range(1, seeds + 1):
            mesh_seed = f'seed{index}'
            shape_seed = rng.randrange(0, 2**31 - 1)
            completed = 0
            def update_texture(event, ripeness):
                nonlocal completed
                if event == 'start':
                    display.start_texture(index, mesh_seed, shape_seed, completed + 1, ripeness)
                else:
                    completed += 1
                    display.finish_texture(completed)
            results.extend(generate_berry_variants(
                library_dir, mesh_seed, values, shape_seed=shape_seed,
                log_callback=display.log, progress_callback=update_texture,
                **generator_options))
            display.finish_seed(index)
    except Exception:
        recent = display.logs[-20:]
        display.close()
        if display.interactive and recent:
            print('Last Blender output:\n' + '\n'.join(recent), file=sys.stderr)
        raise
    finally:
        display.close()
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, default=Path('berry_library'))
    parser.add_argument('--seeds', type=int, default=10, help='unique procedural mesh count')
    parser.add_argument('--ripeness-range', type=float, nargs=3, default=(40, 100, 10),
                        metavar=('START', 'STOP', 'STEP'))
    parser.add_argument('--seed', type=int, default=42, help='repeatable geometry seeds')
    parser.add_argument('--blender', default='blender')
    parser.add_argument('--generator', type=Path)
    parser.add_argument('--blend', type=Path)
    parser.add_argument('--texture-resolution', type=int, default=2048)
    parser.add_argument('--max-faces', type=int, default=12000)
    args = parser.parse_args()
    values = ripeness_values(*args.ripeness_range)
    options = {'blender': args.blender, 'texture_resolution': args.texture_resolution,
               'max_faces': args.max_faces}
    if args.generator:
        options['generator'] = args.generator
    if args.blend:
        options['blend'] = args.blend
    outputs = generate_library(args.output_dir, args.seeds, values, args.seed, **options)
    print(f'Generated {len(outputs)} mesh/texture pairs in {args.output_dir.resolve()}')


if __name__ == '__main__':
    main()
