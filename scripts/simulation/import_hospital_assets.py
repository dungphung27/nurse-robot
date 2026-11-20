#!/usr/bin/env python3
"""Import the already downloaded AWS Hospital World from a local checkout.

Default: symlink model directories to avoid duplicating large 3D assets.
--copy: copy models so the resulting workspace can be packed/moved standalone.
"""
import argparse
import re
import shutil
from pathlib import Path
from xml.etree import ElementTree as ET


def used_model_names(file: Path):
    data = file.read_text(encoding='utf-8')
    return set(re.findall(r'model://([^/<>\\" ]+)', data))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--source', type=Path, default=Path.home() / 'Downloads/d_hospital_world')
    parser.add_argument('--workspace', type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument('--copy', action='store_true', help='Make workspace standalone (may consume significant disk space)')
    args = parser.parse_args()
    source = args.source.expanduser().resolve()
    sim = args.workspace.expanduser().resolve() / 'src/mecanum_simulation'
    src_world = source / 'worlds/hospital.world'
    if not src_world.is_file():
        parser.error(f'Missing {src_world}')
    try:
        ET.parse(src_world)
    except ET.ParseError as e:
        parser.error(f'Invalid hospital world: {e}')
    dest_world = sim / 'worlds/hospital.world'
    dest_world.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(src_world, dest_world)

    source_paths = [source / 'models', source / 'fuel_models']
    output = sim / 'models'
    output.mkdir(parents=True, exist_ok=True)
    pending = list(used_model_names(src_world))
    done = set()
    absent = []
    count = 0
    while pending:
        name = pending.pop()
        if name in done:
            continue
        done.add(name)
        # Standard Gazebo builtins are provided by Gazebo package itself.
        if name in ('sun', 'ground_plane'):
            continue
        candidates = [folder / name for folder in source_paths]
        src = next((candidate for candidate in candidates if (candidate / 'model.sdf').exists()), None)
        if src is None:
            absent.append(name)
            continue
        dst = output / name
        if dst.is_symlink() or dst.exists():
            if dst.is_symlink() and dst.resolve() == src.resolve() and not args.copy:
                pass
            else:
                print(f'KEEP existing: {dst} (remove manually to replace)')
                continue
        else:
            if args.copy:
                shutil.copytree(src, dst, symlinks=False)
            else:
                dst.symlink_to(src, target_is_directory=True)
            count += 1
        for sdf in src.glob('*.sdf'):
            pending.extend(used_model_names(sdf) - done)
    print(f'World: {dest_world}')
    print(f'New model directories: {count} ({"copies" if args.copy else "symlinks"})')
    print(f'Total models referenced: {len(done)}')
    if absent:
        print('Missing model folders:', ', '.join(sorted(absent)))
        print('Download missing Fuel models from the original AWS repository.')
        raise SystemExit(2)
    print('OK: hospital world imported into workspace.')


if __name__ == '__main__':
    main()
