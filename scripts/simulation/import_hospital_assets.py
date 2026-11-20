#!/usr/bin/env python3
"""Copy the AWS RoboMaker Hospital World used assets into the ROS workspace.

The Downloads checkout is an IMPORT SOURCE ONLY. The installed runtime has
no dependency on it and symlinks to it are not allowed.

Example:
 python3 scripts/simulation/import_hospital_assets.py \
   --source ~/Downloads/d_hospital_world \
   --workspace ~/Projects/mecanum_robot_ws
 python3 scripts/simulation/import_hospital_assets.py \
   --workspace ~/Projects/mecanum_robot_ws --check
"""
from __future__ import annotations

import argparse
import json
import re
import shutil
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

STANDARD_GAZEBO_MODELS = {'sun', 'ground_plane'}
MODEL_RE = re.compile(r'model://([^/<>"\s]+)')


def model_names(path: Path) -> set[str]:
    return set(MODEL_RE.findall(path.read_text(encoding='utf-8', errors='replace')))


def xml_files(folder: Path):
    yield from folder.rglob('*.sdf')
    yield from folder.rglob('*.world')
    yield from folder.rglob('*.config')


def ensure_no_links(folder: Path) -> list[Path]:
    return [p for p in folder.rglob('*') if p.is_symlink()]


def check(sim: Path) -> bool:
    world = sim / 'worlds/hospital.world'
    dest = sim / 'models/hospital'
    errors = []
    if not world.is_file():
        errors.append(f'world missing: {world}')
    else:
        try:
            ET.parse(world)
        except ET.ParseError as ex:
            errors.append(f'world XML invalid: {ex}')
    if not dest.is_dir():
        errors.append(f'model root missing: {dest}')
    if errors:
        for e in errors:
            print('[ERROR]', e)
        return False

    pending = list(model_names(world) - STANDARD_GAZEBO_MODELS)
    done = set()
    while pending:
        name = pending.pop()
        if name in done or name in STANDARD_GAZEBO_MODELS:
            continue
        done.add(name)
        folder = dest / name
        if not folder.is_dir() or folder.is_symlink():
            errors.append(f'missing/linked model: {folder}')
            continue
        if not (folder / 'model.sdf').is_file():
            errors.append(f'missing model.sdf: {folder}')
            continue
        if not (folder / 'model.config').is_file():
            errors.append(f'missing model.config: {folder}')
        for f in xml_files(folder):
            if f.suffix in {'.sdf', '.world'}:
                try:
                    ET.parse(f)
                except ET.ParseError as ex:
                    errors.append(f'invalid XML: {f}: {ex}')
            pending.extend(model_names(f) - done - STANDARD_GAZEBO_MODELS)
    links = ensure_no_links(dest)
    if links:
        errors.extend(f'symlink found (not self-contained): {x}' for x in links)
    if errors:
        for e in errors:
            print('[ERROR]', e)
        return False
    print(f'[OK] World: {world}')
    print(f'[OK] {len(done)} referenced model directories are bundled under {dest}')
    print('[OK] No symbolic links inside hospital assets')
    return True


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--source', type=Path, default=Path.home() / 'Downloads/d_hospital_world',
                    help='One-time local source checkout')
    ap.add_argument('--workspace', type=Path,
                    default=Path(__file__).resolve().parents[2])
    ap.add_argument('--check', action='store_true', help='Validate bundled assets without Downloads')
    ap.add_argument('--refresh-models', action='store_true',
                    help='Replace previously copied hospital model directories (careful: overwrites edits)')
    # Compatibility with older invocation: copies are now the only mode.
    ap.add_argument('--copy', action='store_true', help='Deprecated: copying is always enabled')
    args = ap.parse_args()

    ws = args.workspace.expanduser().resolve()
    sim = ws / 'src/mecanum_simulation'
    if not (sim / 'package.xml').is_file():
        ap.error(f'Cannot identify mecanum_simulation package: {sim}')
    if args.check:
        sys.exit(0 if check(sim) else 2)

    source = args.source.expanduser().resolve()
    world_src = source / 'worlds/hospital.world'
    if not world_src.is_file():
        ap.error(f'Source world missing: {world_src}')
    try:
        ET.parse(world_src)
    except ET.ParseError as ex:
        ap.error(f'Source world XML invalid: {ex}')
    model_sources = (source / 'models', source / 'fuel_models')
    dest = sim / 'models/hospital'
    dest.mkdir(parents=True, exist_ok=True)
    pending = list(model_names(world_src) - STANDARD_GAZEBO_MODELS)
    done = set()
    missing = []
    resolved = {}
    while pending:
        name = pending.pop()
        if name in done or name in STANDARD_GAZEBO_MODELS:
            continue
        done.add(name)
        src = next((p / name for p in model_sources if (p / name / 'model.sdf').is_file()), None)
        if src is None:
            missing.append(name)
            continue
        resolved[name] = src
        for f in xml_files(src):
            pending.extend(model_names(f) - done - STANDARD_GAZEBO_MODELS)
    if missing:
        print('[ERROR] Source is missing model(s):', ', '.join(sorted(missing)))
        print('Download all models from AWS Hospital World before importing.')
        sys.exit(2)

    for name, src in sorted(resolved.items()):
        target = dest / name
        # Replacing the OLD importer symlinks inside the new folder is safe;
        # copying the directory tree ensures all meshes/textures stay together.
        if target.is_symlink():
            target.unlink()
        elif target.exists() and args.refresh_models:
            shutil.rmtree(target)
        if not target.exists():
            shutil.copytree(src, target, symlinks=False)
            print('[COPIED]', name)
        else:
            print('[KEPT]  ', name)

        # Remove legacy links previously created at models/<name> by the old
        # importer, but ONLY when they point into the provided AWS checkout.
        legacy = sim / 'models' / name
        if legacy.is_symlink():
            old_target = legacy.resolve(strict=False)
            if any(old_target == (root / name).resolve(strict=False) for root in model_sources):
                legacy.unlink()
                print('[REMOVED obsolete external symlink]', legacy)

    world_dest = sim / 'worlds/hospital.world'
    world_dest.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(world_src, world_dest)

    licenses = dest / '_licenses'
    licenses.mkdir(exist_ok=True)
    for name in ('LICENSE', 'NOTICE'):
        doc = source / name
        if doc.is_file():
            shutil.copy2(doc, licenses / f'AWS_HOSPITAL_{name}')
    (dest / 'ASSET_MANIFEST.json').write_text(json.dumps({
        'upstream': 'aws-robotics/aws-robomaker-hospital-world (local checkout)',
        'world': 'worlds/hospital.world',
        'models': sorted(resolved),
        'note': 'Bundled model folders must remain intact; preserve upstream notices and model licenses.'
    }, indent=2) + '\n', encoding='utf-8')

    if not check(sim):
        sys.exit(2)
    print('Hospital assets are self-contained. Downloads source is no longer needed at runtime.')


if __name__ == '__main__':
    main()
