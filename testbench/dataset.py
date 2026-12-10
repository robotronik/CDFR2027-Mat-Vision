#!/usr/bin/env python3
"""Import and check local datasets for the repository. No SSH, Git writes or camera I/O."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import shutil
import struct
import tempfile

from common import read_json, verify, write_json
from capture import PNG_SIGNATURE, calibration_values, conditions, fingerprint, load_plan

HERE = Path(__file__).resolve().parent


def inspect(root, ready=False, expected_plan=None):
    root = Path(root).expanduser().resolve()
    # Reject links rather than copy files from outside the selected recording.
    for path in root.rglob('*'):
        if path.is_symlink():
            raise ValueError('Dataset contains a symbolic link: ' + str(path))
    session, cases, count = verify(root, require_plan_complete=ready)
    config = read_json(root / 'config.json')
    intrinsics = read_json(root / 'intrinsics.json')
    status = read_json(root / 'initial-status.json')
    if fingerprint(conditions(config, status)) != session['conditions_sha256']:
        raise ValueError('Config/calibration snapshots differ from the capture session signature')
    if calibration_values(status) != {key: intrinsics[key] for key in ('camera_matrix', 'dist_coeffs', 'image_size')}:
        raise ValueError('Saved intrinsics differ from the initial server status')
    plan_path = root / 'plan.json'
    plan = load_plan(plan_path) if plan_path.exists() else None
    if expected_plan is not None and plan != load_plan(expected_plan):
        raise ValueError('Recording does not match the requested capture plan')
    inventory = {c['id'] for c in session['cases']}
    for metadata in root.glob('*/case.json'):
        if metadata.parent.name not in inventory:
            raise ValueError('Scene folder not listed in session.json: ' + metadata.parent.name)
    dimensions = tuple(intrinsics['image_size'])
    for case in cases:
        for image in case['images']:
            path = root / case['id'] / image['file']
            with path.open('rb') as stream:
                header = stream.read(24)
            if len(header) < 24 or header[:8] != PNG_SIGNATURE or header[12:16] != b'IHDR':
                raise ValueError('Not a PNG image (or incomplete transfer): ' + str(path))
            size = struct.unpack('>II', header[16:24])
            if size != dimensions or size != (image['width'], image['height']):
                raise ValueError('PNG dimensions disagree with capture/calibration: ' + str(path))
    files = [p for p in root.rglob('*') if p.is_file()]
    oversized = [p for p in files if p.stat().st_size > 100 * 1024 * 1024]
    if ready and oversized:
        raise ValueError('File exceeds the regular GitHub 100 MiB limit: ' + str(oversized[0]))
    snapshots = ('session.json', 'config.json', 'intrinsics.json', 'initial-status.json')
    return dict(schema_version=1, dataset_id=session['dataset_id'],
                plan_name=plan.get('name') if plan else None,
                planned_scenes=len(plan['scenes']) if plan else None,
                planned_images=sum(s['frames'] for s in plan['scenes']) if plan else None,
                complete_scenes=len(cases), complete_images=count,
                incomplete_attempts=sum(c['status'] != 'complete' for c in session['cases']),
                image_size=list(dimensions),
                snapshots_sha256={name: hashlib.sha256((root/name).read_bytes()).hexdigest() for name in snapshots},
                png_files=sum(p.suffix.lower() == '.png' for p in files),
                png_bytes=sum(p.stat().st_size for p in files if p.suffix.lower() == '.png'),
                conditions_sha256=session['conditions_sha256'],
                clock_note='Wall-clock values are retained as recorded; they are not a validated capture date.',
                source_policy='Raw images and original capture metadata are preserved; generated analysis belongs outside the dataset.')


def write_readme(root, summary):
    if (root / 'README.md').exists():
        return  # Keep any hand-written scene notes.
    session = read_json(root/'session.json')
    lines = [f'# Recording: {root.name}', '',
             f'Dataset ID: `{summary["dataset_id"]}`.', '',
             f'{summary["complete_scenes"]} complete scenes, {summary["complete_images"]} verified PNGs; '
             f'{summary["incomplete_attempts"]} incomplete attempts retained.', '',
             'Raw images and capture metadata are preserved. `dataset-info.json` is an import summary.', '',
             '## Scene inventory', '', '| Folder | Kind | Position in camera view | State | Images |',
             '|---|---|---|---|---|']
    for item in session['cases']:
        case=read_json(root/item['id']/'case.json')
        lines.append(f'| {case["id"]} | {case["kind"]} | {case["position_label"]} | {case["status"]} | {len(case["images"])} |')
    lines += ['', '## Ground truth', '',
              'Bare marker Z = 0 mm. For flat blocks stacked from the table, layer N has',
              'top marker Z = 110×N mm, side marker and block centre Z = 110×(N−0.5) mm.',
              'XY and yaw were not measured. Label only physically visible faces from the images.', '',
              'Saved intrinsics/config are replay inputs, not replacements for the live mast settings.',
              'Reported focus/zoom controls were observed, not changed by the collection tool.',
              'Wall-clock dates are retained as reported by the LattePanda and may be incorrect.', '']
    (root/'README.md').write_text('\n'.join(lines))


def import_dataset(source, datasets_root, name=None, expected_plan=None):
    source=Path(source).expanduser().resolve()
    datasets_root=Path(datasets_root).expanduser().resolve()
    name=name or source.name
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,100}', name):
        raise ValueError('Dataset name must use letters, digits, hyphens or underscores')
    target=datasets_root/name
    if target.exists():
        raise ValueError('Destination already exists; no files overwritten: ' + str(target))
    if datasets_root == source or datasets_root.is_relative_to(source):
        raise ValueError('Destination must be outside the source dataset')
    summary=inspect(source, ready=True, expected_plan=expected_plan)
    datasets_root.mkdir(parents=True, exist_ok=True)
    # Validate a complete copy before it appears as the public dataset folder.
    with tempfile.TemporaryDirectory(prefix='.import-', dir=datasets_root) as tmp:
        staged=Path(tmp)/name
        shutil.copytree(source, staged)
        copied=inspect(staged, ready=True, expected_plan=expected_plan)
        if summary != copied:
            raise ValueError('Source changed during import; destination was not published')
        write_json(staged/'dataset-info.json', copied)
        write_readme(staged, copied)
        if target.exists():
            raise ValueError('Destination appeared during import; no files overwritten')
        staged.rename(target)
    print('Imported:', target)
    return target


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    sub=parser.add_subparsers(dest='action', required=True)
    p=sub.add_parser('check', help='verify local hashes, PNG dimensions, snapshots and optional plan completeness')
    p.add_argument('dataset', type=Path)
    p.add_argument('--ready', action='store_true', help='require every planned scene and normal GitHub file sizes')
    p.add_argument('--expected-plan', type=Path)
    p=sub.add_parser('import', help='copy a finished local recording into datasets without overwriting existing files')
    p.add_argument('source', type=Path)
    p.add_argument('--name')
    p.add_argument('--datasets-root', type=Path, default=HERE/'datasets')
    p.add_argument('--expected-plan', type=Path)
    args=parser.parse_args()
    if args.action == 'check':
        print(json.dumps(inspect(args.dataset, args.ready, args.expected_plan), indent=2))
    else:
        import_dataset(args.source, args.datasets_root, args.name, args.expected_plan)


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, KeyError) as error:
        raise SystemExit(str(error))
