#!/usr/bin/env python3
"""Reset only right-edge scene attempts. Keeps original scenes; archives files, never deletes."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import uuid

RIGHT_IDS = {kind + '_' + pos for kind in ('marker', 'block', 'stack3')
             for pos in ('top_right_edge', 'bottom_right_edge')}


def reset_right(dataset, apply=False):
    root = Path(dataset).expanduser().resolve()
    session_path = root / 'session.json'
    original = session_path.read_bytes()
    session = json.loads(original)
    plan = json.loads((root / 'plan.json').read_text())
    if not RIGHT_IDS.issubset({s['id'] for s in plan['scenes']}):
        raise ValueError('This recording does not have the six right-edge scenes in its plan')
    targets = [entry for entry in session['cases'] if entry.get('plan_scene_id') in RIGHT_IDS]
    if not targets:
        print('No recorded right-edge attempts remain to reset. Resume capture with the seven-position plan.')
        return None
    if len({c['id'] for c in session['cases']}) != len(session['cases']):
        raise ValueError('Duplicate scene folder IDs in session metadata; reset stopped')
    for entry in targets:
        name = entry['id']
        if Path(name).name != name or name in ('.', '..'):
            raise ValueError('Invalid scene folder: ' + name)
        folder = root / name
        if folder.is_symlink():
            raise ValueError('Scene folder is a symbolic link; reset stopped')
        print('Reset:', name, '|', entry['plan_scene_id'], '| folder exists:', folder.exists())
    print('Other', len(session['cases']) - len(targets), 'scene attempts will remain unchanged.')
    if not apply:
        print('Preview only. Use --apply after exiting the capture prompt; leave the mast server running.')
        return None
    if session_path.read_bytes() != original:
        raise ValueError('Session changed: stop the capture script before resetting')
    token = 'reset-' + uuid.uuid4().hex[:12]
    backup = root.parent / (root.name + '-reset-backups') / token
    backup.mkdir(parents=True, exist_ok=False)
    (backup / 'session-before.json').write_bytes(original)
    (backup / 'plan-before.json').write_bytes((root/'plan.json').read_bytes())
    manifest = dict(reason='Retake only the six right-edge scenes after deleted/corrupted images',
                    session_before_sha256=hashlib.sha256(original).hexdigest(),
                    removed_attempt_entries=copy.deepcopy(targets),
                    note='Original right-side folders, if still present, are moved here; missing files cannot be recovered.')
    (backup / 'reset-manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    archived = []
    temporary = root / ('session.json.' + token + '.tmp')
    try:
        for entry in targets:
            source = root / entry['id']
            if source.exists():
                destination = backup / entry['id']
                source.rename(destination)
                archived.append((source, destination))
        if session_path.read_bytes() != original:
            raise ValueError('Session changed: stop the capture script before resetting')
        target_names = {entry['id'] for entry in targets}
        session['cases'] = [entry for entry in session['cases'] if entry['id'] not in target_names]
        temporary.write_text(json.dumps(session, indent=2, ensure_ascii=False) + '\n')
        temporary.replace(session_path)
    except BaseException:
        for source, destination in reversed(archived):
            if not source.exists():
                destination.rename(source)
        if temporary.exists():
            temporary.unlink()
        raise
    print('Right-edge attempts reset. Remaining originals:', len(session['cases']))
    print('Backup outside the active dataset:', backup)
    print('Resume capture with --plan .../seven_positions.json --extend-plan. No server restart needed.')
    return backup


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset', type=Path)
    parser.add_argument('--apply', action='store_true')
    args = parser.parse_args()
    reset_right(args.dataset, args.apply)


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, KeyError) as error:
        raise SystemExit(str(error))
