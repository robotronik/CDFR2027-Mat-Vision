#!/usr/bin/env python3
"""Propose and review physical face labels using fixed image coordinates."""
import argparse
import base64
import html
import json
import math
from pathlib import Path
from common import associate, read_json, verify, verify_labels, write_json


def propose(dataset, results):
    session, cases, _ = verify(dataset)
    labels = {'dataset_id': session['dataset_id'], 'schema_version': 1, 'scenes': {}}
    rows = [json.loads(line) for line in (results / 'results.jsonl').read_text().splitlines()]
    for case in cases:
        faces = {}
        # Use ALL frames: a face missing in frame 1 must still get an anchor.
        for row in rows:
            if row['scene'] != case['id'] or row.get('error'):
                continue
            for obj in row['objects']:
                point = obj['image_centre_px']
                if associate(point, faces) is None:
                    faces['face_' + str(len(faces) + 1)] = {
                        'image_centre_px': point, 'face_type': 'unlabelled',
                        'block_level': None, 'expected_marker_z_mm': None,
                        'reference_file': row['file']}
        labels['scenes'][case['id']] = {
            'scene': case['id'], 'kind': case['kind'], 'reviewed': False,
            'reference_file': case['images'][0]['file'], 'faces': faces}
    return labels


def set_face(dataset, labels, scene, face, face_type, level):
    session, _, _ = verify(dataset)
    info = labels['scenes'][scene]
    item = info['faces'][face]
    height = session['block_height_mm']
    if face_type in ('top', 'side'):
        maximum = 3 if info['kind'] == 'stack3' else 1
        if info['kind'] == 'marker' or level not in range(1, maximum + 1):
            raise ValueError('Choose the physical layer, counted from the table (1..3 for stacks)')
        item.update(block_level=level,
                    expected_marker_z_mm=height * (level if face_type == 'top' else level - .5),
                    expected_center_z_mm=height * (level - .5))
    else:
        if face_type == 'bare' and info['kind'] != 'marker':
            raise ValueError('Use bare only in a marker scene')
        item.update(block_level=None, expected_marker_z_mm=0 if face_type == 'bare' else None,
                    expected_center_z_mm=None)
    item['face_type'] = face_type
    info['reviewed'] = False


def references(dataset, labels, output):
    output.mkdir(parents=True, exist_ok=True)
    for scene, info in labels['scenes'].items():
        case = read_json(dataset / scene / 'case.json')
        width, height = case['images'][0]['width'], case['images'][0]['height']
        # Each anchor is overlaid on the actual frame where it was first found.
        for face, item in info['faces'].items():
            image = dataset / scene / item.get('reference_file', info['reference_file'])
            data = base64.b64encode(image.read_bytes()).decode()
            x, y = item['image_centre_px']
            caption = html.escape(f'{face}: {item["face_type"]}, layer {item.get("block_level")}')
            svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}">'
                   f'<image href="data:image/png;base64,{data}" width="{width}" height="{height}"/>'
                   f'<circle cx="{x}" cy="{y}" r="10" fill="none" stroke="yellow" stroke-width="3"/>'
                   f'<text x="{max(0,x-160)}" y="{max(25,y-18)}" fill="red" stroke="white" stroke-width="0.3" font-size="24">{caption}</text></svg>')
            (output / (scene + '-' + face + '.svg')).write_text(svg)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('action', choices=['init', 'set', 'add', 'review', 'references', 'check'])
    p.add_argument('dataset', type=Path)
    p.add_argument('--results', type=Path)
    p.add_argument('--scene'); p.add_argument('--face')
    p.add_argument('--type', choices=['bare', 'top', 'side', 'ignore'])
    p.add_argument('--level', type=int); p.add_argument('--x', type=float); p.add_argument('--y', type=float)
    p.add_argument('--reference-file', help='PNG filename in this scene for a manually added anchor')
    p.add_argument('--output', type=Path, default=Path(__file__).parent / 'references')
    args = p.parse_args(); root = args.dataset.expanduser().resolve(); path = root / 'labels.json'
    if args.action == 'init':
        if path.exists(): raise ValueError('Labels already exist; edit them, do not overwrite')
        if not args.results: p.error('init requires --results from the solver replay')
        labels = propose(root, args.results)
        write_json(path, labels)
        references(root, labels, args.output)
    else:
        labels = read_json(path)
        verify_labels(root, labels, reviewed=False)
        if args.action == 'set':
            if not all((args.scene, args.face, args.type)): p.error('set requires --scene --face --type')
            set_face(root, labels, args.scene, args.face, args.type, args.level)
        elif args.action == 'add':
            if not all((args.scene, args.face, args.reference_file)) or args.x is None or args.y is None:
                p.error('add requires --scene --face --reference-file --x --y')
            info = labels['scenes'][args.scene]
            if args.face in info['faces']: raise ValueError('Face already exists')
            meta = read_json(root / args.scene / 'case.json')
            image = next((i for i in meta['images'] if i['file'] == args.reference_file), None)
            if not image or not (math.isfinite(args.x) and math.isfinite(args.y) and 0 <= args.x < image['width'] and 0 <= args.y < image['height']):
                raise ValueError('Anchor must lie inside a saved scene image')
            info['faces'][args.face] = dict(image_centre_px=[args.x, args.y], face_type='unlabelled',
                                           reference_file=args.reference_file, block_level=None)
            info['reviewed'] = False
        elif args.action == 'review':
            if not args.scene: p.error('review requires --scene after inspecting its face images')
            info = labels['scenes'][args.scene]
            if not info['faces'] or any(f['face_type'] == 'unlabelled' for f in info['faces'].values()):
                raise ValueError('Assign all visible faces before marking the scene reviewed')
            info['reviewed'] = True
        elif args.action == 'check':
            verify_labels(root, labels)
            print('All complete scenes have reviewed labels.')
        if args.action not in ('check', 'references'):
            write_json(path, labels)
        if args.action in ('references', 'set', 'add'):
            references(root, labels, args.output)
    print('Labels:', path)

if __name__ == '__main__':
    try: main()
    except (OSError, ValueError, KeyError) as error: raise SystemExit(str(error))
