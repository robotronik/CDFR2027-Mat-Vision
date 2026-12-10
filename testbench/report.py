#!/usr/bin/env python3
"""Summarize every frame, including detection failures; never normalize heights."""
import argparse
import csv
import itertools
import json
import math
from pathlib import Path
import statistics
from common import associate, read_json, verify_labels, write_json


def stats(values):
    values = [float(x) for x in values if isinstance(x, (int, float)) and math.isfinite(x)]
    if not values: return None
    ordered = sorted(values)
    return dict(n=len(values), mean=statistics.mean(values), sd=statistics.pstdev(values),
                median=statistics.median(values), min=min(values), max=max(values),
                p95=ordered[max(0, math.ceil(.95 * len(values)) - 1)])


def valid(p):
    return (p.get('success') and p.get('positive_corner_depths') and
            all(isinstance(p.get('marker', {}).get(k), (int, float)) and math.isfinite(p['marker'][k])
                for k in ('x', 'y', 'z', 'a')))


def yaw_stats(poses):
    angles = [p['marker']['a'] for p in poses]
    result = stats(angles)
    if result:
        x = statistics.mean(math.cos(math.radians(a)) for a in angles)
        y = statistics.mean(math.sin(math.radians(a)) for a in angles)
        result['mean'] = math.degrees(math.atan2(y, x))
        result['sd'] = math.degrees(math.sqrt(max(0, -2 * math.log(max(1e-15, math.hypot(x, y))))))
        result['note'] = 'Circular mean/SD; min/max and median use the raw -180..180 interval.'
    return result


def frame_poses(row, faces, methods):
    """Associate raw solver observations, or use explicit corner-run missing rows."""
    found = {f: {m: [] for m in methods} for f in faces}
    unmatched = 0
    for obj in row.get('objects', []):
        face = obj.get('face_key') if 'variants' in row else associate(obj['image_centre_px'], faces)
        if face not in faces:
            unmatched += 1
            continue
        for method, pose in obj['methods'].items():
            if method in methods:
                found[face][method].append(pose)
    out = {}
    for face, variants in found.items():
        out[face] = {}
        for method, poses in variants.items():
            if row.get('error'):
                p = dict(success=False, detected=False, error='frame_error: ' + row['error'])
            elif len(poses) == 1:
                p = dict(poses[0])
                p.setdefault('detected', True)
            else:
                p = dict(success=False, detected=bool(poses), error='not_detected' if not poses else 'ambiguous_image_association')
            out[face][method] = p
    return out, unmatched


def summarize(dataset, run, output):
    labels = read_json(dataset / 'labels.json')
    cases = verify_labels(dataset, labels)
    rows = [json.loads(line) for line in (run / 'results.jsonl').read_text().splitlines()]
    methods = sorted({m for r in rows for o in r.get('objects', []) for m in o['methods']})
    if not methods: raise ValueError('Replay has no method results')
    expected = {(c['id'], i['file']) for c in cases.values() for i in c['images']}
    if len(rows) != len(expected) or {(r['scene'], r['file']) for r in rows} != expected:
        raise ValueError('Replay does not cover every complete scene image exactly once')
    if output.exists(): raise ValueError('Report output exists; use a new directory')
    output.mkdir(parents=True)
    result = dict(manifest=read_json(run / 'manifest.json'), dataset_id=labels['dataset_id'],
                  frames=len(rows), frame_errors=sum(bool(r.get('error')) for r in rows), scenes={},
                  notes=['No outliers removed; no height normalization.',
                         'XY and yaw truth unmeasured: their variation is repeatability, not absolute accuracy.',
                         'Face identities use manually reviewed image anchors and physical layers, never solver height.',
                         'Same-block centre agreement is grouped by physical layer; good agreement alone does not prove accuracy.',
                         'Timing is offline, single-thread replay cost, not live FPS. Candidate timings share a solve.',
                         'Five images per planned scene describe these samples; they cannot establish rare-event rates.'])
    csv_rows, summary_rows = [], []
    for scene, info in labels['scenes'].items():
        faces = {k: v for k, v in info['faces'].items() if v['face_type'] != 'ignore'}
        native = [r for r in rows if r['scene'] == scene]
        frames = []
        unmatched = 0
        for row in native:
            mapped, n = frame_poses(row, info['faces'], methods)
            frames.append((row, mapped)); unmatched += n
            for face in faces:
                for method, p in mapped[face].items():
                    marker, centre = p.get('marker', {}), p.get('block_center', {})
                    csv_rows.append(dict(scene=scene, file=row['file'], face=face, method=method,
                        face_type=faces[face]['face_type'], block_level=faces[face].get('block_level'),
                        detected=p.get('detected', False), valid=bool(valid(p)),
                        x_mm=marker.get('x'), y_mm=marker.get('y'), z_mm=marker.get('z'), yaw_deg=marker.get('a'),
                        center_x_mm=centre.get('x'), center_y_mm=centre.get('y'), center_z_mm=centre.get('z'),
                        normal_z=(p.get('normal') or [None, None, None])[2],
                        reprojection_rms_px=p.get('reprojection_rms_px'), solve_ms=p.get('solve_ms'), error=p.get('error')))
        scene_result = dict(frames=len(native), frame_errors=sum(bool(r.get('error')) for r in native),
                            unmatched_observations=unmatched, faces={}, centre_agreement_by_layer={}, paired={},
                            table_residual_px=stats([r.get('table', {}).get('residual_px') for r in native if not r.get('error')]),
                            detection_ms={})
        for method in methods:
            timing = [r.get('variants', {}).get(method, {}).get('detection_and_refinement_ms') for r in native]
            if 'variants' not in native[0]: timing = [r.get('detect_ms') for r in native]
            scene_result['detection_ms'][method] = stats(timing)
        for face, label in faces.items():
            scene_result['faces'][face] = {}
            for method in methods:
                poses = [mapped[face][method] for _, mapped in frames]
                good = [p for p in poses if valid(p)]
                info_result = dict(attempts=len(native), detected=sum(bool(p.get('detected')) for p in poses),
                                   valid=len(good), invalid_or_missing=len(native)-len(good),
                                   marker={a: stats([p['marker'][a] for p in good]) for a in ('x','y','z')},
                                   center={a: stats([p['block_center'][a] for p in good]) for a in ('x','y','z')} if label['face_type'] != 'bare' else None,
                                   yaw_deg=yaw_stats(good), solve_ms=stats([p.get('solve_ms') for p in poses]),
                                   reprojection_rms_px=stats([p.get('reprojection_rms_px') for p in good]))
                truth = label.get('expected_marker_z_mm')
                info_result['height_error_mm'] = stats([p['marker']['z']-truth for p in good]) if truth is not None else None
                info_result['absolute_height_error_mm'] = stats([abs(p['marker']['z']-truth) for p in good]) if truth is not None else None
                center_truth = label.get('expected_center_z_mm')
                info_result['center_absolute_height_error_mm'] = stats([abs(p['block_center']['z']-center_truth) for p in good]) if center_truth is not None else None
                info_result['inconsistent_normal_count'] = sum((p['normal'][2] < .7 if label['face_type'] in ('top','bare') else abs(p['normal'][2]) > .3) for p in good)
                scene_result['faces'][face][method] = info_result
                z = info_result['marker']['z'] or {}
                error = info_result['absolute_height_error_mm'] or {}
                summary_rows.append(dict(scene=scene, face=face, method=method, expected_z_mm=truth,
                    attempts=len(native), detected=info_result['detected'], valid=len(good),
                    z_mean_mm=z.get('mean'), z_sd_mm=z.get('sd'), z_min_mm=z.get('min'), z_max_mm=z.get('max'),
                    height_mae_mm=error.get('mean'), height_max_abs_error_mm=error.get('max'),
                    inconsistent_normal_count=info_result['inconsistent_normal_count']))
                if method != 'A_current':
                    paired = [(mapped[face].get('A_current', {}), mapped[face][method]) for _, mapped in frames]
                    paired = [(a,b) for a,b in paired if valid(a) and valid(b)]
                    scene_result['paired'].setdefault(face, {})[method] = dict(
                        samples=len(paired),
                        baseline_height_mae_mm=stats([abs(a['marker']['z']-truth) for a,b in paired]) if truth is not None else None,
                        alternative_height_mae_mm=stats([abs(b['marker']['z']-truth) for a,b in paired]) if truth is not None else None,
                        change_marker_xyz_mm={axis: stats([b['marker'][axis]-a['marker'][axis] for a,b in paired]) for axis in ('x','y','z')})
        layers = {label.get('block_level') for label in faces.values()} - {None}
        for level in sorted(layers):
            keys = [k for k,v in faces.items() if v.get('block_level') == level]
            if len(keys) < 2: continue
            layer = {}
            for method in methods:
                distances = []
                for _, mapped in frames:
                    good = [mapped[k][method] for k in keys if valid(mapped[k][method])]
                    distances.extend(math.dist([a['block_center'][k] for k in ('x','y','z')],
                                              [b['block_center'][k] for k in ('x','y','z')])
                                     for a,b in itertools.combinations(good, 2))
                layer[method] = stats(distances)
            scene_result['centre_agreement_by_layer'][str(level)] = layer
        result['scenes'][scene] = scene_result
    write_json(output / 'summary.json', result)
    for name, entries in [('poses.csv', csv_rows), ('height-summary.csv', summary_rows)]:
        with (output/name).open('w', newline='') as stream:
            if entries:
                writer = csv.DictWriter(stream, fieldnames=list(entries[0]))
                writer.writeheader(); writer.writerows(entries)
    print('Saved report:', output, '| frames:', result['frames'], '| frame errors:', result['frame_errors'])
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('dataset', type=Path); p.add_argument('run', type=Path)
    p.add_argument('--output', type=Path, required=True)
    a=p.parse_args(); summarize(a.dataset.resolve(), a.run.resolve(), a.output.resolve())

if __name__ == '__main__':
    try: main()
    except (OSError, ValueError, KeyError) as error: raise SystemExit(str(error))
