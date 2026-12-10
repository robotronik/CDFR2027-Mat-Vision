"""Shared dataset verification and image-space face association; no live I/O."""
import hashlib
import json
import math
from pathlib import Path


def read_json(path):
    return json.loads(Path(path).read_text())


def write_json(path, value):
    Path(path).write_text(json.dumps(value, indent=2, allow_nan=False) + '\n')


def safe_file(root, relative):
    root = Path(root).resolve()
    result = (root / relative).resolve()
    if not result.is_relative_to(root):
        raise ValueError('Dataset path escapes its folder: ' + str(relative))
    return result


def verify(root, require_plan_complete=False):
    root = Path(root).resolve()
    session = read_json(root / 'session.json')
    total, complete = 0, []
    seen = set()
    for entry in session['cases']:
        folder = safe_file(root, entry['id'])
        case = read_json(folder / 'case.json')
        if case['id'] != entry['id'] or case['status'] != entry['status']:
            raise ValueError('Session/case metadata disagree: ' + entry['id'])
        if case['status'] != 'complete':
            continue
        if len(case['images']) != case['requested_images']:
            raise ValueError('Missing images in ' + entry['id'])
        for item in case['images']:
            image = safe_file(folder, item['file'])
            if image in seen:
                raise ValueError('Duplicate image entry: ' + str(image))
            seen.add(image)
            if hashlib.sha256(image.read_bytes()).hexdigest() != item['sha256']:
                raise ValueError('Image hash mismatch (or LFS object not downloaded): ' + str(image))
            total += 1
        complete.append(case)
    if not total:
        raise ValueError('No complete scenes/images')
    if require_plan_complete:
        plan = read_json(root / 'plan.json')
        from capture import fingerprint
        if session.get('plan_sha256') != fingerprint(plan):
            raise ValueError('Capture plan changed')
        for scene in plan['scenes']:
            matches = [c for c in complete if c.get('plan_scene_id') == scene['id']]
            if len(matches) != 1 or matches[0]['requested_images'] != scene['frames']:
                raise ValueError('Planned scene incomplete or repeated: ' + scene['id'])
    return session, complete, total


def verify_labels(root, labels, reviewed=True):
    session, cases, _ = verify(root)
    if labels['dataset_id'] != session['dataset_id']:
        raise ValueError('Labels belong to a different dataset')
    complete = {c['id']: c for c in cases}
    if set(labels['scenes']) != set(complete):
        raise ValueError('Labels must cover every complete scene')
    for scene, info in labels['scenes'].items():
        if reviewed and not info.get('reviewed', False):
            raise ValueError('Review face labels first: ' + scene)
        for face, label in info['faces'].items():
            xy = label['image_centre_px']
            if len(xy) != 2 or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in xy):
                raise ValueError('Invalid image anchor: ' + face)
            if reviewed and label.get('face_type') not in ('bare', 'top', 'side', 'ignore'):
                raise ValueError('Assign face type: ' + face)
            kind = complete[scene]['kind']
            if label.get('face_type') in ('top', 'side'):
                limit = 3 if kind == 'stack3' else 1
                if kind == 'marker' or label.get('block_level') not in range(1, limit + 1):
                    raise ValueError('Invalid block level: ' + face)
            if label.get('face_type') == 'bare' and kind != 'marker':
                raise ValueError('Bare face in block scene: ' + face)
    return complete


def associate(point, faces, radius=8):
    """Unique nearest image anchor, never predicted XYZ or marker ID."""
    distances = sorted((math.dist(point, v['image_centre_px']), k) for k, v in faces.items())
    if not distances or distances[0][0] >= radius:
        return None
    if len(distances) > 1 and abs(distances[0][0] - distances[1][0]) < 1e-8:
        return None
    return distances[0][1]
