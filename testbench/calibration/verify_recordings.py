#!/usr/bin/env python3
"""Check every original PNG hash in a saved checkerboard or motion recording."""
import argparse
import collections
import hashlib
import json
from pathlib import Path
import struct
import sys


def verify_recording(root):
    root=Path(root).expanduser().resolve()
    if (root/'study.json').exists():
        meta=json.loads((root/'study.json').read_text());items=meta['attempts'];expected=meta['image_size'];kind='checkerboard'
    else:
        meta=json.loads((root/'session.json').read_text())
        if meta['status']!='complete':raise ValueError('Recording is incomplete: '+str(root))
        items=[json.loads(l) for l in (root/'frames.jsonl').read_text().splitlines() if l.strip()]
        if len(items)!=meta['frames']:raise ValueError('Frame count mismatch')
        expected=[meta['initial_status']['camera'][x] for x in ('width','height')];kind='motion'
    seen=set();hashes=set()
    for item in items:
        file=(root/item['file']).resolve()
        if not file.is_relative_to(root) or file in seen:raise ValueError('Unsafe or duplicate image path')
        raw=file.read_bytes()
        if hashlib.sha256(raw).hexdigest()!=item['sha256']:raise ValueError('Image hash mismatch: '+str(file))
        if len(raw)<24 or raw[:8]!=b'\x89PNG\r\n\x1a\n' or raw[12:16]!=b'IHDR' or list(struct.unpack('>II',raw[16:24]))!=expected:
            raise ValueError('PNG header/dimensions mismatch: '+str(file))
        seen.add(file);hashes.add(item['sha256'])
    actual={p.resolve() for p in (root/'frames').glob('*.png')}
    if actual!=seen:raise ValueError('Unlogged or missing PNG files')
    return dict(kind=kind,images=len(items),unique_png_hashes=len(hashes),image_size=expected)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('recordings',type=Path,nargs='+');a=p.parse_args()
    try:
        for root in a.recordings:print(root,json.dumps(verify_recording(root)))
    except (OSError,ValueError,KeyError) as e:sys.exit(str(e))
