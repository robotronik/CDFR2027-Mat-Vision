#!/usr/bin/env python3
"""Verify a saved dataset and compare edge fits offline; no camera/network access."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from common import verify


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('dataset',type=Path);p.add_argument('--labels',type=Path,required=True)
    p.add_argument('--build',type=Path,default=Path(__file__).parent/'build');p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    root=a.dataset.expanduser().resolve();out=a.output.expanduser().resolve();session,cases,n=verify(root,True)
    labels=json.loads(a.labels.read_text())
    if labels['dataset_id']!=session['dataset_id'] or set(labels['scenes'])!={c['id'] for c in cases}:raise ValueError('Labels do not match complete dataset scenes')
    binary=a.build.expanduser().resolve()/'edgefit-compare'
    if not binary.is_file():raise ValueError('Build edgefit-compare first')
    if out.exists():raise ValueError('Choose a NEW output folder')
    source=Path(__file__).resolve().parent;paths=list(source.glob('*.cpp'))+list(source.glob('*.hpp'))+[source/'CMakeLists.txt',source/'run.py',source/'analyze.py']
    cache=a.build.expanduser().resolve()/'CMakeCache.txt';mast=source.parent.parent
    for line in cache.read_text().splitlines():
        if line.startswith('MAST_SOURCE:PATH='):mast=Path(line.split('=',1)[1])
    paths+=[mast/'src'/f for f in ('aruco.cpp','table.cpp','geometry.cpp','logger.cpp')]+list((mast/'include/matvision').glob('*.hpp'))+[mast/'testbench/calibration/native/pose_helpers.hpp']
    provenance=dict(dataset_id=session['dataset_id'],verified_images=n,verified_scenes=len(cases),
        binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),
        labels_sha256=hashlib.sha256(a.labels.read_bytes()).hexdigest(),
        input_snapshots_sha256={f:hashlib.sha256((root/f).read_bytes()).hexdigest() for f in ('session.json','config.json','intrinsics.json')},
        source_files_sha256={str(f):hashlib.sha256(f.read_bytes()).hexdigest() for f in paths},production_change=False)
    subprocess.run([str(binary),str(root),str(a.labels.resolve()),str(out)],check=True)
    (out/'provenance.json').write_text(json.dumps(provenance,indent=2)+'\n')
    subprocess.run([sys.executable,str(source/'analyze.py'),str(out),'--labels',str(a.labels.resolve())],check=True)
    print('Saved edge-fit comparison:',out)


if __name__=='__main__':
    try:main()
    except (OSError,ValueError,KeyError,subprocess.CalledProcessError) as e:sys.exit(str(e))
