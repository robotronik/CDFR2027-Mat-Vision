#!/usr/bin/env python3
"""Verify and replay the block dataset without hardware or live calibration changes."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from common import verify,write_json


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('dataset',type=Path)
    p.add_argument('--models',type=Path,required=True)
    p.add_argument('--labels',type=Path,required=True)
    p.add_argument('--build',type=Path,default=Path(__file__).parent/'build')
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();root=a.dataset.expanduser().resolve();out=a.output.expanduser().resolve()
    session,cases,count=verify(root,True)
    labels=json.loads(a.labels.read_text());models=json.loads(a.models.read_text())
    if labels['dataset_id']!=session['dataset_id'] or set(labels['scenes'])!={c['id'] for c in cases}:
        raise ValueError('Labels do not match this dataset')
    names=[m['name'] for m in models]
    if not names or len(set(names))!=len(names):raise ValueError('Unique model names required')
    bins={n:a.build.expanduser().resolve()/('calibration-block-'+n) for n in ('detect','replay')}
    for binary in bins.values():
        if not binary.is_file():raise ValueError('Build this target first: '+str(binary))
    if out.exists():raise ValueError('Choose a NEW output folder')
    out.mkdir(parents=True);shutil.copy2(a.models,out/'models.json');shutil.copy2(a.labels,out/'labels.json')
    subprocess.run([str(bins['replay']),str(root),str(out/'models.json'),'--self-test'],check=True)
    subprocess.run([str(bins['detect']),str(root),str(out/'detections')],check=True)
    subprocess.run([str(bins['replay']),str(root),str(out/'models.json'),str(out/'detections/corners.jsonl'),str(out/'results.jsonl')],check=True)
    subprocess.run([sys.executable,str(Path(__file__).with_name('analyze_blocks.py')),str(out)],check=True)
    write_json(out/'provenance.json',dict(dataset_id=session['dataset_id'],verified_images=count,complete_scenes=len(cases),
        model_names=names,models_sha256=hashlib.sha256(a.models.read_bytes()).hexdigest(),
        labels_sha256=hashlib.sha256(a.labels.read_bytes()).hexdigest(),
        binary_sha256={k:hashlib.sha256(v.read_bytes()).hexdigest() for k,v in bins.items()},
        note='Same raw corners; current square solver; per-model table localization; experimental fisheye adapter. Read the archived optical-state and OpenCV-version limitations.'))
    print('Saved per-frame and per-face results:',out)


if __name__=='__main__':
    try:main()
    except (OSError,ValueError,KeyError,subprocess.CalledProcessError) as e:sys.exit(str(e))
