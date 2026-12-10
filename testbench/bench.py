#!/usr/bin/env python3
"""Verify or replay a saved dataset. No camera or network access."""
import argparse
import hashlib
from pathlib import Path
import subprocess
from common import read_json, verify, verify_labels, write_json


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('action', choices=['verify','solvers','corners'])
    p.add_argument('dataset', type=Path)
    p.add_argument('--output', type=Path)
    p.add_argument('--require-plan-complete', action='store_true')
    p.add_argument('--build', type=Path, default=Path(__file__).parent/'build')
    args=p.parse_args(); root=args.dataset.expanduser().resolve()
    session, cases, count=verify(root, args.require_plan_complete)
    print('Verified:', len(cases), 'complete scenes,', count, 'PNG hashes.', flush=True)
    if args.action == 'verify': return
    if args.output is None: p.error('Replay requires --output NEW_DIRECTORY')
    out=args.output.expanduser().resolve()
    if out.exists(): raise ValueError('Output exists; choose a NEW directory')
    binary=args.build.expanduser().resolve()/('pose-compare' if args.action=='solvers' else 'corner-compare')
    command=[str(binary), str(root)]
    if args.action=='corners':
        verify_labels(root, read_json(root/'labels.json'))
        command.append(str(root/'labels.json'))
    command.append(str(out))
    subprocess.run(command, check=True)
    source=Path(__file__).resolve().parent
    paths=list((source/'native').glob('*'))
    # Record actual baseline source paths used by CMake, including external MAST_SOURCE.
    cache=args.build.expanduser().resolve()/'CMakeCache.txt'
    mast=source.parent
    if cache.exists():
        for line in cache.read_text().splitlines():
            if line.startswith('MAST_SOURCE:PATH='): mast=Path(line.split('=',1)[1])
    paths += [mast/'src'/name for name in ('aruco.cpp','table.cpp','geometry.cpp','logger.cpp')]
    paths += list((mast/'include/matvision').glob('*.hpp'))
    provenance={'dataset_id':session['dataset_id'], 'action':args.action,
                'binary_sha256':hashlib.sha256(binary.read_bytes()).hexdigest(),
                'dataset_snapshots_sha256':{name:hashlib.sha256((root/name).read_bytes()).hexdigest()
                                            for name in ('session.json','config.json','intrinsics.json')},
                'source_files_sha256':{str(f):hashlib.sha256(f.read_bytes()).hexdigest() for f in paths},
                'command':command}
    try: provenance['git_head']=subprocess.check_output(['git','-C',str(mast),'rev-parse','HEAD'],text=True,stderr=subprocess.DEVNULL).strip()
    except subprocess.CalledProcessError: provenance['git_head']=None
    if args.action=='corners': provenance['labels_sha256']=hashlib.sha256((root/'labels.json').read_bytes()).hexdigest()
    write_json(out/'provenance.json',provenance)
    print('Raw replay saved:',out,'— label/review faces, then generate a report.')

if __name__=='__main__':
    try: main()
    except (OSError, ValueError, KeyError, subprocess.CalledProcessError) as error: raise SystemExit(str(error))
