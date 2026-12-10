#!/usr/bin/env python3
"""Recompute quiet/typing/quiet snapshot statistics; no hardware or network access."""
import argparse
import csv
import hashlib
import itertools
import json
from pathlib import Path
import statistics

NAMES=('2026-12-10-quiet-01','2026-12-10-typing-01','2026-12-10-quiet-02')


def analyze(source, output):
    if output.exists():raise ValueError('Choose a new output directory')
    summary={'runs':{},'method':'Two stationary faces matched jointly to fixed initial XYZ anchors, not row/ID. No outliers removed.',
             'limits':['Forty HTTP snapshots per run (~2 Hz over 20 s), not every camera frame.',
                       'Face association here uses reported positions; it is not independent image-space ground truth.',
                       'Status and objects were fetched in separate requests, not guaranteed to be the same frame.',
                       'No instrumented vibration amplitude/frequency measurement; not a competition-vibration test.']}
    csv_rows=[]
    for name in NAMES:
        folder=source/name
        rows=[json.loads(line) for line in (folder/'samples.jsonl').read_text().splitlines()]
        if not rows or not all(row['usable'] for row in rows):raise ValueError('Review unusable snapshots before analysis')
        first=sorted(rows[0]['objects_response']['objects'],key=lambda o:-o['z'])
        if len(first)!=2:raise ValueError('Expected the two stationary faces of the test block')
        groups=[[],[]]
        for row in rows:
            objects=row['objects_response']['objects']
            if len(objects)!=2:raise ValueError('Unexpected face count: retain and review this sample')
            options=list(itertools.permutations(objects,2))
            def cost(pair):return sum(sum((o[k]-anchor[k])**2 for k in ('x','y','z')) for o,anchor in zip(pair,first))
            costs=[cost(pair) for pair in options]
            if abs(costs[0]-costs[1])<1e-8:raise ValueError('Ambiguous face association')
            pair=min(options,key=cost)
            for group,obj in zip(groups,pair):group.append(obj)
        stats=[row['status_before_objects']['stats'] for row in rows]
        cameras=[row['status_before_objects']['camera'] for row in rows]
        tables=[row['status_before_objects']['table'] for row in rows]
        item={'samples':len(rows),'last_sample_elapsed_s':rows[-1]['elapsed_s'],
              'mean_reported_detection_fps':statistics.mean(s['fps'] for s in stats),
              'failed_counter_start':stats[0]['failed'],'failed_counter_end':stats[-1]['failed'],
              'capture_failures_start':cameras[0]['threaded_capture']['capture_failures'],
              'capture_failures_end':cameras[-1]['threaded_capture']['capture_failures'],
              'reference_sets':[t['used_ids'] for t in tables],
              'face_anchors_xyz':[{k:o[k] for k in ('x','y','z')} for o in first], 'faces':{},
              'input_sha256':{f:hashlib.sha256((folder/f).read_bytes()).hexdigest() for f in ('manifest.json','samples.jsonl','summary.json')}}
        for i,group in enumerate(groups):
            face='upper_initial_face' if i==0 else 'side_initial_face'
            values={}
            for axis in ('x','y','z'):
                observed=[o[axis] for o in group]
                values[axis]={'mean':statistics.mean(observed),'sd':statistics.pstdev(observed),
                              'min':min(observed),'max':max(observed)}
            item['faces'][face]=values
            csv_rows.append(dict(run=name,face=face,samples=len(rows),
                                 **{axis+'_'+key+'_mm':values[axis][key] for axis in ('x','y','z') for key in ('mean','sd','min','max')}))
        summary['runs'][name]=item
    output.mkdir(parents=True)
    (output/'analysis.json').write_text(json.dumps(summary,indent=2)+'\n')
    with (output/'variation.csv').open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(csv_rows[0]));writer.writeheader();writer.writerows(csv_rows)
    print('Saved:',output)
    return summary


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source',type=Path,default=Path(__file__).parent/'recordings')
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    try:analyze(args.source,args.output)
    except (OSError,ValueError,KeyError) as error:raise SystemExit(str(error))
