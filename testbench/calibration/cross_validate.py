#!/usr/bin/env python3
"""Hold out consecutive checkerboard groups and exclude neighbouring training views."""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys
from collect import verify


def make_folds(study,count=5,guard=2):
    views=sorted(study['views'],key=lambda v:v['file']);folds=[]
    for i in range(count):
        start=i*len(views)//count;end=(i+1)*len(views)//count
        held={v['id'] for v in views[start:end]}
        purged={v['id'] for v in views[max(0,start-guard):start]+views[end:min(len(views),end+guard)]}
        data=copy.deepcopy(study)
        for v in data['views']:v['split']='validation' if v['id'] in held else 'purged' if v['id'] in purged else 'fit'
        fit=sum(v['split']=='fit' for v in data['views'])
        if fit<8 or len(held)<3:raise ValueError('Every fold needs >=8 fit and >=3 validation views')
        folds.append((data,dict(fold=i+1,fit=fit,validation_ids=sorted(held),purged_ids=sorted(purged))))
    return folds


def summarize(output):
    summary={}
    for name in ('baseline','pinhole5','rational8','fisheye4'):
        results=[json.loads((f/('baseline-scored.json' if name=='baseline' else 'models/'+name+'.json')).read_text()) for f in sorted(output.glob('fold-*'))]
        scores=[d['validation_scored_corner_error_px'] for d in results if d.get('validation_scored_corner_error_px')]
        n=sum(d['n'] for d in scores)
        summary[name]=dict(scored_corners=n,fold_fit_failures=sum(not d['success'] for d in results),
            validation_failures=sum(d.get('validation_failures',0) for d in results),
            rms=math.sqrt(sum(d['rms']**2*d['n'] for d in scores)/n) if n else None,
            mean=sum(d['mean']*d['n'] for d in scores)/n if n else None,
            max=max((d['max'] for d in scores),default=None),
            warning='Fit failures may leave held-out views unscored. Review every fold; a low error over successful fits cannot hide failures.')
    (output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('dataset',type=Path);p.add_argument('--build',type=Path,default=Path(__file__).parent/'build')
    p.add_argument('--output',type=Path,required=True);p.add_argument('--folds',type=int,default=5);p.add_argument('--guard',type=int,default=2)
    a=p.parse_args()
    if not 2<=a.folds<=10 or a.guard<0:p.error('2..10 folds and guard>=0 required')
    root=a.dataset.expanduser().resolve();source=root/'study.json';study=json.loads(source.read_text());verify(study,root)
    folds=make_folds(study,a.folds,a.guard);out=a.output.expanduser().resolve()
    bins={n:a.build.expanduser().resolve()/('calibration-'+n) for n in ('validation-study','score-existing')}
    for binary in bins.values():
        if not binary.is_file():raise ValueError('Build this target first: '+str(binary))
    if out.exists():raise ValueError('Choose a NEW output folder')
    out.mkdir(parents=True);historical=out/'baseline-intrinsics.json';historical.write_text(json.dumps(study['initial_status']['intrinsics'],indent=2)+'\n')
    protocol=dict(source_study_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
        design='Consecutive capture groups, not randomized or guaranteed pose-disjoint; same-session correlation remains possible.',
        seed='Historical intrinsics from before collection; no all-current-data fit reused as fold initialization',
        guard_views_per_side=a.guard,folds=[info for _,info in folds],
        binary_sha256={k:hashlib.sha256(v.read_bytes()).hexdigest() for k,v in bins.items()})
    (out/'protocol.json').write_text(json.dumps(protocol,indent=2)+'\n')
    subprocess.run([str(bins['validation-study']),'--self-test',str(historical)],check=True)
    for data,info in folds:
        f=out/f'fold-{info["fold"]:02d}';f.mkdir();inp=f/'fit-input.json';inp.write_text(json.dumps(data,indent=2)+'\n')
        subprocess.run([str(bins['validation-study']),'fit',str(inp),str(f/'models'),str(historical)],check=True)
        subprocess.run([str(bins['score-existing']),str(inp),str(historical),str(f/'baseline-scored.json')],check=True)
    summarize(out);print('Saved blocked validation:',out)


if __name__=='__main__':
    try:main()
    except (OSError,ValueError,KeyError,subprocess.CalledProcessError) as e:sys.exit(str(e))
