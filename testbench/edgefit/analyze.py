#!/usr/bin/env python3
"""Summarize edge-fit runs without dropping failures or mixing unmatched faces."""
import argparse
import collections
import csv
import hashlib
import html
import json
import math
from pathlib import Path
import statistics


def avg(values):
    return statistics.mean(values) if values else None


def stats(values):
    if not values:return None
    return dict(n=len(values),mean=statistics.mean(values),std=statistics.pstdev(values),min=min(values),max=max(values),median=statistics.median(values),p95=sorted(values)[max(0,math.ceil(.95*len(values))-1)])


def circular(values):
    if not values:return None
    mean=math.degrees(math.atan2(sum(math.sin(math.radians(v)) for v in values),sum(math.cos(math.radians(v)) for v in values)))
    offsets=[(v-mean+180)%360-180 for v in values]
    return dict(mean=mean,std=math.sqrt(statistics.mean(v*v for v in offsets)),min_offset=min(offsets),max_offset=max(offsets))


def face_metrics(observations,keys,labels):
    groups=collections.defaultdict(list)
    for key in sorted(keys):groups[key[0],key[2]].append(observations[key])
    result=[]
    for (scene,face),xs in groups.items():
        label=labels['scenes'][scene][face]
        row=dict(scene=scene,face=face,face_type=label['face_type'],block_level=label['block_level'],n=len(xs),
            expected_marker_z=label['expected_marker_z_mm'],expected_center_z=label['expected_center_z_mm'],
            marker={a:stats([o['marker'][a] for o in xs]) for a in ('x','y','z')},yaw=circular([o['marker']['a'] for o in xs]))
        row['marker_z_bias']=row['marker']['z']['mean']-row['expected_marker_z']
        row['marker_z_mae']=avg([abs(o['marker']['z']-row['expected_marker_z']) for o in xs])
        row['normal_inconsistent_count']=sum(o['normal'][2]<.7 if label['face_type'] in ('bare','top') else abs(o['normal'][2])>.3 for o in xs)
        row['center']=None;row['center_3d_scatter_rms']=None
        if label['face_type']!='bare':
            row['center']={a:stats([o['block_center'][a] for o in xs]) for a in ('x','y','z')}
            row['center_z_bias']=row['center']['z']['mean']-row['expected_center_z']
            row['center_z_mae']=avg([abs(o['block_center']['z']-row['expected_center_z']) for o in xs])
            row['center_3d_scatter_rms']=math.sqrt(sum(row['center'][a]['std']**2 for a in ('x','y','z')))
        result.append(row)
    return result


def aggregate(faces):
    bare=[f for f in faces if f['face_type']=='bare'];blocks=[f for f in faces if f['face_type']!='bare'];repeated=[f for f in blocks if f['n']>1]
    return dict(faces=len(faces),faces_with_repeated_observations=sum(f['n']>1 for f in faces),full_five_faces=sum(f['n']==5 for f in faces),
        bare_marker_z_mae_mm=avg([f['marker_z_mae'] for f in bare]),
        block_center_z_mae_mm=avg([f['center_z_mae'] for f in blocks]),
        mean_block_center_3d_scatter_rms_mm=avg([f['center_3d_scatter_rms'] for f in repeated]),
        median_block_center_3d_scatter_rms_mm=statistics.median([f['center_3d_scatter_rms'] for f in repeated]) if repeated else None,
        mean_block_center_z_std_mm=avg([f['center']['z']['std'] for f in repeated]),
        mean_block_center_x_std_mm=avg([f['center']['x']['std'] for f in repeated]),
        mean_block_center_y_std_mm=avg([f['center']['y']['std'] for f in repeated]),
        mean_yaw_std_deg=avg([f['yaw']['std'] for f in faces if f['n']>1]),
        worst_block_center_height_error_mm=max((abs(s-f['expected_center_z']) for f in blocks for s in (f['center']['z']['min'],f['center']['z']['max'])),default=None),
        inconsistent_normal_observations=sum(f['normal_inconsistent_count'] for f in faces))


def agreement(obs,keys,labels):
    groups=collections.defaultdict(list)
    for scene,file,face in sorted(keys):
        label=labels['scenes'][scene][face]
        if label['face_type']=='bare':continue
        groups[scene,file,label['block_level']].append((face,obs[scene,file,face]))
    result=[]
    for (scene,file,level),items in groups.items():
        for i,(a,first) in enumerate(items):
            for b,second in items[i+1:]:
                delta=[first['block_center'][v]-second['block_center'][v] for v in ('x','y','z')]
                result.append(dict(scene=scene,file=file,level=level,first_face=a,second_face=b,distance_mm=math.sqrt(sum(v*v for v in delta)),delta_x=delta[0],delta_y=delta[1],delta_z=delta[2]))
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('run',type=Path);p.add_argument('--labels',type=Path,required=True);a=p.parse_args();root=a.run.resolve()
    if (root/'summary.json').exists():raise ValueError('Summary already exists; preserve the earlier report')
    manifest=json.loads((root/'manifest.json').read_text());labels=json.loads(a.labels.read_text());methods=manifest['methods']
    rows=[json.loads(l) for l in (root/'results.jsonl').read_text().splitlines() if l.strip()]
    obs={m:{} for m in methods};counts={m:collections.Counter(dict(frames=0,table_failures=0,expected=0,detected=0,success=0)) for m in methods};errors={m:collections.Counter() for m in methods};timings={m:[] for m in methods};permarker={m:[] for m in methods};details=[];expected_keys={m:set() for m in methods}
    for row in rows:
        method=row['method'];counts[method]['frames']+=1
        if 'error' in row:counts[method]['table_failures']+=1
        t=row['timing'];cost=t['baseline_detect_ms'] if method=='A_current' else t['coarse_detect_ms']+t['refinement_ms'];timings[method].append(cost)
        if t['raw_id13_count'] and method in ('B_edge_encoded','C_edge_linear'):permarker[method].append(t['refinement_ms']/t['raw_id13_count'])
        for face,result in row['targets'].items():
            key=row['scene'],row['file'],face
            if key in expected_keys[method]:raise ValueError('Repeated observation key')
            expected_keys[method].add(key);counts[method]['expected']+=1;counts[method]['detected']+=bool(result.get('detected'))
            record=dict(method=method,scene=key[0],file=key[1],face=key[2],face_type=labels['scenes'][key[0]][face]['face_type'],success=bool(result.get('success')),error=result.get('error',''))
            if result.get('success'):
                obs[method][key]=result;counts[method]['success']+=1
                record.update({f'marker_{v}':result['marker'][v] for v in ('x','y','z','a')})
                record.update({f'center_{v}':result['block_center'][v] if result.get('block_center') else None for v in ('x','y','z')})
            else:errors[method][result.get('error','unknown')]+=1
            details.append(record)
    if any(expected_keys[m]!=expected_keys[methods[0]] for m in methods):raise ValueError('Methods have different expected target denominators')
    summary={};face_rows=[];pairwise={};agreements=[]
    for m in methods:
        faces=face_metrics(obs[m],set(obs[m]),labels);face_rows.extend(dict(method=m,**f) for f in faces)
        summary[m]=dict(counts=dict(counts[m]),errors=dict(errors[m]),all_successful_observations=aggregate(faces),
            timing_detector_plus_refinement_ms=stats(timings[m]),extra_refinement_per_id13_ms=stats(permarker[m]))
        agreements.extend(dict(method=m,**g) for g in agreement(obs[m],set(obs[m]),labels))
        if m!='A_current':
            keys=set(obs['A_current'])&set(obs[m]);base=aggregate(face_metrics(obs['A_current'],keys,labels));candidate=aggregate(face_metrics(obs[m],keys,labels))
            pairwise[m]=dict(common_observations=len(keys),baseline=base,candidate=candidate,
                baseline_only_observations=len(set(obs['A_current'])-set(obs[m])),candidate_only_observations=len(set(obs[m])-set(obs['A_current'])))
    paired_agreements={}
    for m in methods:
        if m=='A_current':continue
        keys=set(obs['A_current'])&set(obs[m])
        base_pairs=agreement(obs['A_current'],keys,labels)
        candidate_pairs=agreement(obs[m],keys,labels)
        paired_agreements[m]=dict(samples=len(base_pairs),
            baseline=stats([g['distance_mm'] for g in base_pairs]),
            candidate=stats([g['distance_mm'] for g in candidate_pairs]))
    (root/'same-block-agreement-summary.json').write_text(json.dumps(paired_agreements,indent=2)+'\n')
    failures=[r for r in details if not r['success']]
    (root/'failures.json').write_text(json.dumps(failures,indent=2)+'\n')
    common=set.intersection(*(set(obs[m]) for m in methods))
    common_metrics={m:aggregate(face_metrics(obs[m],common,labels)) for m in methods}
    report=dict(methods=summary,pairwise_against_current=pairwise,all_method_common_observations=len(common),all_method_common=common_metrics,
        note='MAE and scatter are means across physical marker faces. Scatter uses n>=2 only. Always read availability, pairwise cohorts and raw errors; no pose outlier removed. All-method intersection can be selective.')
    (root/'summary.json').write_text(json.dumps(report,indent=2)+'\n');(root/'face-summary.json').write_text(json.dumps(face_rows,indent=2)+'\n')
    flat=[]
    for row in face_rows:
        r={k:row[k] for k in ('method','scene','face','face_type','block_level','n','expected_marker_z','expected_center_z','marker_z_bias','marker_z_mae','center_3d_scatter_rms','normal_inconsistent_count')}
        for typ in ('marker','center'):
            for axis in ('x','y','z'):
                for name in ('mean','std','min','max'):r[f'{typ}_{axis}_{name}']=row[typ][axis][name] if row[typ] else None
        r.update(yaw_mean=row['yaw']['mean'],yaw_std=row['yaw']['std'],center_z_mae=row.get('center_z_mae'),center_z_bias=row.get('center_z_bias'));flat.append(r)
    def save_csv(name,items):
        if not items:return
        fields=list(dict.fromkeys(k for row in items for k in row))
        with (root/name).open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(items)
    save_csv('face-summary.csv',flat);save_csv('observations.csv',details);save_csv('same-block-agreement.csv',agreements)
    save_csv('comparison.csv',[dict(method=m,**s['counts'],**s['all_successful_observations']) for m,s in summary.items()])
    html_rows=[]
    for r in flat:
        html_rows.append('<tr>'+''.join('<td>'+html.escape('—' if r.get(k) is None else f'{r[k]:.3f}' if isinstance(r[k],float) else str(r[k]))+'</td>' for k in ('scene','face','method','face_type','n','marker_z_mean','marker_z_std','center_z_mean','center_z_std','center_z_mae','center_3d_scatter_rms'))+'</tr>')
    (root/'index.html').write_text('<!doctype html><meta charset="utf-8"><title>Edge-fit comparison</title><style>body{font:15px sans-serif;margin:24px}table{border-collapse:collapse;font-variant-numeric:tabular-nums}td,th{padding:7px;border:1px solid #ccc}th{position:sticky;top:0;background:#eee}</style><h1>Edge-fit comparison</h1><p>All values in mm. Read summary.json availability and paired comparisons; this table shows each method’s own successful frames. No filtering or height snapping.</p><table><tr>'+''.join('<th>'+v+'</th>' for v in ['Scene','Face','Method','Type','N','Marker Z mean','Marker Z SD','Centre Z mean','Centre Z SD','Centre Z MAE','3D scatter'])+'</tr>'+''.join(html_rows)+'</table>')
    for method,s in summary.items():print(method,json.dumps(s))
    print('PAIRWISE',json.dumps(pairwise))


if __name__=='__main__':main()
