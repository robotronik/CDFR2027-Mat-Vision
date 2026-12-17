import json,pathlib,math,statistics,collections,csv
import argparse
parser=argparse.ArgumentParser(description='Summarize saved per-face calibration replay outputs.')
parser.add_argument('directory',type=pathlib.Path)
root=parser.parse_args().directory.expanduser().resolve()
if (root/'summary.json').exists():raise ValueError('Summary exists; choose a fresh replay output folder')
labels=json.loads((root/'labels.json').read_text());models=[m['name'] for m in json.loads((root/'models.json').read_text())];rows=[json.loads(l) for l in (root/'results.jsonl').read_text().splitlines()];obs=collections.defaultdict(dict);failures=collections.Counter();detections=collections.Counter();tables=collections.defaultdict(list);unmatched=[];records=[]
for row in rows:
 model=row['model'];scene=row['scene'];file=row['file'];faces=labels['scenes'][scene]
 if 'error' in row:failures[model]+=1;continue
 tables[model].append(row['table']['residual_px'])
 for obj in row['objects']:
  ds=sorted((math.dist(obj['image_centre_px'],v['image_centre_px']),k) for k,v in faces.items())
  if not ds or ds[0][0]>=8:unmatched.append((scene,file,model,obj['image_centre_px']));continue
  face=ds[0][1];info=faces[face]
  if info['face_type']=='ignore':continue
  key=(scene,file,face);detections[model]+=1
  if obj['success']:obs[model][key]=obj
common=set.intersection(*(set(obs[m]) for m in models));print('common valid observations',len(common),'available',[(m,len(obs[m]),failures[m]) for m in models],'unmatched',len(unmatched))

def stats(x):
 return dict(n=len(x),mean=statistics.mean(x),std=statistics.pstdev(x),min=min(x),max=max(x)) if x else None

def yawstats(x):
 if not x:return None
 mean=math.degrees(math.atan2(sum(math.sin(math.radians(v)) for v in x),sum(math.cos(math.radians(v)) for v in x)))
 delta=[(v-mean+180)%360-180 for v in x];return dict(n=len(x),mean=mean,std=math.sqrt(statistics.mean(v*v for v in delta)),min_offset=min(delta),max_offset=max(delta))

def metrics(model,keys):
 groups=collections.defaultdict(list)
 for key in sorted(keys):groups[(key[0],key[2])].append(obs[model][key])
 out=[]
 for (scene,face),xs in groups.items():
  label=labels['scenes'][scene][face];d=dict(scene=scene,face=face,model=model,face_type=label['face_type'],block_level=label['block_level'],expected_marker_z=label['expected_marker_z_mm'],expected_center_z=label['expected_center_z_mm'],n=len(xs),marker={a:stats([o['marker'][a] for o in xs]) for a in ('x','y','z')},yaw=yawstats([o['marker']['a'] for o in xs]))
  d['marker_z_bias']=d['marker']['z']['mean']-d['expected_marker_z'];d['marker_z_mae']=statistics.mean(abs(o['marker']['z']-d['expected_marker_z']) for o in xs)
  if label['face_type']!='bare':
   d['center']={a:stats([o['block_center'][a] for o in xs]) for a in ('x','y','z')};d['center_z_bias']=d['center']['z']['mean']-d['expected_center_z'];d['center_z_mae']=statistics.mean(abs(o['block_center']['z']-d['expected_center_z']) for o in xs);d['center_3d_scatter_rms']=math.sqrt(sum(d['center'][a]['std']**2 for a in ('x','y','z')))
  else:d['center']=None;d['center_3d_scatter_rms']=None
  out.append(d)
 return out
faces=[];summary={}
for model in models:
 per=metrics(model,common);faces.extend(per);bare=[d for d in per if d['face_type']=='bare'];blocks=[d for d in per if d['face_type']!='bare'];summary[model]=dict(valid_observations=len(obs[model]),paired_observations=len(common),table_failures=failures[model],table_residual_px=stats(tables[model]),bare_marker_z_mae_mm=statistics.mean(d['marker_z_mae'] for d in bare),block_center_z_mae_mm=statistics.mean(d['center_z_mae'] for d in blocks),mean_bare_z_std_mm=statistics.mean(d['marker']['z']['std'] for d in bare if d['n']>1),mean_block_center_z_std_mm=statistics.mean(d['center']['z']['std'] for d in blocks if d['n']>1),mean_block_center_3d_scatter_rms_mm=statistics.mean(d['center_3d_scatter_rms'] for d in blocks if d['n']>1),median_block_center_3d_scatter_rms_mm=statistics.median(d['center_3d_scatter_rms'] for d in blocks if d['n']>1),mean_block_center_x_std_mm=statistics.mean(d['center']['x']['std'] for d in blocks if d['n']>1),mean_block_center_y_std_mm=statistics.mean(d['center']['y']['std'] for d in blocks if d['n']>1),faces_with_5_observations=sum(d['n']==5 for d in per),faces=len(per))
 print(model, json.dumps(summary[model]))
(root/'summary.json').write_text(json.dumps(summary,indent=2)+'\n');(root/'face-summary.json').write_text(json.dumps(faces,indent=2)+'\n');(root/'matching.json').write_text(json.dumps(dict(common_count=len(common),unmatched=unmatched,valid_counts={m:len(obs[m]) for m in models}),indent=2)+'\n')
for model in models:
 for key in sorted(common):
  scene,file,face=key;o=obs[model][key];l=labels['scenes'][scene][face];rec=dict(model=model,scene=scene,file=file,face=face,face_type=l['face_type'],block_level=l['block_level'],marker_x=o['marker']['x'],marker_y=o['marker']['y'],marker_z=o['marker']['z'],yaw=o['marker']['a'],center_x=o['block_center']['x'] if o['block_center'] else '',center_y=o['block_center']['y'] if o['block_center'] else '',center_z=o['block_center']['z'] if o['block_center'] else '',expected_marker_z=l['expected_marker_z_mm'],expected_center_z=l['expected_center_z_mm'],normal_z=o['normal'][2],reprojection_rms_px=o['reprojection_rms_px']);records.append(rec)
with (root/'poses.csv').open('w') as f:w=csv.DictWriter(f,fieldnames=records[0]);w.writeheader();w.writerows(records)
flat=[]
for d in faces:
 row={k:d[k] for k in ('model','scene','face','face_type','block_level','n','expected_marker_z','expected_center_z','marker_z_bias','marker_z_mae','center_3d_scatter_rms')}
 for typ in ('marker','center'):
  for axis in ('x','y','z'):
   for stat in ('mean','std','min','max'):row[typ+'_'+axis+'_'+stat]=d[typ][axis][stat] if d[typ] else ''
 for key in ('center_z_bias','center_z_mae'):row[key]=d.get(key,'')
 row['yaw_mean']=d['yaw']['mean'];row['yaw_std']=d['yaw']['std'];flat.append(row)
with (root/'face-summary.csv').open('w') as f:w=csv.DictWriter(f,fieldnames=flat[0]);w.writeheader();w.writerows(flat)
with (root/'comparison.csv').open('w') as f:
 w=csv.writer(f);w.writerow(['model','bare_marker_z_mae_mm','block_center_z_mae_mm','mean_bare_z_std_mm','mean_block_center_z_std_mm','mean_block_center_3d_scatter_rms_mm','mean_block_center_x_std_mm','mean_block_center_y_std_mm','table_failures'])
 for model,d in summary.items():w.writerow([model]+[d[k] for k in ['bare_marker_z_mae_mm','block_center_z_mae_mm','mean_bare_z_std_mm','mean_block_center_z_std_mm','mean_block_center_3d_scatter_rms_mm','mean_block_center_x_std_mm','mean_block_center_y_std_mm','table_failures']])
