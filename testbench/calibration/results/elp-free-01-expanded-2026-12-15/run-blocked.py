import copy,json,pathlib,subprocess,hashlib
root=pathlib.Path('/tmp/elp-extended-calibration-work');src=pathlib.Path('/home/gabriel/Robotronik/mast-import/elp-free-01/study.json');study=json.loads(src.read_text());views=sorted(study['views'],key=lambda v:v['file']);assert len(views)==100
out=root/'blocked-crossvalidation';out.mkdir(exist_ok=False)
manifest={'design':'Five consecutive blocks of 20 usable captures; hold out one full block per fold and purge two usable captures on each side from training. Not randomized; not proof of pose independence or independent-session validation.','source_study_sha256':hashlib.sha256(src.read_bytes()).hexdigest(),'guard_views_per_side':2,'seed':'Independent historical intrinsics, never all-current-data fits','folds':[]}
for f in range(5):
 start=f*20;end=start+20;test={v['id'] for v in views[start:end]};purge={v['id'] for v in views[max(0,start-2):start]+views[end:min(len(views),end+2)]};data=copy.deepcopy(study)
 for v in data['views']:v['split']='validation' if v['id'] in test else 'purged' if v['id'] in purge else 'fit'
 folder=out/f'fold-{f+1:02d}';folder.mkdir();inp=folder/'fit-input.json';inp.write_text(json.dumps(data,indent=2)+'\n')
 info=dict(fold=f+1,fit=sum(v['split']=='fit' for v in data['views']),validation_ids=sorted(test),purged_ids=sorted(purge));manifest['folds'].append(info);(out/'protocol.json').write_text(json.dumps(manifest,indent=2)+'\n');print('FOLD',f+1,'fit',info['fit'],'validation',len(test),'purged',len(purge),flush=True)
 subprocess.run(['/tmp/mast-calibration-blocked/build/calibration-study','fit',str(inp),str(folder/'models')],check=True)
 subprocess.run(['/tmp/mast-calibration-score/build/score-existing',str(inp),str(root/'baseline-intrinsics.json'),str(folder/'baseline-scored.json')],check=True)
print('Completed all five folds',flush=True)
