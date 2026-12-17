#!/usr/bin/env python3
"""Save checkerboard photos via the existing mast localhost API; optional guided capture."""
import argparse
import copy
import fcntl
import hashlib
import json
import math
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import time
import urllib.parse
import uuid

sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
import capture as mast

ZONES=('centre','upper_left','upper_right','lower_left','lower_right')
DEPTHS=('near','mid_near','mid_far','working_far')
TILTS=('front','tilt_left','tilt_right','tilt_up','tilt_down')


def plan(count=100):
    if count not in (50,100):raise ValueError("Choose 50 or 100 views")
    views=[]
    for depth_index,depth in enumerate(DEPTHS):
        for zone_index,zone in enumerate(ZONES):
            for tilt_index,tilt in enumerate(TILTS):
                views.append(dict(id=depth+'_'+zone+'_'+tilt,zone=zone,depth_band=depth,tilt=tilt,
                                  split='validation' if tilt_index==(depth_index+zone_index)%5 else 'fit'))
    if count==100:return views
    # Exactly two fit views in every depth/zone group, and a validation view
    # in alternate groups. Unlike stopping after the first 50, all bands/zones
    # are represented. IDs and fit/validation roles match the full 100-view plan.
    selected=[]
    for depth_index,depth in enumerate(DEPTHS):
        for zone_index,zone in enumerate(ZONES):
            group=[v for v in views if v['depth_band']==depth and v['zone']==zone]
            fit=[v for v in group if v['split']=='fit']
            shift=(depth_index+zone_index)%len(fit)
            chosen=[fit[shift],fit[(shift+1)%len(fit)]]
            if (depth_index+zone_index)%2==0:chosen += [v for v in group if v['split']=='validation']
            selected.extend(v for v in group if v in chosen)
    return selected


def extendable(previous,current):
    if previous==current:return True
    if {k:v for k,v in previous.items() if k!='plan'}!={k:v for k,v in current.items() if k!='plan'}:return False
    old={v['id']:v for v in previous['plan']};new={v['id']:v for v in current['plan']}
    return len(new)>len(old) and all(new.get(key)==value for key,value in old.items())


def similar(corners,previous,threshold=1.5):
    def distance(a,b):
        return math.sqrt((sum(min((p[0]-q[0])**2+(p[1]-q[1])**2 for q in b) for p in a)/len(a)
                          +sum(min((p[0]-q[0])**2+(p[1]-q[1])**2 for q in a) for p in b)/len(b))/2)
    return next((v['id'] for v in previous if distance(corners,v['corners'])<threshold),None)


def verify(study,root):
    for view in study['views']:
        path=(root/view['file']).resolve()
        if not path.is_relative_to(root.resolve()):raise ValueError('Image path escapes study directory')
        if hashlib.sha256(path.read_bytes()).hexdigest()!=view['sha256']:
            raise ValueError('Image hash mismatch: '+str(path))
    ids=[v['id'] for v in study['views']]
    if len(set(ids))!=len(ids):raise ValueError('Repeated study view IDs')
    return len(ids)


def take(api,path,binary,protocol):
    if path.exists():raise ValueError('Snapshot path already exists')
    before=api.get('/status');mast.assert_camera(before)
    previous=before['mode'];paused=False
    try:
        paused=True;api.post('/stop')
        fresh=mast.next_frame(api,before['stats']['frames'])
        api.post('/snapshot?'+urllib.parse.urlencode({'path':str(path)}))
        after=api.get('/status');mast.assert_camera(after)
        if after['mode']!='idle' or after['stats']['frames']<fresh['stats']['frames']:
            raise ValueError('Server mode/frame counter changed during capture')
    finally:
        if paused:api.post('/start' if previous=='detect' else '/stop')
    data=path.read_bytes()
    if len(data)<24 or data[:8]!=mast.PNG_SIGNATURE:raise ValueError('Invalid PNG snapshot header')
    size=struct.unpack('>II',data[16:24])
    if size!=(fresh['camera']['width'],fresh['camera']['height']):raise ValueError('Snapshot/camera dimensions differ')
    inspection=path.with_suffix('.inspection.json')
    subprocess.run([str(binary),'inspect',str(path),str(inspection),str(protocol['cols']),str(protocol['rows']),str(protocol['min_square_spacing_px'])],check=True)
    return json.loads(inspection.read_text()),hashlib.sha256(data).hexdigest(),size


def quality_warnings(inspection):
    value=inspection.get('minimum_square_spacing_px')
    return ['small_corner_spacing_below_8px'] if isinstance(value,(int,float)) and value<8 else []


def reassess(args):
    root=args.dataset.expanduser().resolve()
    with (root/'.capture.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        manifest=root/'study.json';original=manifest.read_bytes();study=json.loads(original)
        if study['protocol'].get('capture_mode')!='free':
            raise ValueError('This recovery command is for free-capture recordings')
        previous=study['protocol']['min_square_spacing_px']
        if not math.isfinite(args.min_spacing) or not 0<=args.min_spacing<=previous:
            raise ValueError('Recovery can only relax the spacing cutoff (0 disables it)')
        verify(study,root)
        recovered=[];existing={v['id'] for v in study['views']}
        expected_corners=study['protocol']['cols']*study['protocol']['rows']
        for attempt in study['attempts']:
            inspection=attempt.get('inspection',{})
            if attempt.get('status')!='rejected' or inspection.get('reason')!='corners_too_small_use_larger_board_or_move_closer':continue
            corners=inspection.get('corners',[]);spacing=inspection.get('minimum_square_spacing_px')
            if not inspection.get('found') or len(corners)!=expected_corners or not isinstance(spacing,(int,float)) or spacing<args.min_spacing:continue
            view=copy.deepcopy(attempt['intended_view'])
            if view['id'] in existing:continue
            image=(root/attempt['file']).resolve()
            if not image.is_relative_to(root):raise ValueError('Image path escapes recording')
            if hashlib.sha256(image.read_bytes()).hexdigest()!=attempt['sha256']:
                raise ValueError('Saved photo changed: '+str(image))
            duplicate=similar(corners,study['views'])
            if duplicate:continue
            view['split']='validation' if len(study['views'])%5==4 else 'fit'
            quality={k:v for k,v in inspection.items() if k!='corners'}
            quality.update(accepted=True,reason='accepted_after_spacing_review',warnings=quality_warnings(inspection),
                           original_inspection_accepted=inspection.get('accepted'),reassessed_minimum_spacing_px=args.min_spacing)
            view.update(file=attempt['file'],sha256=attempt['sha256'],corners=corners,quality=quality)
            study['views'].append(view);existing.add(view['id']);recovered.append(view['id'])
            attempt['original_rejection_reason']=attempt.get('reason',inspection['reason'])
            attempt['status']='accepted';attempt['accepted_after_spacing_review']=True
            # Original inspection and PNG sidecars are retained unchanged.
        changed=args.min_spacing!=previous or bool(recovered)
        if not changed:print('No additional spacing-rejected photos to recover.');return
        history=root/'study-history';history.mkdir(exist_ok=True)
        backup=history/('before-spacing-review-'+uuid.uuid4().hex[:12]+'.json')
        backup.write_bytes(original)
        study['protocol']['min_square_spacing_px']=args.min_spacing
        study.setdefault('acceptance_policy_reviews',[]).append(dict(previous_minimum_px=previous,new_minimum_px=args.min_spacing,
                                                                  recovered_ids=recovered,backup=str(backup.relative_to(root))))
        mast.write_json(manifest,study)
        print('Previous metadata saved:',backup)
        print('Recovered',len(recovered),'saved views:',', '.join(recovered) or '(none)')
        print('Usable candidate views now:',len(study['views']))
        print('Photos with no detected checkerboard remain excluded. Small-spacing warnings are not reliability guarantees.')


def check_server(api):
    config=api.get('/config');status=api.get('/status');mast.assert_camera(status)
    if config.get('detection',{}).get('draw',True):
        raise ValueError('Restart the mast using the separate calibration-study config with drawing disabled')
    device=mast.camera_device(api,None)
    optics=mast.observed_optics(device)
    signature=mast.fingerprint(dict(camera=config['camera'],size=[status['camera']['width'],status['camera']['height']],optics=optics))
    return config,status,optics,signature


def capture(args):
    root=args.output.expanduser().resolve();root.mkdir(parents=True,exist_ok=True)
    with (root/'.capture.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        api=mast.API(args.url);config,status,optics,signature=check_server(api)
        free=getattr(args,'free',False)
        protocol=dict(cols=args.cols,rows=args.rows,square_size_mm=args.square_size,
                      min_square_spacing_px=args.min_spacing,detector='OpenCV SB: NORMALIZE_IMAGE|EXHAUSTIVE|ACCURACY',
                      duplicate_corner_distance_px=1.5,plan=[] if free else plan(args.views))
        if free:protocol['capture_mode']='free'
        manifest=root/'study.json'
        if manifest.exists():
            study=json.loads(manifest.read_text())
            if not extendable(study['protocol'],protocol) or study['capture_signature']!=signature:
                raise ValueError('Study settings/optics differ or plan would shrink; use the original view count or a new recording directory')
            verify(study,root)
            if study['protocol']!=protocol:
                history=root/'study-history';history.mkdir(exist_ok=True)
                backup=history/('before-extension-'+uuid.uuid4().hex[:12]+'.json')
                mast.write_json(backup,study)
                study['protocol']=protocol;mast.write_json(manifest,study)
                print('Expanded plan; original study metadata backed up:',backup)
        else:
            if [p for p in root.iterdir() if p.name!='.capture.lock']:
                raise ValueError('Use an empty output folder or resume a folder with study.json')
            study=dict(format='mast.checkerboard-study/1',study_id=uuid.uuid4().hex,protocol=protocol,
                       config=config,initial_status=status,observed_optics=optics,capture_signature=signature,
                       image_size=[status['camera']['width'],status['camera']['height']],views=[],attempts=[],
                       note='Image zones/depth bands/tilts are operator instructions, not measured physical poses. Existing intrinsics are not used to fit this study.')
            mast.write_json(manifest,study)
        frames=root/'frames';frames.mkdir(exist_ok=True)
        if free:
            print('Free capture: no position names or fixed photo count. No automatic calibration replacement.')
            print('n + Enter = photo after countdown | status = counts | q = finish')
        else:
            print(f"{len(protocol['plan'])} intended poses; {sum(v['split']=='fit' for v in protocol['plan'])} fit and {sum(v['split']=='validation' for v in protocol['plan'])} validation views. No automatic calibration replacement.")
            print('Commands: next | status | quit.')
        print('Use a flat rigid board. Keep lens/focus/zoom/resolution fixed. Move the BOARD, not the camera.')
        while True:
            if free:
                print(f"\nPhotos saved: {sum((root/a['file']).is_file() for a in study['attempts'])}; usable views: {len(study['views'])}")
                view=dict(id=f"photo-{len(study['attempts'])+1:04d}",zone='unlabelled',depth_band='unlabelled',tilt='unlabelled',
                          split='validation' if len(study['views'])%5==4 else 'fit')
            else:
                completed={v['id'] for v in study['views']}
                pending=[v for v in protocol['plan'] if v['id'] not in completed]
                if not pending:print(f"All {len(protocol['plan'])} accepted views saved.");break
                view=pending[0]
                print(f"\n{len(completed)}/{len(protocol['plan'])}. Next: {view['depth_band']} distance, {view['zone']} image zone, {view['tilt']}")
                print('Depth bands span your usable working range. Near/far are not fixed metre values.')
            try:command=input('n = photo, q = finish: ' if free else 'Arrange board, then next: ').strip().lower()
            except (EOFError,KeyboardInterrupt):break
            if command in ('quit','q','exit'):break
            if command=='status':
                print('Accepted:',len(study['views']),'attempts:',len(study['attempts']))
                continue
            if command not in (('n','next') if free else ('next',)):continue
            attempt=dict(number=len(study['attempts'])+1,intended_view=copy.deepcopy(view),status='capturing')
            attempt['file']='frames/'+f"attempt-{attempt['number']:04d}.png"
            study['attempts'].append(attempt);mast.write_json(manifest,study)
            try:
                if check_server(api)[3]!=signature:raise ValueError('Camera settings/optics changed')
                print(f'Remove hands; hold board still. Capture in {args.countdown:g} seconds.',flush=True);time.sleep(args.countdown)
                inspection,digest,size=take(api,root/attempt['file'],args.binary,protocol)
                inspection['warnings']=quality_warnings(inspection)
                attempt.update(inspection=inspection,sha256=digest)
                if list(size)!=study['image_size']:raise ValueError('Image dimensions changed')
                if check_server(api)[3]!=signature:raise ValueError('Camera settings/optics changed')
                duplicate=similar(inspection['corners'],study['views']) if inspection.get('accepted') else None
                if inspection.get('accepted') and duplicate is None:
                    accepted={**view,'file':attempt['file'],'sha256':digest,'corners':inspection['corners'],
                              'quality':{k:v for k,v in inspection.items() if k!='corners'}}
                    study['views'].append(accepted);attempt['status']='accepted'
                else:
                    attempt['status']='rejected';attempt['reason']='too_similar_to_'+duplicate if duplicate else inspection['reason']
                print('Saved:',root/attempt['file'])
                print(attempt['status'],attempt.get('reason',''),
                      '| min square spacing:',inspection.get('minimum_square_spacing_px'),
                      '| board area:',inspection.get('area_ratio'))
                if inspection.get('warnings'):
                    print('Warning: small checkerboard cells; retained candidates may have noisy corners. Review calibration with and without these views.')
                if inspection.get('reason')=='corners_too_small_use_larger_board_or_move_closer':
                    print('A larger board may be needed at this distance. Do not solve this by accepting unreadable corners.')
            except KeyboardInterrupt:
                attempt['status']='interrupted';mast.write_json(manifest,study);break
            except Exception as error:
                attempt['status']='failed';attempt['error']=str(error);print('Attempt retained but not accepted:',error)
            finally:mast.write_json(manifest,study)
        print('Saved on this machine:',root)


def main():
    p=argparse.ArgumentParser(description=__doc__);sub=p.add_subparsers(dest='action',required=True)
    a=sub.add_parser('prepare');a.add_argument('--project',required=True);a.add_argument('--base-config',required=True)
    a.add_argument('--target-config',default='config/calibration-study.json')
    a=sub.add_parser('capture');a.add_argument('--url',default='http://127.0.0.1:5000');a.add_argument('--output',type=Path,required=True)
    a.add_argument('--binary',type=Path,default=Path(__file__).parent/'build/calibration-study')
    a.add_argument('--cols',type=int,default=6);a.add_argument('--rows',type=int,default=9)
    a.add_argument('--square-size',type=float,default=25.8);a.add_argument('--min-spacing',type=float,default=0.,help='optional hard spacing cutoff in pixels; default 0 disables it, <8 px is reported as a warning')
    a.add_argument('--countdown',type=float,default=2.)
    a.add_argument('--free',action='store_true',help='n then Enter takes a photo; no position names, plan or fixed count; q finishes')
    a.add_argument('--views',type=int,choices=(50,100),default=100,help='balanced capture plan; 50 views can later be expanded to 100')
    a=sub.add_parser('reassess',help='recover saved free-capture photos rejected only by the spacing cutoff; stop the capture prompt first')
    a.add_argument('dataset',type=Path);a.add_argument('--min-spacing',type=float,default=0.)
    a=sub.add_parser('fit');a.add_argument('dataset',type=Path);a.add_argument('--output',type=Path,required=True)
    a.add_argument('--binary',type=Path,default=Path(__file__).parent/'build/calibration-study')
    a.add_argument('--fit-min-spacing',type=float,default=0.,help='exclude smaller FIT views only; keep validation views unchanged for a fair comparison')
    a.add_argument('--allow-partial',action='store_true',help='exploratory fit before completing the plan; missing coverage remains explicit')
    args=p.parse_args()
    if args.action=='prepare':mast.prepare(args)
    elif args.action=='reassess':reassess(args)
    elif args.action=='capture':
        if args.cols<3 or args.rows<3 or not math.isfinite(args.square_size) or args.square_size<=0 or not math.isfinite(args.min_spacing) or args.min_spacing<0 or not math.isfinite(args.countdown) or args.countdown<0:
            p.error('Positive measured square size, at least 3x3 internal corners, min-spacing >=0 pixels, countdown >=0 required')
        if not args.binary.is_file():p.error('Build the calibration-study binary first')
        capture(args)
    else:
        root=args.dataset.expanduser().resolve();study=json.loads((root/'study.json').read_text());verify(study,root)
        expected={v['id'] for v in study['protocol']['plan']}
        missing=sorted(expected-{v['id'] for v in study['views']})
        if missing and not args.allow_partial:raise ValueError('Finish the selected capture plan first, or explicitly use --allow-partial for an exploratory comparison')
        if not math.isfinite(args.fit_min_spacing) or args.fit_min_spacing<0:
            raise ValueError('fit-min-spacing must be nonnegative')
        fitting=copy.deepcopy(study)
        excluded=[v['id'] for v in study['views'] if v['split']=='fit' and v.get('quality',{}).get('minimum_square_spacing_px',0)<args.fit_min_spacing]
        fitting['views']=[v for v in fitting['views'] if v['id'] not in excluded]
        if sum(v['split']=='fit' for v in fitting['views'])<8 or sum(v['split']=='validation' for v in fitting['views'])<3:
            raise ValueError('Need at least 8 eligible fit views and 3 validation views')
        results=args.output.expanduser().resolve()
        with tempfile.TemporaryDirectory(prefix='mast-calibration-fit-') as folder:
            input_file=Path(folder)/'fit-input.json';mast.write_json(input_file,fitting)
            subprocess.run([str(args.binary.resolve()),'fit',str(input_file),str(results)],check=True)
        mast.write_json(results/'fit-input.json',fitting)
        coverage=[[0]*4 for _ in range(3)]
        width,height=study['image_size']
        for view in fitting['views']:
            for x,y in view['corners']:
                coverage[min(2,max(0,int(y/height*3)))][min(3,max(0,int(x/width*4)))]+=1
        mast.write_json(results/'provenance.json',dict(study_id=study['study_id'],
            study_sha256=hashlib.sha256((root/'study.json').read_bytes()).hexdigest(),
            binary_sha256=hashlib.sha256(args.binary.read_bytes()).hexdigest(),
            raw_images_verified=len(study['views']),fit_min_spacing_px=args.fit_min_spacing,excluded_fit_view_ids=excluded,
            validation_view_ids=[v['id'] for v in fitting['views'] if v['split']=='validation'],corner_observations_by_image_bin_3x4=coverage,missing_planned_views=missing,exploratory_partial=bool(missing),calibration_replacement=False))


if __name__=='__main__':
    try:main()
    except (OSError,ValueError,KeyError,subprocess.CalledProcessError) as error:raise SystemExit(str(error))
