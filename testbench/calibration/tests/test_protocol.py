import contextlib
import io
from types import SimpleNamespace
import importlib.util
import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(ROOT))
import collect

class API:
    def __init__(self):self.mode='detect';self.frames=10;self.fail=False;self.calls=[]
    def get(self,path):
        self.frames+=1
        return dict(camera=dict(opened=True,width=8,height=6),mode=self.mode,stats=dict(frames=self.frames))
    def post(self,path):
        self.calls.append(path)
        if path=='/stop':self.mode='idle'
        elif path=='/start':self.mode='detect'
        elif path.startswith('/snapshot?'):
            if self.fail:raise RuntimeError('snapshot failed')
            target=Path(collect.urllib.parse.parse_qs(path.split('?',1)[1])['path'][0])
            target.write_bytes(collect.mast.PNG_SIGNATURE+b'\x00\x00\x00\x0dIHDR'+struct.pack('>II',8,6))
        return {}

class ProtocolTests(unittest.TestCase):
    def run_free(self,root,commands,reject=False):
        api=API();sleeps=[];messages=io.StringIO()
        args=SimpleNamespace(output=root,url='http://127.0.0.1:5000',free=True,views=100,
                             cols=6,rows=9,square_size=25.8,min_spacing=8.,countdown=2.,binary=Path('/fake/binary'))
        status=dict(camera=dict(opened=True,width=8,height=6),mode='detect',stats=dict(frames=10))
        def native(args,check):
            number=int(Path(args[2]).stem.split('-')[1])
            points=[[number*20.,0.],[number*20.+3.,0.],[number*20.,3.],[number*20.+3.,3.]]
            value=dict(found=not reject,accepted=not reject,corners=points if not reject else [],
                       reason='checkerboard_not_detected' if reject else 'ok')
            Path(args[3]).write_text(json.dumps(value))
        with patch.object(collect.mast,'API',return_value=api), \
             patch.object(collect,'check_server',return_value=({},status,{},'fixed')), \
             patch.object(collect.subprocess,'run',native), \
             patch.object(collect.time,'sleep',side_effect=sleeps.append), \
             patch('builtins.input',side_effect=commands),contextlib.redirect_stdout(messages):
            collect.capture(args)
        return json.loads((root/'study.json').read_text()),sleeps,messages.getvalue()

    def test_free_n_takes_one_photo_after_two_seconds_without_position_prompts(self):
        with tempfile.TemporaryDirectory() as directory:
            study,sleeps,text=self.run_free(Path(directory)/'photos',['n','n','q'])
            self.assertEqual(len(study['views']),2)
            self.assertEqual(sleeps,[2.,2.])
            self.assertEqual(study['protocol']['plan'],[])
            self.assertEqual(study['protocol']['capture_mode'],'free')
            self.assertNotIn('Next:',text)
            self.assertTrue(all(v['zone']=='unlabelled' for v in study['views']))

    def test_free_capture_can_exceed_one_hundred_and_reserves_every_fifth(self):
        with tempfile.TemporaryDirectory() as directory:
            study,_,_=self.run_free(Path(directory)/'photos',['n']*101+['q'])
            self.assertEqual(len(study['views']),101)
            self.assertEqual(sum(v['split']=='validation' for v in study['views']),20)

    def test_free_capture_resumes_without_overwriting_existing_photos(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)/'photos'
            study,_,_=self.run_free(root,['n','n','q'])
            previous=(root/study['views'][0]['file']).read_bytes()
            resumed,_,_=self.run_free(root,['n','n','n','q'])
            self.assertEqual(len(resumed['views']),5)
            self.assertEqual((root/study['views'][0]['file']).read_bytes(),previous)
            self.assertEqual(resumed['views'][4]['split'],'validation')

    def test_free_rejected_photo_is_still_saved_for_review(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)/'photos'
            study,_,_=self.run_free(root,['n','q'],reject=True)
            self.assertEqual(len(study['views']),0)
            self.assertEqual(study['attempts'][0]['status'],'rejected')
            self.assertTrue((root/study['attempts'][0]['file']).is_file())

    def spacing_fixture(self,root):
        study,_,_=self.run_free(root,['n','n','n','q'],reject=True)
        for index,minimum in ((1,6.1477),(2,4.3251)):
            attempt=study['attempts'][index]
            points=[[index*100.+x*minimum,y*minimum] for y in range(9) for x in range(6)]
            inspection=dict(found=True,accepted=False,reason='corners_too_small_use_larger_board_or_move_closer',
                            minimum_square_spacing_px=minimum,corners=points)
            attempt['inspection']=inspection;attempt['reason']=inspection['reason']
        collect.mast.write_json(root/'study.json',study)
        return study

    def test_spacing_recovery_preserves_raw_images_and_original_metadata(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)/'photos';before=self.spacing_fixture(root)
            original=(root/'study.json').read_bytes()
            images={p:p.read_bytes() for p in (root/'frames').glob('*.png')}
            collect.reassess(SimpleNamespace(dataset=root,min_spacing=0.))
            after=json.loads((root/'study.json').read_text())
            self.assertEqual(len(after['views']),2)
            self.assertEqual(after['attempts'][0]['status'],'rejected')
            self.assertEqual(after['protocol']['min_square_spacing_px'],0)
            self.assertTrue(all(v['quality']['warnings']==['small_corner_spacing_below_8px'] for v in after['views']))
            self.assertFalse(after['attempts'][1]['inspection']['accepted'])
            backup=next((root/'study-history').glob('*.json'))
            self.assertEqual(backup.read_bytes(),original)
            for path,data in images.items():self.assertEqual(path.read_bytes(),data)
            collect.reassess(SimpleNamespace(dataset=root,min_spacing=0.))
            self.assertEqual(len(list((root/'study-history').glob('*.json'))),1)

    def test_spacing_recovery_corrupt_photo_does_not_change_manifest(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)/'photos';study=self.spacing_fixture(root)
            before=(root/'study.json').read_bytes()
            (root/study['attempts'][1]['file']).write_bytes(b'changed')
            with self.assertRaisesRegex(ValueError,'changed'):
                collect.reassess(SimpleNamespace(dataset=root,min_spacing=0.))
            self.assertEqual((root/'study.json').read_bytes(),before)

    def test_spacing_recovery_rejects_tighter_cutoff(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)/'photos';self.spacing_fixture(root)
            with self.assertRaisesRegex(ValueError,'only relax'):
                collect.reassess(SimpleNamespace(dataset=root,min_spacing=9.))

    def test_training_filter_keeps_validation_and_source_manifest_unchanged(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)/'photos';study,_,_=self.run_free(root,['n']*20+['q'])
            for index,view in enumerate(study['views']):
                view['quality']['minimum_square_spacing_px']=4.3 if index<4 else 20.
            collect.mast.write_json(root/'study.json',study)
            original=(root/'study.json').read_bytes()
            output=Path(directory)/'models';binary=Path(directory)/'binary';binary.write_bytes(b'fake')
            def native(args,check):
                fitting=json.loads(Path(args[2]).read_text())
                self.assertEqual(sum(v['split']=='fit' for v in fitting['views']),12)
                self.assertEqual([v['id'] for v in fitting['views'] if v['split']=='validation'],
                                 [v['id'] for v in study['views'] if v['split']=='validation'])
                Path(args[3]).mkdir()
            with patch.object(sys,'argv',['collect.py','fit',str(root),'--output',str(output),'--binary',str(binary),'--fit-min-spacing','8']),patch.object(collect.subprocess,'run',native):
                collect.main()
            self.assertEqual((root/'study.json').read_bytes(),original)
            self.assertEqual(len(json.loads((output/'provenance.json').read_text())['excluded_fit_view_ids']),4)

    def test_stratified_100_view_protocol(self):
        plan=collect.plan()
        self.assertEqual(len(plan),100);self.assertEqual(len({p['id'] for p in plan}),100)
        self.assertEqual(sum(v['split']=='fit' for v in plan),80)
        self.assertEqual(sum(v['split']=='validation' for v in plan),20)
        for depth in collect.DEPTHS:
            for zone in collect.ZONES:
                group=[v for v in plan if v['depth_band']==depth and v['zone']==zone]
                self.assertEqual({v['tilt'] for v in group},set(collect.TILTS))
                self.assertEqual(sum(v['split']=='validation' for v in group),1)

    def test_balanced_50_view_plan_covers_all_depths_and_zones(self):
        selected=collect.plan(50);full={v['id']:v for v in collect.plan(100)}
        self.assertEqual(len(selected),50)
        self.assertEqual(sum(v['split']=='fit' for v in selected),40)
        self.assertEqual(sum(v['split']=='validation' for v in selected),10)
        for v in selected:self.assertEqual(v,full[v['id']])
        for depth in collect.DEPTHS:
            for zone in collect.ZONES:
                group=[v for v in selected if v['depth_band']==depth and v['zone']==zone]
                self.assertEqual(sum(v['split']=='fit' for v in group),2)
        for zone in collect.ZONES:
            self.assertEqual(sum(v['split']=='validation' and v['zone']==zone for v in selected),2)

    def test_expansion_preserves_existing_ids_and_validation_roles(self):
        old=dict(cols=6,plan=collect.plan(50));new=dict(cols=6,plan=collect.plan(100))
        self.assertTrue(collect.extendable(old,new))
        self.assertFalse(collect.extendable(new,old))
        changed=dict(cols=9,plan=collect.plan(100))
        self.assertFalse(collect.extendable(old,changed))
        new['plan'][0]['split']='changed'
        self.assertFalse(collect.extendable(old,new))

    def test_duplicate_pose_gate_ignores_corner_order(self):
        points=[[0,0],[20,0],[0,20],[20,20]]
        previous=[dict(id='first',corners=points)]
        self.assertEqual(collect.similar(list(reversed(points)),previous),'first')
        self.assertIsNone(collect.similar([[x+10,y] for x,y in points],previous))

    def test_saved_image_hashes_are_verified(self):
        import hashlib
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);image=root/'frame.png';image.write_bytes(b'original')
            study=dict(views=[dict(id='one',file='frame.png',sha256=hashlib.sha256(image.read_bytes()).hexdigest())])
            self.assertEqual(collect.verify(study,root),1)
            image.write_bytes(b'changed')
            with self.assertRaisesRegex(ValueError,'hash mismatch'):collect.verify(study,root)

    def test_duplicate_ids_rejected(self):
        import hashlib
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);image=root/'frame.png';image.write_bytes(b'data')
            item=dict(id='one',file='frame.png',sha256=hashlib.sha256(image.read_bytes()).hexdigest())
            with self.assertRaisesRegex(ValueError,'Repeated'):collect.verify(dict(views=[item,item]),root)

    def test_snapshot_and_native_inspection_restore_detection(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'new.png';api=API()
            def native(args,check):Path(args[3]).write_text(json.dumps(dict(found=True,accepted=True,corners=[])))
            protocol=dict(cols=6,rows=9,min_square_spacing_px=8)
            with patch.object(collect.subprocess,'run',native):
                result,digest,size=collect.take(api,path,Path('/fake/binary'),protocol)
            self.assertTrue(result['accepted']);self.assertEqual(api.mode,'detect');self.assertEqual(size,(8,6));self.assertEqual(len(digest),64)

    def test_snapshot_failure_restores_detection(self):
        with tempfile.TemporaryDirectory() as directory:
            api=API();api.fail=True
            with self.assertRaisesRegex(RuntimeError,'snapshot failed'):
                collect.take(api,Path(directory)/'new.png',Path('/fake/binary'),dict(cols=6,rows=9,min_square_spacing_px=8))
            self.assertEqual(api.mode,'detect')

    def test_existing_snapshot_is_not_overwritten(self):
        with tempfile.TemporaryDirectory() as directory:
            image=Path(directory)/'existing.png';image.write_bytes(b'keep')
            with self.assertRaisesRegex(ValueError,'already exists'):
                collect.take(API(),image,Path('/fake/binary'),{})
            self.assertEqual(image.read_bytes(),b'keep')

if __name__=='__main__':unittest.main()
