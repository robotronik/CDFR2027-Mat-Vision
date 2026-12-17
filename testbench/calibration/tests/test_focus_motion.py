import importlib.util,json,pathlib,tempfile,types,unittest,urllib.parse,struct
spec=importlib.util.spec_from_file_location('motion',pathlib.Path(__file__).resolve().parents[1]/'focus_motion.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
class FakeAPI:
 def __init__(self,fail=False,draw=False):self.frame=0;self.calls=[];self.fail=fail;self.draw=draw
 def call(self,path,post=False):
  self.calls.append((path,post))
  if path=='/config':return {'camera':{'device':'0'},'detection':{'draw':self.draw}}
  if path=='/status':
   self.frame+=1;return {'camera':{'opened':True,'width':2,'height':3},'mode':'idle','stats':{'frames':self.frame},'intrinsics':{'image_size':[2,3]}}
  if path.startswith('/snapshot?'):
   if self.fail:raise OSError('simulated dropped connection')
   p=pathlib.Path(urllib.parse.parse_qs(urllib.parse.urlsplit(path).query)['path'][0]);p.write_bytes(m.PNG+b'\0'*8+struct.pack('>II',2,3)+bytes([self.frame%255]));return {'path':str(p)}
  raise AssertionError('Unexpected endpoint '+path)
class TestMotion(unittest.TestCase):
 def args(self,p):return types.SimpleNamespace(url='http://127.0.0.1:5000',output=p,device=None,fps=100,still=.04,move=.04,settle=.04)
 def test_sequence_and_manifest_preserve_timing_and_only_snapshot_posts(self):
  with tempfile.TemporaryDirectory() as d:
   p=pathlib.Path(d)/'new';api=FakeAPI();result=m.record(self.args(p),api,lambda:{'focus_auto':1,'focus_absolute':425},lambda *a,**k:None);rows=[json.loads(l) for l in (p/'frames.jsonl').read_text().splitlines()];self.assertEqual(result['status'],'complete');self.assertEqual(result['frames'],len(rows));self.assertGreater(len(rows),3);self.assertEqual({r['requested_phase'] for r in rows},{'still_A','move','still_B'});self.assertTrue(all(r['snapshot_request_end_s']>=r['snapshot_request_start_s'] for r in rows));self.assertTrue(all(not post or path.startswith('/snapshot?') for path,post in api.calls));self.assertEqual(result['focus_absolute_observed_counts'],{'425':len(rows)});self.assertTrue(all((p/r['file']).exists() for r in rows))
 def test_network_failure_marks_partial_and_retains_metadata(self):
  with tempfile.TemporaryDirectory() as d:
   p=pathlib.Path(d)/'new'
   with self.assertRaisesRegex(ValueError,'simulated dropped connection'):m.record(self.args(p),FakeAPI(fail=True),lambda:{'focus_absolute':425},lambda *a,**k:None)
   saved=json.loads((p/'session.json').read_text());self.assertEqual(saved['status'],'partial');self.assertIn('simulated',saved['error'])
 def test_existing_recording_refused_and_overlays_refused(self):
  with tempfile.TemporaryDirectory() as d:
   p=pathlib.Path(d)/'new';p.mkdir();(p/'keep').write_text('unchanged')
   with self.assertRaisesRegex(ValueError,'Output exists'):m.record(self.args(p),FakeAPI(),lambda:{},lambda *a,**k:None)
   self.assertEqual((p/'keep').read_text(),'unchanged')
   with self.assertRaisesRegex(ValueError,'Overlays'):m.record(self.args(pathlib.Path(d)/'other'),FakeAPI(draw=True),lambda:{},lambda *a,**k:None)
   self.assertFalse((pathlib.Path(d)/'other').exists())
if __name__=='__main__':unittest.main()
