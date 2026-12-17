import hashlib,json,struct,sys,tempfile,unittest
from pathlib import Path
ROOT=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(ROOT))
from verify_recordings import verify_recording
from cross_validate import make_folds
class IntegrityTests(unittest.TestCase):
 def test_changed_image_is_not_accepted(self):
  with tempfile.TemporaryDirectory() as d:
   root=Path(d);(root/'frames').mkdir();image=root/'frames/a.png';raw=b'\x89PNG\r\n\x1a\n'+b'\0\0\0\rIHDR'+struct.pack('>II',2,3);image.write_bytes(raw)
   (root/'study.json').write_text(json.dumps(dict(image_size=[2,3],attempts=[dict(file='frames/a.png',sha256=hashlib.sha256(raw).hexdigest())])))
   self.assertEqual(verify_recording(root)['images'],1);image.write_bytes(raw+b'changed')
   with self.assertRaisesRegex(ValueError,'hash mismatch'):verify_recording(root)
 def test_cross_validation_excludes_held_out_and_neighbours(self):
  study={'views':[dict(id=f'v{i:03}',file=f'{i:03}.png',split='fit') for i in range(100)]};folds=make_folds(study,5,2);held=[]
  for data,info in folds:
   train={v['id'] for v in data['views'] if v['split']=='fit'};self.assertFalse(train&set(info['validation_ids']));self.assertFalse(train&set(info['purged_ids']));self.assertIn(len(train),(76,78));held+=info['validation_ids']
  self.assertEqual(len(set(held)),100);self.assertEqual(len(held),100);self.assertTrue(all(v['split']=='fit' for v in study['views']))
if __name__=='__main__':unittest.main()
