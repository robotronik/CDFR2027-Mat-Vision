import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

spec=importlib.util.spec_from_file_location('reset_right',Path(__file__).resolve().parent.parent/'reset_right.py')
mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)

class ResetTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name)/'dataset';self.root.mkdir()
        entries=[]
        for i in range(15):
            name=f'{i+1:03d}-original'
            folder=self.root/name;folder.mkdir();(folder/'frame.png').write_bytes(b'original'+bytes([i]))
            entries.append(dict(id=name,status='complete',plan_scene_id=f'original_{i}'))
        for i,key in enumerate(sorted(mod.RIGHT_IDS)):
            name=f'{i+16:03d}-right'
            entries.append(dict(id=name,status='complete',plan_scene_id=key))
            if i!=0: # One deleted folder; another deleted image.
                folder=self.root/name;folder.mkdir();(folder/'case.json').write_text('{}')
                if i!=1:(folder/'frame.png').write_bytes(b'bad image')
        self.session=dict(cases=entries,plan_sha256='unchanged',dataset_id='unchanged')
        (self.root/'session.json').write_text(json.dumps(self.session))
        (self.root/'plan.json').write_text(json.dumps(dict(scenes=[dict(id=k) for k in mod.RIGHT_IDS])))

    def test_apply_preserves_all_original_bytes_and_metadata_and_archives_remaining_rights(self):
        saved={p:p.read_bytes() for p in self.root.glob('*original/*')}
        backup=mod.reset_right(self.root,True)
        current=json.loads((self.root/'session.json').read_text())
        self.assertEqual(current['cases'],self.session['cases'][:15])
        self.assertEqual(current['plan_sha256'],'unchanged')
        for path,data in saved.items():self.assertEqual(path.read_bytes(),data)
        self.assertEqual(json.loads((backup/'session-before.json').read_text()),self.session)
        self.assertEqual(len(list(backup.glob('*right'))),5)
        self.assertEqual(list(self.root.glob('*right')),[])
        self.assertIsNone(mod.reset_right(self.root,True))

    def test_preview_does_not_change_anything(self):
        old=(self.root/'session.json').read_bytes()
        mod.reset_right(self.root)
        self.assertEqual((self.root/'session.json').read_bytes(),old)
        self.assertFalse((self.root.parent/'dataset-reset-backups').exists())

    def test_failed_move_restores_previous_folders_and_keeps_session(self):
        original=Path.rename;count=[0]
        def move(path,target):
            count[0]+=1
            if count[0]==2:raise OSError('simulated move failure')
            return original(path,target)
        old=(self.root/'session.json').read_bytes()
        with patch.object(Path,'rename',move):
            with self.assertRaises(OSError):mod.reset_right(self.root,True)
        self.assertEqual((self.root/'session.json').read_bytes(),old)
        self.assertEqual(len(list(self.root.glob('*right'))),5)

if __name__=='__main__':unittest.main()
