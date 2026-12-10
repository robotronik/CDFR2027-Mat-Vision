"""Repository import checks use temporary fake recordings, never SSH or a camera."""
import copy
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

HERE=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(HERE))
import dataset as package
from test_capture import mod as capture, FakeAPI, OPTICS


class DatasetImportTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name)/'recording'
        self.api=FakeAPI()
        self.recording=capture.Dataset(self.root,self.api,110,lambda:dict(OPTICS))
        self.plan=capture.load_plan(HERE/'plans/seven_positions.json')
        self.plan['scenes']=self.plan['scenes'][:1]
        capture.bind_plan(self.recording,self.plan)
        scene=self.plan['scenes'][0]
        with patch.object(capture.time,'sleep',lambda _:None):
            self.recording.capture(scene['kind'],scene['position'],5,.2,plan_scene_id=scene['id'])
        self.scene=self.recording.session['cases'][0]['id']
        self.destination=Path(self.temp.name)/'datasets'

    def test_import_preserves_pngs_metadata_and_adds_inventory(self):
        saved={p.relative_to(self.root):p.read_bytes() for p in self.root.rglob('*') if p.is_file()}
        target=package.import_dataset(self.root,self.destination)
        for path,data in saved.items():self.assertEqual((target/path).read_bytes(),data)
        summary=package.inspect(target,ready=True)
        self.assertEqual(summary['complete_images'],5)
        self.assertEqual(summary['complete_scenes'],1)
        self.assertTrue((target/'README.md').exists())
        self.assertTrue((target/'dataset-info.json').exists())
        self.assertFalse(any(self.destination.glob('.import-*')))

    def test_existing_destination_is_never_overwritten(self):
        target=package.import_dataset(self.root,self.destination)
        (target/'notes.txt').write_text('keep')
        with self.assertRaisesRegex(ValueError,'already exists'):
            package.import_dataset(self.root,self.destination)
        self.assertEqual((target/'notes.txt').read_text(),'keep')

    def test_missing_image_rejects_import_without_destination(self):
        (self.root/self.scene/'frame-001.png').unlink()
        with self.assertRaises(OSError):package.import_dataset(self.root,self.destination)
        self.assertFalse(self.destination.exists())

    def test_incomplete_plan_is_not_ready(self):
        plan=copy.deepcopy(self.plan)
        extra=copy.deepcopy(plan['scenes'][0]);extra['id']='other';extra['position']='other'
        plan['scenes'].append(extra)
        capture.bind_plan(self.recording,plan,allow_extension=True)
        with self.assertRaisesRegex(ValueError,'incomplete'):package.inspect(self.root,ready=True)

    def test_wrong_expected_plan_rejected(self):
        with self.assertRaisesRegex(ValueError,'requested capture plan'):
            package.inspect(self.root,ready=True,expected_plan=HERE/'plans/seven_positions.json')

    def test_config_snapshot_tampering_is_rejected(self):
        value=json.loads((self.root/'config.json').read_text());value['camera']['fps']=90
        (self.root/'config.json').write_text(json.dumps(value))
        with self.assertRaisesRegex(ValueError,'signature'):package.inspect(self.root,ready=True)

    def test_saved_intrinsics_must_match_initial_status(self):
        value=json.loads((self.root/'intrinsics.json').read_text());value['camera_matrix'][0][0]=200
        (self.root/'intrinsics.json').write_text(json.dumps(value))
        with self.assertRaisesRegex(ValueError,'intrinsics'):package.inspect(self.root,ready=True)

    def test_symlink_is_not_followed_during_import(self):
        (self.root/'linked.txt').symlink_to(self.root/'session.json')
        with self.assertRaisesRegex(ValueError,'symbolic link'):package.import_dataset(self.root,self.destination)

    def test_png_header_checked_even_if_hash_was_replaced(self):
        path=self.root/self.scene/'frame-001.png';path.write_bytes(b'Not a PNG, even if its hash is consistent')
        case_path=self.root/self.scene/'case.json'
        case=json.loads(case_path.read_text())
        case['images'][0]['sha256']=hashlib.sha256(path.read_bytes()).hexdigest()
        case_path.write_text(json.dumps(case))
        with self.assertRaisesRegex(ValueError,'Not a PNG'):package.inspect(self.root,ready=True)

    def test_bad_copy_is_not_published_and_temporary_files_removed(self):
        original=package.shutil.copytree
        def broken(source,destination,*args,**kwargs):
            result=original(source,destination,*args,**kwargs)
            image=Path(destination)/self.scene/'frame-001.png'
            if image.exists(): image.write_bytes(b'broken copy')
            return result
        with patch.object(package.shutil,'copytree',broken):
            with self.assertRaisesRegex(ValueError,'hash mismatch'):
                package.import_dataset(self.root,self.destination)
        self.assertFalse((self.destination/self.root.name).exists())
        self.assertFalse(any(self.destination.glob('.import-*')))

    def test_destination_cannot_be_inside_source(self):
        with self.assertRaisesRegex(ValueError,'outside'):
            package.import_dataset(self.root,self.root/'nested')
        self.assertFalse((self.root/'nested').exists())


if __name__=='__main__':unittest.main()
