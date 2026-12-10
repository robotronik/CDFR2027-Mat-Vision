"""Append-only plan extension must preserve previous scene definitions and captures."""
import copy
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from test_capture import mod, FakeAPI, OPTICS

HERE=Path(__file__).resolve().parent.parent

class ExtensionTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup)
        self.root=Path(self.tmp.name)/'dataset'
        self.dataset=mod.Dataset(self.root,FakeAPI(),110,lambda:dict(OPTICS))
        self.old=mod.load_plan(HERE/'plans/five_positions.json')
        self.new=mod.load_plan(HERE/'plans/seven_positions.json')
        mod.bind_plan(self.dataset,self.old)

    def test_completed_originals_only_leave_six_right_edge_scenes(self):
        with patch.object(mod.time,'sleep',lambda _:None):
            for scene in self.old['scenes']:
                self.dataset.capture(scene['kind'],scene['position'],5,.2,plan_scene_id=scene['id'])
        saved={str(p.relative_to(self.root)):p.read_bytes() for p in self.root.glob('*/*') if p.is_file()}
        mod.bind_plan(self.dataset,self.new,allow_extension=True)
        pending=mod.pending_scenes(self.new,self.dataset.session)
        self.assertEqual(len(pending),6)
        self.assertEqual([s['id'] for s in pending],[
            'marker_top_right_edge','marker_bottom_right_edge',
            'block_top_right_edge','block_bottom_right_edge',
            'stack3_top_right_edge','stack3_bottom_right_edge'])
        self.assertEqual(sum(s['frames'] for s in pending),30)
        for path,data in saved.items():self.assertEqual((self.root/path).read_bytes(),data)
        self.assertEqual(json.loads(next((self.root/'plan-history').glob('*.json')).read_text()),self.old)
        mod.bind_plan(self.dataset,self.new)  # Normal resumption needs no extension again.

    def test_extension_requires_explicit_flag(self):
        before=(self.root/'plan.json').read_bytes()
        with self.assertRaisesRegex(ValueError,'extend-plan'):mod.bind_plan(self.dataset,self.new)
        self.assertEqual((self.root/'plan.json').read_bytes(),before)

    def test_original_scene_changes_or_reorder_or_settings_rejected(self):
        variants=[]
        for key,value in [('frames',7),('position','other')]:
            plan=copy.deepcopy(self.new);plan['scenes'][0][key]=value;variants.append(plan)
        plan=copy.deepcopy(self.new);plan['scenes'][0],plan['scenes'][1]=plan['scenes'][1],plan['scenes'][0];variants.append(plan)
        plan=copy.deepcopy(self.new);plan['block_height_mm']=120;variants.append(plan)
        for plan in variants:
            with self.subTest(plan=plan):
                with self.assertRaisesRegex(ValueError,'only append'):mod.bind_plan(self.dataset,plan,True)
                self.assertEqual(json.loads((self.root/'plan.json').read_text()),self.old)

    def test_tampered_old_plan_is_rejected(self):
        altered=copy.deepcopy(self.old);altered['name']='altered'
        (self.root/'plan.json').write_text(json.dumps(altered))
        with self.assertRaisesRegex(ValueError,'signature'):mod.bind_plan(self.dataset,self.new,True)

if __name__=='__main__':unittest.main()
