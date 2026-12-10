"""Offline workflow regressions: missing faces, stacks and capture resumption."""
import copy
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

HERE=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(HERE))
import capture
import common
import labels
import report
from test_capture import FakeAPI, OPTICS


def pose(z, centre=None, normal=1):
    return dict(success=True, positive_corner_depths=True, marker=dict(x=1,y=2,z=z,a=179),
                block_center=dict(x=1,y=2,z=z-55 if centre is None else centre),
                normal=[0,0,normal], solve_ms=.1, reprojection_rms_px=.2)


class BenchTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup)
        self.root=Path(self.tmp.name)/'data';self.api=FakeAPI()
        self.pause=patch.object(capture.time,'sleep',lambda _:None)
        self.pause.start();self.addCleanup(self.pause.stop)
        self.dataset=capture.Dataset(self.root,self.api,110,lambda:dict(OPTICS))
        self.run=Path(self.tmp.name)/'run';self.run.mkdir()
        common.write_json(self.run/'manifest.json',dict(opencv_version='fixture'))

    def record(self,kind='block', count=2):
        self.dataset.capture(kind,'center',count,.2)
        return self.dataset.session['cases'][0]['id']

    def rows(self,scene,objects,second=None):
        rows=[dict(scene=scene,kind='block',file='frame-001.png',objects=objects),
              dict(scene=scene,kind='block',file='frame-002.png',objects=objects if second is None else second)]
        (self.run/'results.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
        return rows

    def label(self,scene):
        value=dict(dataset_id=self.dataset.session['dataset_id'],scenes={scene:dict(
            scene=scene,kind='block',reviewed=True,reference_file='frame-001.png',faces={
                'top':dict(image_centre_px=[20,20],face_type='top',block_level=1,
                           expected_marker_z_mm=110,expected_center_z_mm=55),
                'side':dict(image_centre_px=[20,40],face_type='side',block_level=1,
                           expected_marker_z_mm=55,expected_center_z_mm=55)})})
        common.write_json(self.root/'labels.json',value)
        return value

    def test_plan_is_exactly_15_scenes_five_images(self):
        plan=capture.load_plan(HERE/'plans/five_positions.json')
        self.assertEqual(len(plan['scenes']),15)
        self.assertEqual(sum(s['frames'] for s in plan['scenes']),75)
        self.assertEqual({s['position'] for s in plan['scenes']},
                         {'near_center','mid_center','far_center','top_left_edge','bottom_left_edge'})

    def test_interrupted_plan_retry_keeps_old_images_and_advances_only_on_complete(self):
        plan=dict(scenes=[dict(id='first',kind='marker',position='near',frames=2)])
        capture.bind_plan(self.dataset,plan)
        self.api.fail_on=2
        with self.assertRaises(RuntimeError): self.dataset.capture('marker','near',2,.2,plan_scene_id='first')
        self.assertEqual(len(capture.pending_scenes(plan,self.dataset.session)),1)
        self.api.fail_on=None
        self.dataset.capture('marker','near',2,.2,plan_scene_id='first')
        self.assertEqual(capture.pending_scenes(plan,self.dataset.session),[])
        self.assertTrue((self.root/'001-marker-near/frame-001.png').exists())
        self.assertEqual(common.verify(self.root,True)[2],2)

    def test_changed_plan_rejected_and_saved_plan_retained(self):
        first=dict(scenes=[dict(id='a')])
        capture.bind_plan(self.dataset,first)
        with self.assertRaises(ValueError): capture.bind_plan(self.dataset,dict(scenes=[dict(id='b')]))
        self.assertEqual(common.read_json(self.root/'plan.json'),first)

    def test_device_inferred_from_config(self):
        self.api.config['camera']['device']=2
        self.assertEqual(capture.camera_device(self.api,None),'/dev/video2')
        self.api.config['camera']['device']='/dev/v4l/by-id/camera'
        self.assertEqual(capture.camera_device(self.api,None),'/dev/v4l/by-id/camera')

    def test_corrupted_png_caught_before_replay(self):
        scene=self.record()
        (self.root/scene/'frame-001.png').write_bytes(b'broken')
        with self.assertRaisesRegex(ValueError,'hash mismatch'):common.verify(self.root)

    def test_labels_include_face_first_detected_in_later_image(self):
        scene=self.record()
        obj=dict(image_centre_px=[20,20],methods={'A_current':pose(110)})
        later=dict(image_centre_px=[20,40],methods={'A_current':pose(55,normal=0)})
        self.rows(scene,[obj],[obj,later])
        proposed=labels.propose(self.root,self.run)
        faces=proposed['scenes'][scene]['faces']
        self.assertEqual(len(faces),2)
        self.assertEqual(faces['face_2']['reference_file'],'frame-002.png')
        self.assertIsNone(faces['face_2']['expected_marker_z_mm'])
        self.assertFalse(proposed['scenes'][scene]['reviewed'])

    def test_missing_detections_keep_full_denominator_and_paired_subset(self):
        scene=self.record();self.label(scene)
        top=dict(image_centre_px=[20,20],methods={'A_current':pose(100),'B_IPPE_LM':pose(105)})
        side=dict(image_centre_px=[20,40],methods={'A_current':pose(55,normal=0),'B_IPPE_LM':pose(55,normal=0)})
        self.rows(scene,[top,side],[side])
        summary=report.summarize(self.root,self.run,Path(self.tmp.name)/'out')
        result=summary['scenes'][scene]
        self.assertEqual(result['faces']['top']['A_current']['attempts'],2)
        self.assertEqual(result['faces']['top']['A_current']['valid'],1)
        self.assertEqual(result['paired']['top']['B_IPPE_LM']['samples'],1)
        self.assertEqual(result['faces']['top']['A_current']['absolute_height_error_mm']['mean'],10)
        self.assertEqual(result['centre_agreement_by_layer']['1']['A_current']['n'],1)

    def test_frame_error_kept_in_attempts(self):
        scene=self.record();self.label(scene)
        obj=dict(image_centre_px=[20,20],methods={'A_current':pose(100)})
        rows=self.rows(scene,[obj]);rows[1]['error']='reference unavailable';rows[1]['objects']=[]
        (self.run/'results.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
        summary=report.summarize(self.root,self.run,Path(self.tmp.name)/'out')
        self.assertEqual(summary['frame_errors'],1)
        self.assertEqual(summary['scenes'][scene]['faces']['top']['A_current']['valid'],1)
        self.assertEqual(summary['scenes'][scene]['faces']['top']['A_current']['attempts'],2)

    def test_stack_centres_compared_only_within_same_layer(self):
        scene=self.record('stack3');value=self.label(scene)
        info=value['scenes'][scene];info['kind']='stack3'
        info['faces']['side'].update(block_level=2,expected_marker_z_mm=165,expected_center_z_mm=165)
        common.write_json(self.root/'labels.json',value)
        a=dict(image_centre_px=[20,20],methods={'A_current':pose(110)})
        b=dict(image_centre_px=[20,40],methods={'A_current':pose(165,165,normal=0)})
        self.rows(scene,[a,b])
        result=report.summarize(self.root,self.run,Path(self.tmp.name)/'out')
        self.assertEqual(result['scenes'][scene]['centre_agreement_by_layer'],{})

    def test_review_required_and_dataset_identity_enforced(self):
        scene=self.record();value=self.label(scene)
        value['scenes'][scene]['reviewed']=False
        with self.assertRaisesRegex(ValueError,'Review'):common.verify_labels(self.root,value)
        value['dataset_id']='another'
        with self.assertRaisesRegex(ValueError,'different dataset'):common.verify_labels(self.root,value)

    def test_height_labels_use_physical_layer_not_predicted_height(self):
        scene=self.record('stack3');value=self.label(scene);value['scenes'][scene]['kind']='stack3'
        labels.set_face(self.root,value,scene,'top','top',3)
        face=value['scenes'][scene]['faces']['top']
        self.assertEqual(face['expected_marker_z_mm'],330)
        self.assertEqual(face['expected_center_z_mm'],275)
        self.assertFalse(value['scenes'][scene]['reviewed'])

if __name__=='__main__':unittest.main()
