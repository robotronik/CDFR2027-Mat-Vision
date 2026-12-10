"""Capture workflow tests with a fake HTTP API; no camera/network needed."""
import argparse
import copy
import importlib.util
import json
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch
import urllib.parse
import zlib

HERE = Path(__file__).resolve()
SOURCE = HERE.parent.parent / 'capture.py'
spec = importlib.util.spec_from_file_location('capture_dataset', SOURCE)
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)


def png(width, height, value):
    def chunk(name, data):
        return struct.pack('>I', len(data)) + name + data + struct.pack('>I', zlib.crc32(name + data) & 0xffffffff)
    rows = (b'\0' + bytes([value % 256, 0, 0]) * width) * height
    return (mod.PNG_SIGNATURE + chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0))
            + chunk(b'IDAT', zlib.compress(rows)) + chunk(b'IEND', b''))


class FakeAPI:
    def __init__(self):
        self.config = dict(camera=dict(device='0', width=8, height=6, fps=30), aruco={}, table={},
                           objects=[dict(id=13, size=80)], detection=dict(draw=False))
        self.status = dict(camera=dict(opened=True, width=8, height=6), mode='detect',
                           stats=dict(frames=100), block_stream=dict(running=False), table=dict(ok=True),
                           intrinsics=dict(camera_matrix=[[1,0,0],[0,1,0],[0,0,1]],
                                           dist_coeffs=[0]*5, image_size=[8,6], source='fixture'))
        self.snapshots = 0
        self.fail_on = None
        self.stalled = False
        self.wrong_size = False
        self.posts = []

    def get(self, route):
        if route == '/config':
            return copy.deepcopy(self.config)
        if route == '/status':
            if not self.stalled:
                self.status['stats']['frames'] += 1
            return copy.deepcopy(self.status)
        raise AssertionError(route)

    def post(self, route):
        self.posts.append(route)
        if route in ('/stop', '/start'):
            self.status['mode'] = 'idle' if route == '/stop' else 'detect'
        elif route.startswith('/snapshot?'):
            self.snapshots += 1
            if self.snapshots == self.fail_on:
                raise RuntimeError('simulated snapshot failure')
            path = urllib.parse.parse_qs(urllib.parse.urlsplit(route).query)['path'][0]
            Path(path).write_bytes(png(4 if self.wrong_size else 8, 6, self.snapshots))
        else:
            raise AssertionError(route)
        return {}


OPTICS = dict(device='/dev/video0', focus_auto=0, focus_absolute=10, zoom_absolute=100)


class CaptureTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name) / 'dataset'
        self.api = FakeAPI()
        self.sleep = patch.object(mod.time, 'sleep', lambda _: None)
        self.sleep.start()
        self.addCleanup(self.sleep.stop)

    def dataset(self, read=None):
        return mod.Dataset(self.root, self.api, 110, read or (lambda: dict(OPTICS)))

    def test_height_labels_distinguish_top_side_and_center(self):
        marker = mod.ground_truth('marker', 110)
        self.assertEqual(marker['bare_marker_z_mm'], 0)
        self.assertEqual(marker['physical_block_count'], 0)
        stack = mod.ground_truth('stack3', 110)
        self.assertEqual(stack['block_center_z_mm'], [55,165,275])
        self.assertEqual(stack['horizontal_top_face_marker_z_mm'], [110,220,330])
        self.assertEqual(stack['vertical_side_face_marker_z_mm'], [55,165,275])
        self.assertIsNone(stack['x_y_mm'])
        self.assertIsNone(stack['yaw_deg'])

    def test_capture_png_metadata_fresh_frames_and_restore_mode(self):
        d = self.dataset()
        d.capture('block', 'center', 3, .2, 'both faces')
        case = json.loads((self.root / '001-block-center/case.json').read_text())
        self.assertEqual(case['status'], 'complete')
        self.assertEqual(len(case['images']), 3)
        self.assertEqual(self.api.status['mode'], 'detect')
        self.assertEqual(self.api.config['detection']['draw'], False)
        images = case['images']
        for i in range(1, len(images)):
            self.assertGreater(images[i]['frame_counter_before'], images[i-1]['frame_counter_after'])
        self.assertEqual(images[0]['width'], 8)
        self.assertEqual(len(list(self.root.glob('001-block-center/*.png'))), 3)
        self.assertEqual(case['notes'], 'both faces')

    def test_snapshot_failure_retains_partial_case_and_restores(self):
        d = self.dataset()
        self.api.fail_on = 2
        with self.assertRaisesRegex(RuntimeError, 'snapshot failure'):
            d.capture('marker', 'left_edge', 3, .2)
        case = json.loads((self.root / '001-marker-left_edge/case.json').read_text())
        self.assertEqual(case['status'], 'incomplete')
        self.assertEqual(len(case['images']), 1)
        self.assertEqual(self.api.status['mode'], 'detect')
        self.assertEqual(json.loads((self.root/'session.json').read_text())['cases'][0]['status'], 'incomplete')

    def test_keyboard_interrupt_retains_partial_case_and_restores(self):
        d = self.dataset()
        original = self.api.post
        def interrupted(route):
            if route.startswith('/snapshot?'):
                raise KeyboardInterrupt()
            return original(route)
        self.api.post = interrupted
        with self.assertRaises(KeyboardInterrupt):
            d.capture('marker', 'center', 3, .2)
        self.assertEqual(self.api.status['mode'], 'detect')
        self.assertEqual(json.loads((self.root/'session.json').read_text())['cases'][0]['status'], 'incomplete')

    def test_rejects_annotation_config_before_capture(self):
        self.api.config['detection']['draw'] = True
        with self.assertRaisesRegex(RuntimeError, 'Annotations'):
            self.dataset()
        self.assertEqual(self.api.posts, [])

    def test_optics_observed_without_changing_focus(self):
        self.dataset(lambda: dict(OPTICS, focus_auto=1))
        self.assertEqual(self.api.posts, [])

    def test_changed_calibration_is_rejected(self):
        d = self.dataset()
        self.api.status['intrinsics']['camera_matrix'][0][0] = 2
        with self.assertRaisesRegex(RuntimeError, 'calibration changed'):
            d.capture('marker', 'center', 2, .2)
        self.assertEqual(self.api.posts, [])

    def test_wrong_image_size_never_marks_scene_complete(self):
        d = self.dataset()
        self.api.wrong_size = True
        with self.assertRaisesRegex(RuntimeError, 'Image size'):
            d.capture('marker', 'center', 2, .2)
        self.assertEqual(self.api.status['mode'], 'detect')
        self.assertEqual(json.loads((self.root/'session.json').read_text())['cases'][0]['status'], 'incomplete')

    def test_resume_keeps_old_scenes(self):
        d = self.dataset()
        d.capture('marker', 'center', 1, .2)
        second = self.dataset()
        second.capture('stack3', 'center', 1, .2)
        self.assertEqual(len(second.session['cases']), 2)
        self.assertTrue((self.root/'001-marker-center/frame-001.png').exists())
        self.assertTrue((self.root/'002-stack3-center/frame-001.png').exists())

    def test_existing_dataset_rejects_new_optics(self):
        self.dataset()
        with self.assertRaisesRegex(RuntimeError, 'settings differ'):
            self.dataset(lambda: dict(OPTICS, focus_absolute=15))

    def test_illegal_position_cannot_escape_output_folder(self):
        d = self.dataset()
        with self.assertRaises(ValueError):
            d.capture('marker', '../escape', 1, .2)
        self.assertEqual(d.session['cases'], [])

    def test_stalled_camera_does_not_capture_old_image(self):
        self.api.stalled = True
        with self.assertRaisesRegex(RuntimeError, 'No fresh frame'):
            mod.next_frame(self.api, 100, timeout=0)
        self.assertEqual(self.api.snapshots, 0)

    def test_remote_url_rejected_tool_runs_on_latte(self):
        with self.assertRaisesRegex(ValueError, 'LattePanda'):
            mod.API('http://192.168.8.197:5000')

    def test_prepare_preserves_source_and_calibration(self):
        project = Path(self.tmp.name)/'project'
        (project/'config').mkdir(parents=True)
        (project/'data').mkdir()
        calibration = project/'data/original.json'
        calibration.write_text('original calibration bytes')
        source = project/'config/base.json'
        original = dict(detection=dict(draw=True), block_stream=dict(enabled=True),
                        calibration=dict(intrinsics_file='data/original.json'), camera=dict(device='0'))
        source.write_text(json.dumps(original))
        mod.prepare(argparse.Namespace(project=str(project), base_config='config/base.json', target_config='config/pose-solver-capture.json'))
        c = json.loads((project/'config/pose-solver-capture.json').read_text())
        self.assertFalse(c['detection']['draw'])
        self.assertFalse(c['block_stream']['enabled'])
        self.assertEqual(c['calibration']['intrinsics_file'], str(calibration))
        self.assertEqual(json.loads(source.read_text()), original)
        self.assertEqual(calibration.read_text(), 'original calibration bytes')


if __name__ == '__main__':
    unittest.main()
