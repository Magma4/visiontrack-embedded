"""Vision regressions use synthetic frames; they do not open the camera."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'computer_vision'))

from detector import Face
from hud import DisplayWindow, F11_KEYS, VisionHUD, camera_rect
from main import valid_target
from serial_comm import SerialLink
from test_control import Link, Transport, continuous_settings
from tracker import MotionFilter, SingleTargetTracker, Track, iou


class VisionTests(unittest.TestCase):
    def face(self, x=100):
        return Face(x, 100, 80, 80, 0.95)

    def locked(self):
        tracker = SingleTargetTracker()
        for n in range(3):
            track = tracker.update([self.face(100 + n)], n * 0.04)
        self.assertEqual(track.state, 'TRACKING')
        return tracker

    def test_acquisition_and_ambiguity(self):
        tracker = SingleTargetTracker()
        self.assertEqual(tracker.update([], 0).state, 'WAITING')
        self.assertEqual(tracker.update([self.face(), self.face(300)], 0.01).state, 'AMBIGUOUS')
        for i, state in enumerate(('ACQUIRING', 'ACQUIRING', 'TRACKING')):
            self.assertEqual(tracker.update([self.face()], 0.02 + i * 0.04).state, state)
        self.assertEqual(self.locked().update([self.face(99), self.face(105)], 0.12).state, 'AMBIGUOUS')

    def test_loss_can_visually_reacquire(self):
        tracker = self.locked()
        self.assertEqual(tracker.update([], 0.7).state, 'LOST')
        self.assertEqual(tracker.update([self.face()], 0.8).state, 'ACQUIRING')
        self.assertEqual(tracker.update([self.face()], 0.84).state, 'ACQUIRING')
        self.assertEqual(tracker.update([self.face()], 0.88).state, 'TRACKING')

    def test_filter_iou_and_valid_target(self):
        filt = MotionFilter((100, 100))
        filt.predict(0.033)
        x, _ = filt.correct((110, 100))
        self.assertTrue(100 < x < 110)
        self.assertEqual(iou(self.face(), self.face()), 1)

        good = Track('TRACKING', self.face(), (140, 140))
        self.assertTrue(valid_target(good, [self.face()], (360, 640, 3), 1.0, 1.1))
        self.assertFalse(valid_target(good, [self.face()], (360, 640, 3), 1.0, 1.21))
        self.assertFalse(valid_target(Track('TRACKING', self.face(), (float('nan'), 140)), [self.face()], (360, 640, 3), 1.0, 1.1))
        visual_only = SimpleNamespace(state='VISUAL TRACKING', center=(20, 20), face=None)
        self.assertFalse(valid_target(visual_only, [], (100, 100, 3), 1.0, 1.1))

    def test_hud_layout_and_aspect_ratios(self):
        for shape in ((360, 640, 3), (480, 640, 3), (640, 360, 3)):
            display = VisionHUD().draw(np.zeros(shape, np.uint8), [], Track('WAITING'), (0, 0))
            self.assertEqual(display.shape, (720, 1280, 3))
        for shape in ((720, 1280, 3), (480, 640, 3), (640, 360, 3)):
            for size in ((1280, 720), (900, 700), (1920, 1080), (640, 480)):
                x, y, w, h = camera_rect(shape, size)
                self.assertTrue(w == size[0] or h == size[1])
                self.assertGreaterEqual(x, 0)
                self.assertGreaterEqual(y, 0)
                self.assertLessEqual(x + w, size[0])
                self.assertLessEqual(y + h, size[1])
                self.assertAlmostEqual(w / h, shape[1] / shape[0], delta=0.005)

    def test_hybrid_ambiguity_does_not_fall_back(self):
        from hybrid_tracker import HybridTracker
        with patch('hybrid_tracker.PersonDetector'):
            tracker = HybridTracker()
            tracker.last_confirmed = 1
            tracker.detector_tracker.update = lambda *args: Track('AMBIGUOUS')
            result = tracker.update(np.zeros((360, 640, 3), np.uint8), [self.face()], 1.1)
            self.assertEqual(result.state, 'AMBIGUOUS')
            tracker.person_detector.detect.assert_not_called()

    def test_main_safe_shutdown_releases_camera_and_serial(self):
        import cv2
        import main

        transport = Transport()
        link = SerialLink(transport=transport)
        camera = MagicMock()
        camera.isOpened.return_value = True
        capture = np.zeros((720, 1280, 3), np.uint8)
        camera.read.return_value = (True, capture)
        with patch('detector.FaceDetector') as detector, \
             patch('hybrid_tracker.HybridTracker') as hybrid, \
             patch('main.SerialLink', return_value=link), \
             patch('cv2.VideoCapture', return_value=camera), \
             patch('hud.DisplayWindow') as window, \
             patch('cv2.imshow'), \
             patch('cv2.waitKeyEx', side_effect=[0xF70E, ord('q')]), \
             patch('cv2.getWindowProperty', return_value=1), \
             patch('hud.VisionHUD.draw', return_value=capture) as draw, \
             patch('cv2.destroyAllWindows') as destroy:
            window.return_value.size.return_value = (1280, 720)
            detector.return_value.detect.return_value = []
            hybrid.return_value.update.return_value = Track('WAITING')
            self.assertEqual(main.main(['--port', 'SIMULATED']), 0)
            camera.release.assert_called_once()
            destroy.assert_called_once()
            window.return_value.toggle_fullscreen.assert_called_once()
            np.testing.assert_array_equal(draw.call_args.args[0], capture)
            self.assertEqual(draw.call_args.kwargs['tracking_shape'], (360, 640, 3))
        self.assertTrue(transport.closed)
        self.assertEqual(transport.packets, [b'\nS\n', b'V\n', b'S\n'])

    def test_long_status_stays_inside_viewport_and_fullscreen_restores(self):
        import cv2
        from control import Controller

        c = Controller(Link(), continuous_settings(), count_mode=True)
        c.note = 'Status: /a/very/long/path/' + 'configuration/' * 12 + 'END_OF_REASON'
        for size in ((640, 480), (900, 650), (1280, 720)):
            with patch('cv2.putText', wraps=cv2.putText) as put:
                VisionHUD().draw(np.zeros((720, 1280, 3), np.uint8), [], Track('WAITING'), (0, 0),
                                 controller=c, size=size)
            text = ''.join(call.args[1] for call in put.call_args_list)
            self.assertIn('END_OF_REASON', text)
            self.assertIn('F11 fullscreen', text)

        with patch('hud.sys.platform', 'test'), \
             patch.object(DisplayWindow, 'available_size', return_value=(1024, 600)), \
             patch('cv2.namedWindow'), patch('cv2.resizeWindow') as resize, \
             patch('cv2.getWindowImageRect', return_value=(0, 0, 900, 600)), \
             patch('cv2.setWindowProperty') as prop:
            window = DisplayWindow()
            window.toggle_fullscreen()
            self.assertTrue(window.fullscreen)
            prop.assert_called_with('VisionTrack', cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)
            window.toggle_fullscreen()
            self.assertFalse(window.fullscreen)
            resize.assert_called_with('VisionTrack', 900, 600)
        self.assertIn(0xF70E, F11_KEYS)


if __name__ == '__main__':
    unittest.main(verbosity=2)
