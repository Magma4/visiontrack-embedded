import unittest
from detector import Face
from tracker import SingleTargetTracker, MotionFilter, iou
from control import image_error
from serial_comm import encode, SerialLink


def face(x=100, y=100):
    return Face(x, y, 80, 80, .95)


class FakeSerial:
    def __init__(self):
        self.packets = []
        self.closed = False
    def write(self, data):
        self.packets.append(data)
        return len(data)
    def close(self):
        self.closed = True


class VisionTests(unittest.TestCase):
    def locked(self):
        t = SingleTargetTracker()
        for n in range(3):
            result = t.update([face(100+n)], n*.04)
        self.assertEqual(result.state, 'TRACKING')
        return t

    def test_acquisition(self):
        t = SingleTargetTracker()
        self.assertEqual(t.update([], 0).state, 'WAITING')
        self.assertEqual(t.update([face(), face(300)], .01).state, 'AMBIGUOUS')
        self.assertEqual(t.update([face()], .02).state, 'ACQUIRING')
        self.assertEqual(t.update([face()], .06).state, 'ACQUIRING')
        self.assertEqual(t.update([face()], .10).state, 'TRACKING')

    def test_distant_distractor(self):
        t = self.locked()
        selected = face(104)
        result = t.update([face(350), selected], .12)
        self.assertIs(result.face, selected)
        self.assertEqual(result.state, 'TRACKING')

    def test_close_distractors(self):
        t = self.locked()
        self.assertEqual(t.update([face(99), face(105)], .12).state, 'AMBIGUOUS')

    def test_occlusion_stop_and_confirm(self):
        t = self.locked()
        result = t.update([], .12)
        self.assertEqual(result.state, 'OCCLUDED')
        self.assertIsNone(result.center)
        self.assertEqual(t.update([face()], .16).state, 'ACQUIRING')
        self.assertEqual(t.update([face()], .20).state, 'ACQUIRING')
        self.assertEqual(t.update([face()], .24).state, 'TRACKING')

    def test_expiry_requires_reset(self):
        t = self.locked()
        self.assertEqual(t.update([face(300)], .7).state, 'LOST - press R')
        self.assertEqual(t.update([face()], .8).state, 'LOST - press R')
        t.reset()
        self.assertEqual(t.update([face()], .9).state, 'ACQUIRING')

    def test_filter_stationary(self):
        f = MotionFilter((100,100))
        for _ in range(30):
            f.predict(.033)
            cx,cy = f.correct((100,100))
        self.assertAlmostEqual(cx, 100)
        self.assertAlmostEqual(cy, 100)

    def test_filter_smooths_small_jump(self):
        f = MotionFilter((100,100))
        f.predict(.033)
        cx,_ = f.correct((110,100))
        self.assertTrue(100 < cx < 110)

    def test_iou(self):
        self.assertEqual(iou(face(),face()), 1)
        self.assertEqual(iou(face(),face(300)), 0)

    def test_error(self):
        self.assertEqual(image_error((320,240),640,480),(0,0))
        self.assertEqual(image_error((330,248),640,480),(0,0))
        self.assertEqual(image_error((480,120),640,480),(.5,-.5))
        self.assertEqual(image_error((800,-100),640,480),(1,-1))

    def test_protocol(self):
        self.assertEqual(encode(True,.25,-.125), b'T,250,-125\n')
        self.assertEqual(encode(False,1,1), b'S\n')
        self.assertEqual(encode(True,float('nan'),0), b'S\n')

    def test_serial_rate_and_urgent_stop(self):
        transport = FakeSerial()
        link = SerialLink(transport=transport)
        self.assertTrue(link.send(0,True,.3,0))
        self.assertFalse(link.send(.01,True,.4,0))
        self.assertTrue(link.send(.02,False))
        self.assertEqual(transport.packets, [b'T,300,0\n',b'S\n'])
        link.close()
        self.assertTrue(transport.closed)
        self.assertEqual(transport.packets[-1],b'S\n')


if __name__ == '__main__':
    unittest.main()
