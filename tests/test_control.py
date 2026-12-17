"""Regression tests for calibration, telemetry, serial transport, and control."""
from dataclasses import replace
import math
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'computer_vision'))

from calibration import (
    AxisCalibration, CenterCalibration, CountAxis, CountSettings,
    Settings, degrees, encoder_delta, measure_resolution,
)
from config import VERSION
from control import Controller, choose, choose_candidates, image_error
from main import arguments, valid_target
from serial_comm import SerialLink
from telemetry import Telemetry, parse_telemetry


def degree_settings():
    return Settings(
        pan=AxisCalibration(cpr=1000, half_range=90, margin=60, encoder_sign=1),
        tilt=AxisCalibration(cpr=1000, half_range=30, margin=30, encoder_sign=1),
        clearance_verified=True,
    )


def continuous_settings():
    return CountSettings(
        pan=CountAxis(0, 0, -1),
        tilt=CountAxis(0, 0, 1),
        clearance_verified=True,
    )


def sample(at=0.0, **changes):
    values = dict(
        ticks=100, token=123, pan=0, tilt=0,
        pan_pwm=0, tilt_pwm=0, adc=2048,
        estop=0, active=0, fault=0, armed=0, completed=0,
        received_at=at,
    )
    values.update(changes)
    return Telemetry(**values)


class Transport:
    def __init__(self):
        self.incoming = bytearray()
        self.packets = []
        self.closed = False
        self.short = False

    @property
    def in_waiting(self):
        return len(self.incoming)

    def read(self, n):
        result = bytes(self.incoming[:n])
        del self.incoming[:n]
        return result

    def write(self, data):
        self.packets.append(data)
        return len(data) - 1 if self.short else len(data)

    def close(self):
        self.closed = True


class Link:
    def __init__(self, telemetry=None):
        self.t = telemetry or sample()
        self.version = True
        self.commands = []

    def send(self, command):
        self.commands.append(command)


class CalibrationTests(unittest.TestCase):
    def test_degrees_and_known_angle(self):
        for cpr in (408, 1632):
            self.assertEqual(degrees(37 + cpr, 37, cpr), 360)
            self.assertEqual(degrees(37 - cpr // 2, 37, cpr), -180)
        self.assertTrue(math.isnan(degrees(10, 0, None)))
        for cpr in (0, -1, math.nan):
            with self.assertRaises(ValueError):
                degrees(0, 0, cpr)
        self.assertEqual(measure_resolution(100, 508, 90), 1632)
        self.assertEqual(measure_resolution(200, 98, -90), 408)
        for angle in (0, math.nan, 361):
            with self.assertRaises(ValueError):
                measure_resolution(0, 20, angle)

    def test_wrap(self):
        self.assertEqual(encoder_delta(2, 65534), 4)
        self.assertEqual(encoder_delta(65534, 2), -4)

    def test_settings_persistence_and_validation(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / 'config.json'
            degree_settings().save(p)
            self.assertEqual(Settings.load(p), degree_settings())
            self.assertNotIn('token', p.read_text())
        with self.assertRaises(ValueError):
            replace(degree_settings(), clearance_verified=False).validate()
        with self.assertRaises(ValueError):
            CountSettings(CountAxis(0, 10, 1), CountAxis(0, 0, 1), True).validate()

    def test_soft_limit_and_continuous_projection(self):
        s = degree_settings()
        self.assertEqual(s.command(77, 12, -4), 'L,77,12,-4,250,83,60,30,1,1')
        center = CenterCalibration(s, 0, 0, 77)
        self.assertTrue(center.inside(sample(pan=0, tilt=0)))
        self.assertTrue(center.allows(sample(pan=0, tilt=0), 'F'))
        self.assertFalse(center.inside(sample(pan=250, tilt=0)))
        self.assertFalse(center.allows(sample(pan=180, tilt=0), 'F'))
        self.assertTrue(center.allows(sample(pan=180, tilt=0), 'd'))

        cont = CenterCalibration(continuous_settings(), 0, 0, 77)
        self.assertEqual(continuous_settings().command(77, 0, 0), 'L,77,0,0,0,0,0,0,-1,1')
        self.assertTrue(cont.inside(sample(pan=500000, tilt=-500000)))
        self.assertTrue(cont.allows(sample(pan=500000, tilt=-500000), 'f'))


class SelectionTests(unittest.TestCase):
    def test_direction_deadband_and_candidates(self):
        self.assertEqual(image_error((640, 360), 1280, 720), (0.0, 0.0))
        self.assertEqual(choose((0.5, 0.0)), 'F')
        self.assertEqual(choose((-0.5, 0.0)), 'B')
        self.assertEqual(choose((0.0, 0.5)), 'D')
        self.assertEqual(choose((0.0, -0.5)), 'U')
        self.assertEqual(choose((0.2, 0.0)), 'f')
        self.assertIsNone(choose((0.05, -0.05)))
        self.assertIsNone(choose((0.11, 0.0), holding=True))
        self.assertEqual(choose((0.13, 0.0), holding=True), 'f')
        self.assertEqual(choose_candidates((0.6, 0.4)), ['F', 'd'])
        for err in ((math.nan, 0.0), (math.inf, 0.0), (2.0, 0.0)):
            self.assertIsNone(choose(err))


class SerialTests(unittest.TestCase):
    line = 'TEL,100,123,0,0,0,0,2048,0,0,0,0,0\r\n'

    def test_parse_13_fields_and_reject_invalid(self):
        parsed = parse_telemetry(self.line.strip(), 3.0)
        self.assertEqual(parsed.token, 123)
        self.assertTrue(parsed.stopped)
        for bad in (
            'TEL,1,2',
            'TEL,1,2,3,4,5,6,7,0,0,0,0,0,0,0,0,0,1',
            self.line.strip().replace('2048', '4096'),
            self.line.strip().replace('123', 'nan'),
        ):
            with self.assertRaises(ValueError):
                parse_telemetry(bad, 0.0)

    def test_fragmented_stream_and_enc_ignored(self):
        tr = Transport()
        link = SerialLink(transport=tr, clock=lambda: 1.0)
        tr.incoming.extend((VERSION + '\r\nENC,1,2\r\n' + self.line[:10]).encode())
        link.poll()
        self.assertTrue(link.version)
        self.assertIsNone(link.t)
        tr.incoming.extend(self.line[10:].encode())
        link.poll()
        self.assertEqual(link.t.token, 123)

    def test_invalid_ascii_and_tick_order_stop(self):
        for data in (b'\xff\n', b'x' * 193 + b'\n', b'TEL,1,2\n', b'unknown\n'):
            tr = Transport()
            link = SerialLink(transport=tr)
            tr.incoming.extend(data)
            with self.assertRaises(ValueError):
                link.poll()
            self.assertEqual(tr.packets[-1], b'S\n')
            self.assertIsNone(link.t)
        for tick in (100, 99):
            tr = Transport()
            link = SerialLink(transport=tr)
            tr.incoming.extend(self.line.encode())
            link.poll()
            tr.incoming.extend(self.line.replace('100,', f'{tick},', 1).encode())
            with self.assertRaises(ValueError):
                link.poll()

    def test_tick_wrap_and_close(self):
        tr = Transport()
        link = SerialLink(transport=tr)
        tr.incoming.extend(self.line.replace('100,', '4294967290,', 1).encode())
        link.poll()
        tr.incoming.extend(self.line.replace('100,', '4,', 1).encode())
        link.poll()
        self.assertEqual(link.t.ticks, 4)
        tr.short = True
        with self.assertRaises(OSError):
            link.close()
        self.assertTrue(tr.closed)


class ControllerTests(unittest.TestCase):
    def test_degree_mode_calibrate_arm_pulse_and_settle(self):
        link = Link(sample(ticks=10, token=0, at=1.0))
        c = Controller(link, degree_settings())
        c.tick(1.0, True, (0.6, 0.0))
        self.assertEqual(c.state, 'READY')
        link.t = sample(ticks=80, token=0, at=1.8)
        c.tick(1.8, True, (0.6, 0.0))
        c.key('c', 1.8, True, (0.6, 0.0))
        self.assertTrue(link.commands[-1].startswith('L,'))
        token = c.token
        link.t = sample(ticks=82, token=token, at=1.82)
        c.tick(1.82, True, (0.6, 0.0), ('OK: CENTER LIMITS',))
        self.assertEqual(c.state, 'READY')
        c.key('a', 1.83, True, (0.6, 0.0))
        self.assertEqual(link.commands[-1], f'A,{token}')
        link.t = sample(ticks=84, token=token, armed=1, at=1.84)
        c.tick(1.84, True, (0.6, 0.0))
        self.assertEqual(c.state, 'HOLDING')
        link.t = sample(ticks=86, token=token, armed=1, at=1.86)
        c.tick(1.86, True, (0.6, 0.0))
        self.assertEqual(link.commands[-1], f'M,{token},1,F')
        self.assertEqual(c.state, 'TRACKING')
        link.t = sample(ticks=88, token=token, pan=5, armed=1, completed=1, at=2.0)
        c.tick(2.0, True, (0.3, 0.0))
        self.assertEqual(c.state, 'SETTLING')
        link.t = sample(ticks=90, token=token, pan=5, armed=1, completed=1, at=2.2)
        c.tick(2.2, True, (0.3, 0.0))
        link.t = sample(ticks=92, token=token, pan=5, armed=1, completed=1, at=3.0)
        c.tick(3.0, True, (0.3, 0.0))
        self.assertEqual(c.state, 'HOLDING')

    def test_continuous_mode_unlimited_session_budget_and_settling_tolerance(self):
        link = Link(sample(ticks=10, token=0, at=1.0))
        c = Controller(link, continuous_settings(), count_mode=True, session_seconds=10, correction_budget=2)
        self.assertTrue(c.unlimited_corrections)
        c.tick(1.0, True, (0.6, 0.0))
        link.t = sample(ticks=80, token=0, at=1.8)
        c.tick(1.8, True, (0.6, 0.0))
        c.key('a', 1.8, True, (0.6, 0.0))
        token = c.token
        self.assertEqual(c.budget, math.inf)
        link.t = sample(ticks=82, token=token, at=1.82)
        c.tick(1.82, True, (0.6, 0.0), ('OK: CENTER LIMITS',))
        c.tick(1.83, True, (0.6, 0.0))
        self.assertEqual(link.commands[-1], f'A,{token}')
        link.t = sample(ticks=84, token=token, armed=1, at=1.84)
        c.tick(1.84, True, (0.6, 0.0))
        c.tick(1.85, True, (0.6, 0.0))
        self.assertEqual(link.commands[-1], f'M,{token},1,f')
        # Complete pulse within 1.5s deadline, then run past nominal session_seconds=10.
        link.t = sample(ticks=90, token=token, pan=-10, armed=1, completed=1, at=2.0)
        c.tick(2.0, True, (0.2, 0.0))
        self.assertEqual(c.state, 'SETTLING')
        # 1-count jitter during SETTLING stays within tolerance=2.
        link.t = sample(ticks=95, token=token, pan=-10, armed=1, completed=1, at=2.2)
        c.tick(2.2, True, (0.2, 0.0))
        link.t = sample(ticks=100, token=token, pan=-11, armed=1, completed=1, at=3.0)
        c.tick(3.0, True, (0.0, 0.0))
        self.assertEqual(c.state, 'HOLDING')
        # Verify no session cutoff past 10s when target remains centered.
        link.t = sample(ticks=150, token=token, pan=-11, armed=1, completed=1, at=20.0)
        c.tick(20.0, True, (0.0, 0.0))
        self.assertEqual(c.state, 'HOLDING')
        self.assertTrue(c.authorized)
        # Verify correction_budget=2 does not stop continuous mode on a 2nd/3rd pulse.
        c.tick(20.2, True, (0.6, 0.0))
        c.tick(20.3, True, (0.6, 0.0))
        self.assertEqual(c.state, 'TRACKING')
        self.assertEqual(c.sequence, 2)
        self.assertEqual(c.budget, math.inf)

    def test_visual_no_progress_holds_axis_without_disarming(self):
        link = Link(sample(ticks=10, token=0, at=1.0))
        c = Controller(link, continuous_settings(), count_mode=True)
        c.token = 77
        c.center = CenterCalibration(continuous_settings(), 0, 0, 77)
        c.state = 'HOLDING'
        c.authorized = True
        c.connection_seen = True
        c.selected = 'f'
        c.start_pos = (0, 0)
        c.start_error = (0.5, 0.0)
        for _ in range(8):
            self.assertTrue(c._check_visual_progress(0, 0.5, 0.5))
        self.assertIsNotNone(c.axis_hold[0])
        self.assertFalse(c._axis_available(0, 0.52))
        self.assertTrue(c._axis_available(0, 0.70))

    def test_estop_and_explicit_reset(self):
        link = Link(sample(ticks=10, token=77, armed=1, at=1.0))
        c = Controller(link, degree_settings())
        c.token = 77
        c.center = CenterCalibration(degree_settings(), 0, 0, 77)
        c.state = 'HOLDING'
        c.authorized = True
        c.connection_seen = True
        link.t = sample(ticks=12, token=77, estop=1, at=1.1)
        c.tick(1.1, True, (0.0, 0.0))
        self.assertEqual(c.state, 'FAULT')
        self.assertFalse(c.authorized)
        link.t = sample(ticks=14, token=77, estop=0, fault=1, at=1.2)
        c.key('e', 1.2)
        self.assertEqual(link.commands[-1], 'R')
        link.t = sample(ticks=16, token=0, estop=0, fault=0, at=1.3)
        c.tick(1.3, False, (0.0, 0.0), ('OK: RESET; CENTER REQUIRED',))
        self.assertEqual(c.state, 'READY')
        self.assertIsNone(c.center)

    def test_cli_arguments_and_preview_validation(self):
        args = arguments(['--counts', '--clearance-confirmed', '--pan-span', '0', '--tilt-span', '0', '--pan-margin', '0', '--tilt-margin', '0'])
        self.assertTrue(args.counts)
        self.assertEqual(args.pan_span, 0)
        with self.assertRaises(SystemExit):
            arguments(['--preview', '--port', '/dev/cu.usbserial-test'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
