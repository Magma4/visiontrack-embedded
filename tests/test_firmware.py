"""Execute final C firmware logic with register stubs; no board or serial device opened."""
import ctypes
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
sys.path.insert(0, str(ROOT / 'computer_vision'))

from check_firmware import build_harness, syntax_check
from control import Controller
from serial_comm import SerialLink
from test_control import continuous_settings, degree_settings


class FirmwareSerial:
    def __init__(self, firmware):
        self.fw = firmware
        self.buffer = bytearray()
        self.closed = False
        self.packets = []

    def drain(self):
        while True:
            value = self.fw.host_tx()
            if value < 0:
                break
            self.buffer.append(value)

    @property
    def in_waiting(self):
        self.drain()
        return len(self.buffer)

    def read(self, n):
        result = bytes(self.buffer[:n])
        del self.buffer[:n]
        return result

    def write(self, data):
        self.packets.append(data)
        for byte in data:
            self.fw.host_feed(byte)
        self.drain()
        return len(data)

    def close(self):
        self.closed = True


class FirmwareTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory = tempfile.TemporaryDirectory()
        cls.fw = ctypes.CDLL(str(build_harness(cls.directory.name)))

    @classmethod
    def tearDownClass(cls):
        cls.directory.cleanup()

    def setUp(self):
        self.fw.host_reset()
        self.transport = FirmwareSerial(self.fw)

    def get(self, name, typ=ctypes.c_ulong):
        return typ.in_dll(self.fw, name).value

    def set(self, name, value, typ=ctypes.c_ulong):
        typ.in_dll(self.fw, name).value = value

    def reg(self, name, value):
        self.set(name, value, ctypes.c_uint)

    def flag(self, name):
        return self.get(name, ctypes.c_ushort)

    def command(self, command):
        self.transport.write((command + '\n').encode())

    def drain_text(self):
        self.transport.drain()
        text = bytes(self.transport.buffer).decode('ascii', errors='replace')
        self.transport.buffer.clear()
        return text

    def ticks(self, n=1, pan_step=0, tilt_step=0):
        for _ in range(n):
            self.reg('TIM2_CNT', (self.get('TIM2_CNT', ctypes.c_uint) + pan_step) & 65535)
            self.reg('TIM3_CNT', (self.get('TIM3_CNT', ctypes.c_uint) + tilt_step) & 65535)
            self.fw.Timer5_ISR()

    def calibrate(self, settings=None):
        settings = settings or degree_settings()
        self.ticks(60)
        self.command(settings.command(123, 0, 0))
        self.assertEqual(self.get('calibrationToken'), 123)
        self.command('A,123')
        self.assertEqual(self.flag('hostArmed'), 1)

    def test_arm_target_syntax(self):
        syntax_check()

    def test_startup_motor_disabled_and_uncalibrated_rejected(self):
        self.assertEqual(self.get('TIM4_CCR1', ctypes.c_uint), 0)
        self.assertEqual(self.get('TIM4_CCR2', ctypes.c_uint), 0)
        self.assertEqual(self.get('calibrationToken'), 0)
        self.command('M,123,1,F')
        self.assertEqual(self.get('TIM4_CCR1', ctypes.c_uint), 0)
        self.assertEqual(self.flag('faultCode'), 3)

    def test_version_and_13_field_telemetry(self):
        self.drain_text()
        self.command('V')
        self.assertIn('OK: VISIONTRACK 1.0 CAPS=CENTER,LIMITS,PULSE,WATCHDOG,TOKEN', self.drain_text())
        self.fw.host_emit()
        tel = self.drain_text().strip()
        self.assertTrue(tel.startswith('TEL,'))
        self.assertEqual(len(tel.split(',')), 13)

    def test_pan_coarse_pulse_and_startup_allowance(self):
        self.calibrate()
        self.command('M,123,1,F')
        self.assertEqual(self.get('TIM4_CCR1', ctypes.c_uint), 400)
        # Motor starts moving before normal COARSE_TICKS (5) expires -> stops at tick 5.
        self.ticks(4, pan_step=1)
        self.assertEqual(self.flag('trackingActive'), 1)
        self.ticks(1, pan_step=1)
        self.assertEqual(self.flag('trackingActive'), 0)
        self.assertEqual(self.get('completedSequence'), 1)
        self.assertEqual(self.flag('faultCode'), 0)

        # Zero movement at tick 3 (FINE_TICKS) extends up to STARTUP_MAX_TICKS (6).
        self.ticks(30)
        self.command('H,123')
        self.ticks(30)
        self.command('H,123')
        self.command('M,123,2,f')
        self.ticks(3)
        self.assertEqual(self.flag('trackingActive'), 1)
        self.ticks(2)
        self.assertEqual(self.flag('trackingActive'), 1)
        self.ticks(1, pan_step=2)
        self.assertEqual(self.flag('trackingActive'), 0)
        self.assertEqual(self.get('completedSequence'), 2)
        self.assertEqual(self.flag('faultCode'), 0)

    def test_tilt_fine_pulse_and_count_threshold(self):
        self.calibrate()
        self.command('M,123,1,u')
        self.assertEqual(self.get('TIM4_CCR2', ctypes.c_uint), 300)
        self.ticks(2, tilt_step=1)
        self.assertEqual(self.flag('trackingActive'), 1)
        self.ticks(1, tilt_step=1)
        self.assertEqual(self.flag('trackingActive'), 0)
        self.assertEqual(self.get('completedSequence'), 1)

        self.ticks(30)
        self.command('H,123')
        self.ticks(30)
        self.command('H,123')
        self.command('M,123,2,f')
        self.ticks(1, pan_step=15)
        self.assertEqual(self.flag('trackingActive'), 0)
        self.assertEqual(self.get('completedSequence'), 2)

    def test_stall_fault_and_wrong_direction_fault(self):
        self.calibrate()
        self.command('M,123,1,F')
        self.ticks(6)
        self.assertEqual(self.flag('faultCode'), 5)
        self.assertEqual(self.get('calibrationToken'), 0)

        self.fw.host_reset()
        self.calibrate()
        self.command('M,123,1,F')
        self.ticks(1, pan_step=-3)
        self.assertEqual(self.flag('faultCode'), 6)

    def test_continuous_zero_span_mode_allows_unbounded_travel(self):
        self.calibrate(continuous_settings())
        self.command('M,123,1,f')
        self.ticks(1, pan_step=-15)
        self.assertEqual(self.flag('faultCode'), 0)
        self.assertEqual(self.get('completedSequence'), 1)

    def test_degree_limits_and_encoder_wrap(self):
        self.calibrate()
        self.set('panPosition', 220, ctypes.c_long)
        self.command('M,123,1,F')
        self.assertEqual(self.get('TIM4_CCR1', ctypes.c_uint), 0)
        self.assertNotEqual(self.flag('faultCode'), 0)

        self.fw.host_reset()
        self.set('previousPan', 65534, ctypes.c_uint)
        self.reg('TIM2_CNT', 2)
        self.fw.Timer5_ISR()
        self.assertEqual(self.get('panPosition', ctypes.c_long), 4)
        self.reg('TIM2_CNT', 65534)
        self.fw.Timer5_ISR()
        self.assertEqual(self.get('panPosition', ctypes.c_long), 0)

    def test_pb12_estop_and_uart_error_and_watchdog(self):
        self.calibrate()
        self.command('M,123,1,F')
        self.reg('GPIOB_IDR', 4096)
        self.reg('EXTI_PR', 4096)
        self.fw.EmergencyStop_ISR()
        self.assertEqual(self.get('TIM4_CCR1', ctypes.c_uint), 0)
        self.assertEqual(self.flag('faultCode'), 1)
        self.command('R')
        self.assertEqual(self.flag('emergencyStop'), 1)
        self.reg('GPIOB_IDR', 0)
        self.reg('EXTI_PR', 0)
        self.command('R')
        self.assertEqual(self.flag('emergencyStop'), 0)

        self.fw.host_reset()
        self.calibrate()
        self.command('M,123,1,F')
        self.reg('USART2_SR', 8)
        self.reg('USART2_DR', 0)
        self.fw.UartReceive_ISR()
        self.assertEqual(self.get('TIM4_CCR1', ctypes.c_uint), 0)
        self.assertEqual(self.flag('faultCode'), 3)

        self.fw.host_reset()
        self.calibrate()
        self.ticks(55)
        self.assertEqual(self.flag('faultCode'), 4)
        self.assertEqual(self.flag('hostArmed'), 0)

    def test_python_to_c_continuous_session(self):
        now = [0.0]
        link = SerialLink(transport=self.transport, clock=lambda: now[0])
        c = Controller(link, continuous_settings(), count_mode=True)

        def step(error=(0.0, 0.0), valid=True, pan_step=0):
            now[0] += 0.2
            for _ in range(20):
                self.ticks(1, pan_step=pan_step if self.flag('trackingActive') else 0)
                if self.get('systemTicks') % 20 == 0 and self.get('calibrationToken') and self.flag('hostArmed'):
                    self.command('H,' + str(self.get('calibrationToken')))
            self.fw.host_emit()
            link.poll()
            c.tick(now[0], valid, error, link.take_events())

        for _ in range(5):
            step()
        self.assertEqual(c.state, 'READY')
        c.key('a', now[0], True, (0.5, 0.0))
        for _ in range(10):
            step((0.5, 0.0))
            if c.state == 'HOLDING':
                break
        self.assertEqual(c.state, 'HOLDING')
        step((0.5, 0.0), pan_step=-1)
        self.assertIn(c.state, ('TRACKING', 'SETTLING'))
        for _ in range(10):
            step((0.0, 0.0), pan_step=-1)
            if c.state == 'HOLDING':
                break
        self.assertEqual(c.state, 'HOLDING')
        link.close()
        self.assertTrue(self.transport.closed)


if __name__ == '__main__':
    unittest.main(verbosity=2)
