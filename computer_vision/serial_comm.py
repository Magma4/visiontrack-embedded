"""Bounded UART transport for the no-switch centre/limits firmware."""
import time
from config import BAUD, VERSION
from telemetry import parse_telemetry


class SerialLink:
    def __init__(self, port=None, *, transport=None, clock=time.monotonic):
        real_port = transport is None
        if transport is None:
            import serial
            transport = serial.Serial(port, BAUD, timeout=0, write_timeout=0.1)
        self.ser, self.clock = transport, clock
        self.buf = bytearray()
        self.t = None
        self.version = False
        self.events = []
        self.closed = False
        try:
            if real_port:
                # Let the USB-UART link and TFT initialization settle.
                time.sleep(2.0)
                self.ser.reset_input_buffer()
                # Opening the port can start reception halfway through a line.
                # Align to the next newline, retaining any complete first message.
                first = bytearray()
                end = time.monotonic() + 1.0
                while time.monotonic() < end:
                    b = self.ser.read(1)
                    if not b:
                        time.sleep(0.005)
                        continue
                    first.extend(b)
                    if b == b'\n':
                        if first.startswith((b'TEL,', b'OK:', b'ERROR:',
                                             b'SAFETY:', b'VisionTrack Ready')):
                            self.buf.extend(first)
                        break
                    if len(first) > 192:
                        raise ValueError('Oversized startup UART line')
                else:
                    raise OSError('No complete STM32 startup line received')
                # Reproduce the successful diagnostic: newline, stop, version.
                # Poll during the waits so safety messages are not discarded.
                for command in ('', 'S'):
                    self.send(command)
                    end = time.monotonic() + 1.0
                    while time.monotonic() < end:
                        self.poll()
                        time.sleep(0.01)
                self.send('V')
            else:
                self.send('\nS')
                self.send('V')
        except Exception:
            self.ser.close()
            raise

    def send(self, command):
        data = (command + '\n').encode('ascii')
        if self.ser.write(data) != len(data):
            raise OSError('Short UART write')

    def poll(self):
        try:
            count = self.ser.in_waiting
            if count > 2048:
                raise ValueError('UART backlog; stop and restart with fresh telemetry')
            if count:
                self.buf.extend(self.ser.read(count))
            while b'\n' in self.buf:
                raw, _, rest = self.buf.partition(b'\n')
                self.buf = bytearray(rest)
                if len(raw) > 192:
                    raise ValueError('Oversized UART line')
                line = raw.decode('ascii').rstrip('\r')
                if line.startswith('TEL,'):
                    sample = parse_telemetry(line, self.clock())
                    if self.t is not None:
                        delta = (sample.ticks - self.t.ticks) & 0xffffffff
                        if delta == 0 or delta > 0x7fffffff:
                            raise ValueError('Repeated/out-of-order telemetry or MCU reboot')
                    self.t = sample
                elif line == VERSION:
                    self.version = True
                    self.events.append(line)
                elif line == 'VisionTrack Ready':
                    self.version = False
                    self.t = None
                    self.events.append(line)
                elif line.startswith(('OK:', 'ERROR:', 'SAFETY:')):
                    self.events.append(line)
                elif line and not line.startswith('ENC,'):
                    raise ValueError('Unknown UART response / incompatible firmware: ' + line)
            if len(self.buf) > 192 or len(self.events) > 64:
                raise ValueError('Malformed or excessive UART data')
        except (ValueError, UnicodeError, OSError):
            self.t = None
            self.version = False
            try:
                self.send('S')
            except OSError:
                pass
            raise

    def take_events(self):
        events, self.events = self.events, []
        return events

    def close(self):
        if self.closed:
            return
        self.closed = True
        try:
            self.send('S')
        finally:
            self.ser.close()
