"""Proposed ASCII protocol; not compatible with firmware until implemented."""
import math
from config import BAUD, SEND_HZ


def encode(valid, x=0., y=0.):
    if not valid or not (math.isfinite(x) and math.isfinite(y)):
        return b'S\n'
    def scale(v):
        return round(max(-1., min(1., v))*1000)
    return f'T,{scale(x)},{scale(y)}\n'.encode('ascii')


class SerialLink:
    def __init__(self, port=None, baud=BAUD, transport=None):
        self.transport = transport
        if port is not None and transport is None:
            import serial
            self.transport = serial.Serial(port, baud, timeout=0, write_timeout=0.1)
        self.last_sent = None
        self.last_packet = b'S\n'

    def send(self, now, valid, x=0., y=0., force=False):
        packet = encode(valid, x, y)
        urgent_stop = packet == b'S\n' and self.last_packet != packet
        if not (force or urgent_stop or self.last_sent is None or now-self.last_sent >= 1/SEND_HZ):
            return False
        if self.transport is not None:
            if self.transport.write(packet) != len(packet):
                raise OSError('Incomplete serial packet')
        self.last_packet = packet
        self.last_sent = now
        return True

    def close(self):
        if self.transport is not None:
            try:
                self.transport.write(b'S\n')
            finally:
                self.transport.close()
