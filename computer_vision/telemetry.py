"""Strict parser for the centre/soft-limit firmware telemetry (13 fields)."""
from dataclasses import dataclass
import re
from config import TELEMETRY_TIMEOUT


@dataclass(frozen=True)
class Telemetry:
    ticks: int
    token: int
    pan: int
    tilt: int
    pan_pwm: int
    tilt_pwm: int
    adc: int
    estop: int
    active: int
    fault: int
    armed: int
    completed: int
    received_at: float

    @property
    def stopped(self):
        return not (self.active or self.pan_pwm or self.tilt_pwm)

    def fresh(self, now):
        return 0 <= now - self.received_at < TELEMETRY_TIMEOUT


def parse_telemetry(line, now):
    fields = line.split(',')
    if len(fields) != 13 or fields[0] != 'TEL':
        raise ValueError('Invalid telemetry format: expected centre-limit firmware (13 fields)')
    if not all(re.fullmatch(r'-?[0-9]{1,10}', field) for field in fields[1:]):
        raise ValueError('Invalid telemetry number')
    v = list(map(int, fields[1:]))
    ticks, token, pan, tilt, pp, tp, adc, estop, active, fault, armed, done = v
    if not (
        0 <= ticks <= 0xffffffff and 0 <= token <= 1_000_000_000
        and abs(pan) <= 1_000_000_000 and abs(tilt) <= 1_000_000_000
        and 0 <= pp <= 40 and 0 <= tp <= 30 and 0 <= adc <= 4095
        and all(n in (0, 1) for n in (estop, active, armed))
        and 0 <= fault <= 9 and 0 <= done <= 1_000_000_000
    ):
        raise ValueError('Telemetry field outside supported range')
    return Telemetry(*v, now)
