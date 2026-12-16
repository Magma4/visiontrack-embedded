"""Encoder-based centre calibration and software travel limits; no home switches."""
from dataclasses import dataclass, asdict
import json
import math
from pathlib import Path
from config import PAN, TILT


def encoder_delta(current, previous):
    """Signed 16-bit delta; sample before half a counter revolution elapses."""
    return ((current - previous + 32768) & 0xffff) - 32768


def measure_resolution(start, end, known_angle):
    """Estimate output-shaft counts/revolution from a measured angular move."""
    if not math.isfinite(known_angle) or not 1 <= abs(known_angle) <= 360:
        raise ValueError('Known angle must be between 1 and 360 degrees')
    if not all(isinstance(v, int) and abs(v) <= 1_000_000_000 for v in (start, end)) or start == end:
        raise ValueError('Use different, signed accumulated telemetry counts')
    result = abs(end - start) * 360.0 / abs(known_angle)
    if not 16 <= result <= 1_000_000:
        raise ValueError('Measured resolution outside supported range')
    return result


@dataclass(frozen=True)
class AxisCalibration:
    cpr: float
    half_range: float
    margin: int
    encoder_sign: int  # encoder direction for F (pan) or U (tilt)

    def span(self):
        return math.floor(self.cpr * self.half_range / 360.0)

    def validate(self, maximum, tuning):
        if type(self.cpr) not in (int, float) or not math.isfinite(self.cpr) or not 16 <= self.cpr <= 1_000_000:
            raise ValueError('Verified output-shaft counts per revolution are missing or invalid')
        if type(self.half_range) not in (int, float) or not math.isfinite(self.half_range) or not 0 < self.half_range <= maximum:
            raise ValueError('Angular range exceeds the supported mechanical maximum')
        if type(self.margin) is not int or self.margin < tuning.coarse_counts:
            raise ValueError('Stopping margin must cover at least the coarse pulse; include measured coast and clearance')
        if type(self.encoder_sign) is not int or self.encoder_sign not in (-1, 1):
            raise ValueError('Verify encoder sign for F/pan and U/tilt')
        if self.span() <= self.margin + tuning.fine_counts:
            raise ValueError('Range is too small for the stopping margin and a fine correction')


@dataclass(frozen=True)
class Settings:
    pan: AxisCalibration
    tilt: AxisCalibration
    clearance_verified: bool

    def validate(self):
        self.pan.validate(180, PAN)
        self.tilt.validate(45, TILT)
        if self.clearance_verified is not True:
            raise ValueError('Verify physical mechanism and cable clearance before enabling motor output')

    def save(self, path):
        self.validate()
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.with_suffix(path.suffix + '.tmp')
        temporary.write_text(json.dumps(asdict(self), indent=2, allow_nan=False) + '\n')
        temporary.replace(path)

    @classmethod
    def load(cls, path):
        data = json.loads(Path(path).read_text())
        # Accept both the earlier nested `axes` schema and the flat centre-build schema.
        axes = data.get('axes', data)
        result = cls(
            AxisCalibration(**axes['pan']),
            AxisCalibration(**axes['tilt']),
            axes['clearance_verified'],
        )
        result.validate()
        return result

    def command(self, token, center_pan, center_tilt):
        """Firmware L command: set current encoder position as centre + soft limits."""
        self.validate()
        values = (
            token, center_pan, center_tilt,
            self.pan.span(), self.tilt.span(),
            self.pan.margin, self.tilt.margin,
            self.pan.encoder_sign, self.tilt.encoder_sign,
        )
        return 'L,' + ','.join(map(str, values))


@dataclass(frozen=True)
class CenterCalibration:
    settings: Settings
    pan: int
    tilt: int
    token: int

    def inside(self, sample):
        if sample is None:
            return False
        return all(
            axis.span() == 0 or abs(pos - center) < axis.span()
            for pos, center, axis in (
                (sample.pan, self.pan, self.settings.pan),
                (sample.tilt, self.tilt, self.settings.tilt),
            )
        )

    def allows(self, sample, command):
        if not self.inside(sample):
            return False
        tilt_axis = command.upper() in ('U', 'D')
        axis, tuning = (self.settings.tilt, TILT) if tilt_axis else (self.settings.pan, PAN)
        pos, center = (sample.tilt, self.tilt) if tilt_axis else (sample.pan, self.pan)
        direction = axis.encoder_sign * (1 if command.upper() in ('F', 'U') else -1)
        travel = tuning.fine_counts if command.islower() else tuning.coarse_counts
        if axis.span() == 0:
            return command in ('F', 'B', 'U', 'D', 'f', 'b', 'u', 'd')
        projected = pos - center + direction * travel
        return abs(projected) < axis.span() - axis.margin


@dataclass(frozen=True)
class CountAxis:
    travel: int
    margin: int
    encoder_sign: int
    cpr: object = None

    def span(self):
        return self.travel

    def validate(self, maximum, tuning):
        # Explicit zero span and margin select a mechanically unrestricted axis.
        if type(self.travel) is int and self.travel == 0:
            if type(self.margin) is not int or self.margin != 0 or self.encoder_sign not in (-1, 1):
                raise ValueError('Continuous axis requires zero margin and valid encoder sign')
            return
        if type(self.travel) is not int or not 0 < self.travel <= maximum:
            raise ValueError('Invalid raw count half-range')
        if type(self.margin) is not int or self.margin < tuning.coarse_counts:
            raise ValueError('Invalid stopping margin in counts')
        if self.travel <= self.margin + tuning.fine_counts:
            raise ValueError('Insufficient count range for a fine pulse')
        if self.encoder_sign not in (-1, 1):
            raise ValueError('Invalid encoder sign')


@dataclass(frozen=True)
class CountSettings(Settings):
    def validate(self):
        self.pan.validate(500000, PAN)
        self.tilt.validate(125000, TILT)
        if self.clearance_verified is not True:
            raise ValueError('Confirm physical and cable clearance and stopping margin before motor output')


def degrees(count, center, counts_per_revolution):
    if counts_per_revolution is None:
        return float('nan')  # Legacy HUD compatibility; updated HUD displays counts only.
    if not math.isfinite(counts_per_revolution) or counts_per_revolution <= 0:
        raise ValueError('Invalid encoder resolution')
    return (count-center)*360.0/counts_per_revolution
