"""Automatic face-to-pan/tilt control using encoder centre calibration and soft limits."""
import math
import secrets
from collections import deque
from statistics import median
from config import PAN, TILT
from calibration import CenterCalibration


def image_error(center, width, height, deadband=0.0):
    if width <= 0 or height <= 0 or center is None or not all(math.isfinite(v) for v in center):
        raise ValueError('Invalid image coordinates')
    values = ((center[0] - width / 2) / (width / 2),
              (center[1] - height / 2) / (height / 2))
    return tuple(0.0 if abs(v) <= deadband else max(-1.0, min(1.0, v)) for v in values)


def choose_candidates(error, pan_positive='F', tilt_positive='D', *, holding=False):
    """Return over-deadband axis commands, largest normalized error first."""
    if len(error) != 2 or not all(math.isfinite(v) and abs(v) <= 1 for v in error):
        return []
    x, y = error
    factor = 1.2 if holding else 1.0
    xp, yp = abs(x) / PAN.deadband, abs(y) / TILT.deadband
    candidates = []
    if xp > factor:
        command = pan_positive if x > 0 else ('B' if pan_positive == 'F' else 'F')
        candidates.append((xp, command.lower() if abs(x) < PAN.coarse_error else command))
    if yp > factor:
        command = tilt_positive if y > 0 else ('D' if tilt_positive == 'U' else 'U')
        candidates.append((yp, command.lower() if abs(y) < TILT.coarse_error else command))
    candidates.sort(key=lambda item: item[0], reverse=True)
    return [command for _, command in candidates]


def choose(error, pan_positive='F', tilt_positive='D', *, holding=False):
    """Choose the dominant axis; lowercase directions request a fine pulse."""
    candidates = choose_candidates(error, pan_positive, tilt_positive, holding=holding)
    return candidates[0] if candidates else None


class Controller:
    """Controller states: INITIALIZING, READY, CONFIGURING, ARMING, HOLDING,
    TRACKING, SETTLING, PAUSED, RESETTING and FAULT.

    C captures the current stopped encoder position as the centre and uploads
    encoder-based software limits. A starts tracking. No switch homing occurs.
    """
    def __init__(self, link, settings=None, *, session_seconds=180,
                 correction_budget=60, configuration_error=None,
                 pan_positive='F', tilt_positive='D', count_mode=False):
        if not 1 <= session_seconds <= 300 or not 1 <= correction_budget <= 100:
            raise ValueError('Session limits: 1..300 seconds and 1..100 corrections')
        self.link = link
        self.bench = False
        self.count_mode = count_mode
        self.unlimited_corrections = bool(count_mode and settings is not None
            and settings.pan.span() == 0 and settings.tilt.span() == 0
            and settings.clearance_verified is True)
        self.reference_used = False
        self.settings = settings
        self.configuration_error = configuration_error
        self.pan_positive = pan_positive
        self.tilt_positive = tilt_positive
        self.session_seconds = session_seconds
        self.correction_budget = correction_budget
        self.center = None
        self.token = 0
        self.sequence = 0
        self.budget = 0
        self.authorized = False
        self.connection_seen = False
        self.state = 'INITIALIZING'
        self.motion_phase = 'IDLE'
        self.note = 'Connecting to STM32; camera detection can run independently.'
        self.deadline = 0.0
        self.session_end = 0.0
        self.heartbeat_at = 0.0
        self.last_sample_at = -1.0
        self.stable_pos = None
        self.stable_at = 0.0
        self.selected = None
        self.start_pos = None
        self.start_error = None
        self.reset_at = None
        self.initialized_at = None
        self._last_stop_sent = False
        self.center_ack = False
        self.reset_ack = False
        self.pause_until = 0.0
        self.reacquire_frames = 0
        self.stop_reason = ""
        self.pause_verify = None
        self.visual_worse = [0, 0]
        self.visual_no_progress = [0, 0]
        self.visual_samples = deque(maxlen=5)
        self.axis_hold = [None, None]
        self.visual_crossings = [0, 0]

    def _check_visual_progress(self, axis, before, after):
        """Use signed visual change, not just change in absolute error."""
        if not all(math.isfinite(v) and abs(v) <= 1 for v in (before, after)):
            self._send_stop('Invalid visual error after correction; stopped.')
            return False
        band = (PAN, TILT)[axis].deadband * 1.2
        signed_progress = (before - after) * (1 if before > 0 else -1)
        crossed = before * after < 0
        improved = abs(after) < abs(before) - .01
        if abs(after) <= band or improved:
            self.visual_worse[axis] = 0
            self.visual_no_progress[axis] = 0
            self.visual_crossings[axis] = 0
        elif crossed:
            # A centre crossing is overshoot, not proof of reversed direction.
            self.visual_worse[axis] = 0
            self.visual_no_progress[axis] += 1
            self.visual_crossings[axis] += 1
        else:
            self.visual_worse[axis] = self.visual_worse[axis] + 1 if signed_progress < -.035 else 0
            self.visual_no_progress[axis] = self.visual_no_progress[axis] + 1 if signed_progress < .01 else 0
            self.visual_crossings[axis] = 0
        print(f'VisionTrack {("PAN", "TILT")[axis]}: error {before:+.3f} -> {after:+.3f}; '
              f'worse={self.visual_worse[axis]}, no_progress={self.visual_no_progress[axis]}', flush=True)
        if self.visual_worse[axis] >= 3:
            self._send_stop('Repeated corrections moving away from target; inspect direction.')
            return False
        if self.visual_no_progress[axis] >= 8 or self.visual_crossings[axis] >= 4:
            if not self.unlimited_corrections:
                self._send_stop('Repeated corrections without visual progress; inspect direction or overshoot.')
                return False
            # Do not spin blindly or disarm the other axis. Resume this axis only
            # on a meaningful new target position (or on returning to deadband).
            self.axis_hold[axis] = after
            print(f'VisionTrack HOLD: {("PAN", "TILT")[axis]} awaiting new target position.', flush=True)
        return True

    def _axis_available(self, axis, error):
        held = self.axis_hold[axis]
        if held is None:
            return True
        band = (PAN, TILT)[axis].deadband * 1.2
        if abs(error) <= band or abs(error - held) >= .15:
            self.axis_hold[axis] = None
            self.visual_no_progress[axis] = 0
            self.visual_crossings[axis] = 0
            self.visual_worse[axis] = 0
            return True
        return False

    @property
    def armed(self):
        return self.state in ('ARMING', 'HOLDING', 'TRACKING', 'SETTLING')

    def _update_stability(self, now, telemetry):
        if telemetry is None or not telemetry.fresh(now) or not telemetry.stopped:
            self.stable_pos = None
            self.stable_at = now
            self.last_sample_at = -1.0
            return
        if telemetry.received_at != self.last_sample_at:
            position = (telemetry.pan, telemetry.tilt)
            # Allow tiny encoder jitter only after a completed pulse in
            # continuous mode. Compare with a fixed anchor, not the last
            # sample, so slow accumulated movement still restarts the timer.
            tolerance = 2 if self.unlimited_corrections and self.state == 'SETTLING' else 0
            if (self.stable_pos is None or
                    any(abs(value - anchor) > tolerance
                        for value, anchor in zip(position, self.stable_pos))):
                self.stable_pos = position
                self.stable_at = now
            self.last_sample_at = telemetry.received_at

    def stable(self, now, seconds=0.70):
        return self.stable_pos is not None and now - self.stable_at >= seconds

    def _ready_telemetry(self, now):
        t = self.link.t
        return bool(self.link.version and t and t.fresh(now) and t.stopped
                    and not t.estop and not t.fault)

    def _send_stop(self, note, *, state='READY', revoke=True):
        try:
            self.link.send('S')
        finally:
            self.state = state
            self.motion_phase = 'IDLE'
            self.note = note
            self.stop_reason = note
            print('VisionTrack STOP:', note, flush=True)
            self.selected = None
            self._last_stop_sent = True
            # Firmware requires a fresh 0.6 s stopped interval before re-arming.
            self.stable_pos = None
            self.last_sample_at = -1.0
            if revoke:
                self.authorized = False

    def fail(self, note):
        if self.state == 'FAULT':
            return
        try:
            self.link.send('S')
        except OSError:
            pass
        self.authorized = False
        self.state = 'FAULT'
        self.motion_phase = 'IDLE'
        self.note = note
        self.stop_reason = note
        print('VisionTrack FAULT:', note, flush=True)
        self.selected = None

    def _configure_center(self, now):
        t = self.link.t
        if self.settings is None:
            self.note = self.configuration_error or 'Encoder calibration settings are missing.'
            return
        if not self._ready_telemetry(now) or not self.stable(now):
            self.note = 'Centre calibration blocked: motors must be stopped with stable encoder readings.'
            return
        try:
            self.settings.validate()
        except (TypeError, ValueError) as exc:
            self.note = 'Calibration settings invalid: ' + str(exc)
            return
        if self.count_mode and self.reference_used:
            self.note = 'Reference already used; restart only after checking physical clearance.'
            self.authorized = False
            return
        self.reference_used = True
        self.token = secrets.randbelow(999_999_999) + 1
        self.sequence = 0
        self.visual_worse = [0, 0]
        self.visual_no_progress = [0, 0]
        self.visual_crossings = [0, 0]
        self.axis_hold = [None, None]
        self.visual_samples.clear()
        self.pause_verify = None
        self.center = CenterCalibration(self.settings, t.pan, t.tilt, self.token)
        self.center_ack = False
        self.link.send(self.settings.command(self.token, t.pan, t.tilt))
        self.state = 'CONFIGURING'
        self.motion_phase = 'CENTER_LIMITS'
        self.deadline = now + 2.0
        self.note = 'Uploading encoder centre and software travel limits.'
        self._last_stop_sent = False

    def _arm(self, now):
        t = self.link.t
        if not self.center or not self._ready_telemetry(now) or not self.stable(now):
            self.note = 'Arm blocked: need a valid centre calibration and stable stopped encoders.'
            return False
        if t.token != self.token or not self.center.inside(t):
            self.note = 'Arm blocked: encoder token or software travel limits do not match.'
            return False
        self.link.send(f'A,{self.token}')
        self.state = 'ARMING'
        self.motion_phase = 'ARM_ACK'
        self.deadline = now + 1.0
        self.heartbeat_at = now
        self.note = 'Waiting for STM32 arm confirmation.'
        self._last_stop_sent = False
        return True

    def _pause_for_target_loss(self, note, now):
        if self.state != 'PAUSED':
            try:
                self.link.send('S')
            except OSError:
                self.fail('Could not send stop after target loss.')
                return
        self.state = 'PAUSED'
        self.motion_phase = 'IDLE'
        self.note = note + '; waiting for a confirmed face before automatic resume.'
        self.selected = None
        # Force a new stable-encoder interval after the firmware receives S.
        self.stable_pos = None
        self.last_sample_at = -1.0
        self.pause_until = now + 3.0
        self.reacquire_frames = 0
        print('VisionTrack PAUSE:', note, flush=True)
        # Keep the user's original authorization for automatic reacquisition.

    def _fire(self, now, command, error):
        t = self.link.t
        if not self.center or not self.center.allows(t, command):
            self.note = 'Software travel limit reached; holding position.'
            return
        if not self.unlimited_corrections and self.budget <= 0:
            self._send_stop('Correction budget reached; press A to authorize a new session.')
            return
        self.sequence += 1
        if not self.unlimited_corrections:
            self.budget -= 1
        self.selected = command
        self.start_pos = (t.pan, t.tilt)
        self.start_error = error
        self.link.send(f'M,{self.token},{self.sequence},{command}')
        self.state = 'TRACKING'
        self.motion_phase = 'PULSE'
        self.deadline = now + 1.5
        self.note = 'Tracking: bounded ' + command + ' pulse.'

    def tick(self, now, valid, error, events=()):
        t = self.link.t
        self._update_stability(now, t)
        if self.unlimited_corrections:
            valid = bool(valid and len(error) == 2 and all(math.isfinite(v) and abs(v) <= 1 for v in error))
            if valid:
                self.visual_samples.append(tuple(error))
                error = tuple(median(sample[i] for sample in self.visual_samples) for i in range(2))
            else:
                self.visual_samples.clear()

        if 'VisionTrack Ready' in events:
            if self.connection_seen:
                self.fail('STM32 rebooted; centre calibration and authorization were cleared.')
            else:
                self.note = 'STM32 booted; waiting for matching firmware handshake and telemetry.'
            return

        fault_event = next((e for e in events if e.startswith(('ERROR:', 'SAFETY:'))), None)
        if fault_event or (t and (t.estop or (t.fault and self.state != 'RESETTING'))):
            self.fail(fault_event or f'STM32 safety fault {t.fault}; inspect the cause before reset.')
            return

        fresh = bool(self.link.version and t and t.fresh(now))
        if not fresh:
            if self.connection_seen:
                self.fail('Communication fault: telemetry stale or firmware protocol mismatch.')
            else:
                if self.initialized_at is None:
                    self.initialized_at = now
                if now - self.initialized_at >= 5.0:
                    self.fail('Startup handshake timed out; check serial port, baud rate and firmware version.')
            return

        self.connection_seen = True
        if not t.stopped and self.state in ('INITIALIZING', 'READY', 'CONFIGURING'):
            self.fail('Unexpected motor activity while initializing/calibrating.')
            return

        if self.state == 'INITIALIZING':
            self.state = 'READY'
            if self.settings is None:
                self.note = self.configuration_error or 'Camera ready; encoder calibration settings are required for motor output.'
            else:
                self.note = 'Ready; A captures the current reference and starts bounded tracking.' if self.count_mode else 'Ready. Physically centre the mechanism, wait for stable encoders, then press C.'
            return

        if self.state == 'CONFIGURING':
            if self.count_mode and not valid:
                self.fail('Target lost during reference setup; restart after clearance check.')
                return
            if now >= self.deadline:
                self.fail('Centre/soft-limit configuration acknowledgement timed out.')
                return
            if 'OK: CENTER LIMITS' in events:
                self.center_ack = True
            if self.center_ack and t.token == self.token and t.stopped:
                self.state = 'READY'
                self.motion_phase = 'IDLE'
                self.note = 'Reference accepted; starting authorized tracking.' if self.authorized else 'Encoder reference accepted; press A.'
            return

        if self.state == 'RESETTING':
            if now >= self.deadline:
                self.fail('Explicit reset acknowledgement timed out.')
                return
            if any(e.startswith('OK: RESET; CENTER REQUIRED') for e in events):
                self.reset_ack = True
            if (self.reset_ack and t.received_at > self.reset_at and t.stopped
                  and not t.estop and not t.fault and t.token == 0):
                self.center = None
                self.token = 0
                self.center_ack = False
                self.reset_ack = False
                self.authorized = False
                self.state = 'READY'
                self.motion_phase = 'IDLE'
                self.note = 'Fault reset; restart after checking clearance.' if self.count_mode else 'Fault reset acknowledged. Re-centre the mechanism and press C to recalibrate.'
            return

        if self.state == 'FAULT':
            return

        if self.center and (t.token != self.token or not self.center.inside(t)):
            self.fail('Encoder calibration token or software travel envelope is invalid.')
            return

        # Confirmed continuous-rotation mode has no session time cutoff.
        # Keep the finite session_end value for legacy HUD compatibility.
        if self.authorized and not self.unlimited_corrections and now >= self.session_end:
            self._send_stop('Tracking session time limit reached; press A to start another session.')
            return

        if self.state in ('ARMING', 'HOLDING', 'TRACKING', 'SETTLING') and not valid:
            # An interrupted pulse has uncertain motion/sequence outcome; do not
            # automatically resume it. Completed pulses still need direction checks.
            if self.count_mode and self.state == 'TRACKING' and not (t.completed == self.sequence and t.stopped):
                self._send_stop('Face lost during unconfirmed motor pulse; stopped. Inspect before rearm.')
                return
            if self.count_mode and self.state in ('TRACKING', 'SETTLING'):
                # Let the already completed pulse settle; keep motors off via S.
                axis = 0 if self.selected.upper() in ('F', 'B') else 1
                calibration = self.settings.pan if axis == 0 else self.settings.tilt
                expected = calibration.encoder_sign * (1 if self.selected.upper() in ('F', 'U') else -1)
                delta = (t.pan, t.tilt)[axis] - self.start_pos[axis]
                if delta * expected <= 0:
                    self.fail('Encoder direction not confirmed at target loss.')
                    return
                self.pause_verify = (axis, expected, self.start_pos[axis], self.start_error[axis])
            self._pause_for_target_loss('Face lost or invalid; motors stopped', now)
            return

        if self.state == 'ARMING':
            if t.armed:
                self.state = 'HOLDING'
                self.motion_phase = 'HOLD'
                self.note = 'Automatic tracking armed; following the confirmed face.'
            elif now >= self.deadline:
                self.fail('STM32 did not confirm motor arming.')
            return

        if self.state == 'READY':
            if self.count_mode and self.authorized and not valid:
                self._send_stop('Target lost before arm; press A again.')
                return
            if self.authorized and valid and not t.armed and self._ready_telemetry(now) and self.stable(now):
                self._arm(now)
            return

        if self.state == 'PAUSED':
            if now >= self.pause_until:
                self._send_stop('Target reacquisition timed out; session ended.')
                return
            self.reacquire_frames = self.reacquire_frames + 1 if valid else 0
            if (self.authorized and self.reacquire_frames >= 3 and not t.armed
                    and self._ready_telemetry(now) and self.stable(now)):
                if self.pause_verify is not None:
                    axis, expected, start, start_error = self.pause_verify
                    if ((t.pan, t.tilt)[axis] - start) * expected <= 0:
                        self.fail('Encoder direction mismatch after reacquisition.')
                        return
                    if not self._check_visual_progress(axis, start_error, error[axis]):
                        return
                    self.pause_verify = None
                self._arm(now)
            return

        if self.state in ('HOLDING', 'TRACKING', 'SETTLING') and t.armed:
            if now - self.heartbeat_at >= 0.15:
                self.link.send(f'H,{self.token}')
                self.heartbeat_at = now
        elif self.state in ('HOLDING', 'TRACKING', 'SETTLING') and not t.armed:
            self.fail('STM32 unexpectedly disarmed during an authorized tracking session.')
            return

        if self.state == 'TRACKING':
            if now >= self.deadline:
                self.fail('Motor pulse completion was not confirmed before the deadline.')
                return
            if t.completed == self.sequence and t.stopped:
                self.state = 'SETTLING'
                self.visual_samples.clear()
                self.motion_phase = 'SETTLE'
                self.deadline = now + (4.0 if self.unlimited_corrections else 2.0)
                self.stable_pos = None
                self.stable_at = now
                self.last_sample_at = -1.0
                self.note = 'Pulse complete; waiting for encoder readings to settle.'
            return

        if self.state == 'SETTLING':
            if now >= self.deadline:
                print(f'VisionTrack SETTLE TIMEOUT: command={self.selected}, '
                      f'pan={t.pan}, tilt={t.tilt}, anchor={self.stable_pos}, '
                      f'stable_for={now - self.stable_at:.2f}s', flush=True)
                self.fail('Encoder position did not settle after the motor pulse.')
                return
            if self.stable(now, seconds=0.70):
                axis = 0 if self.selected.upper() in ('F', 'B') else 1
                delta = (t.pan, t.tilt)[axis] - self.start_pos[axis]
                calibration = self.settings.pan if axis == 0 else self.settings.tilt
                expected = calibration.encoder_sign * (1 if self.selected.upper() in ('F', 'U') else -1)
                if delta * expected <= 0:
                    self.fail('Encoder movement disagrees with the commissioned motor direction; stop and correct mapping.')
                    return
                if self.count_mode and not self._check_visual_progress(axis, self.start_error[axis], error[axis]):
                    return
                self.state = 'HOLDING'
                self.motion_phase = 'HOLD'
                self.selected = None
                self.note = 'Position settled; recalculating face error.'
            return

        if self.state == 'HOLDING':
            if not self.center.inside(t):
                self.fail('Position is outside the calibrated software travel envelope.')
                return
            axis_available = [self._axis_available(i, error[i]) for i in range(2)]
            proposals = choose_candidates(error, self.pan_positive, self.tilt_positive, holding=True)
            blocked_visual = False
            if self.unlimited_corrections:
                available = [p for p in proposals if axis_available[0 if p.upper() in ('F', 'B') else 1]]
                blocked_visual = len(available) != len(proposals)
                proposals = available
            if self.count_mode:
                proposals = [proposal.lower() for proposal in proposals]
            for proposal in proposals:
                if self.center.allows(t, proposal):
                    self._fire(now, proposal, error)
                    break
            else:
                if proposals:
                    self.note = 'Requested correction is blocked by the encoder software limit; holding position.'
                elif blocked_visual:
                    self.note = 'Tracking paused on non-progress axis; move target slightly to resume.'
                else:
                    self.note = 'Face centred; motors holding. Tracking remains active.'

    def key(self, key, now, valid=False, error=(0.0, 0.0)):
        key = key.lower()
        if key == ' ':
            if self.state == 'FAULT':
                try:
                    self.link.send('S')
                except OSError:
                    pass
            else:
                self._send_stop('Manual stop. Press A to authorize tracking again.')
        elif key == 'c' and not self.count_mode:
            if self.state == 'READY' and not self.authorized:
                self._configure_center(now)
            else:
                self.note = 'C is available only while stopped in READY state.'
        elif key == 'a':
            if self.state == 'PAUSED' and self.authorized:
                self.note = 'Session still authorized; waiting for stable face reacquisition.'
                return
            if self.count_mode and not self.authorized and self.reference_used:
                self.note = self.stop_reason or 'Reference already used; inspect clearance before restarting.'
                return
            if self.state in ('READY', 'PAUSED'):
                if not self.center and self.count_mode:
                    if not valid or not self._ready_telemetry(now) or not self.stable(now) or self.settings is None or self.reference_used:
                        self.note = self.configuration_error or 'A blocked: need fresh face, stable telemetry and valid unused clearance reference.'
                        return
                    self.authorized = True
                    self.session_end = now + self.session_seconds
                    self.budget = math.inf if self.unlimited_corrections else self.correction_budget
                    self._configure_center(now)
                    if self.state != 'CONFIGURING':
                        self.authorized = False
                elif not self.center:
                    self.note = 'Calibrate the current mechanical centre first: press C.'
                elif not valid:
                    self.note = 'A start blocked: a fresh, confirmed face must be visible.'
                else:
                    self.authorized = True
                    self.session_end = now + self.session_seconds
                    self.budget = math.inf if self.unlimited_corrections else self.correction_budget
                    if self.state == 'READY':
                        self._arm(now)
                    elif self._ready_telemetry(now) and self.stable(now):
                        self._arm(now)
                    else:
                        self.note = 'Tracking authorized; waiting for stable stopped encoders.'
            else:
                self.note = 'A is available in READY or PAUSED state.'
        elif key == 'e':
            if self.state == 'FAULT' and self.link.version and self.link.t and self.link.t.fresh(now) and self.link.t.stopped:
                self.link.send('R')
                self.state = 'RESETTING'
                self.reset_at = now
                self.reset_ack = False
                self.deadline = now + 2.0
                self.note = 'Explicit reset requested; motor output remains stopped.'
            else:
                self.note = 'E reset requires a fault and fresh stopped telemetry.'
        elif key == 'x' and self.state == 'READY' and not self.authorized:
            self.pan_positive = 'B' if self.pan_positive == 'F' else 'F'
            self.note = 'Pan image-to-motor direction changed to ' + self.pan_positive + '.'
        elif key == 'y' and self.state == 'READY' and not self.authorized:
            self.tilt_positive = 'U' if self.tilt_positive == 'D' else 'D'
            self.note = 'Tilt image-to-motor direction changed to ' + self.tilt_positive + '.'
        else:
            self.note = 'C calibrate centre | A start/resume | Space stop | E reset fault | X/Y reverse direction | Q quit'
