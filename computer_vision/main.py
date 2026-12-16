"""VisionTrack: automatic face detection/tracking with encoder-centre motor control."""
import argparse
import math
import time
from pathlib import Path

from config import (DEFAULT_SETTINGS, MODEL, CONFIDENCE, WIDTH, HEIGHT,
                    PROCESS_WIDTH, PROCESS_HEIGHT, MAX_PROCESS_SECONDS)
from calibration import Settings, CountAxis, CountSettings
from control import Controller, image_error
from serial_comm import SerialLink


def arguments(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', help='STM32 serial port; omit for camera-only preview')
    parser.add_argument('--camera', type=int, default=0)
    parser.add_argument('--preview', action='store_true', help='Never open serial or send motor commands')
    parser.add_argument('--settings', type=Path, default=DEFAULT_SETTINGS,
                        help='JSON containing measured CPR, travel range, margin and encoder signs')
    parser.add_argument('--check-settings', action='store_true', help='Validate settings without opening camera/serial')
    parser.add_argument('--session-seconds', type=float, default=180)
    parser.add_argument('--correction-budget', type=int, default=60)
    parser.add_argument('--pan-positive', choices=('F', 'B'), default='F')
    parser.add_argument('--tilt-positive', choices=('U', 'D'), default='D')
    parser.add_argument('--counts', action='store_true', help='Supervised raw-count mode; no CPR needed')
    parser.add_argument('--clearance-confirmed', action='store_true', help='Confirm actual travel and stopping clearance for configured count envelope')
    parser.add_argument('--pan-span', type=int, default=240)
    parser.add_argument('--tilt-span', type=int, default=180)
    parser.add_argument('--pan-margin', type=int, default=150)
    parser.add_argument('--tilt-margin', type=int, default=120)
    parser.add_argument('--pan-sign', type=int, choices=(-1,1), default=-1)
    parser.add_argument('--tilt-sign', type=int, choices=(-1,1), default=1)
    args = parser.parse_args(argv)
    if not 1 <= args.session_seconds <= 300 or not 1 <= args.correction_budget <= 100:
        parser.error('Session must be 1..300 seconds and correction budget 1..100')
    if args.preview and args.port:
        parser.error('--preview and --port are mutually exclusive')
    return args


def valid_target(track, faces, frame_shape, captured, now):
    height, width = frame_shape[:2]
    if not 0 <= now - captured <= MAX_PROCESS_SECONDS or track.center is None:
        return False
    if not all(math.isfinite(v) for v in track.center):
        return False
    if not (0 <= track.center[0] < width and 0 <= track.center[1] < height):
        return False
    if track.state == 'TRACKING':
        return len(faces) == 1 and track.face is not None and track.face.score >= CONFIDENCE
    # A fallback tracker is allowed only while its associated detector result is fresh.
    return (track.state == 'PERSON TRACKING' and len(faces) <= 1
            and track.face is not None and track.face.score >= 0.60)


def poll_connection(link, controller):
    if link.closed:
        return
    try:
        link.poll()
    except (OSError, ValueError, UnicodeError) as exc:
        controller.fail('Communication fault: ' + str(exc) + '; inspect the link and restart manually.')
        try:
            link.close()
        except OSError:
            pass


def main(argv=None):
    args = arguments(argv)
    if args.check_settings:
        try:
            if args.counts:
                CountSettings(CountAxis(args.pan_span, args.pan_margin, args.pan_sign), CountAxis(args.tilt_span, args.tilt_margin, args.tilt_sign), args.clearance_confirmed).validate()
            else:
                Settings.load(args.settings)
            print('Settings validated (no physical hardware test performed).')
            return 0
        except (OSError, ValueError, TypeError, KeyError) as exc:
            print('Settings invalid:', exc)
            return 1

    import cv2
    from detector import FaceDetector
    from hybrid_tracker import HybridTracker
    from enhancement import AdaptiveEnhancement
    from hud import VisionHUD, DisplayWindow, F11_KEYS

    cap = link = None
    result = 0
    try:
        settings = None
        settings_error = None
        try:
            if args.counts:
                settings = CountSettings(
                    CountAxis(args.pan_span, args.pan_margin, args.pan_sign),
                    CountAxis(args.tilt_span, args.tilt_margin, args.tilt_sign),
                    args.clearance_confirmed)
                settings.validate()
            else:
                settings = Settings.load(args.settings)
        except (OSError, ValueError, TypeError, KeyError) as exc:
            settings_error = 'Motor output unavailable: ' + str(exc)

        detector = FaceDetector(MODEL, CONFIDENCE)
        tracker = HybridTracker()
        enhancer = AdaptiveEnhancement()
        cap = cv2.VideoCapture(args.camera)
        if not cap.isOpened():
            raise RuntimeError('Camera unavailable; check macOS camera permission or try --camera 1')
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
        cap.set(cv2.CAP_PROP_FPS, 30)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        controller = None
        if args.port and not args.preview:
            link = SerialLink(args.port)
            controller = Controller(
                link, settings,
                session_seconds=args.session_seconds,
                correction_budget=args.correction_budget,
                configuration_error=settings_error,
                count_mode=args.counts,
                pan_positive=args.pan_positive,
                tilt_positive=args.tilt_positive,
            )

        hud = VisionHUD()
        window = DisplayWindow()
        print('VisionTrack: camera detection live. Press A to start; Space to stop.' if args.counts else 'VisionTrack: C then A for degree-based operation.')

        while True:
            if link:
                poll_connection(link, controller)

            captured = time.monotonic()
            ok, frame = cap.read()
            if not ok or frame is None or not frame.size:
                raise RuntimeError('Camera capture failed')
            display_frame = frame.copy()

            height, width = frame.shape[:2]
            scale = min(1.0, PROCESS_WIDTH / width, PROCESS_HEIGHT / height)
            if scale < 1.0:
                frame = cv2.resize(
                    frame,
                    (round(width * scale), round(height * scale)),
                    interpolation=cv2.INTER_AREA,
                )
            frame = enhancer.process(frame)
            faces = detector.detect(frame)
            track = tracker.update(frame, faces, captured)

            if link:
                poll_connection(link, controller)
            now = time.monotonic()
            valid = valid_target(track, faces, frame.shape, captured, now)
            proc_h, proc_w = frame.shape[:2]
            error = image_error(track.center, proc_w, proc_h, deadband=0.0) if valid else (0.0, 0.0)

            if controller:
                controller.tick(now, valid, error, link.take_events())

            display = hud.draw(
                display_frame, faces, track, error,
                valid=valid, controller=controller, now=now,
                size=window.size(), tracking_shape=frame.shape,
            )
            cv2.imshow(window.title, display)
            key = cv2.waitKeyEx(1)
            if key in (ord('q'), ord('Q'), 27) or cv2.getWindowProperty(window.title, cv2.WND_PROP_VISIBLE) < 1:
                break
            if key in F11_KEYS:
                window.toggle_fullscreen()
            elif 0 <= key < 128 and controller:
                controller.key(chr(key), time.monotonic(), valid, error)

    except KeyboardInterrupt:
        print('VisionTrack stopped by keyboard interrupt.')
    except (OSError, RuntimeError, ValueError, cv2.error) as exc:
        print('VisionTrack stopped:', exc)
        result = 1
    finally:
        try:
            if link:
                link.close()
        except OSError as exc:
            print('Stop delivery failed; MCU pulse/heartbeat watchdog remains independent:', exc)
            result = 1
        finally:
            if cap:
                cap.release()
            cv2.destroyAllWindows()
    return result


if __name__ == '__main__':
    raise SystemExit(main())
