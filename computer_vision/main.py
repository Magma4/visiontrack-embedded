"""VisionTrack camera preview. Motor output is opt-in and disarmed at launch."""
import argparse
import csv
from pathlib import Path
import time
import cv2
from config import MODEL, WIDTH, HEIGHT, CAMERA_FPS, CONFIDENCE, DEADBAND, BAUD, MAX_PROCESS_SECONDS
from detector import FaceDetector
from tracker import SingleTargetTracker
from control import image_error
from serial_comm import SerialLink


def draw(frame, faces, track, error, fps, armed, serial_active, process_ms):
    h, w = frame.shape[:2]
    cx, cy = w//2, h//2
    cv2.drawMarker(frame, (cx, cy), (255, 255, 255), cv2.MARKER_CROSS, 20, 1)
    dx, dy = int(w/2*DEADBAND), int(h/2*DEADBAND)
    cv2.rectangle(frame, (cx-dx, cy-dy), (cx+dx, cy+dy), (180, 180, 180), 1)
    for face in faces:
        color = (0, 210, 0) if face is track.face else (100, 100, 230)
        cv2.rectangle(frame, (int(face.x), int(face.y)), (int(face.x+face.w), int(face.y+face.h)), color, 2)
        cv2.putText(frame, f'{face.score:.2f}', (int(face.x), max(15, int(face.y)-5)),
                    cv2.FONT_HERSHEY_SIMPLEX, .45, color, 1)
    if track.center is not None:
        point = tuple(round(v) for v in track.center)
        cv2.circle(frame, point, 4, (0, 220, 255), -1)
        cv2.line(frame, (cx, cy), point, (0, 220, 255), 1)
    mode = 'PREVIEW ONLY' if not serial_active else ('ARMED' if armed else 'DISARMED')
    lines = [f'{track.state} | {mode}', f'X {error[0]:+.3f} Y {error[1]:+.3f}',
             f'{fps:.1f} FPS | processing {process_ms:.1f} ms', 'R reset | A arm | SPACE stop | Q quit']
    for i, line in enumerate(lines):
        cv2.putText(frame, line, (8, 20+i*19), cv2.FONT_HERSHEY_SIMPLEX, .48, (0, 0, 0), 3)
        cv2.putText(frame, line, (8, 20+i*19), cv2.FONT_HERSHEY_SIMPLEX, .48, (255, 255, 255), 1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera', type=int, default=0)
    parser.add_argument('--video', type=Path, help='Offline test; serial output forbidden')
    parser.add_argument('--model', type=Path, default=MODEL)
    parser.add_argument('--confidence', type=float, default=CONFIDENCE)
    parser.add_argument('--port', help='Enable serial transport, e.g. COM3; still disarmed')
    parser.add_argument('--baud', type=int, default=BAUD)
    parser.add_argument('--csv', type=Path, help='Optional numeric metrics; no images saved')
    args = parser.parse_args()
    if args.video and args.port:
        parser.error('Serial output is disabled for recorded video.')
    if not 0 < args.confidence <= 1:
        parser.error('Confidence must be in (0, 1].')
    detector = FaceDetector(args.model, args.confidence)
    tracker = SingleTargetTracker()
    cap = cv2.VideoCapture(str(args.video) if args.video else args.camera)
    link = log = None
    armed = False
    try:
        if not cap.isOpened():
            raise RuntimeError('Could not open camera/video. Try --camera 1 or check permissions.')
        if not args.video:
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
            cap.set(cv2.CAP_PROP_FPS, CAMERA_FPS)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # best effort; backend may ignore
        link = SerialLink(args.port, args.baud)
        link.send(time.monotonic(), False, force=True)
        if args.csv:
            log = args.csv.open('w', newline='', encoding='utf-8')
            writer = csv.writer(log)
            writer.writerow(['time_s','state','detections','raw_x_px','raw_y_px','filtered_x_px','filtered_y_px','error_x','error_y','fps','process_ms','armed'])
        start = last = time.monotonic()
        fps = 0.
        previous_size = None
        while True:
            ok, frame = cap.read()
            captured = time.monotonic()
            if not ok:
                link.send(captured, False, force=True)
                break
            h, w = frame.shape[:2]
            if w > WIDTH:
                frame = cv2.resize(frame, (WIDTH, round(h*WIDTH/w)), interpolation=cv2.INTER_AREA)
            h, w = frame.shape[:2]
            if previous_size is not None and previous_size != (w,h):
                tracker.reset()
                armed = False
            previous_size = (w,h)
            faces = detector.detect(frame)
            track = tracker.update(faces, captured)
            now = time.monotonic()
            valid = track.state == 'TRACKING' and now-captured <= MAX_PROCESS_SECONDS
            error = image_error(track.center, w, h) if valid else (0., 0.)
            if not valid:
                armed = False
            link.send(now, armed and valid, *error)
            instant = 1/max(now-last, 1e-6)
            fps = instant if fps == 0 else .9*fps+.1*instant
            last = now
            ms = (now-captured)*1000
            draw(frame, faces, track, error, fps, armed, bool(args.port), ms)
            if log:
                raw = track.face.center if track.face else ('','')
                filt = track.center if track.center else ('','')
                writer.writerow([now-start,track.state,len(faces),*raw,*filt,*error,fps,ms,int(armed)])
            cv2.imshow('VisionTrack', frame)
            key = cv2.waitKey(1) & 0xff
            if key in (ord('q'), 27):
                break
            if key == ord('r'):
                tracker.reset()
                armed = False
                link.send(time.monotonic(), False, force=True)
            if key == ord(' '):
                armed = False
                link.send(time.monotonic(), False, force=True)
            if key == ord('a') and args.port and valid:
                armed = True
            if cv2.getWindowProperty('VisionTrack', cv2.WND_PROP_VISIBLE) < 1:
                break
    finally:
        try:
            if link:
                link.close()
        finally:
            if log:
                log.close()
            cap.release()
            cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
