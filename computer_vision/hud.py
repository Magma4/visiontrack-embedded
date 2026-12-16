"""Resizable camera presentation; rendering and window controls never authorize motion."""
import ctypes
import platform
import sys
import cv2
import numpy as np
from config import PAN, TILT
from calibration import degrees

DEFAULT_SIZE = (1280, 720)
# waitKeyEx preserves Cocoa function keys and Win32/Qt/X11 extended key codes.
F11_KEYS = frozenset((0xF70E, 0x7A0000, 0x0100003A, 0xFFC8))


class _CocoaGeometry:
    """Read Cocoa content bounds: HighGUI's Cocoa image rect is the *input image* size.

    Use the existing NSApplication/NSWindow; no additional window or event loop.
    NSRect uses a separate structure-return ABI on Intel Macs.
    """
    class Rect(ctypes.Structure):
        _fields_ = [(name, ctypes.c_double) for name in ('x', 'y', 'width', 'height')]

    def __init__(self):
        self.appkit = ctypes.CDLL('/System/Library/Frameworks/AppKit.framework/AppKit')
        self.objc = ctypes.CDLL('/usr/lib/libobjc.A.dylib')
        self.objc.objc_getClass.argtypes = [ctypes.c_char_p]
        self.objc.objc_getClass.restype = ctypes.c_void_p
        self.objc.sel_registerName.argtypes = [ctypes.c_char_p]
        self.objc.sel_registerName.restype = ctypes.c_void_p
        self.selectors = {}
        self.message = ctypes.cast(self.objc.objc_msgSend, ctypes.c_void_p).value
        self.pointer_call = ctypes.CFUNCTYPE(ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p)(self.message)
        self.count_call = ctypes.CFUNCTYPE(ctypes.c_ulong, ctypes.c_void_p, ctypes.c_void_p)(self.message)
        self.index_call = ctypes.CFUNCTYPE(ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_ulong)(self.message)
        self.string_call = ctypes.CFUNCTYPE(ctypes.c_char_p, ctypes.c_void_p, ctypes.c_void_p)(self.message)
        if platform.machine() == 'x86_64':
            self.rect_call = None
            self.stret = self.objc.objc_msgSend_stret
            self.stret.argtypes = [ctypes.POINTER(self.Rect), ctypes.c_void_p, ctypes.c_void_p]
            self.stret.restype = None
        else:
            self.rect_call = ctypes.CFUNCTYPE(self.Rect, ctypes.c_void_p, ctypes.c_void_p)(self.message)

    def selector(self, name):
        if name not in self.selectors:
            self.selectors[name] = self.objc.sel_registerName(name.encode())
        return self.selectors[name]

    def pointer(self, obj, name):
        return self.pointer_call(obj, self.selector(name)) if obj else None

    def rectangle(self, obj, name):
        if not obj:
            return self.Rect()
        if self.rect_call:
            return self.rect_call(obj, self.selector(name))
        result = self.Rect()
        self.stret(ctypes.byref(result), obj, self.selector(name))
        return result

    def available_size(self):
        screen = self.pointer(self.objc.objc_getClass(b'NSScreen'), 'mainScreen')
        rect = self.rectangle(screen, 'visibleFrame')
        return int(rect.width), int(rect.height)-32  # leave room for the title bar

    def content_size(self, title):
        app = self.pointer(self.objc.objc_getClass(b'NSApplication'), 'sharedApplication')
        windows = self.pointer(app, 'windows')
        if not windows:
            return None
        for i in range(self.count_call(windows, self.selector('count'))):
            window = self.index_call(windows, self.selector('objectAtIndex:'), i)
            name = self.pointer(window, 'title')
            if name and self.string_call(name, self.selector('UTF8String')) == title.encode():
                rect = self.rectangle(self.pointer(window, 'contentView'), 'bounds')
                return round(rect.width), round(rect.height)
        return None


class DisplayWindow:
    """HighGUI window lifecycle and viewport sizing, separate from tracking decisions."""
    def __init__(self, title='VisionTrack'):
        self.title = title
        self.fullscreen = False
        self.cocoa = None
        if sys.platform == 'darwin':
            try:
                self.cocoa = _CocoaGeometry()
            except (OSError, AttributeError):
                pass
        available = self.available_size()
        self.minimum_size = (min(640, available[0]), min(400, available[1]))
        scale = min(1., available[0]/DEFAULT_SIZE[0], available[1]/DEFAULT_SIZE[1])
        self.windowed_size = tuple(max(1, round(v*scale)) for v in DEFAULT_SIZE)
        self.last_size = self.windowed_size
        cv2.namedWindow(title, cv2.WINDOW_NORMAL | cv2.WINDOW_FREERATIO)
        cv2.resizeWindow(title, *self.windowed_size)

    def available_size(self):
        if self.cocoa:
            size = self.cocoa.available_size()
            if size[0] >= 320 and size[1] >= 240:
                return size
        # Tk is an optional screen-size fallback, not an application event loop.
        try:
            import tkinter
        except ImportError:
            return DEFAULT_SIZE
        try:
            root = tkinter.Tk()
            root.withdraw()
            try:
                size = root.winfo_screenwidth()-40, root.winfo_screenheight()-80
                return size if size[0] >= 320 and size[1] >= 240 else DEFAULT_SIZE
            finally:
                root.destroy()
        except tkinter.TclError:
            # Headless/missing Tcl installations still allow a sensible default.
            return DEFAULT_SIZE

    def size(self):
        size = self.cocoa.content_size(self.title) if self.cocoa else None
        if not size:
            try:
                _, _, width, height = cv2.getWindowImageRect(self.title)
                size = (width, height)
            except cv2.error:
                size = None
        if size and min(size) >= 64:
            if not self.fullscreen:
                usable = tuple(max(value, minimum) for value, minimum in zip(size, self.minimum_size))
                if usable != size:
                    # Keep controls readable when dragging the window very small.
                    cv2.resizeWindow(self.title, *usable)
                    size = usable
            self.last_size = size
        return self.last_size

    def toggle_fullscreen(self):
        if not self.fullscreen:
            self.windowed_size = self.size()
        self.fullscreen = not self.fullscreen
        cv2.setWindowProperty(self.title, cv2.WND_PROP_FULLSCREEN,
                              cv2.WINDOW_FULLSCREEN if self.fullscreen else cv2.WINDOW_NORMAL)
        if not self.fullscreen:
            cv2.resizeWindow(self.title, *self.windowed_size)


def camera_rect(frame_shape, size):
    """Largest uncropped, aspect-preserving camera rectangle in the viewport."""
    height, width = frame_shape[:2]
    out_width, out_height = size
    scale = min(out_width/width, out_height/height)
    width, height = max(1, round(width*scale)), max(1, round(height*scale))
    return (out_width-width)//2, (out_height-height)//2, width, height


def wrap_text(value, width, font_size):
    """Wrap all status text, including long paths, without dropping trailing words."""
    lines, line = [], ''
    for char in value:
        candidate = line + char
        if line and cv2.getTextSize(candidate, cv2.FONT_HERSHEY_SIMPLEX, font_size, 1)[0][0] > width:
            split = line.rfind(' ')
            if split > 0:
                lines.append(line[:split])
                line = line[split+1:] + char
            else:
                lines.append(line)
                line = char
        else:
            line = candidate
    return lines + [line]


class VisionHUD:
    def draw(self, frame, faces, track, error, *, valid=False, controller=None, now=0,
             size=DEFAULT_SIZE, tracking_shape=None):
        width, height = size
        canvas = np.zeros((height, width, 3), dtype=np.uint8)
        ox, oy, vw, vh = camera_rect(frame.shape, size)
        interpolation = cv2.INTER_AREA if vw < frame.shape[1] else cv2.INTER_LINEAR
        canvas[oy:oy+vh, ox:ox+vw] = cv2.resize(frame, (vw, vh), interpolation=interpolation)
        # Detection stays at its established processing size; presentation uses the capture.
        th, tw = (tracking_shape or frame.shape)[:2]
        sx, sy = vw/tw, vh/th
        center = (ox+vw//2, oy+vh//2)
        cv2.drawMarker(canvas, center, (235, 235, 235), cv2.MARKER_CROSS, 24, 1)
        dx, dy = round(vw*PAN.deadband/2), round(vh*TILT.deadband/2)
        cv2.rectangle(canvas, (center[0]-dx, center[1]-dy), (center[0]+dx, center[1]+dy), (180, 180, 180), 1)
        boxes = list(faces)
        if track.face is not None and track.face not in boxes:
            boxes.append(track.face)
        for box in boxes:
            cv2.rectangle(canvas, (ox+round(box.x*sx), oy+round(box.y*sy)),
                          (ox+round((box.x+box.w)*sx), oy+round((box.y+box.h)*sy)), (80, 210, 90), 2)
        if valid:
            target = (ox+round(track.center[0]*sx), oy+round(track.center[1]*sy))
            cv2.line(canvas, center, target, (50, 210, 255), 1)
            cv2.circle(canvas, target, 4, (50, 210, 255), 1)

        c = controller
        t = c.link.t if c else None
        fresh = bool(t and t.fresh(now))
        mode = 'UNLOADED BENCH' if c and getattr(c, "bench", False) else 'AUTOMATIC' if c else 'PREVIEW'
        angles = ('--', '--')
        if c and c.center and fresh and not getattr(c, "count_mode", False):
            angles = (f'{degrees(t.pan,c.center.pan,c.center.settings.pan.cpr):+.1f}',
                      f'{degrees(t.tilt,c.center.tilt,c.center.settings.tilt.cpr):+.1f}')
        status = 'CONNECTED' if c and c.link.version and fresh else 'WAITING / STALE' if c else 'OFF'
        left = [
            f'{mode} | {"ARMED" if c and c.armed else "START AUTHORIZED" if c and getattr(c, "authorized", False) else "DISARMED"} | {c.state if c else "CAMERA ONLY"}',
            f'Target: {track.state} | Error X {error[0]:+.3f} Y {error[1]:+.3f}',
            f'Pan: {angles[0]} deg | Count {t.pan if fresh else "--"} | PWM {str(t.pan_pwm)+"%" if fresh else "--"}',
            f'Tilt: {angles[1]} deg | Count {t.tilt if fresh else "--"} | PWM {str(t.tilt_pwm)+"%" if fresh else "--"}',
        ]
        right = [
            f'Serial: {status} | Reference: {"SET" if c and c.center else "AUTO ON A" if c and getattr(c, "count_mode", False) else "REQUIRED"}',
            f'E-stop: {"LATCHED" if t and t.estop else "CLEAR" if fresh else "UNKNOWN"} | Fault: {t.fault if fresh else "--"}',
            f'Correction: {getattr(c, "selected", None) or "HOLD" if c else "NONE"} | Deadband {PAN.deadband:.2f}/{TILT.deadband:.2f}',
            f'Session: {max(0,getattr(c, "session_end", 0)-now):.0f}s | Corrections left: {getattr(c, "budget", 0)}' if c else 'Preview: no serial output',
        ]
        controls = ['A start tracking | C reference (degree mode) | Space stop | E fault reset | F11 fullscreen | Q/Esc quit' +
                    (' | F/B/U/D pulse (lowercase: fine)' if c and getattr(c, "bench", False) else '')]
        note = c.note if c else 'Preview only. Use --port to connect STM32.'
        font_size = min(.52, width/2200, height/1000)
        padding = max(4, round(12*min(1., width/1280)))
        column_width = (width-3*padding)//2
        # Reflow at smaller sizes; retain every telemetry value, control and blocking reason.
        while True:
            line_height = max(8, round(36*font_size))
            left_lines = [line for value in left for line in wrap_text(value, column_width, font_size)]
            right_lines = [line for value in right for line in wrap_text(value, column_width, font_size)]
            note_lines = wrap_text(note, width-2*padding, font_size)
            control_lines = [line for value in controls for line in wrap_text(value, width-2*padding, font_size)]
            rows = max(len(left_lines), len(right_lines)) + len(note_lines) + len(control_lines)
            panel_height = rows*line_height + 3*padding
            if panel_height < height*.60 or font_size <= .15:
                break
            font_size *= .9
        top = max(0, height-panel_height)
        roi = canvas[top:height]
        shade = np.full_like(roi, (24, 28, 32))
        cv2.addWeighted(roi, .25, shade, .75, 0, dst=roi)

        def text(value, x, y, color=(235, 235, 235)):
            cv2.putText(canvas, value, (x, y), cv2.FONT_HERSHEY_SIMPLEX,
                        font_size, color, 1, cv2.LINE_AA)
        baseline = top+padding+line_height-5
        for lines, x in ((left_lines, padding), (right_lines, 2*padding+column_width)):
            for i, line in enumerate(lines):
                text(line, x, baseline+i*line_height)
        baseline += max(len(left_lines), len(right_lines))*line_height + padding//2
        for line in note_lines:
            text(line, padding, baseline, (70, 200, 255))
            baseline += line_height
        for line in control_lines:
            text(line, padding, baseline, (190, 205, 215))
            baseline += line_height
        return canvas
