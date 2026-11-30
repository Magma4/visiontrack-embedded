# VisionTrack — computer vision subsystem

Research-informed prototype for a Logitech C270 camera on a laptop and an STM32F107VC pan/tilt controller. Local face detection only (no recognition or identity database). Use a consenting participant. The firmware and physical motor control are separate and not implemented here.

## Quick start

Use Python 3.10–3.13 (3.11 recommended), a desktop with a graphical session, and webcam permission. Run commands inside this `computer_vision` directory.

```sh
python -m venv .venv
```

Activate on Windows PowerShell: `.\.venv\Scripts\Activate.ps1` (or use `.venv\Scripts\python.exe` directly if activation is restricted).

Activate on macOS/Linux: `source .venv/bin/activate`.

```sh
python -m pip install -r requirements.txt
python download_model.py
python main.py --camera 0
```

Try `--camera 1` or `--camera 2` if your internal webcam opens instead of the C270. No STM32 or motor is required for the preview. `R` resets the target lock; `Q` or Escape quits. Stand alone in view for three consecutive matched detections to acquire a target. If multiple faces are visible before acquisition, the program waits. It does not identify people; a similarly positioned face may still be mistaken for the target. After 0.5 s without an accepted match, press R to reacquire. A lost/ambiguous detection stops commands immediately and disarms.

## Design

- `detector.py`: pretrained YuNet (OpenCV FaceDetectorYN, CPU, 2023mar model for OpenCV 4.x). Uses 640-pixel maximum processing width, 0.80 initial confidence, 0.30 NMS and 24 px minimum face size. Maintains aspect ratio. `download_model.py` fetches pinned official weights and checks SHA-256. Weights are not bundled.
- `tracker.py`: constant-velocity Kalman filter for the face center (state x,y,vx,vy); spatial gating by predicted center and area, ranked by normalized distance and IoU. Close competing matches suppress commands. Three consecutive matches before motion is permitted. This is a custom single-target tracker inspired by SORT, not the original SORT algorithm or a robust re-identification system. Prediction is used for matching only when no measurement is available; no predicted-only commands.
- `control.py`: normalized error relative to frame center; positive X is right, positive Y is down. No mirrored control coordinates. Deadband is 5% of half-frame dimensions (16 px X and 12 px Y at 640x480). This is a simplified image-space visual feedback signal, not the full calibrated interaction-matrix IBVS controller. STM32 must implement the motor control loop and motor sign calibration.
- `serial_comm.py`: ASCII packets, rate limited to 20 Hz; stop bypasses rate limit after active target output. Preview is default, optional serial remains disarmed until A is pressed with confirmed fresh detection. Space, R, lost detection, slow processing, and normal exit send stop (where possible). Serial failures terminate; firmware must stop independently.
- `main.py`: camera loop, overlay, metrics. The buffer size request is best effort and may be ignored. Processing time measures from the completion of camera read, not exposure-to-actuation latency. Actual frame freshness and physical latency require measurement. Offline video uses processing wall clock, not video timestamps; intended for qualitative tests only.

## Firmware interface (proposed; not yet integrated)

115200 baud, 8N1, ASCII newline terminated. `T,250,-125\n` = normalized error +0.250 right, -0.125 up. `T,0,0\n` = centered. `S\n` = stop/disable motion. Signed integers in [-1000,1000]. A newline ends a packet. Not the old single-letter direction protocol. The STM32 must validate field count, sign/range, maximum line length, and reject malformed packets; do not refresh its timer on bad data. STM32 must default to stopped, enforce travel limits and a physical stop, and independently stop on a communication timeout (initial target <=250 ms). Require physical enable/reset and safe limit checks before motion. Motor direction mapping, speed cap, acceleration, PWM and encoder feedback are firmware responsibilities. Use a proper external motor supply, common ground and verified serial voltage levels. Test with motor supply disconnected before enabling real motion. Software stop alone is not a safety-rated emergency stop.

Once the firmware parser and safety checks are implemented, test serial with motors disconnected:

```sh
python -m serial.tools.list_ports
python main.py --camera 1 --port COM3
```

Replace COM3 with actual port (e.g., `/dev/cu.usbserial-*` on macOS). A arms while a valid target is visible; Space disarms. Loss of target requires pressing A again after tracking returns. No automatic rearm. Stop packets are best effort; a crash, blocked camera read or cable disconnect can prevent delivery. No motor enable before firmware watchdog and physical limits are tested.

## Tests and evaluation

```sh
python -m unittest discover -s tests -v
python main.py --camera 0 --csv run.csv
python main.py --video sample.mp4 --csv offline.csv
```

CSV includes state, face count, raw and filtered centers, normalized errors, smoothed loop FPS, processing milliseconds and armed status. No images are saved; numeric measurements are written only if requested. Use separate logs for each condition: static subject (center jitter), slow/fast movement, low light, partial occlusion, two faces, departure from view. Compare detector-only raw centers and filtered centers on stationary trials; compare RMS error and lag with known image motion. Report mean and 95th percentile processing time, valid-track fraction and false switches (manual labels). For moving platform, measure settling time, overshoot, error RMS and actual end-to-end latency. Compare a Haar or SCRFD baseline with identical footage before claiming improvement. No performance numbers from the literature are claimed as measured project results.

## References and implementation attribution

1. Wu, W., Peng, H., & Yu, S. (2023). YuNet: A Tiny Millisecond-level Face Detector. *Machine Intelligence Research*, 20, 656–665. https://doi.org/10.1007/s11633-023-1423-y
2. Bewley, A., Ge, Z., Ott, L., Ramos, F., & Upcroft, B. (2016). Simple Online and Realtime Tracking. https://arxiv.org/abs/1602.00763
3. Chaumette, F., & Hutchinson, S. (2006). Visual Servo Control, Part I: Basic Approaches. https://doi.org/10.1109/MRA.2006.250573
4. Crétual, A., & Chaumette, F. (2001). Application of Motion-Based Visual Servoing to Target Tracking. https://doi.org/10.1177/02783640122068164
5. Zhang, Y., et al. (2022). ByteTrack: Multi-Object Tracking by Associating Every Detection Box (future work). https://arxiv.org/abs/2110.06864
6. Guo, J., et al. (2022). Sample and Computation Redistribution for Efficient Face Detection (alternative benchmark). https://arxiv.org/abs/2105.04714

Official YuNet model and license (MIT): https://github.com/opencv/opencv_zoo/tree/main/models/face_detection_yunet ; API: https://docs.opencv.org/4.x/df/d20/classcv_1_1FaceDetectorYN.html. The pretrained weights are third-party; the wrapper, tracking logic and protocol are original project scaffolding. Retain upstream license if redistributing weights. This is a prototype, not a validated production or safety system.
