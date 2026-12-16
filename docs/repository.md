# Publication inventory

## Final directory tree

This lists the publication index. The local virtual environment, Python caches and separately provisioned YOLO weights are intentionally excluded.

```text
visiontrack-embedded/
├── .gitignore
├── README.md
├── computer_vision/
│   ├── calibration.py
│   ├── config.py
│   ├── control.py
│   ├── detector.py
│   ├── download_model.py
│   ├── enhancement.py
│   ├── hud.py
│   ├── hybrid_tracker.py
│   ├── main.py
│   ├── models/
│   │   ├── LICENSE-YuNet.txt
│   │   ├── README.md
│   │   └── face_detection_yunet_2023mar.onnx
│   ├── person_detector.py
│   ├── serial_comm.py
│   ├── telemetry.py
│   └── tracker.py
├── config/
│   └── hardware.example.json
├── docs/
│   ├── cleanup.md
│   ├── images/
│   │   ├── README.md
│   │   ├── development-board.jpg
│   │   └── hardware-assembly.jpg
│   ├── protocol.md
│   ├── reports/
│   │   └── R3_Raymond.pdf
│   ├── repository.md
│   ├── third-party.md
│   ├── verification.md
│   └── wiring.md
├── firmware/
│   └── main.c
├── requirements.txt
├── tests/
│   ├── test_control.py
│   ├── test_firmware.py
│   └── test_vision.py
└── tools/
    ├── check_firmware.py
    └── download_person_model.py
```

## Retained publication files

| File | Role |
|---|---|
| `.gitignore` | Publication exclusions |
| `README.md` | Documentation / third-party notice |
| `computer_vision/calibration.py` | Existing host implementation |
| `computer_vision/config.py` | Existing host implementation |
| `computer_vision/control.py` | Existing host implementation |
| `computer_vision/detector.py` | Existing host implementation |
| `computer_vision/download_model.py` | Existing host implementation |
| `computer_vision/enhancement.py` | Existing host implementation |
| `computer_vision/hud.py` | Existing host implementation |
| `computer_vision/hybrid_tracker.py` | Existing host implementation |
| `computer_vision/main.py` | Existing host implementation |
| `computer_vision/models/LICENSE-YuNet.txt` | Documentation / third-party notice |
| `computer_vision/models/README.md` | Documentation / third-party notice |
| `computer_vision/models/face_detection_yunet_2023mar.onnx` | Required YuNet model |
| `computer_vision/person_detector.py` | Existing host implementation |
| `computer_vision/serial_comm.py` | Existing host implementation |
| `computer_vision/telemetry.py` | Existing host implementation |
| `computer_vision/tracker.py` | Existing host implementation |
| `config/hardware.example.json` | Optional hardware settings template |
| `docs/cleanup.md` | Documentation / third-party notice |
| `docs/images/README.md` | Documentation / third-party notice |
| `docs/images/development-board.jpg` | Hardware photograph from report |
| `docs/images/hardware-assembly.jpg` | Hardware photograph from report |
| `docs/protocol.md` | Documentation / third-party notice |
| `docs/reports/R3_Raymond.pdf` | Original final report, retained unchanged |
| `docs/repository.md` | Documentation / third-party notice |
| `docs/third-party.md` | Documentation / third-party notice |
| `docs/verification.md` | Documentation / third-party notice |
| `docs/wiring.md` | Documentation / third-party notice |
| `firmware/main.c` | Production firmware |
| `requirements.txt` | Host dependency declarations |
| `tests/test_control.py` | Applicable regression test |
| `tests/test_firmware.py` | Applicable regression test |
| `tests/test_vision.py` | Applicable regression test |
| `tools/check_firmware.py` | Verification / model provisioning |
| `tools/download_person_model.py` | Verification / model provisioning |

Locally retained dependencies: `computer_vision/.venv/` and `computer_vision/models/yolo11n.pt`. No project configuration file for mikroC was supplied. See [cleanup manifest](cleanup.md) for removed and archived files, [verification](verification.md) for checks and privacy findings, and [licensing](third-party.md) for the unresolved author choice.

## Git handoff

The existing `main` branch and its history are preserved. The publication changes include working implementation changes that were already uncommitted before cleanup. This preparation did not modify production behavior, commit, push, change the remote, create a repository or rewrite history.

Recommended commit message:

```text
Prepare VisionTrack repository, documentation and final report for publication
```

After reviewing the staged changes and resolving the licensing choice, run these commands from the repository root:

```sh
git diff --cached --check
git diff --cached --stat
git commit -m "Prepare VisionTrack repository, documentation and final report for publication"
git fetch origin
git log --oneline --left-right main...origin/main
git push -u origin main
```

The existing remote is `https://github.com/Magma4/visiontrack-embedded.git`; no `git remote add` is needed. If `origin/main` has diverged, review and integrate those changes before pushing. Do not force-push. Remote visibility and current server state were not queried.
