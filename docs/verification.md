# Repository verification

Checked on December 15, 2026. These results describe software verification during repository preparation, separately from the bench observations in the final report.

| Check | Result |
|---|---|
| Complete external backup | Includes `.git`, uncommitted source, ignored environment, models and metadata; archive read successfully |
| Source preservation | `firmware/main.c` and all 14 host Python modules match the pre-cleanup backup by SHA-256 |
| Python syntax | Host modules, tests and tools compile successfully |
| Imports | All host modules import in the existing Python 3.13 environment |
| Dependencies | `pip check`: no broken requirements |
| Model resources | Expected hashes verified; YuNet and YOLO11n load successfully on CPU |
| Count-mode CLI | Zero spans/margins with `--check-settings --counts --clearance-confirmed` validate without opening hardware |
| Regression tests | All 31 tests pass, including Python-to-C continuous-session integration, watchdog, PB12 stop, encoder faults, target loss and GUI layout checks |
| C syntax | Clang ARMv7-M target, C99, `-Wall -Wextra -Werror`, with register stubs |
| Protocol | Python/C integration verifies the capability handshake and 13-field telemetry |
| Hardware allocation | Register-stub assertions and source inspection confirm TIM2 PA15/PB3, TIM3 PC6/PC7, TIM4 PD12/PD13, PD0–PD3 direction, USART2 PD5/PD6, PB12 stop, PC0 ADC, TIM5 control, GPIOE TFT, 8 MHz clock assumption |
| Original report | 27-page PDF copied byte-for-byte; text, metadata and rendered pages reviewed |
| Git integrity | `git fsck --full` reports no corruption; existing dangling trees retained |

## Verification tooling repair

The existing helper referenced nonexistent `firmware/VisionTrack.c`. It now reads `firmware/main.c`, the supplied production file. Its mikroC interrupt-annotation regex now accepts whitespace/newlines introduced by source formatting. No production C code was edited. The harness disables the TFT section for compilation and supplies register stubs; it does not compile the proprietary TFT library or model actual peripherals.

## Environment checked

| Package | Installed version |
|---|---|
| opencv-python | 4.14.0.94 |
| numpy | 2.5.5 |
| pyserial | 3.5 |
| ultralytics | 8.4.239 |
| torch | 2.15.0 |

These are the inspected environment versions, not a portable dependency lock. `requirements.txt` retains the working version ranges. A clean dependency installation on another platform was not tested.

## Security and privacy review

A heuristic credential scan covered working project files outside the virtual environment and every existing Git blob/commit/tag, including unreachable objects (130 blobs, two commits, 49 trees at inspection). It found no private-key, common provider-token or assigned-secret matches. The original two commits contain author/committer email metadata; history has been preserved. This scan is not a guarantee that every possible secret format is absent.

No compiler license file, installer, private hardware configuration, old ZIP archive, superseded firmware, or home-switch implementation was present in the supplied working tree. The existing virtual environment is retained locally and excluded from Git. The previously tracked `.DS_Store` is removed from the publication index, but historical copies remain because history was not rewritten.

The user-requested original report includes identifying academic/author information, a face in a GUI screenshot, a computer name and a serial-device identifier in raster screenshots. These are visible in the report and were not silently redacted. No license key or credential was identified in the reviewed screenshots. Documentation launch commands use configurable device examples. The report has no JavaScript, encryption or interactive form according to `pdfinfo`; no embedded files were reported by `pdfdetach -list`.

The 37,015,958-byte report is retained as a normal Git file. It is below GitHub's 50 MiB warning and 100 MiB rejection thresholds, though larger than its 25 MiB browser-upload limit; use Git for this publication. See [GitHub file-size guidance](https://docs.github.com/en/repositories/working-with-files/managing-large-files/about-large-files-on-github). No Git LFS pointer or altered PDF was substituted.

The [third-party licensing decision](third-party.md) remains with the author. No project license, commit or push was made during preparation.

## Limits of validation

No mikroC compilation, firmware flashing, live serial session, camera test, powered motor test, or physical TFT test was performed during cleanup. Clock-tree configuration, library selection and electrical behavior still require the original hardware/toolchain. Historical screenshots in the report are evidence supplied by the author, not tests performed by the cleanup process.
