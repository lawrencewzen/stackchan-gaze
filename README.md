# StackChan Gaze

**Expressive Procedural Avatar & 50 Hz Face-Tracking Servo Firmware for M5Stack StackChan (ESP32-S3)**
**基于 M5Stack StackChan (ESP32-S3) 的灵动表情动画与 50 Hz 人脸双轴舵机追踪开源固件**

StackChan Gaze upgrades the M5Stack StackChan desktop robot with two tightly integrated subsystems: a 320×240 procedural expression & ocular gaze engine, and a 50 Hz closed-loop face auto-tracking + dual-axis SCSCL servo coordination pipeline.

---

## Core Architecture / 核心模块

### Part 1 — Expressive Animation & Gaze Engine（表情动画与眼神跟随）

- **On-Device Procedural Avatar Renderer** ([`studio_avatar.h`](firmware/main/stackchan/avatar/skins/studio/studio_avatar.h), [`studio_avatar.cpp`](firmware/main/stackchan/avatar/skins/studio/studio_avatar.cpp)):
  - Native 320×240 LVGL procedural face rendering with **3 visual styles** (`CLASSIC` / `CYBER` / `MOCHI`) × **12 emotions** (`NEUTRAL`, `HAPPY`, `ANGRY`, `SAD`, `DOUBT`, `SLEEPY`, `EXCITED`, `SHY`, `LOVE`, `DIZZY`, `CONFUSED`, `WINK`).
  - Spring-damped natural blinking, idle micro-saccades, mouth/touch responsiveness, and **sub-20 ms ocular gaze lead** paired with **50 Hz VOR (vestibulo-ocular reflex) eye-neck coordination** so the eyes lead head turns and smoothly settle as the neck catches up.
- **Browser-Based 3D Expression Studio** ([`expression-studio/`](expression-studio/)):
  - Interactive Three.js 3D preview and tuning workbench ([`index.html`](expression-studio/index.html), [`expressions.js`](expression-studio/expressions.js), [`stackchan3d.js`](expression-studio/stackchan3d.js)) for authoring and inspecting avatar styles, eye geometry, and emotion curves in a browser.

### Part 2 — Face Auto-Tracking & Dual-Axis Servo Coordination（人脸自动追踪与双轴舵机协同）

- **Vision & Pure Math Kernel** ([`face_tracker_math.h`](firmware/main/stackchan/tracking/face_tracker_math.h), [`face_tracker.h`](firmware/main/stackchan/tracking/face_tracker.h), [`face_tracker.cpp`](firmware/main/stackchan/tracking/face_tracker.cpp)):
  - **ESP-DL `HumanFaceDetect`**: MSR 160×120 full-frame search + MNP 320×240 ROI fast-path with 5-landmark (eye/nose) gaze anchor fusion.
  - **Adaptive Low-Light Pipeline**: Flash-resident `constexpr` gamma/exposure LUT with Schmitt-trigger hysteresis for stable detection across changing room lighting.
  - **50 Hz Control & Stability**: Ego-motion-compensated multi-face scoring, 50 Hz physical servo lag observer, reversal braking, single-frame outlier jump guard, and blur-free `48°/s` auto scan-back recentering when no face is present.
- **Dual-Axis SCSCL Synchronous Servo Bus** ([`servo.h`](firmware/main/stackchan/motion/servo.h), [`servo.cpp`](firmware/main/stackchan/motion/servo.cpp), [`motion.h`](firmware/main/stackchan/motion/motion.h), [`motion.cpp`](firmware/main/stackchan/motion/motion.cpp), [`hal_servo.cpp`](firmware/main/hal/hal_servo.cpp)):
  - Single-packet `SyncWritePos` streaming over half-duplex UART with turnaround guard and retry.
  - Link-health windup freeze & pose resynchronization, safe adaptive interpolation (`compute_safe_interp_ms`), and `0.3125°` step-boundary hysteresis to eliminate micro-jitter.
- **Host Unit Tests & USB HIL / HUD Tools**:
  - C++23 host unit tests ([`face_tracker_math_test.cpp`](firmware/tests/face_tracker_math_test.cpp), [`motion_math_test.cpp`](firmware/tests/motion_math_test.cpp)) runnable directly on macOS/Linux without ESP-IDF.
  - Live USB-Serial-JTAG telemetry & camera HUD ([`tools/cam_hud.py`](tools/cam_hud.py)), non-resetting serial logger ([`tools/serial_logger.py`](tools/serial_logger.py)), and automated USB HIL runner ([`tests/usb_hil_test.py`](tests/usb_hil_test.py)).

---

## Repository Layout / 目录结构

```text
stackchan-gaze/
├── docs/
│   └── hardware_and_protocol.md      # Hardware pinouts, NVS layout, build & protocol notes
├── expression-studio/                # Three.js 3D avatar & expression preview workbench
│   ├── index.html
│   ├── expressions.js
│   └── stackchan3d.js
├── firmware/
│   ├── CMakeLists.txt
│   ├── sdkconfig.defaults            # ESP32-S3 target & PSRAM/LVGL/Camera defaults
│   ├── partitions.csv
│   ├── main/
│   │   ├── stackchan/
│   │   │   ├── avatar/skins/studio/  # 320x240 procedural avatar renderer (3 styles x 12 emotions)
│   │   │   ├── motion/               # SCSCL servo bus, motion math & 50 Hz interpolation
│   │   │   └── tracking/             # ESP-DL face detection, LUT, lag observer & tracker
│   │   ├── hal/                      # CoreS3 + StackChan body HAL & servo/camera drivers
│   │   └── assets/assets_bin/        # Prebuilt SPIFFS/asset binaries
│   └── tests/                        # Pure C++23 host unit tests (tracker & motion math)
├── tests/
│   └── usb_hil_test.py               # USB-Serial-JTAG Hardware-in-the-Loop test runner
├── tools/
│   ├── cam_hud.py                    # Real-time camera & face-lock telemetry HUD
│   └── serial_logger.py              # Non-resetting USB Serial-JTAG logger
├── LICENSE
└── THIRD_PARTY_NOTICES.md
```

---

## Hardware & Factory NVS Calibration Warning / 硬件与出厂 NVS 校准警告

> [!CAUTION]
> **Back up your NVS partition (`0x9000`, 16 KB) before erasing flash!**
>
> Each StackChan unit stores its factory yaw/pitch zero-position calibration (`[servo] zero_pos_1`, `[servo] zero_pos_2`) and device identity (`[board] uuid`) in the `nvs` partition (`0x9000`).
> - If you erase the entire flash without backing up NVS, `zero_pos_1` / `zero_pos_2` will revert to firmware defaults (`460` / `620`), shifting physical head alignment until recalibrated in Setup.
> - Use `idf.py -p <PORT> app-flash` when iterating on application firmware so `nvs` and `assets` remain untouched. See [`docs/hardware_and_protocol.md`](docs/hardware_and_protocol.md) for full partition details.

---

## Building & Flashing Firmware / 编译与烧录固件

Requires **ESP-IDF `v6.1.x`** (`>= 6.1.0, < 6.2.0`).

```bash
# 1. Source your ESP-IDF v6.1 environment
source ~/esp/esp-idf/export.sh

# 2. Fetch external component dependencies if not already populated
cd firmware
python3 fetch_repos.py

# 3. Configure target & build
idf.py set-target esp32s3
idf.py build

# 4. Flash application only (preserves factory NVS calibration)
idf.py -p /dev/cu.usbmodem2101 app-flash monitor
```

---

## Running Host Unit Tests / 运行主机单元测试

The pure math kernels for face tracking and servo motion compile and run natively on macOS/Linux with any C++23 compiler:

```bash
# Motion math unit tests
clang++ -std=c++23 -Wall -Wextra -Werror -Ifirmware/main \
  firmware/tests/motion_math_test.cpp firmware/main/stackchan/motion/motion_math.cpp \
  -o /tmp/sg_motion_test && /tmp/sg_motion_test

# Face tracker math unit tests
clang++ -std=c++23 -Wall -Wextra -Werror -Ifirmware/main \
  firmware/tests/face_tracker_math_test.cpp \
  -o /tmp/sg_tracker_test && /tmp/sg_tracker_test
```

---

## Running Expression Studio / 运行 3D 表情工作台

Serve `expression-studio/` over any static HTTP server:

```bash
cd expression-studio
python3 -m http.server 8080
# Open http://localhost:8080 in your browser
```

---

## License & Third-Party Acknowledgments / 开源协议与致谢

- Released under the **MIT License** — see [`LICENSE`](LICENSE).
- Built upon M5Stack's official [`m5stack/StackChan`](https://github.com/m5stack/StackChan), [`78/xiaozhi-esp32`](https://github.com/78/xiaozhi-esp32), LVGL, ESP-DL, Mooncake, Smooth UI Toolkit, and Three.js. Full attributions and upstream licenses are listed in [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md).
