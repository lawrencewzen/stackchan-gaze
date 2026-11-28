# M5Stack StackChan Hardware, Build System, and Backend Protocol Reference

This document records verified hardware mappings, build configuration, firmware architecture, NVS layout, and backend protocol details observed directly in the official [`m5stack/StackChan`](https://github.com/m5stack/StackChan) repository (cloned at commit `28b9f0c`), its fetched Xiaozhi dependency [`78/xiaozhi-esp32`](../firmware/xiaozhi-esp32) (`v2.5.2`, `49b380` with `patches/xiaozhi-esp32.patch` applied), and (where noted) [`m5stack/StackChan-BSP`](https://github.com/m5stack/StackChan-BSP) cross-checked for body peripherals unreferenced by the Xiaozhi/Mooncake firmware.

> [!CAUTION]
> **Preserve Factory Servo Calibration (`servo.zero_pos_1` / `servo.zero_pos_2`)**
> Before erasing flash or writing a custom NVS image, back up NVS (`0x9000`, 16 KB). Each unit stores its factory `[servo] zero_pos_1` / `zero_pos_2` offsets and `[board] uuid` in NVS. Losing `zero_pos_1` / `zero_pos_2` reverts to firmware defaults (`460` / `620`), shifting physical head alignment unless recalibrated in Setup.

---

## Section 1: Build System & Toolchain Requirements

### 1.1 Project Entry & CMake Configuration

| File | Key Verified Settings & Behavior | Source |
| :--- | :--- | :--- |
| Top-level ESP-IDF CMake | `cmake_minimum_required(VERSION 3.16)`, `PROJECT_VER = "1.6.2"`, `-DFIRMWARE_VERSION="1.6.2"`, `-Wno-missing-field-initializers`, appends `sdkconfig.defaults.local` to `SDKCONFIG_DEFAULTS` if present, `project(stack-chan)` | [firmware/CMakeLists.txt](../firmware/CMakeLists.txt#L1-L28) |
| Main component CMake | Compiles `apps/`, `assets/`, `hal/`, `stackchan/`, `main.cpp` plus Xiaozhi sources; enforces non-nano Newlib (`CONFIG_LIBC_NEWLIB_NANO_FORMAT` fatal error because `HttpClient` uses `%zx`); enforces C++23 (`cxx_std_23`, `-std=gnu++23`); sets `BOARD_TYPE="m5stack-stack-chan"`, `BOARD_MANUFACTURER="m5stack"`, `BUILTIN_TEXT_FONT=font_noto_sans_basic_20_4`, `BUILTIN_ICON_FONT=font_material_symbols_20_4`, `DEFAULT_EMOJI_COLLECTION=noto-color-emoji_64`; builds & flashes `assets` SPIFFS partition when `CONFIG_FLASH_DEFAULT_ASSETS=y` | [firmware/main/CMakeLists.txt](../firmware/main/CMakeLists.txt#L1-L559) |
| External repo fetcher | Clones `mooncake` (`v2.3.3`), `mooncake_log` (`v1.5.0`), `smooth_ui_toolkit` (`v2.12.0`), `xiaozhi-esp32` (`v2.5.2` + `patches/xiaozhi-esp32.patch`), `ArduinoJson` (`v7.4.2`), `esp-now` (`c3b5f9be245f1a80db9cb938600566aa6a8dd1e5`) | [repos.json](../firmware/repos.json), [fetch_repos.py](../firmware/fetch_repos.py) |
| IDF Component Manager | Requires **`idf: '>=6.1.0,<6.2.0'`**; pulls `espressif/esp-sr: ==2.4.7`, `espressif/esp_codec_dev: ~1.6.2`, `espressif/esp_video: ^2.4.1`, `espressif/esp32-camera: ^2.1.7`, `lvgl/lvgl: ~9.5.0`, `esp_lvgl_port: ~2.9.0`, `espressif/esp_new_jpeg: ^0.6.1`, `espressif/bmi270_sensor: ^0.1.2`, `78/esp-wifi-connect: ~3.3.1`, `78/xiaozhi-fonts: ~2.0.0`, `78/esp-ml307` (pinned commit `39638f2a...`) | [idf_component.yml](../firmware/main/idf_component.yml#L1-L130), [dependencies.lock](../firmware/dependencies.lock) |
| Custom Kconfig | `CONFIG_STACKCHAN_SERVER_URL` (`"http://47.113.125.164:12800"`), `CONFIG_OTA_URL` (`"https://api.tenclass.net/xiaozhi/ota/"`), `CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN`, `CONFIG_USE_AUDIO_PROCESSOR` (default `y`), `CONFIG_USE_DEVICE_AEC` (default `n`, board not enabled), Wi-Fi config menu gated on `!BOARD_TYPE_M5STACK_STACK_CHAN` | [Kconfig.projbuild](../firmware/main/Kconfig.projbuild#L1-L815) |
| Flash partition table | `nvs` `0x9000` (16 KB), `otadata` `0xd000` (8 KB), `phy_init` `0xf000` (4 KB), `ota_0` `0x20000` (5056 KB / `0x4f0000`), `ota_1` `0x510000` (5056 KB / `0x4f0000`), `assets` spiffs `0xA00000` (4 MB), `coredump` `0xe00000` (64 KB) | [partitions.csv](../firmware/partitions.csv) |

### 1.2 `sdkconfig.defaults` Summary

There is only one tracked `sdkconfig` file ([`firmware/sdkconfig.defaults`](../firmware/sdkconfig.defaults)); `sdkconfig`, `sdkconfig.old`, and `sdkconfig.defaults.local` are gitignored in [`firmware/.gitignore`](../firmware/.gitignore). Critical flags in [`sdkconfig.defaults`](../firmware/sdkconfig.defaults#L1-L88):

- **Target & Boot**: `CONFIG_IDF_TARGET="esp32s3"`, `CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_240=y`, `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y`, `CONFIG_ESPTOOLPY_FLASHMODE_QIO=y`, `CONFIG_ESPTOOLPY_FLASHSIZE_16MB=y`, `CONFIG_PARTITION_TABLE_CUSTOM=y`.
- **Board & App Behavior**: `CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN=y`, `CONFIG_LANGUAGE_EN_US=y`, `CONFIG_USE_HOTSPOT_WIFI_PROVISIONING=n`, `CONFIG_USE_ESP_BLUFI_WIFI_PROVISIONING=n`, `CONFIG_SEND_WAKE_WORD_DATA=n`, `CONFIG_SR_WN_WN9L_HISTACKCHAN_TTS3=y`.
- **PSRAM / SRAM Tuning**: `CONFIG_SPIRAM=y`, `CONFIG_SPIRAM_SPEED_80M=y`, `CONFIG_SPIRAM_MEMTEST=n`, `CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL=512`, `CONFIG_SPIRAM_MALLOC_RESERVE_INTERNAL=65536` (reserves 64 KB internal RAM strictly for DMA/Wi-Fi/tasks), `CONFIG_MBEDTLS_EXTERNAL_MEM_ALLOC=y`, `CONFIG_MBEDTLS_DYNAMIC_BUFFER=y`, `CONFIG_BT_NIMBLE_MEM_ALLOC_MODE_EXTERNAL=y`.
- **C++ / Libc / Stack / NimBLE**: `CONFIG_COMPILER_CXX_EXCEPTIONS=y` (`EMG_POOL_SIZE=1024`), `CONFIG_COMPILER_CXX_RTTI=y`, `CONFIG_LIBC_NEWLIB=y` (Nano disabled), `CONFIG_UART_ISR_IN_IRAM=y`, `CONFIG_ESP_MAIN_TASK_STACK_SIZE=8192`, `CONFIG_ESP_TASK_WDT_TIMEOUT_S=10`, `CONFIG_BT_NIMBLE_ATT_PREFERRED_MTU=512`.
- **Camera & LVGL**: `CONFIG_CAMERA_GC0308=y`, `CONFIG_CAMERA_GC0308_DVP_YUV422_320X240_20FPS=y`, `CONFIG_LV_USE_SNAPSHOT=y`, `CONFIG_LV_USE_QRCODE=y`, `CONFIG_LV_USE_LODEPNG=y`, `CONFIG_LV_USE_IMGFONT=y`.

### 1.3 Required Patch: `patches/xiaozhi-esp32.patch`

Applied automatically by [`fetch_repos.py`](../firmware/fetch_repos.py), [`patches/xiaozhi-esp32.patch`](../firmware/patches/xiaozhi-esp32.patch#L1-L600) modifies 11 files in `xiaozhi-esp32`:

1. **`main/application.cc` & `.h` + `main/ota.cc` & `.h`**: Replaces `HasActivationCode()` / `ShowActivationCode()` (spoken 6-digit OGG prompt) with `RequiresAppBinding()`, calling `GetHAL().requestAppSetup()` immediately when `activation.code` is present or after `challenge_rounds > 3`; also adds `board.SetPowerSaveLevel(PowerSaveLevel::LOW_POWER)` when audio channel open fails.
2. **`main/boards/common/esp_video.cc` & `.h`**:
   - Adds `CaptureFrame(bool preview, int discard_frames)` under `std::recursive_mutex capture_mutex_`, allowing headless streaming without UI preview.
   - Moves `encoder_thread_.join()` **before** `network->CreateHttp(3)->Open(...)` inside `Explain()` so JPEG encoder scratch memory and thread stack are freed from internal SRAM before TCP allocates its receive task; adds internal/PSRAM memory logging and a 30s HTTP response read timeout.
3. **`main/boards/common/i2c_device.cc` & `.h`**: Adds non-aborting `TryReadRegs(uint8_t reg, uint8_t* buffer, size_t length)` with 100 ms timeout (used by AXP2101 and FT6336 polling).
4. **`main/boards/common/wifi_board.h`**: Makes `StartWifiConfigMode()` `virtual` so `M5StackCoreS3Board` overrides hotspot/BluFi with BLE App setup.
5. **`main/boards/m5stack/core-s3/cores3_audio_codec.cc` & `.h`**: Adds `float input_gain = 30.0f` constructor parameter (StackChan passes `60.0f`); fixes I2S TDM RX vs STD TX BCLK mismatch by using 4×16-bit RX slots (`channel = 4`) alongside 32-bit TX (`bits_per_sample = 32`, `channel = 1`), expanding signed PCM16 samples via `static_cast<int32_t>(data[...]) * 65536` in 240-sample frames so both share 64 BCLK/frame without dynamic allocation.

### 1.4 Host Toolchain Requirements

To build firmware from source, install **ESP-IDF `>= 6.1.0, < 6.2.0`** (with `cmake`, `ninja`, `xtensa-esp32s3-elf-gcc`, `esptool`, and `python3`), source `export.sh`, and run `idf.py set-target esp32s3 && idf.py build` inside `firmware/`.

---

## Section 2: CoreS3 + StackChan Body Hardware Mapping

All CoreS3 board integration lives in [`firmware/main/hal/board/`](../firmware/main/hal/board), while StackChan body peripherals live in [`firmware/main/hal/`](../firmware/main/hal).

### 2.1 Shared Internal I2C Bus Map

Configured in [`M5StackCoreS3Board::InitializeI2c()`](../firmware/main/hal/board/stackchan.cc#L474-L490): **I2C Port 1**, `SDA = GPIO 12`, `SCL = GPIO 11`, internal pull-ups enabled (`100 kHz` standard, `400 kHz` on `BMI270` device handle).

| 7-bit Addr | Chip | Function | Driver / Source |
| :--- | :--- | :--- | :--- |
| `0x34` | **AXP2101** | PMIC, DLDO1 LCD backlight, 700 mA battery charger, power status (`0x01`), battery % (`0xA4`) | [stackchan.cc](../firmware/main/hal/board/stackchan.cc#L74-L200) |
| `0x38` | **FT6336U** | Capacitive screen touch & panel ID probe (`0xA3`: `firm_id=0x12, vendor=0x11` -> `ILI9342E`) | [stackchan.cc](../firmware/main/hal/board/stackchan.cc#L251-L338) |
| `0x51` | **PCF8563** | Real-Time Clock (RTC) | [hal_rtc.cpp](../firmware/main/hal/hal_rtc.cpp), [PCF8563_Class.hpp](../firmware/main/hal/drivers/PCF8563_Class/PCF8563_Class.hpp#L29) |
| `0x58` | **AW9523** | CoreS3 GPIO expander: resets `AW88298` (P0) and `ILI9342` (P1) | [stackchan.cc](../firmware/main/hal/board/stackchan.cc#L218-L249) |
| `0x68` | **Si12T** (`SI12T_GND_ADDRESS`) | Body head-top 3-zone capacitive touch controller | [Si12T.h](../firmware/main/hal/drivers/Si12T/Si12T.h#L16), [hal_head_touch.cpp](../firmware/main/hal/hal_head_touch.cpp) |
| `0x69` | **BMI270** | 6-axis Accel + Gyro (`BMI2_ACC_ODR_100HZ`, `BMI2_ACC_RANGE_2G`) | [hal_imu.cpp](../firmware/main/hal/hal_imu.cpp#L48), [bmi270.cpp](../firmware/main/hal/drivers/bmi270/bmi270.cpp#L16-L100) |
| `0x6F` | **PY32** (`PY32IOExpander_Class`) | StackChan base MCU IO expander: Pin `0` = `VM EN` (servo power), Pin `13` = 12 RGB LEDs | [hal_io_expander.cpp](../firmware/main/hal/hal_io_expander.cpp), [PY32IOExpander_Class.hpp](../firmware/main/hal/drivers/PY32IOExpander_Class/PY32IOExpander_Class.hpp#L16) |
| Codec / Cam | **AW88298** (`AW88298_CODEC_DEFAULT_ADDR`), **ES7210** (`ES7210_CODEC_DEFAULT_ADDR`), **GC0308** | Speaker amp, quad-ADC mic array, camera SCCB (shared `i2c_bus_`) | [config.h](../firmware/main/hal/board/config.h#L18-L21), [stackchan.cc](../firmware/main/hal/board/stackchan.cc#L655-L674) |
| `0x41` *(BSP only)* | **INA226** | Power/current monitor in `StackChan-BSP` (not initialized in `vendor/StackChan` firmware) | `StackChan-BSP/src/M5StackChan.cpp:320`, `examples/INA226/INA226.ino` |

### 2.2 Yaw (360°) & Pitch (90°) Serial Bus Servos

Configured in [`Hal::servo_init()`](../firmware/main/hal/hal_servo.cpp#L331-L361) and [`SCSerial::begin()`](../firmware/main/hal/drivers/FTServo_Arduino/src/SCSerial.cpp):

- **Bus / Pins / Protocol**: Half-duplex/UART serial bus servos driven by `FTServo_Arduino` (`SCSCL` protocol) on **`UART_NUM_1`**, **`1,000,000` baud (8N1)**, **`TX = GPIO 6`**, **`RX = GPIO 7`** (`_scs_bus.begin(UART_NUM_1, 1000000, 6, 7)`).
- **Power Gate**: `PY32` IO expander `@0x6F` **Pin 0 (`VM EN`)** is configured output pull-up high during `Hal::io_expander_init()` to supply servo rail power.
- **Logical Angle Units & Resolution Formula**:
  - Firmware logical angles are in **tenths of a degree** (`-1280` = `-128.0°`, `870` = `+87.0°`). Notice `hal_mcp.cpp` accepts whole degrees from the LLM and multiplies by `10`.
  - Step conversion in [`ScsServo::set_angle_impl()`](../firmware/main/hal/hal_servo.cpp#L74-L87):
    ```cpp
    int mapped_angle = _zero_pos + angle * 16 / 5 / 10; // 1 raw step = 0.3125° (5/16°)
    mapped_angle = uitk::clamp(mapped_angle, _runtime_raw_pos_limit.x, _runtime_raw_pos_limit.y);
    _scs_bus.WritePos(_config.id, mapped_angle, 20, 0);
    ```
  - Inverse read in [`ScsServo::raw_pos_to_angle()`](../firmware/main/hal/hal_servo.cpp#L204-L207): `(raw_pos - _zero_pos) * 5 * 10 / 16`.

| Axis | Servo ID | Default `zero_pos` | NVS Namespace & Key | Backup Factory Value | Logical Angle Limit | Raw Pos Limit | Mode & Protection |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **Yaw** (horizontal) | `1` | `460` | `servo` / `zero_pos_1` (`I32`) | **`459`** | `[-1280, 1280]` (±128°) | `[0, 1000]` | `enablePwmMode = true` (`SwitchMode` PWM velocity `-1000..1000` -> `0..1023`); `enableStallProtection = false` |
| **Pitch** (vertical) | `2` | `620` | `servo` / `zero_pos_2` (`I32`) | **`620`** | `[30, 870]` (+3°..+87°) | `[0, 1000]` | `enablePwmMode = false`; **`enableStallProtection = true`** (`kStallFeedbackIntervalMs = 50`, `kStallMinTargetDeltaRaw = 8`, `kStallMaxPositionDeltaRaw = 1`, `kStallCurrentAbsThreshold = 350` / rise `80`, `kStallLoadAbsThreshold = 650` / rise `150`, `kStallConfirmSamples = 2` -> dynamically shrinks `angleLimit` & stops motion) |

- **CRITICAL Calibration Rule**: At boot, [`ScsServo::get_zero_pos_from_nvs()`](../firmware/main/hal/hal_servo.cpp#L45-L72) reads `servo.zero_pos_1` / `servo.zero_pos_2`. If missing or outside `[0, 1000]`, it **overwrites NVS with `defaultZeroPos` (`460` / `620`)**. In `Hal::startXiaozhi()` ([`hal.cpp:184-185`](../firmware/main/hal/hal.cpp#L184-L185)), both `setAutoAngleSyncEnabled(true)` and `setAutoTorqueReleaseEnabled(true)` are enabled.

### 2.3 GC0308 Camera

Configured in [`firmware/main/hal/board/config.h`](../firmware/main/hal/board/config.h#L47-L65) and [`M5StackCoreS3Board::InitializeCamera()`](../firmware/main/hal/board/stackchan.cc#L632-L675):

- **DVP Pinout**:

| Signal | GPIO | Signal | GPIO |
| :--- | :--- | :--- | :--- |
| `D0` | `GPIO 39` | `D4` | `GPIO 15` |
| `D1` | `GPIO 40` | `D5` | `GPIO 16` |
| `D2` | `GPIO 41` | `D6` | `GPIO 48` |
| `D3` | `GPIO 42` | `D7` | `GPIO 47` |
| `VSYNC` | `GPIO 46` | `PWDN` / `RESET` | `GPIO_NUM_NC` |
| `HREF` (DE) | `GPIO 38` | `XCLK` | `GPIO_NUM_NC` (external 20 MHz osc, `XCLK_FREQ_HZ = 20000000`) |
| `PCLK` | `GPIO 45` | `SIOD` / `SIOC` | `GPIO_NUM_NC` (`init_sccb = false`, shares `i2c_bus_` @ 100 kHz) |

- **Resolution & Pixel Format**:
  - `sdkconfig.defaults` enables `CONFIG_CAMERA_GC0308=y` and `CONFIG_CAMERA_GC0308_DVP_YUV422_320X240_20FPS=y` (`320x240`, up to 20 FPS).
  - [`EspVideo`](../firmware/xiaozhi-esp32/main/boards/common/esp_video.cc#L131-L358) opens V4L2 `/dev/video*` (`ESP_VIDEO_DVP_DEVICE_NAME`) with MMAP (`req.count = 1` for DVP), calls `SetHMirror(false)` (`stackchan.cc:674`), and enumerates formats preferring `V4L2_PIX_FMT_YUYV` / `UYVY` / `YUV422P` (which `CaptureFrame()` normalizes to `V4L2_PIX_FMT_YUYV`) before `RGB565` / `RGB24`.
- **Capture API (`StackChanCamera : EspVideo`)** ([`stackchan_camera.h`](../firmware/main/hal/board/stackchan_camera.h), [`stackchan_camera.cc`](../firmware/main/hal/board/stackchan_camera.cc)):
  - `Capture()`: Plays `OGG_CAMERA_SHUTTER` sound, then calls `CaptureFrame(true, 2)` (discards 2 queued frames, copies the 3rd frame into a PSRAM `frame_.data` buffer, and displays LVGL preview for 6 seconds).
  - `StreamCaptures()`: Calls `CaptureFrame(false, 0)` (no preview, no frame discard — grabs next V4L2 buffer immediately).
  - Lock/read accessors: `TryLockFrame()` (`std::unique_lock<std::recursive_mutex>(capture_mutex_, std::try_to_lock)`), `GetFrameData()`, `GetFrameSize()`, `GetFrameWidth()`, `GetFrameHeight()`, `GetFrameFormat()`.
  - `Explain(question)`: Encodes `frame_.data` to JPEG Q80 on a spawned `std::thread`, **joins** the encoder thread to free internal SRAM before `Open("POST", explain_url_)`, then streams `multipart/form-data` (`question`, `file=camera.jpg`) in chunks.

### 2.4 Audio Codec (`ES7210` + `AW88298`), I2S0 & AFE SRAM Constraints

Configured in [`config.h`](../firmware/main/hal/board/config.h#L1-L21), [`stackchan.cc`](../firmware/main/hal/board/stackchan.cc#L701-L708), and [`cores3_audio_codec.cc`](../firmware/xiaozhi-esp32/main/boards/m5stack/core-s3/cores3_audio_codec.cc#L40-L245):

- **I2S0 Pins (`I2S_NUM_0`, duplex master)**:
  - `MCLK = GPIO 0` (`I2S_MCLK_MULTIPLE_256`), `WS = GPIO 33`, `BCLK = GPIO 34`, `DIN = GPIO 14`, `DOUT = GPIO 13`.
  - ⚠️ **Shared Pin Conflict Note**: `config.h:23` defines `BOOT_BUTTON_GPIO = GPIO_NUM_0`, the same pin as `AUDIO_I2S_GPIO_MCLK = GPIO_NUM_0` (CoreS3 does not expose a separate usable user boot button on GPIO0 while I2S MCLK is active).
- **Codec & Sample-Rate Pipeline**:
  - **Speaker (`AW88298` @ `AW88298_CODEC_DEFAULT_ADDR`)**: `pa_voltage = 5.0`, `codec_dac_voltage = 3.3`, `pa_gain = 1`, reset via `AW9523` P0. Configured as I2S STD 32-bit mono (`sample_rate = 24000 Hz`) with `CoreS3AudioCodec::Write()` scaling PCM16 by `* 65536` in 240-sample frames (`AUDIO_CODEC_DMA_FRAME_NUM = 240`, `AUDIO_CODEC_DMA_DESC_NUM = 6`).
  - **Microphone Array (`ES7210` @ `ES7210_CODEC_DEFAULT_ADDR`)**: `ES7210_SEL_MIC1 | ES7210_SEL_MIC2 | ES7210_SEL_MIC3`, I2S TDM 4×16-bit (`I2S_TDM_SLOT0..3`, `channel = 4`, `bclk_div = 8`, `24000 Hz`). `AUDIO_INPUT_REFERENCE = true` enables `channel_mask = BIT(0) | BIT(1)` (channel 0 mic, channel 1 AEC reference -> `input_channels_ = 2`, AFE format `"MR"`). StackChan instantiates `CoreS3AudioCodec` with `input_gain = 60.0f` (overriding the `30.0f` default).
  - **Resampling & Opus**: [`AudioService`](../firmware/xiaozhi-esp32/main/audio/audio_service.cc#L62-L80) resamples 24 kHz `ES7210` input down to 16 kHz (`esp_ae_rate_cvt_open`) before feeding AFE / Opus (`16000 Hz`, mono, `OPUS_FRAME_DURATION_MS = 60` ms). Server downlink audio (16 kHz or 24 kHz) is decoded at `codec->output_sample_rate()` (24 kHz; verified in `boot_log.txt`: `Resampling audio from 16000 to 24000`).
- **AFE & SRAM Constraints**:
  - `CONFIG_USE_AUDIO_PROCESSOR = y` enables [`AfeAudioEngine`](../firmware/xiaozhi-esp32/main/audio/engines/afe_audio_engine.cc#L83-L250) with a single shared `AFE_TYPE_FD`, `AFE_MODE_LOW_COST` (`AEC_MODE_FD_LOW_COST`, `AEC_NLP_LEVEL_VERYAGGR`, `VAD_MODE_0`, `ns_init = false`, `agc_init = false`), and `afe_config->memory_alloc_mode = AFE_MEMORY_ALLOC_MORE_PSRAM`.
  - `CONFIG_USE_DEVICE_AEC` defaults to `n` (StackChan is not in `Kconfig.projbuild:770`'s `depends on` list), so [`AfeAudioEngine`](../firmware/xiaozhi-esp32/main/audio/engines/afe_audio_engine.cc#L201-L203) calls `afe_iface_->disable_aec(afe_data_)` unless enabled.
  - **Wake Word**: `sdkconfig.defaults:15` selects `CONFIG_SR_WN_WN9L_HISTACKCHAN_TTS3=y` (WakeNet9L model inside AFE).
  - **Critical Internal SRAM Pressure**:
    - Even with `AFE_MEMORY_ALLOC_MORE_PSRAM` and `audio_afe` task stack (`4096` B) allocated in PSRAM (`MALLOC_CAP_SPIRAM`), internal SRAM remains tight (`CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL = 512`, `CONFIG_SPIRAM_MALLOC_RESERVE_INTERNAL = 65536`).
    - Audio FreeRTOS tasks consume internal SRAM stacks: `audio_input` (`2048 * 3 = 6144` B, Core 0), `audio_output` (`2048 * 2 = 4096` B), `opus_codec` (`2048 * 12 = 24576` B) ([`audio_service.cc:133-170`](../firmware/xiaozhi-esp32/main/audio/audio_service.cc#L133-L170)), plus `StaticTask_t` control blocks and Wi-Fi RX buffers (`CONFIG_ESP_WIFI_STATIC_RX_BUFFER_NUM = 3`, `CONFIG_ESP_WIFI_DYNAMIC_RX_BUFFER_NUM = 6`, `CONFIG_ESP_WIFI_RX_BA_WIN = 3`).
    - Because internal SRAM exhausts easily under concurrent JPEG encoding + HTTPS sockets + AFE, `patches/xiaozhi-esp32.patch` explicitly joins and frees the camera JPEG encoder thread before opening an HTTP socket in `EspVideo::Explain()`.

### 2.5 Display, Touch, Head Touch, IMU, RGB LEDs, RTC, IR, NFC

- **Screen (`320x240` ILI9342C / ILI9342E)**:
  - **SPI3_HOST**: `MOSI = GPIO 37`, `SCLK = GPIO 36`, `CS = GPIO 3`, `DC = GPIO 35`, `MISO = NC`, `spi_mode = 2`, `40 MHz`, `DISPLAY_MIRROR_X/Y = false`, `DISPLAY_SWAP_XY = false` ([`config.h:26-34`](../firmware/main/hal/board/config.h#L26-L34), [`stackchan.cc:565-630`](../firmware/main/hal/board/stackchan.cc#L565-L630)).
  - Uses `esp_lcd_new_panel_ili9341` + `esp_lcd_panel_invert_color(panel, true)` + `AW9523` P1 hardware reset; probes `FT6336` `0xA3` (`firm_id == 0x12 && vendor == 0x11`) to apply custom `kIli9342eInitCommands` for `ILI9342E` revisions.
  - Backlight driven via `AXP2101` DLDO1 (reg `0x90` bit 7 enable, reg `0x99` `20 + brightness * 8 / 100` for `brightness` `1..100`).
  - [`StackChanAvatarDisplay`](../firmware/main/hal/board/stackchan_display.cc#L105-L162) runs LVGL on **Core 1** at priority `3`, single DMA RGB565 buffer (`320 * 20` pixels, `swap_bytes = 1`), and resizes LVGL image cache to **2 MB PSRAM** (`>= 8 MB` PSRAM).
- **Screen Touch (`FT6336U`)**: I2C `0x38`, reads 6 bytes from reg `0x02` every `20 ms` via `esp_timer`, pushed to LVGL pointer `indev` in [`hal.cpp:284-316`](../firmware/main/hal/hal.cpp#L284-L316).
- **Top 3-Zone Head Touch (`Si12T`)**: I2C `0x68` (`SI12T_GND_ADDRESS`), configured as `SI12T_TYPE_LOW`, `SI12T_SENSITIVITY_LEVEL_3` ([`hal_head_touch.cpp`](../firmware/main/hal/hal_head_touch.cpp)). Polled every `50 ms` on Core 1 (PSRAM stack `6144` B); computes weighted intensity across 3 zones (`-100..100`), swipe delta threshold `40`, emitting `Press`, `Release`, `SwipeForward`, and `SwipeBackward`.
- **IMU (`BMI270`)**: I2C `0x69`, initialized at `100 Hz` ODR / `±2G` accel ([`hal_imu.cpp`](../firmware/main/hal/hal_imu.cpp), [`bmi270.cpp`](../firmware/main/hal/drivers/bmi270/bmi270.cpp)). Polled every `100 ms` on Core 1 (PSRAM stack `4096` B); `MotionDetector` triggers shake event at threshold `16.0f`. *(Note: Although StackChan hardware variants are often described as "9-axis", `firmware` only initializes the 6-axis `BMI270` and has no magnetometer/BMM150 driver.)*
- **12 RGB LEDs (`PY32` Expander)**: `PY32IOExpander_Class` `@0x6F` **Pin 13** drives 12 RGB LEDs via I2C LED RAM (`REG_LED_CFG`, `REG_LED_RAM_START`, 2-byte little-endian RGB565 per LED + bit 6 refresh flag; [`hal_io_expander.cpp`](../firmware/main/hal/hal_io_expander.cpp), [`PY32IOExpander_Class.cpp`](../firmware/main/hal/drivers/PY32IOExpander_Class/PY32IOExpander_Class.cpp)). [`neon_light.cpp`](../firmware/main/stackchan/addons/neon_light/neon_light.cpp) maps **`LeftNeonLight` = indices `0..5`** and **`RightNeonLight` = indices `6..11`** updated at `50 Hz`.
- **IR & NFC Status**:
  - In `firmware/main/hal/`, **no IR or NFC drivers or pins are initialized**.
  - Cross-checking `StackChan-BSP` examples shows how the StackChan body hardware wires them when used under Arduino BSP:
    - **IR TX**: `GPIO 5` (`StackChan-BSP/examples/IR/Send/Send.ino:12`)
    - **IR RX**: `GPIO 10` (`StackChan-BSP/examples/IR/Receive/Receive.ino:16`)
    - **NFC**: Attached via `M5.In_I2C` (`M5UnitUnifiedNFC` / `UnitNFC` in `StackChan-BSP/examples/NFC/Detect/Detect.ino:19-27`; specific I2C address is inside `M5UnitUnifiedNFC`, not specified in the `.ino`).

---

## Section 3: Backend Protocol & Local-Override Mechanism

### 3.1 Dual-Mode Architecture & NVS Configuration Map

The firmware has two primary network modes launched from the Mooncake OS ([`main.cpp:30-65`](../firmware/main/main.cpp#L30-L65)):
1. **Xiaozhi Voice AI Mode (`AppAiAgent` / `boot_ai = 1`)**: Hands off permanently to `GetHAL().startXiaozhi()`, running `xiaozhi-esp32`'s `Application`.
2. **Avatar / StackChan World Mode (`AppAvatar`)**: Runs `WebSocketAvatar` + `local_network::AvatarClient` ([`hal_ws_avatar.cpp`](../firmware/main/hal/hal_ws_avatar.cpp), [`app_avatar.cpp`](../firmware/main/apps/app_avatar/app_avatar.cpp)).

All verified NVS namespaces/keys (from firmware source):

| NVS Namespace | Observed Keys & Types | Source / Purpose |
| :--- | :--- | :--- |
| `servo` | `zero_pos_1` (`I32`, default `460`), `zero_pos_2` (`I32`, default `620`) | [`hal_servo.cpp`](../firmware/main/hal/hal_servo.cpp#L51-L52) — Factory yaw/pitch zero positions |
| `board` | `uuid` (`SZ`, e.g. `xxxxxxxx-xxxx-xxxx-xxxx-xxxxxxxxxxxx`) | `Board::GetUuid()` — Sent as HTTP/WS `Client-Id` |
| `wifi` | `ssid`, `password`, `ssid1`, `password1`, `channel`, `channel1`, **`ota_url`** (`SZ`) | `WifiManager` + [`Ota::GetCheckVersionUrl()`](../firmware/xiaozhi-esp32/main/ota.cc#L56-L63) (`ota_url` overrides `CONFIG_OTA_URL`) |
| `websocket` | `url` (`SZ`), `token` (`SZ`), `version` (`I32`, default `1`) | [`WebsocketProtocol::OpenAudioChannel()`](../firmware/xiaozhi-esp32/main/protocols/websocket_protocol.cc#L80-L86) |
| `mqtt` | `endpoint`, `client_id`, `username`, `password`, `keepalive`, `publish_topic`, `subscribe_topic` | [`MqttProtocol`](../firmware/xiaozhi-esp32/main/protocols/mqtt_protocol.cc) (TLS port `8883`) |
| `app_config` | `is_configed` (`U8`, `1`) | [`hal_ble.cpp:610-614`](../firmware/main/hal/hal_ble.cpp#L610-L614) |
| `xiaozhi` | `idle_sec` (`I32`, `2100`), `ext_pwr` (`U8`, `0`), `idle_lv` (`I32`, `0`/`2`), `boot_ai` (`U8`, `1`) | [`hal_bridge.h`](../firmware/main/hal/board/hal_bridge.h#L27-L32), Setup AI Agent worker |
| `warm_boot` | `app_index` (`I32`, `-1`) | [`hal.cpp:325-353`](../firmware/main/hal/hal.cpp#L325-L353) — Skips `boot_ai` auto-start when `>= 0` |
| `display` | `theme` (`SZ`, `"light"` / `"dark"`), `brightness` (`I32`) | [`stackchan_display.cc`](../firmware/main/hal/board/stackchan_display.cc), [`stackchan.cc:801`](../firmware/main/hal/board/stackchan.cc#L801) |
| `audio` | `output_volume` (`I32`) | [`stackchan.cc:823`](../firmware/main/hal/board/stackchan.cc#L823) |
| `assets` | `download_url` (`SZ`) | [`mcp_server.cc:323`](../firmware/xiaozhi-esp32/main/mcp_server.cc#L323) |
| `stackchan` | `device_name` (`SZ`) | [`hal_ws_avatar.cpp:34-35`](../firmware/main/hal/hal_ws_avatar.cpp#L34-L35) |

### 3.2 Xiaozhi OTA, WebSocket, and MQTT Wire Protocols

1. **Startup OTA Bootstrap** ([`Ota::CheckVersion()`](../firmware/xiaozhi-esp32/main/ota.cc#L56-L250), [`Application::CheckNewVersion()`](../firmware/xiaozhi-esp32/main/application.cc#L443-L534)):
   - Sends `POST` (JSON body `Board::GetSystemInfoJson()`) to `settings("wifi").GetString("ota_url")` or fallback `CONFIG_OTA_URL` (`"https://api.tenclass.net/xiaozhi/ota/"`), with headers `Activation-Version`, `Device-Id`, `Client-Id`, `User-Agent`, `Accept-Language`, `Content-Type: application/json`, optional `Serial-Number`.
   - Resets in-memory `has_mqtt_config_ = false` and `has_websocket_config_ = false` on every run (`ota.cc:152, 173`).
   - If response JSON contains `"mqtt"` object, writes every string/int key to NVS `mqtt` and sets `has_mqtt_config_ = true`.
   - If response JSON contains `"websocket"` object, writes every string/int key (`url`, `token`, `version`) to NVS `websocket` and sets `has_websocket_config_ = true`.
   - Parses `"activation"` (`code` sets `requires_app_binding_ = true`, triggering `GetHAL().requestAppSetup()`; `challenge` enters challenge polling loop), `"server_time"` (`timestamp`, `timezone_offset`), and `"firmware"` (`version`, `url`, `force`).
2. **Protocol Selection Precedence** ([`Application::InitializeProtocol()`](../firmware/xiaozhi-esp32/main/application.cc#L536-L550)):
   ```cpp
   if (ota_->HasMqttConfig()) {
       protocol_ = std::make_unique<MqttProtocol>();
   } else if (ota_->HasWebsocketConfig()) {
       protocol_ = std::make_unique<WebsocketProtocol>();
   } else {
       protocol_ = std::make_unique<MqttProtocol>();
   }
   ```
   **Critical behavior**:
   - **MQTT always wins over WebSocket** if both `"mqtt"` and `"websocket"` appear in OTA response.
   - Because `has_websocket_config_` is **only set in memory during `Ota::CheckVersion()`**, if `CheckVersion()` fails (`MAX_RETRY = 10`, exponential backoff from `10 s`) or omits `"websocket"`, existing `[websocket]` NVS keys are ignored and firmware falls back to `MqttProtocol` (`mqtt.endpoint`).
3. **Xiaozhi WebSocket Protocol** ([`websocket_protocol.cc`](../firmware/xiaozhi-esp32/main/protocols/websocket_protocol.cc#L79-L255), [`protocol.h`](../firmware/xiaozhi-esp32/main/protocols/protocol.h), [`application.cc:610-705`](../firmware/xiaozhi-esp32/main/application.cc#L610-L705)):
   - **Handshake Headers**: `Authorization: Bearer <token>` (prefixed with `"Bearer "` if `token` has no space), `Protocol-Version`, `Device-Id`, `Client-Id`.
   - **Client `hello`**: `{"type":"hello","version":1,"features":{"mcp":true},"transport":"websocket","audio_params":{"format":"opus","sample_rate":16000,"channels":1,"frame_duration":60}}` (plus text glyph capabilities; server must respond with `{"type":"hello","transport":"websocket",...}` within 10 s).
   - **Binary Audio Frames**: Version 1 sends raw Opus packet bytes; `BinaryProtocol2` uses a 16-byte header (`version`, `type`, `reserved`, `timestamp`, `payload_size`); `BinaryProtocol3` uses a 4-byte header (`type`, `reserved`, `payload_size`). `server_sample_rate_` defaults/negotiates Opus at 16 kHz / 24 kHz.
   - **Inbound JSON `type` messages**: `"tts"` (`state`: `"start"` / `"stop"` / `"sentence_start"` + `text`), `"stt"` (`text`), `"llm"` (`emotion`), `"mcp"` (`payload`: JSON-RPC `2.0`), `"system"` (`command`: `"reboot"`), `"alert"` (`status`, `message`, `emotion`), `"notify"` (`audio_url`, `subtitles`), `"custom"`.
4. **BLE GATT & Setup Service** ([`bleprph.h`](../firmware/main/hal/utils/bleprph/bleprph.h#L42-L68), [`hal_ble.cpp`](../firmware/main/hal/hal_ble.cpp#L470-L614)):
   - Exposes custom service `e2e5e5e0-1234-5678-1234-56789abcdef0` (alt `...e5ff...`) with Motion (`e1`), Avatar (`e2`), Config (`e3`), and RGB (`e4`) JSON characteristics (`STACKCHAN_MAX_JSON_LEN = 2048`), fragmented with 10-byte `AA 55 C3 01` + big-endian u16 index/total/len headers, plus Battery Service (`0x180F`/`0x2A19`).
   - `WifiConfigServer` (`e3` Config) ONLY handles `"setWifi"`, `"getWifiStatus"`, and `"handshake"` — it has **no** command for `ota_url` or backend URLs.

### 3.3 Complete Built-in Device MCP Tool Catalog (`m5stack/StackChan` `v1.6.2`)

Exposed over Xiaozhi JSON-RPC `2.0` (`{"type":"mcp","payload":{...}}`, methods `initialize`, `tools/list` paginated at `8000` bytes with optional `params.withUserTools=true`, and `tools/call`; [`mcp_server.cc`](../firmware/xiaozhi-esp32/main/mcp_server.cc#L28-L460), [`hal_mcp.cpp`](../firmware/main/hal/hal_mcp.cpp#L16-L149)):

#### Model-Visible Tools (returned by default `tools/list`) — **11 Tools**

| Tool Name | Source | Arguments & Ranges | Behavior |
| :--- | :--- | :--- | :--- |
| `self.get_device_status` | `McpServer::AddCommonTools()` | *(none)* | Returns JSON: `audio_speaker.volume`, `screen.{brightness, theme}`, `battery.{level, charging}`, `network.{type, ssid, signal}` (`wifi_board.cc:299-355`) |
| `self.audio_speaker.set_volume` | `McpServer::AddCommonTools()` | `volume`: int `0..100` | Sets speaker output volume |
| `self.screen.set_brightness` | `McpServer::AddCommonTools()` | `brightness`: int `0..100` | Sets AXP2101 DLDO1 backlight (`permanent=true`) |
| `self.screen.set_theme` | `McpServer::AddCommonTools()` | `theme`: string (`"light"` or `"dark"`) | Switches LVGL theme + avatar foreground/background colors |
| `self.camera.take_photo` | `McpServer::AddCommonTools()` | `question`: string | Captures GC0308 frame (`Capture()`), encodes JPEG Q80 in PSRAM, `POST`s multipart upload to `capabilities.vision.url` (configured via MCP `initialize`) |
| `self.robot.get_head_angles` | `Hal::xiaozhi_mcp_init()` | *(none)* | Returns JSON string `{"yaw": <deg>, "pitch": <deg>}` (`0,0` neutral) |
| `self.robot.set_head_angles` | `Hal::xiaozhi_mcp_init()` | `yaw`: int `-9999..128` (`-9999` = omit); `pitch`: int `-9999..90` (`-9999` = omit); `speed`: int `100..1000` (default `150`) | Moves servos via `moveWithSpeed(deg * 10, speed)` under `LvglLockGuard` |
| `self.robot.set_led_color` | `Hal::xiaozhi_mcp_init()` | `red`, `green`, `blue`: int `0..168` | Sets both `leftNeonLight()` & `rightNeonLight()` (all 12 LEDs) |
| `self.robot.create_reminder` | `Hal::xiaozhi_mcp_init()` | `duration_seconds`: int `1..86400` (default `60`); `message`: string; `repeat`: bool (`false`) | Schedules on-device reminder; returns reminder ID |
| `self.robot.get_reminders` | `Hal::xiaozhi_mcp_init()` | *(none)* | Returns JSON array of active reminders (`id`, `duration_ms`, `message`, `repeat`) |
| `self.robot.stop_reminder` | `Hal::xiaozhi_mcp_init()` | `id`: int (default `-1`) | Cancels reminder by ID |

#### User-Only Tools (returned only when `tools/list` sets `params.withUserTools: true`) — **7 Tools**

| Tool Name | Source | Arguments | Behavior |
| :--- | :--- | :--- | :--- |
| `self.get_system_info` | `McpServer::AddUserOnlyTools()` | *(none)* | Returns chip/board/OTA/heap JSON |
| `self.reboot` | `McpServer::AddUserOnlyTools()` | *(none)* | Schedules reboot in 1000 ms |
| `self.upgrade_firmware` | `McpServer::AddUserOnlyTools()` | `url`: string | Schedules OTA binary download & flash from `url` |
| `self.screen.get_info` | `McpServer::AddUserOnlyTools()` | *(none)* | Returns `{"width":320,"height":240,"monochrome":false}` |
| `self.screen.snapshot` | `McpServer::AddUserOnlyTools()` | `url`: string; `quality`: int `1..100` (`80`) | Captures LVGL screen as JPEG (`CONFIG_LV_USE_SNAPSHOT=y`) & POSTs multipart upload to `url` |
| `self.screen.preview_image` | `McpServer::AddUserOnlyTools()` | `url`: string | HTTP GETs image from `url` and displays it on `preview_image_` for 6 s |
| `self.assets.set_download_url` | `McpServer::AddUserOnlyTools()` | `url`: string | Writes NVS `assets.download_url` |

*(Note: `PressToTalkMcpTool` in `xiaozhi-esp32/main/boards/common/press_to_talk_mcp_tool.cc` is NOT registered by `M5StackCoreS3Board`.)*

---

### 3.4 Fast Path: Pointing Stock `v1.6.2` to `<LAN_SERVER_IP>` Without Rebuilding App Firmware

**Verdict on Zero-Touch UI/BLE Override**: Stock `v1.6.2` **cannot** be redirected to `<LAN_SERVER_IP>` from any UI menu, captive portal, BLE command, or MCP tool:
- `CONFIG_USE_HOTSPOT_WIFI_PROVISIONING=n` disables the Xiaozhi hotspot config web portal (which normally accepts `ota_url`).
- `M5StackCoreS3Board::StartWifiConfigMode()` overrides provisioning to BLE App Setup (`WifiConfigServer`), which only accepts `setWifi`, `getWifiStatus`, and `handshake`.
- Furthermore, even if `[websocket]` NVS keys existed, `Application::InitializeProtocol()` checks `ota_->HasMqttConfig()` first, and `has_websocket_config_` is reset to `false` unless returned in the live `Ota::CheckVersion()` response.

**Practical Fast Paths Without Recompiling or Flashing `ota_0`/`ota_1` (`v1.6.2` App Binary Remains Untouched)**:

1. **Path A — NVS-Only Partition Update (`0x9000`, 16 KB) -> Xiaozhi WebSocket Gateway (`<LAN_SERVER_IP>`) [Recommended]**
   - **On device**: Generate a modified 16 KB `nvs.bin` preserving factory `[servo] zero_pos_1`, `zero_pos_2`, `[board] uuid`, Wi-Fi credentials, `[app_config] is_configed=1`, `[xiaozhi] boot_ai=1`, and `[phy] cal_*`, adding one key:
     - Namespace **`wifi`**, key **`ota_url`** (`SZ`) = `"http://<LAN_SERVER_IP>:<port>/xiaozhi/ota/"` (plain `http://` works cleanly).
   - Write **only** the 16 KB NVS partition at offset `0x9000` (e.g., `esptool write-flash 0x9000 patched_nvs.bin`); the `v1.6.2` firmware binaries in `ota_0`/`ota_1` and `assets` are untouched.
   - **On gateway `<LAN_SERVER_IP>`**:
     - Serve `POST /xiaozhi/ota/` returning HTTP `200` JSON with **`"websocket"` ONLY**:
       ```json
       {
         "websocket": {
           "url": "ws://<LAN_SERVER_IP>:<ws_port>/xiaozhi/v1/",
           "token": "local-dev-token",
           "version": 1
         },
         "server_time": { "timestamp": 1700000000000, "timezone_offset": 0 }
       }
       ```
       - **Do NOT include `"mqtt"`** -> forces `ota_->HasMqttConfig() == false` and selects `WebsocketProtocol`.
       - **Do NOT include `"activation"`** -> skips `RequiresAppBinding()` and activation loop.
       - **Do NOT include `"firmware"`** (or keep `"version": "1.6.2"`, `"force": 0`) -> prevents OTA flashing.
     - On WebSocket connect (`ws://<LAN_SERVER_IP>:<ws_port>/xiaozhi/v1/`), exchange `hello`, then send JSON-RPC `2.0` MCP `initialize` containing `params.capabilities.vision = {"url": "http://<LAN_SERVER_IP>:<port>/vision/explain", "token": "..."}` so `self.camera.take_photo` uploads JPEG frames directly to the local server. All 11 model-visible tools (`set_head_angles`, `set_led_color`, `take_photo`, etc.) and 7 user-only tools (`screen.snapshot`, `screen.preview_image`, etc.) become immediately usable.

2. **Path B — Strict Zero-Flash Network Interception (Constraints & Option)**:
   - **Xiaozhi Mode (`https://api.tenclass.net/xiaozhi/ota/` & `mqtts://api.tenclass.net:8883`)**: Spoofing DNS for `api.tenclass.net -> <LAN_SERVER_IP>` **hits TLS certificate verification** (`esp-x509-crt-bundle`), so a self-signed cert on `<LAN_SERVER_IP>` will fail TLS handshake unless the router/host holds a CA-trusted cert for `api.tenclass.net`.
   - **Avatar Mode (`AppAvatar`) Exception**: Switch on-screen via Home -> `AVATAR` (`warm_boot.app_index`). [`WebSocketAvatar`](../firmware/main/hal/hal_ws_avatar.cpp#L49-L180) builds `{secret_logic::get_server_url()}/stackChan/ws?deviceType=StackChan` (default `CONFIG_STACKCHAN_SERVER_URL = "http://47.113.125.164:12800"`) and connects via `AvatarSocket::Connect` ([`avatar_socket.cpp:349-356`](../firmware/main/hal/utils/local_network/avatar_socket.cpp#L349-L356)) over **plaintext (non-TLS)** HTTP/WebSocket with header `Authorization: hi-stack-chan` ([`secret_logic.cpp:11-28`](../firmware/main/hal/utils/secret_logic/secret_logic.cpp#L11-L28)). Because `47.113.125.164` is a literal IP, DNS spoofing cannot catch it, but **router DNAT (`47.113.125.164:12800 -> <LAN_SERVER_IP>:<port>`)** works with **zero flash modifications** to stream binary packets (`[Type:1][Len:4 BE][Payload]`, including `0x05 StartCameraStream`, `0x02 Jpeg`, `0x03 ControlAvatar`, `0x04 ControlMotion`, `0x10/0x11 HeartbeatPing/Pong`). Note `local_network::AvatarClient` only connects to a LAN IP after the remote server sends `0x1B AppLanAddress`.

---

### 3.5 Custom Firmware Path: Replacing the Avatar Renderer & Low-Latency Camera/Tracking Control

#### Where the "Two Dots and a Line" Face Renders

1. **LVGL Widget Geometry** ([`firmware/main/stackchan/avatar/skins/default/`](../firmware/main/stackchan/avatar/skins/default)):
   - [`DefaultAvatar::init()`](../firmware/main/stackchan/avatar/skins/default/default.cpp#L11-L26): Creates a `320x240` container (`_pannel`, bg `secondaryColor`, click signal) containing 4 `KeyElements_t`:
     - `DefaultEyes` (`leftEye`, `rightEye`, [`eyes.cpp`](../firmware/main/stackchan/avatar/skins/default/eyes.cpp#L12-L144)): Base position `(±70, -16)` offset by `±16 px`, `LV_RADIUS_CIRCLE` dot (`_eye_size_limit = 8..32`), overlaid by a rectangular `_eyelid` container (`secondaryColor`) shifted vertically by `setWeight(0..100)` and rotated (`setRotation()` in tenths of a degree: Happy `±1550`, Angry `±450`, Sad `∓400`, Sleepy weight `35` rotation `∓50`).
     - `DefaultMouth` ([`mouth.cpp`](../firmware/main/stackchan/avatar/skins/default/mouth.cpp#L12-L58)): Centered at `(0, 26)` offset `±16 px`, interpolating from closed horizontal line (`90x6`, radius `0` at `weight=0`) to open rounded pill (`60x50`, radius `16` at `weight=100`).
     - `DefaultSpeechBubble` ([`speech_bubble.cpp`](../firmware/main/stackchan/avatar/skins/default/speech_bubble.cpp)): Centered near bottom `(0, 89)`, `320x74` container with triangle arrow + circular pill label.
2. **Lifecycle & Modifiers** ([`firmware/main/hal/board/stackchan_display.cc`](../firmware/main/hal/board/stackchan_display.cc#L233-L569)):
   - `StackChanAvatarDisplay::SetupUI()` attaches `DefaultAvatar`, registers permanent `BreathModifier`, `BlinkModifier` (`blink_modifier_id_`), `HeadPetModifier`, `ImuEventModifier`, and creates `preview_image_` (`320x240`, hidden, 6 s auto-hide timer).
   - `SetStatus()` toggles `SpeakingModifier(0, 180, false)` + blue LED0 `(0,0,50)` on `SPEAKING`, green LED0 `(0,50,0)` on `LISTENING`, and `IdleMotionModifier` + `IdleExpressionModifier` + LED0 off on `STANDBY`.
   - `SetEmotion()` maps `"neutral"`, `"happy"`, `"laughing"`, `"angry"`, `"sad"`, `"crying"`, `"sleepy"` (clears idle modifiers, moves pitch `0 @ 80`, sets `"Zzz…"`), and `"doubtful"`.

#### Replacement Strategy for Custom Expressions & Low-Latency Tracking

1. **Custom Expression Renderer**:
   - Subclass `stackchan::avatar::Avatar` (implementing `init()`, `setEmotion()`, `setSpeech()`, `clearSpeech()`, and `update()`) or replace `DefaultAvatar` / `DefaultEyes` / `DefaultMouth` directly inside `StackChanAvatarDisplay::SetupUI()` and `SetEmotion()`.
   - Keep `LvglLockGuard` / `DisplayLockGuard` around all LVGL mutations, preserve `preview_image_` (or z-order) if `self.camera.take_photo` / `self.screen.preview_image` remain active, and disable or guard `BlinkModifier` (`blink_modifier_id_`) and `SpeakingModifier` if your custom skin handles eye weights / lip-sync directly rather than via `Feature::setWeight()`.
   - ⚠️ **CRITICAL Loop Rate Caveat in [`hal.cpp:145-161`](../firmware/main/hal/hal.cpp#L145-L161)**:
     ```cpp
     while (1) {
         vTaskDelay(pdMS_TO_TICKS(20));
         ...
         LvglLockGuard lock;
         if (!hal_bridge::is_xiaozhi_idle()) {
             vTaskDelay(pdMS_TO_TICKS(100));
         }
         GetStackChan().update();
     ```
     `_stackchan_update_task` sleeps an **extra 100 ms while holding `LvglLockGuard`** whenever `!hal_bridge::is_xiaozhi_idle()` (i.e., during `LISTENING` / `SPEAKING`), throttling `GetStackChan().update()` — and therefore `Motion::update()` spring interpolation and avatar animation — from `50 Hz` down to **`~8.3 Hz`** and blocking other LVGL callers! Remove or refactor that extra `100 ms` delay (and do not hold `LvglLockGuard` across `vTaskDelay`) in custom firmware for smooth 50 Hz servo tracking and animations.
2. **Low-Latency Camera Streaming & Head Tracking**:
   - **Avoid `EspVideo::Capture()` + `EspVideo::Explain()` for real-time tracking**: `Capture()` discards 2 frames and blocks on LVGL preview; `Explain()` spawns a std::thread for JPEG Q80 encoding, joins, and opens a fresh HTTP connection per frame.
   - **Reuse `StackChanCamera::StreamCaptures()`** (`CaptureFrame(false, 0)`): Acquire `auto lock = camera->TryLockFrame()`, read `GetFrameData()` (`YUYV` 320×240 = 153,600 B in PSRAM) / `GetFrameWidth()` / `GetFrameHeight()`, and either:
     - Run lightweight on-device centroid/luma/face tracking directly on YUYV `Y` bytes (every other byte in YUYV is 8-bit luma!) at ~20 Hz with **zero JPEG overhead**, driving `Motion::moveWithSpeed()` / `lookAtNormalized()` directly, or
     - Stream compressed JPEG (`image_to_jpeg()` Q10–Q20) over an already-open WebSocket / UDP socket (mirroring `WebSocketAvatar::captureAndSendFrame()` in [`hal_ws_avatar.cpp:418-462`](../firmware/main/hal/hal_ws_avatar.cpp#L418-L462), reducing its `350 ms` interval).
   - **Suppress Competing Motion Sources**: Disable `IdleMotionModifier` (`xiaozhi.idle_lv = 0` or omit creation in `StackChanAvatarDisplay::SetStatus()`) and consider disabling `ImuEventModifier` during active tracking so idle gaze movements do not fight external or vision-driven servo targets.
   - **Watch Internal SRAM**: Keep any new streaming/vision task stack allocated in PSRAM (`xTaskCreatePinnedToCoreWithCaps(..., MALLOC_CAP_SPIRAM)`) and frame buffers in `MALLOC_CAP_SPIRAM` so `AfeAudioEngine` and Wi-Fi LWIP RX buffers do not starve of internal SRAM.
