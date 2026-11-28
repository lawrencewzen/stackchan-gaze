# Third-Party Notices and Acknowledgments

DeskMind (栈灵) builds upon and integrates open-source hardware definitions, firmware modules, and libraries from the projects listed below. All original copyrights and license notices are retained in their respective directories and reproduced here for attribution.

---

## 1. M5Stack StackChan
- **Upstream**: https://github.com/m5stack/StackChan
- **Location**: `firmware/`
- **License**: MIT License
- **Copyright**: `Copyright (c) 2026 M5Stack Technology CO LTD`
- **Usage in DeskMind**: ESP32-S3 hardware abstraction layer (`firmware/main/hal/`), peripheral initialization, LVGL launcher and settings framework (`AppLauncher`, `AppSetup`), and base firmware layout, pruned of upstream cloud services (`ezdata`, `app_center`, `account`, `espnow_ctrl`, `ws_call`) and modified for DeskMind.

```text
MIT License

Copyright (c) 2026 M5Stack Technology CO LTD

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

---

## 2. xiaozhi-esp32
- **Upstream**: https://github.com/78/xiaozhi-esp32
- **Location**: `firmware/xiaozhi-esp32/`
- **License**: MIT License
- **Copyright**:
  - `Copyright (c) 2025 Shenzhen Xinzhi Future Technology Co., Ltd.`
  - `Copyright (c) 2025 Project Contributors`
- **Usage in DeskMind**: Local audio capture/playback, wake word & acoustic front-end, Opus audio codec pipeline, WebSocket transport, MCP tool bridge, and local OTA client, modified to remove `MqttProtocol`, cloud activation challenges, and external cloud server defaults.

```text
MIT License

Copyright (c) 2025 Shenzhen Xinzhi Future Technology Co., Ltd.
Copyright (c) 2025 Project Contributors

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

---

## 3. Mooncake
- **Upstream**: https://github.com/Forairaaaaa/mooncake
- **Location**: `firmware/components/mooncake/`
- **License**: MIT License
- **Copyright**: `Copyright (c) 2023 Forairaaaaa`
- **Usage in DeskMind**: Modular application and ability lifecycle framework powering `AppLauncher`, `AppAiAgent`, `AppAvatar`, and `AppSetup`.

```text
MIT License

Copyright (c) 2023 Forairaaaaa

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

---

## 4. mooncake_log
- **Location**: `firmware/components/mooncake_log/`
- **License**: MIT License
- **Copyright**: `Copyright (c) 2024 海底撩`
- **Usage in DeskMind**: Logging library used by Mooncake and firmware HAL modules.

```text
MIT License

Copyright (c) 2024 海底撩

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

---

## 5. smooth_ui_toolkit
- **Location**: `firmware/components/smooth_ui_toolkit/`
- **License**: MIT License
- **Copyright**: `Copyright (c) 2023 Forairaaaaa`
- **Usage in DeskMind**: Animation curves, spring physics, and UI transition primitives used in `StudioAvatar` and firmware UI components.

```text
MIT License

Copyright (c) 2023 Forairaaaaa

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

---

## 6. ArduinoJson
- **Upstream**: https://github.com/bblanchon/ArduinoJson
- **Location**: `firmware/components/ArduinoJson/`
- **License**: MIT License
- **Copyright**: `Copyright © 2014-2025, Benoit BLANCHON`
- **Usage in DeskMind**: JSON serialization/deserialization in the firmware HAL and app layer.

```text
The MIT License (MIT)
---------------------

Copyright © 2014-2025, Benoit BLANCHON

Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files (the “Software”), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED “AS IS”, WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
```

---

## 7. Three.js
- **Upstream**: https://threejs.org/
- **Location**: `expression-studio/vendor/three/`
- **License**: MIT License (`SPDX-License-Identifier: MIT`)
- **Copyright**: `Copyright 2010-2024 Three.js Authors`
- **Usage in DeskMind**: 3D visualization and expression preview inside `expression-studio/`.

---

## 8. Espressif ESP-IDF & Managed Components
- **Upstream**: https://github.com/espressif/esp-idf
- **Managed Dependencies**: Declared in `firmware/idf_component.yml` and `firmware/dependencies.lock`, including Espressif `ESP-IDF` (v6.1), `esp-dl`, `esp-sr`, `esp_video`, `esp32-camera`, and companion ESP-IDF registry packages.
- **License**: Apache License, Version 2.0 (see individual managed component manifests for component-specific notices).
- **Usage in DeskMind**: ESP32-S3 SoC SDK, RTOS, audio/speech recognition (`esp-sr`), deep learning face detection (`esp-dl`), camera/video capture (`esp_video` / `esp32-camera`), LVGL, and networking stack.
