/*
 * Copyright (c) 2026 Lawrence
 *
 * SPDX-License-Identifier: MIT
 */
#include "usb_diag.h"

#include <application.h>
#include <cJSON.h>
#include <esp_app_desc.h>
#include <esp_heap_caps.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <hal/usb_serial_jtag_ll.h>
#include <jpg/image_to_jpeg.h>
#include <lvgl.h>
#include <mooncake_log.h>
#include <nvs.h>
#include <nvs_flash.h>
#include <settings.h>
#include <ssid_manager.h>
#include <wifi_manager.h>
#include <esp_wifi.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <new>

#include "hal/board/hal_bridge.h"
#include "hal/board/stackchan_camera.h"
#include "hal/hal.h"
#include "stackchan/avatar/skins/studio/studio_avatar.h"
#include "stackchan/stackchan.h"
#include "stackchan/tracking/face_tracker.h"

namespace stackchan::diag {

struct DiagScratch {
    static constexpr size_t kLineCap = 384;
    static constexpr size_t kRespCap = 1536;
    static constexpr size_t kTxCap   = 1664;

    char line_buf[kLineCap] = {};
    char resp[kRespCap]     = {};
    char tx_frame[kTxCap]   = {};
};

namespace {

constexpr const char* kTag       = "UsbDiag";
constexpr uint32_t kTaskStackSz  = 6656;  // Internal SRAM stack (safe during NVS/SPI flash writes)
constexpr uint32_t kPollPeriodMs = 20;

std::mutex s_tx_mutex;

constexpr avatar::StudioStyle kAllStyles[3] = {
    avatar::StudioStyle::Classic,
    avatar::StudioStyle::Cyber,
    avatar::StudioStyle::Mochi,
};

constexpr avatar::Emotion kAllEmotions[12] = {
    avatar::Emotion::Neutral,   avatar::Emotion::Happy,    avatar::Emotion::Excited,
    avatar::Emotion::Love,      avatar::Emotion::Shy,      avatar::Emotion::Angry,
    avatar::Emotion::Sad,       avatar::Emotion::Surprised, avatar::Emotion::Dizzy,
    avatar::Emotion::Thinking,  avatar::Emotion::Sleepy,   avatar::Emotion::Doubt,
};

struct HeapCapsDeleter {
    void operator()(DiagScratch* ptr) const
    {
        if (ptr) {
            ptr->~DiagScratch();
            heap_caps_free(ptr);
        }
    }
};

std::unique_ptr<DiagScratch, HeapCapsDeleter> allocDiagScratch()
{
    void* mem = heap_caps_malloc(sizeof(DiagScratch), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!mem) {
        mem = heap_caps_malloc(sizeof(DiagScratch), MALLOC_CAP_8BIT);
    }
    if (!mem) {
        return {nullptr, HeapCapsDeleter{}};
    }
    return {new (mem) DiagScratch{}, HeapCapsDeleter{}};
}

size_t encodeBase64(const uint8_t* src, size_t len, char* dst, size_t dstCap)
{
    static constexpr char kTbl[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    if (!src || !dst || dstCap == 0) {
        return 0;
    }
    const size_t needed = ((len + 2) / 3) * 4;
    if (needed + 1 > dstCap) {
        dst[0] = '\0';
        return 0;
    }
    size_t si = 0;
    size_t di = 0;
    while (si + 2 < len) {
        const uint32_t v = (static_cast<uint32_t>(src[si]) << 16) |
                           (static_cast<uint32_t>(src[si + 1]) << 8) |
                           static_cast<uint32_t>(src[si + 2]);
        dst[di++] = kTbl[(v >> 18) & 0x3F];
        dst[di++] = kTbl[(v >> 12) & 0x3F];
        dst[di++] = kTbl[(v >> 6) & 0x3F];
        dst[di++] = kTbl[v & 0x3F];
        si += 3;
    }
    const size_t rem = len - si;
    if (rem == 1) {
        const uint32_t v = static_cast<uint32_t>(src[si]) << 16;
        dst[di++]        = kTbl[(v >> 18) & 0x3F];
        dst[di++]        = kTbl[(v >> 12) & 0x3F];
        dst[di++]        = '=';
        dst[di++]        = '=';
    } else if (rem == 2) {
        const uint32_t v = (static_cast<uint32_t>(src[si]) << 16) | (static_cast<uint32_t>(src[si + 1]) << 8);
        dst[di++]        = kTbl[(v >> 18) & 0x3F];
        dst[di++]        = kTbl[(v >> 12) & 0x3F];
        dst[di++]        = kTbl[(v >> 6) & 0x3F];
        dst[di++]        = '=';
    }
    dst[di] = '\0';
    return di;
}

size_t minExpectedFrameBytes(int fw, int fh, uint32_t fmt)
{
    if (fw <= 0 || fh <= 0) {
        return 0;
    }
    const size_t w  = static_cast<size_t>(fw);
    const size_t h  = static_cast<size_t>(fh);
    const size_t px = w * h;
    if (h != 0 && px / h != w) {
        return 0;
    }
    switch (fmt) {
        case V4L2_PIX_FMT_YUYV:
        case V4L2_PIX_FMT_UYVY:
        case V4L2_PIX_FMT_YUV422P:
        case V4L2_PIX_FMT_RGB565:
        case V4L2_PIX_FMT_RGB565X:
            return px * 2;
        case V4L2_PIX_FMT_GREY:
            return px;
        case V4L2_PIX_FMT_RGB24:
            return px * 3;
        default:
            return 0;
    }
}

bool appendRaw(char* dst, size_t cap, size_t& pos, const char* s)
{
    if (!dst || cap == 0 || !s) {
        return false;
    }
    while (*s != '\0') {
        if (pos + 1 >= cap) {
            dst[cap - 1] = '\0';
            return false;
        }
        dst[pos++] = *s++;
    }
    dst[pos] = '\0';
    return true;
}

bool appendJsonEscaped(char* dst, size_t cap, size_t& pos, const char* src)
{
    if (!dst || cap == 0) {
        return false;
    }
    if (!src) {
        dst[std::min(pos, cap - 1)] = '\0';
        return true;
    }
    for (const unsigned char* p = reinterpret_cast<const unsigned char*>(src); *p != '\0'; ++p) {
        const unsigned char c = *p;
        if (c == '"' || c == '\\') {
            if (pos + 2 >= cap) {
                dst[cap - 1] = '\0';
                return false;
            }
            dst[pos++] = '\\';
            dst[pos++] = static_cast<char>(c);
        } else if (c == '\b' || c == '\f' || c == '\n' || c == '\r' || c == '\t') {
            if (pos + 2 >= cap) {
                dst[cap - 1] = '\0';
                return false;
            }
            dst[pos++] = '\\';
            dst[pos++] = (c == '\b')   ? 'b'
                         : (c == '\f') ? 'f'
                         : (c == '\n') ? 'n'
                         : (c == '\r') ? 'r'
                                       : 't';
        } else if (c < 0x20) {
            if (pos + 6 >= cap) {
                dst[cap - 1] = '\0';
                return false;
            }
            std::snprintf(dst + pos, cap - pos, "\\u%04x", static_cast<unsigned>(c));
            pos += 6;
        } else {
            if (pos + 1 >= cap) {
                dst[cap - 1] = '\0';
                return false;
            }
            dst[pos++] = static_cast<char>(c);
        }
    }
    dst[pos] = '\0';
    return true;
}

void readServoSnapshot(bool& hasMotion, float& yawDeg, float& pitchDeg, int& yawRaw, int& pitchRaw)
{
    hasMotion = GetStackChan().hasMotion();
    if (!hasMotion) {
        yawDeg   = 0.0f;
        pitchDeg = 0.0f;
        yawRaw   = -1;
        pitchRaw = -1;
        return;
    }
    auto& motion     = GetStackChan().motion();
    auto motion_lock = motion.scopedLock();
    yawDeg           = static_cast<float>(motion.yawServo().getCurrentAngle()) * 0.1f;
    pitchDeg         = static_cast<float>(motion.pitchServo().getCurrentAngle()) * 0.1f;
    yawRaw           = motion.yawServo().getRawPosition();
    pitchRaw         = motion.pitchServo().getRawPosition();
}

/** RAII guard that pauses live StudioAvatar rendering during isolated diagnostics. */
struct DiagRenderPauseGuard {
    avatar::StudioAvatar* avatar = nullptr;
    ~DiagRenderPauseGuard()
    {
        if (avatar) {
            LvglLockGuard lock;
            avatar->setDiagRenderPause(false);
        }
    }
};

}  // namespace

UsbDiag& UsbDiag::getInstance()
{
    static UsbDiag instance;
    return instance;
}

void UsbDiag::start()
{
    bool expected = false;
    if (!_started.compare_exchange_strong(expected, true)) {
        return;
    }

    // Pin stack strictly in internal SRAM (NOT PSRAM) because commands like TEST_NVS invoke SPI flash writes.
    // Run on Core 1 at priority 2 so Core 0 AFE audio / FaceTrack / IDLE0 are never starved during TEST_AVATAR.
    BaseType_t ok = xTaskCreatePinnedToCore(taskTrampoline, "usb_diag", kTaskStackSz, this, 2, nullptr, 1);
    if (ok != pdPASS) {
        mclog::tagError(kTag, "failed to create internal-SRAM usb_diag task");
        _started.store(false);
        return;
    }
    mclog::tagInfo(kTag, "HIL USB command listener started (stack={}B)", static_cast<unsigned>(kTaskStackSz));
}

void UsbDiag::taskTrampoline(void* param)
{
    static_cast<UsbDiag*>(param)->taskLoop();
    vTaskDelete(nullptr);
}

void UsbDiag::sendResponse(DiagScratch* scratch, const char* json)
{
    if (!json) {
        return;
    }
    const size_t json_len = std::strlen(json);
    std::lock_guard<std::mutex> lock(s_tx_mutex);
    if (scratch && json_len + 10 < DiagScratch::kTxCap) {
        const int n = std::snprintf(scratch->tx_frame, DiagScratch::kTxCap, "\nSC_RES %s\n", json);
        if (n > 0 && static_cast<size_t>(n) < DiagScratch::kTxCap) {
            std::fwrite(scratch->tx_frame, 1, static_cast<size_t>(n), stdout);
            std::fflush(stdout);
            return;
        }
    }
    static constexpr const char kPrefix[] = "\nSC_RES ";
    static constexpr const char kSuffix[] = "\n";
    std::fwrite(kPrefix, 1, sizeof(kPrefix) - 1, stdout);
    std::fwrite(json, 1, json_len, stdout);
    std::fwrite(kSuffix, 1, sizeof(kSuffix) - 1, stdout);
    std::fflush(stdout);
}

void UsbDiag::taskLoop()
{
    auto scratch = allocDiagScratch();
    if (!scratch) {
        mclog::tagError(kTag, "failed to allocate DiagScratch");
        _started.store(false);
        return;
    }

    size_t line_len  = 0;
    bool overflow    = false;
    uint8_t rx_chunk[64];

    while (true) {
        while (usb_serial_jtag_ll_rxfifo_data_available()) {
            const uint32_t n = usb_serial_jtag_ll_read_rxfifo(rx_chunk, sizeof(rx_chunk));
            if (n == 0) {
                break;
            }
            for (uint32_t i = 0; i < n; ++i) {
                const char ch = static_cast<char>(rx_chunk[i]);
                if (ch == '\r') {
                    continue;
                }
                if (ch == '\n') {
                    if (overflow) {
                        sendResponse(scratch.get(), "{\"cmd\":\"\",\"ok\":false,\"err\":\"line_too_long\"}");
                    } else if (line_len > 0) {
                        scratch->line_buf[line_len] = '\0';
                        handleLine(*scratch, scratch->line_buf);
                    }
                    line_len = 0;
                    overflow = false;
                    continue;
                }
                if (overflow) {
                    continue;
                }
                if (line_len + 1 < DiagScratch::kLineCap) {
                    scratch->line_buf[line_len++] = ch;
                } else {
                    overflow = true;
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(kPollPeriodMs));
    }
}

void UsbDiag::handleLine(DiagScratch& scratch, const char* rawLine)
{
    while (*rawLine == ' ' || *rawLine == '\t') {
        ++rawLine;
    }
    if (std::strncmp(rawLine, "SC_CMD", 6) != 0) {
        return;
    }

    const char* p = rawLine + 6;
    while (*p == ' ' || *p == '\t') {
        ++p;
    }

    char verb[48] = {};
    size_t vi     = 0;
    while (*p != '\0' && *p != ' ' && *p != '\t' && vi + 1 < sizeof(verb)) {
        verb[vi++] = *p++;
    }
    verb[vi] = '\0';

    if (verb[0] == '\0') {
        sendResponse(&scratch, "{\"cmd\":\"\",\"ok\":false,\"err\":\"missing_verb\"}");
        return;
    }

    mclog::tagInfo(kTag, "rx SC_CMD {}", verb);

    if (std::strcmp(verb, "PING") == 0) {
        handlePing(scratch);
    } else if (std::strcmp(verb, "STATUS") == 0) {
        handleStatus(scratch);
    } else if (std::strcmp(verb, "TEST_AVATAR") == 0) {
        handleTestAvatar(scratch);
    } else if (std::strcmp(verb, "TEST_CAMERA") == 0) {
        handleTestCamera(scratch);
    } else if (std::strcmp(verb, "SNAP_CAM") == 0) {
        handleSnapCam(scratch, p);
    } else if (std::strcmp(verb, "TEST_SERVOS_AND_TRACKER") == 0) {
        handleTestServosAndTracker(scratch);
    } else if (std::strcmp(verb, "TEST_NVS") == 0) {
        handleTestNvs(scratch);
    } else if (std::strcmp(verb, "NET_STATUS") == 0) {
        handleNetStatus(scratch);
    } else if (std::strcmp(verb, "SET_HUB") == 0) {
        handleSetHub(scratch, p);
    } else if (std::strcmp(verb, "SET_WIFI") == 0) {
        handleSetWifi(scratch, p);
    } else if (std::strcmp(verb, "WIFI_BSSID") == 0) {
        handleWifiBssid(scratch, p);
    } else if (std::strcmp(verb, "CHAT_TOGGLE") == 0) {
        handleChatToggle(scratch);
    } else if (std::strcmp(verb, "REBOOT") == 0) {
        handleReboot(scratch);
    } else {
        size_t pos = 0;
        appendRaw(scratch.resp, DiagScratch::kRespCap, pos, "{\"cmd\":\"");
        appendJsonEscaped(scratch.resp, DiagScratch::kRespCap, pos, verb);
        appendRaw(scratch.resp, DiagScratch::kRespCap, pos, "\",\"ok\":false,\"err\":\"unknown_cmd\"}");
        sendResponse(&scratch, scratch.resp);
    }
}

void UsbDiag::handlePing(DiagScratch& scratch)
{
    const esp_app_desc_t* desc = esp_app_get_description();
    const char* ver            = (desc && desc->version[0] != '\0') ? desc->version : "unknown";
    const uint32_t uptime_ms   = GetHAL().millis();

    char hdr[96];
    std::snprintf(hdr, sizeof(hdr), "{\"cmd\":\"PING\",\"ok\":true,\"uptime_ms\":%lu,\"ver\":\"",
                  static_cast<unsigned long>(uptime_ms));
    size_t pos = 0;
    appendRaw(scratch.resp, DiagScratch::kRespCap, pos, hdr);
    appendJsonEscaped(scratch.resp, DiagScratch::kRespCap, pos, ver);
    appendRaw(scratch.resp, DiagScratch::kRespCap, pos, "\"}");
    sendResponse(&scratch, scratch.resp);
}

void UsbDiag::handleStatus(DiagScratch& scratch)
{
    auto tel = tracking::FaceTracker::getInstance().getTelemetry();

    bool has_avatar        = false;
    bool is_studio         = false;
    const char* style_str  = "NONE";
    const char* emo_str    = "NONE";
    bool avatar_track_on   = false;
    bool has_motion        = false;
    float yaw_deg          = 0.0f;
    float pitch_deg        = 0.0f;
    int yaw_raw            = -1;
    int pitch_raw          = -1;
    uint32_t render_us     = 0;

    {
        LvglLockGuard lock(2000);
        if (!lock.isLocked()) {
            sendResponse(&scratch, "{\"cmd\":\"STATUS\",\"ok\":false,\"err\":\"lvgl_lock_timeout\"}");
            return;
        }
        has_avatar = GetStackChan().hasAvatar();
        if (has_avatar) {
            auto& av  = GetStackChan().avatar();
            is_studio = av.isStudioAvatar();
            if (is_studio) {
                auto* st        = static_cast<avatar::StudioAvatar*>(&av);
                style_str       = avatar::StudioAvatar::styleName(st->getStyle());
                emo_str         = avatar::StudioAvatar::emotionHudLabel(st->getEmotion());
                avatar_track_on = st->isTrackingEnabled();
                render_us       = st->getLastRenderUs();
            }
        }
    }
    readServoSnapshot(has_motion, yaw_deg, pitch_deg, yaw_raw, pitch_raw);

    const size_t dma_free      = heap_caps_get_free_size(MALLOC_CAP_DMA);
    const size_t sram_free     = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    const size_t psram_free    = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    const size_t min_sram_free = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
    const size_t min_dma_free  = heap_caps_get_minimum_free_size(MALLOC_CAP_DMA);
    const uint32_t stack_hwm   = static_cast<uint32_t>(uxTaskGetStackHighWaterMark(nullptr) * sizeof(StackType_t));

    std::snprintf(
        scratch.resp, DiagScratch::kRespCap,
        "{\"cmd\":\"STATUS\",\"ok\":true,\"uptime_ms\":%lu,\"has_avatar\":%s,\"is_studio\":%s,\"style\":\"%s\","
        "\"emotion\":\"%s\",\"avatar_track\":%s,\"tracker_started\":%s,\"tracker_on\":%s,\"inv_x\":%s,\"inv_y\":%s,"
        "\"has_face\":%s,\"msr_cnt\":%u,\"msr_max\":%.2f,\"mnp_cnt\":%u,\"mnp_max\":%.2f,"
        "\"track_phase\":%u,"
        "\"frames\":%lu,\"loop_50hz\":%.2f,\"cam_fps\":%.2f,\"infer_ms\":%.2f,\"render_us\":%lu,"
        "\"has_motion\":%s,\"yaw_deg\":%.1f,\"pitch_deg\":%.1f,\"yaw_raw\":%d,\"pitch_raw\":%d,"
        "\"dma_free\":%lu,\"sram_free\":%lu,\"psram_free\":%lu,\"min_sram_free\":%lu,\"min_dma_free\":%lu,"
        "\"stack_hwm\":%lu}",
        static_cast<unsigned long>(GetHAL().millis()), has_avatar ? "true" : "false", is_studio ? "true" : "false",
        style_str, emo_str, avatar_track_on ? "true" : "false", tel.started ? "true" : "false",
        tel.enabled ? "true" : "false", tel.invert_x ? "true" : "false", tel.invert_y ? "true" : "false",
        tel.has_face ? "true" : "false", static_cast<unsigned>(tel.msr_cnt), tel.msr_max,
        static_cast<unsigned>(tel.mnp_cnt), tel.mnp_max, static_cast<unsigned>(tel.track_phase),
        static_cast<unsigned long>(tel.frames_captured),
        tel.loop_50hz_hz, tel.fps,
        tel.infer_ms, static_cast<unsigned long>(render_us), has_motion ? "true" : "false", yaw_deg, pitch_deg,
        yaw_raw, pitch_raw, static_cast<unsigned long>(dma_free), static_cast<unsigned long>(sram_free),
        static_cast<unsigned long>(psram_free), static_cast<unsigned long>(min_sram_free),
        static_cast<unsigned long>(min_dma_free), static_cast<unsigned long>(stack_hwm));
    sendResponse(&scratch, scratch.resp);
}

void UsbDiag::handleTestAvatar(DiagScratch& scratch)
{
    bool attached                        = false;
    bool is_studio                       = false;
    lv_obj_t* scratch_screen             = nullptr;
    std::unique_ptr<avatar::StudioAvatar> temp_studio;
    DiagRenderPauseGuard render_pause_guard;

    {
        LvglLockGuard lock;
        attached  = GetStackChan().hasAvatar();
        is_studio = attached && GetStackChan().avatar().isStudioAvatar();
        if (is_studio) {
            auto* live_studio = static_cast<avatar::StudioAvatar*>(&GetStackChan().avatar());
            live_studio->setDiagRenderPause(true);
            render_pause_guard.avatar = live_studio;
        }
        scratch_screen = lv_obj_create(nullptr);
        if (scratch_screen) {
            temp_studio = std::make_unique<avatar::StudioAvatar>();
            temp_studio->init(scratch_screen);
            temp_studio->setTrackingEnabled(true, false, false, false);
        }
    }

    if (!scratch_screen || !temp_studio) {
        {
            LvglLockGuard lock;
            temp_studio.reset();
            if (scratch_screen) {
                lv_obj_del(scratch_screen);
                scratch_screen = nullptr;
            }
        }
        sendResponse(&scratch, "{\"cmd\":\"TEST_AVATAR\",\"ok\":false,\"err\":\"scratch_avatar_alloc_failed\"}");
        return;
    }

    uint32_t hashes[36]     = {};
    int unique_hashes       = 0;
    uint32_t nonbg_min      = 0xFFFFFFFFu;
    uint32_t nonbg_max      = 0u;
    uint16_t min_rgb565     = 0xFFFFu;
    uint16_t max_rgb565     = 0x0000u;
    uint64_t render_sum_us  = 0;
    uint64_t prof_bg_sum    = 0;
    uint64_t prof_cheek_sum = 0;
    uint64_t prof_eye_sum   = 0;
    uint64_t prof_mouth_sum = 0;
    uint64_t prof_ov_sum    = 0;
    uint64_t prof_mem_sum   = 0;
    uint64_t prof_wait_sum  = 0;
    int32_t last_mcp_err    = 0;
    uint8_t last_dma_used   = 0;
    uint32_t render_max_us  = 0;
    int combos_run          = 0;

    for (int s = 0; s < 3; ++s) {
        for (int e = 0; e < 12; ++e) {
            uint32_t h      = 0;
            uint32_t nonbg  = 0;
            uint16_t lo565  = 0;
            uint16_t hi565  = 0;
            uint32_t ren_us = 0;
            avatar::StudioRenderProfile prof{};

            {
                LvglLockGuard lock;
                temp_studio->setStyle(kAllStyles[s], false, false);
                temp_studio->setEmotion(kAllEmotions[e], false);
                temp_studio->stepAndRenderForDiag(0.40f, 0.02f, true);
                ren_us = temp_studio->getLastRenderUs();
                prof   = temp_studio->getLastRenderProfile();
                temp_studio->computeFrameStats(h, nonbg, lo565, hi565);
            }
            prof_bg_sum += prof.bg_us;
            prof_cheek_sum += prof.cheek_us;
            prof_eye_sum += prof.eye_us;
            prof_mouth_sum += prof.mouth_us;
            prof_ov_sum += prof.overlay_us;
            prof_mem_sum += prof.memcpy_us;
            prof_wait_sum += prof.wait_us;
            last_mcp_err  = prof.mcp_err;
            last_dma_used = prof.dma_used;

            bool seen = false;
            for (int u = 0; u < unique_hashes; ++u) {
                if (hashes[u] == h) {
                    seen = true;
                    break;
                }
            }
            if (!seen && unique_hashes < 36) {
                hashes[unique_hashes++] = h;
            }
            if (nonbg < nonbg_min) nonbg_min = nonbg;
            if (nonbg > nonbg_max) nonbg_max = nonbg;
            if (lo565 < min_rgb565) min_rgb565 = lo565;
            if (hi565 > max_rgb565) max_rgb565 = hi565;
            render_sum_us += ren_us;
            if (ren_us > render_max_us) render_max_us = ren_us;
            ++combos_run;

            // Yield after every software render so Core 1 IDLE1 feeds task_wdt reliably.
            vTaskDelay(pdMS_TO_TICKS(15));
        }
    }

    // Gaze extremes (-1,-1) vs (1,1) on isolated scratch instance
    float gx_tl = 0.0f, gy_tl = 0.0f, tgx = 0.0f, tgy = 0.0f;
    float gx_br = 0.0f, gy_br = 0.0f;
    uint32_t h_tl = 0, h_br = 0, nb_tmp = 0;
    uint16_t lo_tmp = 0, hi_tmp = 0;

    {
        LvglLockGuard lock;
        temp_studio->setStyle(avatar::StudioStyle::Cyber, false, false);
        temp_studio->setEmotion(avatar::Emotion::Neutral, false);
        temp_studio->setGazeTarget(-1.0f, -1.0f, true);
        temp_studio->stepAndRenderForDiag(0.24f, 0.02f, true);
        temp_studio->getGazeState(gx_tl, gy_tl, tgx, tgy);
        temp_studio->computeFrameStats(h_tl, nb_tmp, lo_tmp, hi_tmp);
    }
    vTaskDelay(pdMS_TO_TICKS(10));
    {
        LvglLockGuard lock;
        temp_studio->setGazeTarget(1.0f, 1.0f, true);
        temp_studio->stepAndRenderForDiag(0.24f, 0.02f, true);
        temp_studio->getGazeState(gx_br, gy_br, tgx, tgy);
        temp_studio->computeFrameStats(h_br, nb_tmp, lo_tmp, hi_tmp);
    }
    vTaskDelay(pdMS_TO_TICKS(10));

    // Mouth open verification on isolated scratch instance
    uint32_t h_m0 = 0, h_m1 = 0;
    float mouth_peak = 0.0f;
    {
        LvglLockGuard lock;
        temp_studio->setGazeTarget(0.0f, 0.0f, false);
        temp_studio->setMouthOpen(0.0f);
        temp_studio->stepAndRenderForDiag(0.24f, 0.02f, false);
        temp_studio->computeFrameStats(h_m0, nb_tmp, lo_tmp, hi_tmp);
    }
    vTaskDelay(pdMS_TO_TICKS(10));
    {
        LvglLockGuard lock;
        temp_studio->setMouthOpen(0.9f);
        temp_studio->stepAndRenderForDiag(0.24f, 0.02f, false);
        mouth_peak = temp_studio->getMouthOpenValue();
        temp_studio->computeFrameStats(h_m1, nb_tmp, lo_tmp, hi_tmp);
    }

    // Tear down isolated scratch avatar and screen inside LVGL lock
    {
        LvglLockGuard lock;
        temp_studio.reset();
        if (scratch_screen) {
            lv_obj_del(scratch_screen);
            scratch_screen = nullptr;
        }
    }

    const uint32_t render_avg_us = (combos_run > 0) ? static_cast<uint32_t>(render_sum_us / combos_run) : 0u;
    const float gaze_dx          = std::fabsf(gx_br - gx_tl);
    const float gaze_dy          = std::fabsf(gy_br - gy_tl);
    const bool gaze_ok           = (gx_br > gx_tl + 0.05f) && (gy_br > gy_tl + 0.05f) && (h_tl != h_br);
    const bool mouth_changed     = (h_m1 != h_m0) && (mouth_peak >= 0.30f);
    const bool ok = (combos_run == 36) && (unique_hashes >= 30) && (nonbg_min > 500u) && (max_rgb565 > min_rgb565) &&
                    gaze_ok && mouth_changed;

    if (combos_run > 0) {
        mclog::tagInfo(kTag,
                       "avatar_prof avg_us bg={} cheek={} eye={} mouth={} ov={} memcpy={} wait={} dma={} mcp_err={}",
                       static_cast<unsigned long>(prof_bg_sum / combos_run),
                       static_cast<unsigned long>(prof_cheek_sum / combos_run),
                       static_cast<unsigned long>(prof_eye_sum / combos_run),
                       static_cast<unsigned long>(prof_mouth_sum / combos_run),
                       static_cast<unsigned long>(prof_ov_sum / combos_run),
                       static_cast<unsigned long>(prof_mem_sum / combos_run),
                       static_cast<unsigned long>(prof_wait_sum / combos_run), static_cast<unsigned>(last_dma_used),
                       static_cast<long>(last_mcp_err));
    }

    std::snprintf(scratch.resp, DiagScratch::kRespCap,
                  "{\"cmd\":\"TEST_AVATAR\",\"ok\":%s,\"attached\":%s,\"is_studio\":%s,\"isolated\":true,"
                  "\"combos\":%d,\"unique_hashes\":%d,\"nonbg_min\":%lu,\"nonbg_max\":%lu,\"min_rgb565\":%u,"
                  "\"max_rgb565\":%u,\"render_avg_us\":%lu,\"render_max_us\":%lu,\"gaze_delta_x\":%.3f,"
                  "\"gaze_delta_y\":%.3f,\"mouth_open_peak\":%.3f,\"mouth_hash_changed\":%s}",
                  ok ? "true" : "false", attached ? "true" : "false", is_studio ? "true" : "false", combos_run,
                  unique_hashes, static_cast<unsigned long>(nonbg_min), static_cast<unsigned long>(nonbg_max),
                  static_cast<unsigned>(min_rgb565), static_cast<unsigned>(max_rgb565),
                  static_cast<unsigned long>(render_avg_us), static_cast<unsigned long>(render_max_us), gaze_dx,
                  gaze_dy, mouth_peak, mouth_changed ? "true" : "false");
    sendResponse(&scratch, scratch.resp);
}

void UsbDiag::handleTestCamera(DiagScratch& scratch)
{
    auto& tracker          = tracking::FaceTracker::getInstance();
    auto t0                = tracker.getTelemetry();
    const uint32_t f_start = t0.frames_captured;

    bool live              = false;
    uint32_t frames_delta  = 0;

    if (t0.started && t0.enabled) {
        live = true;
        // Allow up to ~3.6s (30 * 120ms) for 3 frames even under concurrent FaceTrack+AFE load (~2 fps).
        for (int i = 0; i < 30; ++i) {
            vTaskDelay(pdMS_TO_TICKS(120));
            t0           = tracker.getTelemetry();
            frames_delta = (t0.frames_captured >= f_start) ? (t0.frames_captured - f_start) : 0u;
            if (frames_delta >= 3u && t0.fps > 1.0f && t0.cam_w > 0 && t0.cam_h > 0) {
                break;
            }
        }
    } else {
        tracker.probeCamera(t0);
        frames_delta = t0.frames_captured;
    }

    const bool has_dims  = (t0.cam_w > 0 && t0.cam_h > 0 && t0.frames_captured > 0);
    const bool not_stuck = !(t0.luma_min == t0.luma_max && t0.luma_std < 0.01f);
    const bool rate_ok   = live ? (frames_delta >= 3u && t0.fps > 1.0f) : true;
    const bool ok        = has_dims && not_stuck && rate_ok;

    std::snprintf(scratch.resp, DiagScratch::kRespCap,
                  "{\"cmd\":\"TEST_CAMERA\",\"ok\":%s,\"live\":%s,\"w\":%d,\"h\":%d,\"fmt\":\"0x%08lx\","
                  "\"frames\":%lu,\"frames_delta\":%lu,\"fps\":%.2f,\"infer_ms\":%.2f,"
                  "\"luma_min\":%u,\"luma_max\":%u,\"luma_mean\":%.2f,\"luma_std\":%.2f}",
                  ok ? "true" : "false", live ? "true" : "false", t0.cam_w, t0.cam_h,
                  static_cast<unsigned long>(t0.cam_fmt), static_cast<unsigned long>(t0.frames_captured),
                  static_cast<unsigned long>(frames_delta), t0.fps, t0.infer_ms, static_cast<unsigned>(t0.luma_min),
                  static_cast<unsigned>(t0.luma_max), t0.luma_mean, t0.luma_std);
    sendResponse(&scratch, scratch.resp);
}

void UsbDiag::handleSnapCam(DiagScratch& scratch, const char* args)
{
    int jpeg_quality = 65;
    if (args) {
        while (*args == ' ' || *args == '\t') {
            ++args;
        }
        if (*args != '\0') {
            char* endptr      = nullptr;
            const long parsed = std::strtol(args, &endptr, 10);
            if (endptr != args) {
                jpeg_quality = std::clamp(static_cast<int>(parsed), 25, 85);
            }
        }
    }

    auto* camera = hal_bridge::board_get_camera();
    if (!camera) {
        sendResponse(&scratch, "{\"cmd\":\"SNAP_CAM\",\"ok\":false,\"err\":\"no_camera\"}");
        return;
    }

    uint8_t* raw_copy = nullptr;
    size_t raw_cap    = 0;
    size_t raw_len    = 0;
    int w             = 0;
    int h             = 0;
    int fmt           = 0;
    bool captured       = false;
    bool invalid_frame  = false;

    for (int attempt = 0; attempt < 15 && !captured; ++attempt) {
        {
            auto frame_lock = camera->TryLockFrame();
            if (frame_lock.owns_lock() && camera->StreamCaptures()) {
                const size_t fsize    = camera->GetFrameSize();
                const uint8_t* fdata  = camera->GetFrameData();
                const int fw          = camera->GetFrameWidth();
                const int fh          = camera->GetFrameHeight();
                const int ffmt        = camera->GetFrameFormat();
                const size_t min_len  = minExpectedFrameBytes(fw, fh, static_cast<uint32_t>(ffmt));
                if (!fdata || min_len == 0 || fsize < min_len) {
                    invalid_frame = true;
                } else {
                    invalid_frame = false;
                    if (!raw_copy || raw_cap < fsize) {
                        if (raw_copy) {
                            heap_caps_free(raw_copy);
                            raw_copy = nullptr;
                        }
                        raw_copy = static_cast<uint8_t*>(
                            heap_caps_malloc(fsize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
                        raw_cap = raw_copy ? fsize : 0;
                    }
                    if (raw_copy) {
                        std::memcpy(raw_copy, fdata, fsize);
                        raw_len  = fsize;
                        w        = fw;
                        h        = fh;
                        fmt      = ffmt;
                        captured = true;
                    }
                }
            }
        }
        if (!captured) {
            vTaskDelay(pdMS_TO_TICKS(15));
        }
    }

    if (!captured || !raw_copy) {
        if (raw_copy) {
            heap_caps_free(raw_copy);
        }
        sendResponse(&scratch, invalid_frame ? "{\"cmd\":\"SNAP_CAM\",\"ok\":false,\"err\":\"invalid_or_short_frame\"}"
                                             : "{\"cmd\":\"SNAP_CAM\",\"ok\":false,\"err\":\"capture_timeout\"}");
        return;
    }

    uint8_t* jpg   = nullptr;
    size_t jpg_len = 0;
    const bool jpg_ok = image_to_jpeg(raw_copy, raw_len, static_cast<uint16_t>(w), static_cast<uint16_t>(h),
                                      static_cast<v4l2_pix_fmt_t>(fmt), static_cast<uint8_t>(jpeg_quality),
                                      &jpg, &jpg_len);
    heap_caps_free(raw_copy);
    raw_copy = nullptr;

    if (!jpg_ok || !jpg || jpg_len == 0) {
        if (jpg) {
            std::free(jpg);
        }
        sendResponse(&scratch, "{\"cmd\":\"SNAP_CAM\",\"ok\":false,\"err\":\"jpeg_encode_failed\"}");
        return;
    }

    static constexpr size_t kRawChunkBytes = 300;  // 300 raw bytes -> 400 Base64 chars (fits kTxCap=896 cleanly)
    const size_t total_chunks = (jpg_len + kRawChunkBytes - 1) / kRawChunkBytes;
    size_t b64_total          = 0;

    for (size_t idx = 0; idx < total_chunks; ++idx) {
        const size_t offset   = idx * kRawChunkBytes;
        const size_t raw_span = std::min(kRawChunkBytes, jpg_len - offset);
        const size_t hdr_len  = static_cast<size_t>(std::snprintf(
            scratch.resp, DiagScratch::kRespCap, "\nSC_CAM_B64 %lu/%lu ",
            static_cast<unsigned long>(idx + 1), static_cast<unsigned long>(total_chunks)));
        const size_t enc_len =
            encodeBase64(jpg + offset, raw_span, scratch.resp + hdr_len, DiagScratch::kRespCap - hdr_len - 2);
        if (enc_len == 0) {
            std::free(jpg);
            sendResponse(&scratch, "{\"cmd\":\"SNAP_CAM\",\"ok\":false,\"err\":\"b64_overflow\"}");
            return;
        }
        scratch.resp[hdr_len + enc_len]     = '\n';
        scratch.resp[hdr_len + enc_len + 1] = '\0';
        b64_total += enc_len;

        {
            std::lock_guard<std::mutex> lock(s_tx_mutex);
            std::fwrite(scratch.resp, 1, hdr_len + enc_len + 1, stdout);
            std::fflush(stdout);
        }
        if ((idx % 3) == 2 || idx + 1 == total_chunks) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }

    std::free(jpg);
    jpg = nullptr;

    const auto tel = tracking::FaceTracker::getInstance().getTelemetry();

    char msr_json[48] = "[]";
    if (tel.has_msr_box) {
        std::snprintf(msr_json, sizeof(msr_json), "[%d,%d,%d,%d]", static_cast<int>(tel.msr_box[0]),
                      static_cast<int>(tel.msr_box[1]), static_cast<int>(tel.msr_box[2]),
                      static_cast<int>(tel.msr_box[3]));
    }

    char box_json[48] = "[]";
    if (tel.has_face_box) {
        std::snprintf(box_json, sizeof(box_json), "[%d,%d,%d,%d]", static_cast<int>(tel.face_box[0]),
                      static_cast<int>(tel.face_box[1]), static_cast<int>(tel.face_box[2]),
                      static_cast<int>(tel.face_box[3]));
    }

    char kps_json[96] = "[]";
    if (tel.has_kps) {
        std::snprintf(kps_json, sizeof(kps_json), "[%d,%d,%d,%d,%d,%d,%d,%d,%d,%d]",
                      static_cast<int>(tel.face_kps[0]), static_cast<int>(tel.face_kps[1]),
                      static_cast<int>(tel.face_kps[2]), static_cast<int>(tel.face_kps[3]),
                      static_cast<int>(tel.face_kps[4]), static_cast<int>(tel.face_kps[5]),
                      static_cast<int>(tel.face_kps[6]), static_cast<int>(tel.face_kps[7]),
                      static_cast<int>(tel.face_kps[8]), static_cast<int>(tel.face_kps[9]));
    }

    const int written = std::snprintf(
        scratch.resp, DiagScratch::kRespCap,
        "{\"cmd\":\"SNAP_CAM\",\"ok\":true,\"w\":%d,\"h\":%d,\"fmt\":\"0x%08lx\","
        "\"jpeg_bytes\":%lu,\"b64_len\":%lu,\"chunks\":%lu,\"msr_cnt\":%u,\"msr_max\":%.3f,"
        "\"mnp_cnt\":%u,\"mnp_max\":%.3f,\"fps\":%.2f,\"infer_ms\":%.2f,"
        "\"phase\":%u,\"has_face\":%s,\"luma\":%.1f,\"msr_box\":%s,\"box\":%s,\"kps\":%s,"
        "\"err\":[%.4f,%.4f],\"filt\":[%.4f,%.4f],\"gaze\":[%.3f,%.3f],\"pose\":[%.1f,%.1f]}",
        w, h, static_cast<unsigned long>(static_cast<uint32_t>(fmt)),
        static_cast<unsigned long>(jpg_len), static_cast<unsigned long>(b64_total),
        static_cast<unsigned long>(total_chunks), static_cast<unsigned>(tel.msr_cnt), tel.msr_max,
        static_cast<unsigned>(tel.mnp_cnt), tel.mnp_max, tel.fps, tel.infer_ms,
        static_cast<unsigned>(tel.track_phase), tel.has_face ? "true" : "false", tel.luma_mean,
        msr_json, box_json, kps_json, tel.raw_x, tel.raw_y, tel.filt_x, tel.filt_y,
        tel.gaze_x, tel.gaze_y, tel.cur_yaw_deg, tel.cur_pitch_deg);
    if (written <= 0 || static_cast<size_t>(written) >= DiagScratch::kRespCap) {
        sendResponse(&scratch, "{\"cmd\":\"SNAP_CAM\",\"ok\":false,\"err\":\"resp_overflow\"}");
        return;
    }
    sendResponse(&scratch, scratch.resp);
}

void UsbDiag::handleTestServosAndTracker(DiagScratch& scratch)
{
    if (!GetStackChan().hasMotion()) {
        sendResponse(&scratch, "{\"cmd\":\"TEST_SERVOS_AND_TRACKER\",\"ok\":false,\"err\":\"no_motion\"}");
        return;
    }

    auto& tracker           = tracking::FaceTracker::getInstance();
    const bool orig_enabled = tracker.isEnabled();
    const bool orig_inv_x   = tracker.getInvertX();
    const bool orig_inv_y   = tracker.getInvertY();

    bool orig_avatar_track = true;
    bool orig_yaw_sync     = true;
    bool orig_pitch_sync   = true;
    bool orig_yaw_rel      = true;
    bool orig_pitch_rel    = true;
    avatar::StudioAvatar* studio_av = nullptr;
    {
        LvglLockGuard lock;
        if (GetStackChan().hasAvatar() && GetStackChan().avatar().isStudioAvatar()) {
            studio_av         = static_cast<avatar::StudioAvatar*>(&GetStackChan().avatar());
            orig_avatar_track = studio_av->isTrackingEnabled();
            studio_av->setDiagRenderPause(true);
        }
    }
    {
        auto& motion     = GetStackChan().motion();
        auto motion_lock = motion.scopedLock();
        orig_yaw_sync    = motion.yawServo().isAutoAngleSyncEnabled();
        orig_pitch_sync  = motion.pitchServo().isAutoAngleSyncEnabled();
        orig_yaw_rel     = motion.yawServo().isAutoTorqueReleaseEnabled();
        orig_pitch_rel   = motion.pitchServo().isAutoTorqueReleaseEnabled();
    }

    DiagRenderPauseGuard render_pause_guard{studio_av};

    // Wait briefly for any in-flight render/50Hz tick to settle, then detect live 50 Hz loop
    vTaskDelay(pdMS_TO_TICKS(30));
    const auto u0 = tracker.getTelemetry();
    vTaskDelay(pdMS_TO_TICKS(120));
    const auto u1            = tracker.getTelemetry();
    const bool external_50hz = (u1.update_count > u0.update_count + 2);

    auto advance_ms = [&](uint32_t ms) {
        if (external_50hz) {
            vTaskDelay(pdMS_TO_TICKS(ms));
            return;
        }
        const uint32_t steps = std::max<uint32_t>(1, (ms + 19) / 20);
        for (uint32_t i = 0; i < steps; ++i) {
            vTaskDelay(pdMS_TO_TICKS(20));
            tracker.update50Hz(GetStackChan(), true);
            GetStackChan().updateMotion();
        }
    };

    // Normalize invert axes for predictable test geometry, then restore at end
    tracker.setInvert(false, true, false);
    tracker.setEnabled(true, false);
    tracker.setSyntheticFace(true, false, 0.0f, 0.0f);
    tracker.pauseServoControlForMs(750);

    {
        LvglLockGuard lock;
        if (GetStackChan().hasAvatar() && GetStackChan().avatar().isStudioAvatar()) {
            static_cast<avatar::StudioAvatar*>(&GetStackChan().avatar())->setTrackingEnabled(true, false, false, false);
        }
    }
    {
        auto& motion     = GetStackChan().motion();
        auto motion_lock = motion.scopedLock();
        motion.setAutoAngleSyncEnabled(true);
        motion.setAutoTorqueReleaseEnabled(false);
        motion.yawServo().moveWithSpringParams(0, 90.0f, 19.0f);
        motion.pitchServo().moveWithSpringParams(180, 90.0f, 19.0f);
    }
    advance_ms(750);
    tracker.pauseServoControlForMs(0);

    bool hm = false;
    float yaw0 = 0.0f, pitch0 = 0.0f;
    int yr0 = -1, pr0 = -1;
    readServoSnapshot(hm, yaw0, pitch0, yr0, pr0);

    // 1. Center deadzone (|err| < 0.018): servo holds steady, gaze tracks softly
    tracker.setSyntheticFace(true, true, 0.008f, -0.008f);
    advance_ms(300);
    float yaw_c = 0.0f, pitch_c = 0.0f;
    int yr_c = -1, pr_c = -1;
    readServoSnapshot(hm, yaw_c, pitch_c, yr_c, pr_c);

    // 2. Left target (errX = -0.32 -> yaw moves negative)
    tracker.setSyntheticFace(true, true, -0.32f, 0.0f);
    advance_ms(450);
    float yaw_l = 0.0f, pitch_l = 0.0f;
    int yr_l = -1, pr_l = -1;
    readServoSnapshot(hm, yaw_l, pitch_l, yr_l, pr_l);
    const float gx_l = tracker.getTelemetry().gaze_x;

    // 3. Right target (errX = +0.32 -> yaw moves positive across center)
    tracker.setSyntheticFace(true, true, 0.32f, 0.0f);
    advance_ms(750);
    float yaw_r = 0.0f, pitch_r = 0.0f;
    int yr_r = -1, pr_r = -1;
    readServoSnapshot(hm, yaw_r, pitch_r, yr_r, pr_r);
    const float gx_r = tracker.getTelemetry().gaze_x;

    // 4. Up target (errY = -0.30, inv_y=true -> pitch moves higher)
    tracker.setSyntheticFace(true, true, 0.0f, -0.30f);
    advance_ms(500);
    float yaw_u = 0.0f, pitch_u = 0.0f;
    int yr_u = -1, pr_u = -1;
    readServoSnapshot(hm, yaw_u, pitch_u, yr_u, pr_u);

    // 5. Down target (errY = +0.30, inv_y=true -> pitch swings back below neutral)
    tracker.setSyntheticFace(true, true, 0.0f, 0.30f);
    advance_ms(850);
    float yaw_d = 0.0f, pitch_d = 0.0f;
    int yr_d = -1, pr_d = -1;
    readServoSnapshot(hm, yaw_d, pitch_d, yr_d, pr_d);

    // 6. Lost coast: accelerate yaw right with fresh face timestamp, then lose face -> coast -> hold
    tracker.setSyntheticFace(true, true, 0.30f, 0.0f);
    advance_ms(120);
    tracker.setSyntheticFace(true, true, 0.30f, 0.0f);
    advance_ms(100);
    tracker.setSyntheticFace(true, true, 0.30f, 0.0f);  // anchor last_seen_us at coast start
    tracker.setSyntheticFace(true, false, 0.0f, 0.0f);

    advance_ms(680);  // t_since_seen = 680ms (just entering 650..1150ms coast window)
    float yaw_coast0 = 0.0f, pitch_tmp = 0.0f;
    int yr_tmp = -1, pr_tmp = -1;
    readServoSnapshot(hm, yaw_coast0, pitch_tmp, yr_tmp, pr_tmp);

    advance_ms(370);  // t_since_seen = 1050ms (within 650..1150ms coast window)
    float yaw_coast1 = 0.0f;
    readServoSnapshot(hm, yaw_coast1, pitch_tmp, yr_tmp, pr_tmp);

    advance_ms(220);  // t_since_seen = 1270ms (coast complete, settled into hold)
    float yaw_hold0 = 0.0f;
    readServoSnapshot(hm, yaw_hold0, pitch_tmp, yr_tmp, pr_tmp);

    advance_ms(300);  // t_since_seen = 1570ms (inside 1150..5000ms calm hold window)
    float yaw_hold = 0.0f;
    readServoSnapshot(hm, yaw_hold, pitch_tmp, yr_tmp, pr_tmp);

    // Cleanly restore neutral (0, 360 when enabled else 180) and prior tracker / servo / invert / avatar settings
    tracker.setSyntheticFace(false, false, 0.0f, 0.0f);
    tracker.pauseServoControlForMs(850);
    const int restore_pitch_tenths = orig_enabled ? 360 : 180;
    {
        auto& motion     = GetStackChan().motion();
        auto motion_lock = motion.scopedLock();
        motion.yawServo().moveWithSpringParams(0, 70.0f, 16.7f);
        motion.pitchServo().moveWithSpringParams(restore_pitch_tenths, 70.0f, 16.7f);
    }
    advance_ms(850);
    tracker.setInvert(orig_inv_x, orig_inv_y, false);
    tracker.setEnabled(orig_enabled, false);
    tracker.pauseServoControlForMs(0);

    float final_yaw = 0.0f, final_pitch = 0.0f;
    int final_yr = -1, final_pr = -1;
    if (!external_50hz) {
        tracker.update50Hz(GetStackChan(), false);
    } else {
        vTaskDelay(pdMS_TO_TICKS(30));
    }
    {
        auto& motion     = GetStackChan().motion();
        auto motion_lock = motion.scopedLock();
        motion.yawServo().setAutoAngleSyncEnabled(orig_yaw_sync);
        motion.pitchServo().setAutoAngleSyncEnabled(orig_pitch_sync);
        motion.yawServo().setAutoTorqueReleaseEnabled(orig_yaw_rel);
        motion.pitchServo().setAutoTorqueReleaseEnabled(orig_pitch_rel);
    }
    {
        LvglLockGuard lock;
        if (GetStackChan().hasAvatar() && GetStackChan().avatar().isStudioAvatar()) {
            static_cast<avatar::StudioAvatar*>(&GetStackChan().avatar())
                ->setTrackingEnabled(orig_avatar_track, false, false, false);
        }
    }
    readServoSnapshot(hm, final_yaw, final_pitch, final_yr, final_pr);

    const float coast_delta = std::fabsf(yaw_coast1 - yaw_coast0);
    const float hold_drift  = std::fabsf(yaw_hold - yaw_hold0);
    const bool hw_valid     = (yr_l >= 0 && yr_r >= 0 && pr_u >= 0 && pr_d >= 0 && std::abs(yr_r - yr_l) >= 15 &&
                           std::abs(pr_u - pr_d) >= 8);
    const bool deadzone_ok  = (std::fabsf(yaw_c - yaw0) <= 3.5f) && (std::fabsf(pitch_c - pitch0) <= 3.5f);
    const bool yaw_dir_ok   = (yaw_r > yaw_l + 8.0f) && (gx_l > gx_r + 0.10f);
    const bool pit_dir_ok   = (pitch_u > pitch_d + 4.0f);
    const bool coast_ok     = (coast_delta >= 0.8f) && (hold_drift <= 1.5f);
    const float expect_pitch_deg = orig_enabled ? 36.0f : 18.0f;
    const bool restore_ok =
        (std::fabsf(final_yaw) <= 6.0f) && (std::fabsf(final_pitch - expect_pitch_deg) <= 6.0f);
    const bool ok           = hw_valid && deadzone_ok && yaw_dir_ok && pit_dir_ok && coast_ok && restore_ok;

    std::snprintf(
        scratch.resp, DiagScratch::kRespCap,
        "{\"cmd\":\"TEST_SERVOS_AND_TRACKER\",\"ok\":%s,\"ext_50hz\":%s,\"hw_valid\":%s,\"deadzone_ok\":%s,"
        "\"yaw_dir_ok\":%s,\"pitch_dir_ok\":%s,\"coast_ok\":%s,\"restore_ok\":%s,"
        "\"yaw_c\":%.1f,\"yaw_l\":%.1f,\"yaw_r\":%.1f,\"pitch_u\":%.1f,\"pitch_d\":%.1f,"
        "\"yaw_coast0\":%.1f,\"yaw_coast\":%.1f,\"yaw_hold\":%.1f,\"final_yaw\":%.1f,\"final_pitch\":%.1f,"
        "\"raw_yaw_l\":%d,\"raw_yaw_r\":%d,\"raw_pit_u\":%d,\"raw_pit_d\":%d,\"gx_l\":%.2f,\"gx_r\":%.2f}",
        ok ? "true" : "false", external_50hz ? "true" : "false", hw_valid ? "true" : "false",
        deadzone_ok ? "true" : "false", yaw_dir_ok ? "true" : "false", pit_dir_ok ? "true" : "false",
        coast_ok ? "true" : "false", restore_ok ? "true" : "false", yaw_c, yaw_l, yaw_r, pitch_u, pitch_d, yaw_coast0,
        yaw_coast1, yaw_hold, final_yaw, final_pitch, yr_l, yr_r, pr_u, pr_d, gx_l, gx_r);
    sendResponse(&scratch, scratch.resp);
}

void UsbDiag::handleTestNvs(DiagScratch& scratch)
{
    uint32_t seq_written  = 0;
    uint32_t seq_readback = 0;
    bool roundtrip_ok     = false;

    uint8_t style_u8 = 0xFF;
    uint8_t track_u8 = 0xFF;
    uint8_t inv_x_u8 = 0xFF;
    uint8_t inv_y_u8 = 0xFF;
    int32_t z1       = -1;
    int32_t z2       = -1;

    nvs_handle_t h     = 0;
    esp_err_t studio_err = nvs_open("studio", NVS_READWRITE, &h);
    if (studio_err == ESP_OK) {
        uint32_t cur = 0;
        nvs_get_u32(h, "diag_seq", &cur);
        seq_written  = cur + 1;
        esp_err_t e1 = nvs_set_u32(h, "diag_seq", seq_written);
        esp_err_t e2 = nvs_commit(h);
        nvs_close(h);

        if (e1 != ESP_OK) {
            studio_err = e1;
        } else if (e2 != ESP_OK) {
            studio_err = e2;
        } else {
            studio_err = nvs_open("studio", NVS_READONLY, &h);
            if (studio_err == ESP_OK) {
                esp_err_t er = nvs_get_u32(h, "diag_seq", &seq_readback);
                if (er == ESP_OK && seq_readback == seq_written) {
                    roundtrip_ok = true;
                } else if (er != ESP_OK) {
                    studio_err = er;
                }
                nvs_get_u8(h, "style", &style_u8);
                nvs_get_u8(h, "track", &track_u8);
                nvs_get_u8(h, "inv_x", &inv_x_u8);
                nvs_get_u8(h, "inv_y", &inv_y_u8);
                nvs_close(h);
            }
        }
    }

    const bool servo_nvs_open_ok = (nvs_open("servo", NVS_READONLY, &h) == ESP_OK);
    bool zero_pos_1_ok           = false;
    bool zero_pos_2_ok           = false;
    if (servo_nvs_open_ok) {
        zero_pos_1_ok = (nvs_get_i32(h, "zero_pos_1", &z1) == ESP_OK);
        zero_pos_2_ok = (nvs_get_i32(h, "zero_pos_2", &z2) == ESP_OK);
        nvs_close(h);
    }

    std::snprintf(
        scratch.resp, DiagScratch::kRespCap,
        "{\"cmd\":\"TEST_NVS\",\"ok\":%s,\"studio_err\":%d,\"diag_seq\":%lu,\"readback\":%lu,"
        "\"style\":%u,\"track\":%u,\"inv_x\":%u,\"inv_y\":%u,"
        "\"servo_nvs_open_ok\":%s,\"zero_pos_1_ok\":%s,\"zero_pos_2_ok\":%s,"
        "\"zero_pos_1\":%ld,\"zero_pos_2\":%ld}",
        roundtrip_ok ? "true" : "false", static_cast<int>(studio_err), static_cast<unsigned long>(seq_written),
        static_cast<unsigned long>(seq_readback), static_cast<unsigned>(style_u8), static_cast<unsigned>(track_u8),
        static_cast<unsigned>(inv_x_u8), static_cast<unsigned>(inv_y_u8), servo_nvs_open_ok ? "true" : "false",
        zero_pos_1_ok ? "true" : "false", zero_pos_2_ok ? "true" : "false", static_cast<long>(z1),
        static_cast<long>(z2));
    sendResponse(&scratch, scratch.resp);
}

void UsbDiag::handleNetStatus(DiagScratch& scratch)
{
    const auto& saved = SsidManager::GetInstance().GetSsidList();
    const size_t saved_count = saved.size();
    const char* primary_ssid = saved.empty() ? "" : saved.front().ssid.c_str();

    auto& wifi = WifiManager::GetInstance();
    const bool wifi_init      = wifi.IsInitialized();
    const bool wifi_connected = wifi_init && wifi.IsConnected();
    const std::string cur_ssid = wifi_connected ? wifi.GetSsid() : std::string{};
    const std::string cur_ip   = wifi_connected ? wifi.GetIpAddress() : std::string{};
    const int rssi             = wifi_connected ? wifi.GetRssi() : 0;
    const int channel          = wifi_connected ? wifi.GetChannel() : 0;

    char bssid_str[18] = {};
    if (wifi_connected) {
        wifi_ap_record_t ap_info = {};
        if (esp_wifi_sta_get_ap_info(&ap_info) == ESP_OK) {
            std::snprintf(bssid_str, sizeof(bssid_str), "%02x:%02x:%02x:%02x:%02x:%02x",
                          ap_info.bssid[0], ap_info.bssid[1], ap_info.bssid[2],
                          ap_info.bssid[3], ap_info.bssid[4], ap_info.bssid[5]);
        }
    }
    wifi_ps_type_t ps_type = WIFI_PS_NONE;
    if (wifi_init) {
        esp_wifi_get_ps(&ps_type);
    }

    std::string ota_url;
    std::string pin_bssid;
    {
        Settings wifi_settings("wifi", false);
        ota_url   = wifi_settings.GetString("ota_url");
        pin_bssid = wifi_settings.GetString("pin_bssid");
    }
    const bool has_custom_ota = !ota_url.empty();
#ifdef CONFIG_OTA_URL
    if (ota_url.empty()) {
        ota_url = CONFIG_OTA_URL;
    }
#endif

    std::string ws_url;
    {
        Settings ws_settings("websocket", false);
        ws_url = ws_settings.GetString("url");
    }

    const bool xiaozhi_mode  = hal_bridge::is_xiaozhi_mode();
    const bool xiaozhi_ready = hal_bridge::is_xiaozhi_ready();
    const int app_state      = static_cast<int>(Application::GetInstance().GetDeviceState());

    char buf[160];
    size_t pos = 0;
    std::snprintf(buf, sizeof(buf),
                  "{\"cmd\":\"NET_STATUS\",\"ok\":true,\"saved_ssids\":%lu,\"primary_ssid\":\"",
                  static_cast<unsigned long>(saved_count));
    appendRaw(scratch.resp, DiagScratch::kRespCap, pos, buf);
    appendJsonEscaped(scratch.resp, DiagScratch::kRespCap, pos, primary_ssid);

    std::snprintf(buf, sizeof(buf),
                  "\",\"wifi_init\":%s,\"wifi_connected\":%s,\"rssi\":%d,\"channel\":%d,\"ps_mode\":%d,\"ssid\":\"",
                  wifi_init ? "true" : "false", wifi_connected ? "true" : "false", rssi, channel,
                  static_cast<int>(ps_type));
    appendRaw(scratch.resp, DiagScratch::kRespCap, pos, buf);
    appendJsonEscaped(scratch.resp, DiagScratch::kRespCap, pos, cur_ssid.c_str());

    appendRaw(scratch.resp, DiagScratch::kRespCap, pos, "\",\"ip\":\"");
    appendJsonEscaped(scratch.resp, DiagScratch::kRespCap, pos, cur_ip.c_str());

    appendRaw(scratch.resp, DiagScratch::kRespCap, pos, "\",\"bssid\":\"");
    appendJsonEscaped(scratch.resp, DiagScratch::kRespCap, pos, bssid_str);

    appendRaw(scratch.resp, DiagScratch::kRespCap, pos, "\",\"pin_bssid\":\"");
    appendJsonEscaped(scratch.resp, DiagScratch::kRespCap, pos, pin_bssid.c_str());

    std::snprintf(buf, sizeof(buf), "\",\"custom_ota\":%s,\"ota_url\":\"",
                  has_custom_ota ? "true" : "false");
    appendRaw(scratch.resp, DiagScratch::kRespCap, pos, buf);
    appendJsonEscaped(scratch.resp, DiagScratch::kRespCap, pos, ota_url.c_str());

    appendRaw(scratch.resp, DiagScratch::kRespCap, pos, "\",\"ws_url\":\"");
    appendJsonEscaped(scratch.resp, DiagScratch::kRespCap, pos, ws_url.c_str());

    std::snprintf(buf, sizeof(buf),
                  "\",\"xiaozhi_mode\":%s,\"xiaozhi_ready\":%s,\"app_state\":%d}",
                  xiaozhi_mode ? "true" : "false", xiaozhi_ready ? "true" : "false", app_state);
    appendRaw(scratch.resp, DiagScratch::kRespCap, pos, buf);
    sendResponse(&scratch, scratch.resp);
}

void UsbDiag::handleSetHub(DiagScratch& scratch, const char* args)
{
    if (!args) {
        sendResponse(&scratch, "{\"cmd\":\"SET_HUB\",\"ok\":false,\"err\":\"missing_url\"}");
        return;
    }
    while (*args == ' ' || *args == '\t') {
        ++args;
    }

    char url[192] = {};
    if (*args == '{') {
        cJSON* root = cJSON_Parse(args);
        if (!cJSON_IsObject(root)) {
            if (root) {
                cJSON_Delete(root);
            }
            sendResponse(&scratch, "{\"cmd\":\"SET_HUB\",\"ok\":false,\"err\":\"invalid_json\"}");
            return;
        }
        const cJSON* j_url = cJSON_GetObjectItemCaseSensitive(root, "ota_url");
        if (!cJSON_IsString(j_url) || !j_url->valuestring) {
            cJSON_Delete(root);
            sendResponse(&scratch, "{\"cmd\":\"SET_HUB\",\"ok\":false,\"err\":\"missing_ota_url\"}");
            return;
        }
        const size_t n = std::strlen(j_url->valuestring);
        if (n == 0 || n >= sizeof(url)) {
            cJSON_Delete(root);
            sendResponse(&scratch, "{\"cmd\":\"SET_HUB\",\"ok\":false,\"err\":\"url_length\"}");
            return;
        }
        std::memcpy(url, j_url->valuestring, n + 1);
        cJSON_Delete(root);
    } else {
        size_t len = std::strlen(args);
        while (len > 0 && (args[len - 1] == ' ' || args[len - 1] == '\t')) {
            --len;
        }
        if (len == 0 || len >= sizeof(url)) {
            sendResponse(&scratch, "{\"cmd\":\"SET_HUB\",\"ok\":false,\"err\":\"url_length\"}");
            return;
        }
        std::memcpy(url, args, len);
        url[len] = '\0';
    }

    const bool scheme_ok =
        (std::strncmp(url, "http://", 7) == 0) || (std::strncmp(url, "https://", 8) == 0);
    if (!scheme_ok) {
        sendResponse(&scratch, "{\"cmd\":\"SET_HUB\",\"ok\":false,\"err\":\"invalid_scheme\"}");
        return;
    }

    {
        Settings wifi_settings("wifi", true);
        wifi_settings.SetString("ota_url", url);
    }

    size_t pos = 0;
    appendRaw(scratch.resp, DiagScratch::kRespCap, pos, "{\"cmd\":\"SET_HUB\",\"ok\":true,\"ota_url\":\"");
    appendJsonEscaped(scratch.resp, DiagScratch::kRespCap, pos, url);
    appendRaw(scratch.resp, DiagScratch::kRespCap, pos, "\"}");
    sendResponse(&scratch, scratch.resp);
}

void UsbDiag::handleSetWifi(DiagScratch& scratch, const char* args)
{
    if (!args) {
        sendResponse(&scratch, "{\"cmd\":\"SET_WIFI\",\"ok\":false,\"err\":\"missing_args\"}");
        return;
    }
    while (*args == ' ' || *args == '\t') {
        ++args;
    }

    cJSON* root = cJSON_Parse(args);
    if (!cJSON_IsObject(root)) {
        if (root) {
            cJSON_Delete(root);
        }
        sendResponse(&scratch, "{\"cmd\":\"SET_WIFI\",\"ok\":false,\"err\":\"invalid_json\"}");
        return;
    }

    const cJSON* j_ssid = cJSON_GetObjectItemCaseSensitive(root, "ssid");
    const cJSON* j_pass = cJSON_GetObjectItemCaseSensitive(root, "password");
    if (!cJSON_IsString(j_ssid) || !j_ssid->valuestring || !cJSON_IsString(j_pass) || !j_pass->valuestring) {
        cJSON_Delete(root);
        sendResponse(&scratch, "{\"cmd\":\"SET_WIFI\",\"ok\":false,\"err\":\"missing_ssid_or_password\"}");
        return;
    }

    const size_t ssid_len = std::strlen(j_ssid->valuestring);
    const size_t pass_len = std::strlen(j_pass->valuestring);
    if (ssid_len == 0 || ssid_len > 32 || pass_len > 64) {
        cJSON_Delete(root);
        sendResponse(&scratch, "{\"cmd\":\"SET_WIFI\",\"ok\":false,\"err\":\"credential_length\"}");
        return;
    }

    char ssid_buf[33] = {};
    std::memcpy(ssid_buf, j_ssid->valuestring, ssid_len + 1);
    const std::string ssid_str(j_ssid->valuestring, ssid_len);
    const std::string pass_str(j_pass->valuestring, pass_len);
    cJSON_Delete(root);

    SsidManager::GetInstance().AddSsid(ssid_str, pass_str);
    const size_t saved_count = SsidManager::GetInstance().GetSsidList().size();

    size_t pos = 0;
    appendRaw(scratch.resp, DiagScratch::kRespCap, pos, "{\"cmd\":\"SET_WIFI\",\"ok\":true,\"ssid\":\"");
    appendJsonEscaped(scratch.resp, DiagScratch::kRespCap, pos, ssid_buf);
    char tail[48];
    std::snprintf(tail, sizeof(tail), "\",\"saved_ssids\":%lu}", static_cast<unsigned long>(saved_count));
    appendRaw(scratch.resp, DiagScratch::kRespCap, pos, tail);
    sendResponse(&scratch, scratch.resp);
}

void UsbDiag::handleWifiBssid(DiagScratch& scratch, const char* args)
{
    if (!args) {
        sendResponse(&scratch, "{\"cmd\":\"WIFI_BSSID\",\"ok\":false,\"err\":\"missing_arg\"}");
        return;
    }
    while (*args == ' ' || *args == '\t') {
        ++args;
    }
    size_t len = std::strlen(args);
    while (len > 0 && (args[len - 1] == ' ' || args[len - 1] == '\t')) {
        --len;
    }
    const std::string arg(args, len);

    wifi_config_t cfg = {};
    const bool has_cfg = WifiManager::GetInstance().IsInitialized() &&
                         (esp_wifi_get_config(WIFI_IF_STA, &cfg) == ESP_OK);

    if (arg == "auto" || arg == "clear") {
        {
            Settings wifi_settings("wifi", true);
            wifi_settings.EraseKey("pin_bssid");
        }
        if (has_cfg) {
            cfg.sta.bssid_set = false;
            std::memset(cfg.sta.bssid, 0, sizeof(cfg.sta.bssid));
            esp_wifi_set_ps(WIFI_PS_NONE);
            esp_wifi_set_config(WIFI_IF_STA, &cfg);
            esp_wifi_disconnect();
        }
        sendResponse(&scratch, "{\"cmd\":\"WIFI_BSSID\",\"ok\":true,\"pin_bssid\":\"\"}");
        return;
    }

    if (arg.size() != 17) {
        sendResponse(&scratch, "{\"cmd\":\"WIFI_BSSID\",\"ok\":false,\"err\":\"invalid_bssid\"}");
        return;
    }
    for (int i = 0; i < 6; ++i) {
        const size_t idx = static_cast<size_t>(i) * 3;
        if (!std::isxdigit(static_cast<unsigned char>(arg[idx])) ||
            !std::isxdigit(static_cast<unsigned char>(arg[idx + 1])) ||
            (i < 5 && arg[idx + 2] != ':')) {
            sendResponse(&scratch, "{\"cmd\":\"WIFI_BSSID\",\"ok\":false,\"err\":\"invalid_bssid\"}");
            return;
        }
    }
    unsigned int bytes[6] = {};
    if (std::sscanf(arg.c_str(), "%2x:%2x:%2x:%2x:%2x:%2x",
                    &bytes[0], &bytes[1], &bytes[2], &bytes[3], &bytes[4], &bytes[5]) != 6) {
        sendResponse(&scratch, "{\"cmd\":\"WIFI_BSSID\",\"ok\":false,\"err\":\"invalid_bssid\"}");
        return;
    }
    char normalized[18] = {};
    std::snprintf(normalized, sizeof(normalized), "%02x:%02x:%02x:%02x:%02x:%02x",
                  bytes[0], bytes[1], bytes[2], bytes[3], bytes[4], bytes[5]);

    {
        Settings wifi_settings("wifi", true);
        wifi_settings.SetString("pin_bssid", normalized);
    }
    if (has_cfg) {
        for (int i = 0; i < 6; ++i) {
            cfg.sta.bssid[i] = static_cast<uint8_t>(bytes[i]);
        }
        cfg.sta.bssid_set       = true;
        cfg.sta.listen_interval = 1;
        esp_wifi_set_ps(WIFI_PS_NONE);
        esp_wifi_set_config(WIFI_IF_STA, &cfg);
        esp_wifi_disconnect();
    }

    std::snprintf(scratch.resp, DiagScratch::kRespCap,
                  "{\"cmd\":\"WIFI_BSSID\",\"ok\":true,\"pin_bssid\":\"%s\"}", normalized);
    sendResponse(&scratch, scratch.resp);
}

void UsbDiag::handleChatToggle(DiagScratch& scratch)
{
    hal_bridge::toggle_xiaozhi_chat_state();
    const int app_state = static_cast<int>(Application::GetInstance().GetDeviceState());
    std::snprintf(scratch.resp, DiagScratch::kRespCap,
                  "{\"cmd\":\"CHAT_TOGGLE\",\"ok\":true,\"app_state\":%d}", app_state);
    sendResponse(&scratch, scratch.resp);
}

void UsbDiag::handleReboot(DiagScratch& scratch)
{
    sendResponse(&scratch, "{\"cmd\":\"REBOOT\",\"ok\":true}");
    vTaskDelay(pdMS_TO_TICKS(100));
    esp_restart();
}

}  // namespace stackchan::diag
