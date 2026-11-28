/*
 * Copyright (c) 2026 Lawrence
 *
 * SPDX-License-Identifier: MIT
 */
#pragma GCC optimize("O3", "no-math-errno")
#include "studio_avatar.h"
#include "../default/default.h"
#include <hal/board/hal_bridge.h>
#include <hal/hal.h>
#include <stackchan/tracking/face_tracker.h>
#include <ArduinoJson.hpp>
#include <esp_async_memcpy.h>
#include <esp_attr.h>
#include <esp_cache.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_memory_utils.h>
#include <esp_random.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <mooncake_log.h>
#include <nvs.h>
#include <algorithm>
#include <array>
#include <cassert>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>

namespace stackchan::avatar {

struct PolyEdgeCache {
    static constexpr int kMaxEdges = 32;
    float ax[kMaxEdges];
    float ay[kMaxEdges];
    float ayOther[kMaxEdges];
    float vx[kMaxEdges];
    float vy[kMaxEdges];
    float invVv[kMaxEdges];
    float slopeXy[kMaxEdges];
};

struct StudioWorkMem {
    static constexpr int kMaxCachedSegs = 48;
    static constexpr int kMaxPolyVerts  = 32;

    uint16_t bg_tile[4][4]       = {};
    uint32_t bg_pair0[4]         = {};
    uint32_t bg_pair1[4]         = {};
    uint8_t radial_lut[256]      = {};
    uint32_t radial_pair[2][256] = {};
    uint64_t bg_cache_key        = ~0ULL;
    int max_rad_r2               = 175 * 175;

    StudioRgb cyber_grad_lut[32] = {};
    uint32_t cyber_lut_key       = 0xFFFFFFFFu;

    uint16_t row_cov[StudioAvatar::kWidth] = {};

    float poly_svx[kMaxPolyVerts]    = {};
    float poly_svy[kMaxPolyVerts]    = {};
    float poly_inv_dy[kMaxPolyVerts] = {};
    float poly_xs[kMaxPolyVerts]     = {};

    float seg_ax[kMaxCachedSegs]     = {};
    float seg_ay[kMaxCachedSegs]     = {};
    float seg_vx[kMaxCachedSegs]     = {};
    float seg_vy[kMaxCachedSegs]     = {};
    float seg_inv_vv[kMaxCachedSegs] = {};
    float seg_fx0[kMaxCachedSegs]    = {};
    float seg_fx1[kMaxCachedSegs]    = {};
    float seg_fy0[kMaxCachedSegs]    = {};
    float seg_fy1[kMaxCachedSegs]    = {};
    int16_t seg_sy0[kMaxCachedSegs]  = {};
    int16_t seg_sy1[kMaxCachedSegs]  = {};
    int16_t seg_sx0[kMaxCachedSegs]  = {};
    int16_t seg_sx1[kMaxCachedSegs]  = {};
    uint8_t row_segs[kMaxCachedSegs] = {};

    PolyEdgeCache edge_cache{};
};

namespace {

constexpr const char* kTag       = "StudioAvatar";
constexpr const char* kNvsNs     = "studio";
constexpr const char* kNvsStyle  = "style_c1";
constexpr const char* kNvsTrack  = "track";
constexpr float kPi              = 3.14159265358979323846f;
constexpr float kTwoPi           = 6.28318530717958647692f;
constexpr uint32_t kHudFadeMs    = 260;

struct SharedAsyncMcp {
    std::once_flag once;
    std::mutex mtx;
    async_memcpy_handle_t hdl = nullptr;
    SemaphoreHandle_t sem     = nullptr;
    esp_err_t install_err     = ESP_OK;
    bool ready                = false;
    uint16_t* strip_fb[2]     = {nullptr, nullptr};
    StudioWorkMem* work       = nullptr;
    int ref_count             = 0;
};

SharedAsyncMcp& get_shared_async_mcp()
{
    static SharedAsyncMcp s_mcp;
    return s_mcp;
}

IRAM_ATTR bool on_mcp_done(async_memcpy_handle_t mcp_hdl, async_memcpy_event_t* event, void* cb_args)
{
    (void)mcp_hdl;
    (void)event;
    SemaphoreHandle_t sem = static_cast<SemaphoreHandle_t>(cb_args);
    BaseType_t hp_woken   = pdFALSE;
    xSemaphoreGiveFromISR(sem, &hp_woken);
    return hp_woken == pdTRUE;
}

bool ensure_async_mcp_ready()
{
    SharedAsyncMcp& m = get_shared_async_mcp();
    std::call_once(m.once, [&]() {
        m.sem = xSemaphoreCreateBinary();
        if (!m.sem) {
            m.install_err = ESP_ERR_NO_MEM;
            return;
        }
        async_memcpy_config_t cfg = ASYNC_MEMCPY_DEFAULT_CONFIG();
        cfg.backlog               = 4;
        cfg.dma_burst_size        = 64;
        m.install_err             = esp_async_memcpy_install_gdma_ahb(&cfg, &m.hdl);
        if (m.install_err == ESP_OK && m.hdl) {
            m.ready = true;
            ESP_LOGI(kTag, "Installed AHB-GDMA async memcpy (burst=64) for strip->PSRAM overlap");
        } else {
            ESP_LOGW(kTag, "AHB-GDMA async memcpy unavailable (err=%d), using CPU memcpy",
                     static_cast<int>(m.install_err));
            m.hdl   = nullptr;
            m.ready = false;
        }
    });
    return m.ready;
}

void acquire_shared_render_pool(StudioWorkMem*& out_work, uint16_t* out_strip[2], size_t strip_bytes)
{
    SharedAsyncMcp& m = get_shared_async_mcp();
    std::lock_guard<std::mutex> lock(m.mtx);
    if (m.ref_count == 0) {
        m.strip_fb[0] = static_cast<uint16_t*>(
            heap_caps_aligned_alloc(64, strip_bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA | MALLOC_CAP_8BIT));
        m.strip_fb[1] = nullptr;
        if (!m.strip_fb[0]) {
            ESP_LOGW(kTag, "Internal strip buffer fallback to direct PSRAM render (%zu bytes)", strip_bytes);
        } else {
            ESP_LOGI(kTag, "Allocated shared internal-SRAM strip buffer: single (%zu bytes x 1)", strip_bytes);
        }
        void* work_mem = heap_caps_malloc(sizeof(StudioWorkMem), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!work_mem) {
            work_mem = heap_caps_malloc(sizeof(StudioWorkMem), MALLOC_CAP_8BIT);
        }
        if (work_mem) {
            m.work = new (work_mem) StudioWorkMem{};
        } else {
            ESP_LOGW(kTag, "StudioWorkMem alloc failed (%zu bytes)", sizeof(StudioWorkMem));
        }
    }
    ++m.ref_count;
    out_work     = m.work;
    out_strip[0] = m.strip_fb[0];
    out_strip[1] = m.strip_fb[1];
}

void release_shared_render_pool()
{
    SharedAsyncMcp& m = get_shared_async_mcp();
    std::lock_guard<std::mutex> lock(m.mtx);
    if (m.ref_count <= 0) {
        return;
    }
    --m.ref_count;
    if (m.ref_count == 0) {
        for (int i = 0; i < 2; ++i) {
            if (m.strip_fb[i]) {
                heap_caps_free(m.strip_fb[i]);
                m.strip_fb[i] = nullptr;
            }
        }
        if (m.work) {
            m.work->~StudioWorkMem();
            heap_caps_free(m.work);
            m.work = nullptr;
        }
    }
}

#define STUDIO_ALWAYS_INLINE __attribute__((always_inline)) inline

STUDIO_ALWAYS_INLINE float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

STUDIO_ALWAYS_INLINE float clamp01(float v)
{
    return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v);
}

STUDIO_ALWAYS_INLINE float lerpf(float a, float b, float t)
{
    return a + (b - a) * t;
}

inline float rand01()
{
    return static_cast<float>(esp_random() & 0xFFFFFFu) / 16777216.0f;
}

STUDIO_ALWAYS_INLINE uint8_t div255(int c)
{
    return static_cast<uint8_t>((c + 1 + (c >> 8)) >> 8);
}

STUDIO_ALWAYS_INLINE StudioRgb mix_rgb_u8(StudioRgb a, StudioRgb b, int u)
{
    if (u <= 0) {
        return a;
    }
    if (u >= 255) {
        return b;
    }
    const int inv = 255 - u;
    return {
        div255(static_cast<int>(a.r) * inv + static_cast<int>(b.r) * u),
        div255(static_cast<int>(a.g) * inv + static_cast<int>(b.g) * u),
        div255(static_cast<int>(a.b) * inv + static_cast<int>(b.b) * u),
    };
}

STUDIO_ALWAYS_INLINE StudioRgb mix_rgb(StudioRgb a, StudioRgb b, float t)
{
    if (t <= 0.0f) {
        return a;
    }
    if (t >= 1.0f) {
        return b;
    }
    const int u = static_cast<int>(t * 255.0f + 0.5f);
    return mix_rgb_u8(a, b, u);
}

// Fast inline IEEE inverse-sqrt & sqrt approximation (zero libm call/errno/division overhead)
STUDIO_ALWAYS_INLINE float fast_inv_sqrtf(float x)
{
    if (x <= 0.0f) {
        return 0.0f;
    }
    const float xhalf = 0.5f * x;
    uint32_t i;
    std::memcpy(&i, &x, sizeof(i));
    i = 0x5f375a86u - (i >> 1);
    float y;
    std::memcpy(&y, &i, sizeof(y));
    y = y * (1.5f - xhalf * y * y);
    y = y * (1.5f - xhalf * y * y);
    return y;
}

STUDIO_ALWAYS_INLINE float fast_sqrtf(float x)
{
    if (x <= 0.0f) {
        return 0.0f;
    }
    return x * fast_inv_sqrtf(x);
}

constexpr uint8_t kBayer4x4[4][4] = {
    {0, 8, 2, 10},
    {12, 4, 14, 6},
    {3, 11, 1, 9},
    {15, 7, 13, 5},
};

constexpr uint8_t kBayer2x2[4] = {0, 8, 12, 4};

// Native little-endian RGB565 matching LV_COLOR_FORMAT_RGB565 with swap_bytes = 1 on SPI DMA.
inline uint16_t pack_rgb565_dither(int x, int y, uint8_t r, uint8_t g, uint8_t b)
{
    const uint8_t thr = kBayer4x4[y & 3][x & 3];
    int r5            = r >> 3;
    int g6            = g >> 2;
    int b5            = b >> 3;
    if ((r & 7) > (thr >> 1) && r5 < 31) {
        ++r5;
    }
    if ((g & 3) > (thr >> 2) && g6 < 63) {
        ++g6;
    }
    if ((b & 7) > (thr >> 1) && b5 < 31) {
        ++b5;
    }
    return static_cast<uint16_t>((r5 << 11) | (g6 << 5) | b5);
}

inline uint16_t pack_rgb565_bayer2(uint8_t idx2x2, uint8_t r, uint8_t g, uint8_t b)
{
    const uint8_t thr = kBayer2x2[idx2x2 & 3];
    int r5            = r >> 3;
    int g6            = g >> 2;
    int b5            = b >> 3;
    if ((r & 7) > (thr >> 1) && r5 < 31) {
        ++r5;
    }
    if ((g & 3) > (thr >> 2) && g6 < 63) {
        ++g6;
    }
    if ((b & 7) > (thr >> 1) && b5 < 31) {
        ++b5;
    }
    return static_cast<uint16_t>((r5 << 11) | (g6 << 5) | b5);
}

STUDIO_ALWAYS_INLINE uint16_t pack_rgb565_fast(uint8_t r, uint8_t g, uint8_t b)
{
    return static_cast<uint16_t>((static_cast<uint16_t>(r & 0xF8u) << 8) | (static_cast<uint16_t>(g & 0xFCu) << 3) |
                                 (b >> 3));
}

STUDIO_ALWAYS_INLINE void unpack_rgb565(uint16_t c, int& r, int& g, int& b)
{
    r = ((c >> 8) & 0xF8) | ((c >> 13) & 0x07);
    g = ((c >> 3) & 0xFC) | ((c >> 9) & 0x03);
    b = ((c << 3) & 0xF8) | ((c >> 2) & 0x07);
}

STUDIO_ALWAYS_INLINE void blend_row_px(uint16_t* row, int x, StudioRgb src, int a255)
{
    if (a255 <= 0) {
        return;
    }
    uint16_t& dst = row[x];
    if (a255 >= 254) {
        dst = pack_rgb565_fast(src.r, src.g, src.b);
        return;
    }
    int dr, dg, db;
    unpack_rgb565(dst, dr, dg, db);
    const int inv    = 255 - a255;
    const uint8_t nr = div255(src.r * a255 + dr * inv);
    const uint8_t ng = div255(src.g * a255 + dg * inv);
    const uint8_t nb = div255(src.b * a255 + db * inv);
    dst              = pack_rgb565_fast(nr, ng, nb);
}

STUDIO_ALWAYS_INLINE void blend_px(const StudioRenderTarget& rt, int x, int y, StudioRgb src, float alpha)
{
    if (static_cast<unsigned>(x) >= StudioAvatar::kWidth || y < rt.y0 || y > rt.y1) {
        return;
    }
    const int a = static_cast<int>(alpha * 255.0f + 0.5f);
    blend_row_px(rt.buf + (y - rt.y0) * StudioAvatar::kWidth, x, src, a);
}

enum MouthMode : uint8_t {
    MM_Auto = 0,
    MM_Smile,
    MM_Cat,
    MM_O,
    MM_Wavy,
    MM_Pout,
};

enum EyeShape : uint8_t {
    ES_Normal = 0,
    ES_Star,
    ES_Heart,
    ES_Dizzy,
};

enum ClassicEye : int8_t {
    CE_Dome = 0,
    CE_Arc,
    CE_Star,
    CE_Dot,
    CE_Dizzy,
    CE_Line,
    CE_Squeeze,
    CE_Heart,
};

enum ClassicMouth : int8_t {
    CM_Bar = 0,
    CM_Smile,
    CM_Open,
    CM_Surprised,
    CM_Wave,
    CM_Cat,
};

enum ClassicBadge : int8_t {
    CB_None = 0,
    CB_Sparkle,
    CB_Heart,
    CB_Question,
    CB_Sweat,
    CB_Anger,
    CB_Zzz,
    CB_Music,
};

struct EmotionPreset {
    float eyeWL, eyeWR;
    float eyeHL, eyeHR;
    float radiusMul;
    float topLidL, topLidR;
    float topTiltL, topTiltR;
    float botLidL, botLidR;
    float botArchL, botArchR;
    float pupilScale;
    float gazeBiasX, gazeBiasY;
    float headYawBias, headPitchBias, headRollBias;
    float mouthCurve, mouthWidth, mouthOpen;
    MouthMode mouthMode;
    EyeShape eyeShape;
    float blush, tear, anger, thinking, sleepy, bounce;
    ClassicEye classicEye;
    ClassicMouth classicMouth;
    ClassicBadge classicBadge;
};

// Matches EMOTION_PRESETS and CLASSIC_EMOTION_MAP in expression-studio/expressions.js
const EmotionPreset& preset_for_emotion(Emotion emo)
{
    static constexpr EmotionPreset kNeutral = {
        1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 0.25f, 0.85f, 0.0f, MM_Auto, ES_Normal, 0.12f, 0.0f, 0.0f, 0.0f, 0.0f, 0.08f,
        CE_Dome, CM_Bar, CB_None,
    };
    static constexpr EmotionPreset kHappy = {
        1.08f, 1.08f, 0.96f, 0.96f, 1.05f, 0.02f, 0.02f, 0.0f, 0.0f, 0.38f, 0.38f, 0.95f, 0.95f, 1.08f, 0.0f, -0.08f,
        0.0f, 3.0f, 0.0f, 0.95f, 1.15f, 0.22f, MM_Smile, ES_Normal, 0.65f, 0.0f, 0.0f, 0.0f, 0.0f, 0.45f,
        CE_Arc, CM_Smile, CB_Sparkle,
    };
    static constexpr EmotionPreset kExcited = {
        1.14f, 1.14f, 1.12f, 1.12f, 1.1f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.18f, 0.0f, -0.12f,
        0.0f, 5.0f, 0.0f, 1.0f, 1.25f, 0.46f, MM_Smile, ES_Star, 0.55f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f,
        CE_Star, CM_Open, CB_Sparkle,
    };
    static constexpr EmotionPreset kLove = {
        1.08f, 1.08f, 1.04f, 1.04f, 1.1f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.08f, 0.0f, -0.05f,
        0.0f, 2.0f, -3.5f, 0.85f, 0.95f, 0.14f, MM_Cat, ES_Heart, 0.9f, 0.0f, 0.0f, 0.0f, 0.0f, 0.42f,
        CE_Dome, CM_Bar, CB_Heart,
    };
    static constexpr EmotionPreset kDoubt = {
        1.12f, 0.86f, 1.14f, 0.78f, 1.05f, 0.0f, 0.14f, -0.08f, 0.12f, 0.0f, 0.12f, 0.0f, 0.0f, 1.08f, 0.42f, -0.22f,
        8.0f, 3.0f, 9.5f, 0.12f, 0.65f, 0.18f, MM_O, ES_Normal, 0.15f, 0.0f, 0.0f, 0.0f, 0.0f, 0.12f,
        CE_Dot, CM_Surprised, CB_Question,
    };
    static constexpr EmotionPreset kThinking = {
        0.96f, 0.96f, 0.84f, 0.74f, 0.95f, 0.22f, 0.3f, -0.06f, -0.06f, 0.16f, 0.24f, 0.0f, 0.0f, 0.92f, 0.62f, -0.52f,
        10.0f, 6.0f, -4.0f, -0.05f, 0.72f, 0.0f, MM_Wavy, ES_Normal, 0.05f, 0.0f, 0.0f, 1.0f, 0.0f, 0.05f,
        CE_Dot, CM_Wave, CB_Question,
    };
    static constexpr EmotionPreset kSurprised = {
        1.16f, 1.16f, 1.22f, 1.22f, 1.22f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.42f, 0.0f, -0.05f,
        0.0f, 5.5f, 0.0f, -0.1f, 0.68f, 0.76f, MM_O, ES_Normal, 0.2f, 0.0f, 0.0f, 0.0f, 0.0f, 0.25f,
        CE_Dot, CM_Surprised, CB_Sparkle,
    };
    static constexpr EmotionPreset kShy = {
        0.96f, 0.96f, 0.88f, 0.88f, 1.08f, 0.18f, 0.18f, -0.12f, -0.12f, 0.16f, 0.16f, 0.22f, 0.22f, 0.94f, -0.52f, 0.38f,
        -9.0f, -6.0f, -5.0f, 0.15f, 0.68f, 0.04f, MM_Wavy, ES_Normal, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.15f,
        CE_Arc, CM_Wave, CB_Sweat,
    };
    static constexpr EmotionPreset kAngry = {
        1.02f, 1.02f, 0.88f, 0.88f, 0.85f, 0.36f, 0.36f, 0.46f, 0.46f, 0.12f, 0.12f, 0.0f, 0.0f, 0.78f, 0.0f, 0.08f,
        0.0f, -4.5f, 0.0f, -0.78f, 0.95f, 0.16f, MM_Pout, ES_Normal, 0.22f, 0.0f, 1.0f, 0.0f, 0.0f, 0.18f,
        CE_Dome, CM_Wave, CB_Anger,
    };
    static constexpr EmotionPreset kSad = {
        0.96f, 0.96f, 0.9f, 0.9f, 1.12f, 0.28f, 0.28f, -0.4f, -0.4f, 0.1f, 0.1f, 0.12f, 0.12f, 1.08f, 0.0f, 0.38f,
        0.0f, -8.5f, 3.0f, -0.82f, 0.78f, 0.05f, MM_Wavy, ES_Normal, 0.32f, 1.0f, 0.0f, 0.0f, 0.0f, 0.06f,
        CE_Dome, CM_Wave, CB_Sweat,
    };
    static constexpr EmotionPreset kDizzy = {
        1.04f, 1.04f, 1.02f, 1.02f, 1.25f, 0.04f, 0.04f, 0.0f, 0.0f, 0.04f, 0.04f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 0.0f, -0.25f, 0.95f, 0.18f, MM_Wavy, ES_Dizzy, 0.42f, 0.0f, 0.0f, 0.0f, 0.0f, 0.3f,
        CE_Dizzy, CM_Wave, CB_None,
    };
    static constexpr EmotionPreset kSleepy = {
        1.02f, 1.02f, 0.84f, 0.84f, 1.0f, 0.64f, 0.64f, -0.08f, -0.08f, 0.18f, 0.18f, 0.0f, 0.0f, 0.86f, 0.0f, 0.24f,
        0.0f, -10.5f, 4.5f, -0.05f, 0.56f, 0.16f, MM_O, ES_Normal, 0.35f, 0.0f, 0.0f, 0.0f, 1.0f, 0.04f,
        CE_Line, CM_Surprised, CB_Zzz,
    };

    switch (emo) {
        case Emotion::Neutral:
            return kNeutral;
        case Emotion::Happy:
            return kHappy;
        case Emotion::Excited:
            return kExcited;
        case Emotion::Love:
            return kLove;
        case Emotion::Doubt:
            return kDoubt;
        case Emotion::Thinking:
            return kThinking;
        case Emotion::Surprised:
            return kSurprised;
        case Emotion::Shy:
            return kShy;
        case Emotion::Angry:
            return kAngry;
        case Emotion::Sad:
            return kSad;
        case Emotion::Dizzy:
            return kDizzy;
        case Emotion::Sleepy:
            return kSleepy;
    }
    return kNeutral;
}

// Style C (Warm Dot) emotion targets: pure black frame, warm cream eyes, zero blush or cartoon stickers
const EmotionPreset& mochi_preset_for_emotion(Emotion emo)
{
    static constexpr EmotionPreset kMochiNeutral = {
        1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.98f, 0.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 0.28f, 0.82f, 0.0f, MM_Auto, ES_Normal, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.05f,
        CE_Dome, CM_Bar, CB_None,
    };
    static constexpr EmotionPreset kMochiHappy = {
        1.04f, 1.04f, 1.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.98f, 0.0f, -0.04f,
        0.0f, 3.0f, 0.0f, 0.85f, 1.12f, 0.20f, MM_Smile, ES_Normal, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.35f,
        CE_Arc, CM_Smile, CB_None,
    };
    static constexpr EmotionPreset kMochiExcited = {
        1.03f, 1.03f, 1.06f, 1.06f, 1.02f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.12f, 0.0f, -0.06f,
        0.0f, 4.0f, 0.0f, 0.65f, 1.05f, 0.26f, MM_Smile, ES_Normal, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.60f,
        CE_Dome, CM_Open, CB_None,
    };
    static constexpr EmotionPreset kMochiLove = {
        1.04f, 1.04f, 1.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.98f, 0.0f, 0.0f,
        0.0f, 2.0f, -3.0f, 0.55f, 0.86f, 0.0f, MM_Smile, ES_Normal, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.22f,
        CE_Arc, CM_Smile, CB_None,
    };
    static constexpr EmotionPreset kMochiDoubt = {
        0.95f, 1.06f, 0.85f, 1.08f, 1.02f, 0.20f, 0.0f, 0.08f, 0.0f, 0.06f, 0.0f, 0.0f, 0.0f, 0.98f, 0.28f, -0.20f,
        7.0f, 3.0f, 10.0f, 0.0f, 0.62f, 0.24f, MM_O, ES_Normal, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.08f,
        CE_Dot, CM_Surprised, CB_None,
    };
    static constexpr EmotionPreset kMochiThinking = {
        0.96f, 0.96f, 0.88f, 0.84f, 0.96f, 0.24f, 0.24f, -0.06f, -0.06f, 0.08f, 0.08f, 0.0f, 0.0f, 0.96f, 0.34f, -0.32f,
        8.0f, 5.0f, -4.0f, 0.0f, 0.64f, 0.0f, MM_Auto, ES_Normal, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.04f,
        CE_Dot, CM_Bar, CB_None,
    };
    static constexpr EmotionPreset kMochiSurprised = {
        1.08f, 1.08f, 1.12f, 1.12f, 1.08f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.73f, 0.0f, -0.05f,
        0.0f, 5.0f, 0.0f, 0.0f, 0.66f, 0.42f, MM_O, ES_Normal, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.18f,
        CE_Dot, CM_Surprised, CB_None,
    };
    static constexpr EmotionPreset kMochiShy = {
        0.94f, 0.94f, 0.90f, 0.90f, 1.02f, 0.18f, 0.18f, -0.08f, -0.08f, 0.32f, 0.32f, 0.65f, 0.65f, 0.98f, -0.45f, 0.25f,
        -8.0f, -5.0f, -5.0f, 0.28f, 0.72f, 0.0f, MM_Auto, ES_Normal, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.10f,
        CE_Arc, CM_Smile, CB_None,
    };
    static constexpr EmotionPreset kMochiAngry = {
        1.0f, 1.0f, 0.92f, 0.92f, 0.90f, 0.26f, 0.26f, 0.36f, 0.36f, 0.08f, 0.08f, 0.0f, 0.0f, 0.88f, 0.0f, 0.06f,
        0.0f, -4.0f, 0.0f, -0.20f, 0.78f, 0.0f, MM_Pout, ES_Normal, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.08f,
        CE_Dome, CM_Bar, CB_None,
    };
    static constexpr EmotionPreset kMochiSad = {
        0.96f, 0.96f, 0.94f, 0.94f, 1.04f, 0.24f, 0.24f, -0.32f, -0.32f, 0.04f, 0.04f, 0.0f, 0.0f, 1.04f, 0.0f, 0.32f,
        0.0f, -7.0f, 3.0f, -0.52f, 0.76f, 0.0f, MM_Auto, ES_Normal, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.04f,
        CE_Dome, CM_Wave, CB_None,
    };
    static constexpr EmotionPreset kMochiDizzy = {
        1.06f, 0.88f, 1.06f, 0.86f, 1.05f, 0.04f, 0.04f, 0.0f, 0.0f, 0.04f, 0.04f, 0.0f, 0.0f, 0.92f, 0.0f, 0.0f,
        0.0f, 0.0f, 0.0f, -0.10f, 0.80f, 0.0f, MM_Wavy, ES_Normal, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.18f,
        CE_Dizzy, CM_Wave, CB_None,
    };
    static constexpr EmotionPreset kMochiSleepy = {
        1.0f, 1.0f, 0.92f, 0.92f, 1.0f, 0.62f, 0.62f, -0.06f, -0.06f, 0.06f, 0.06f, 0.0f, 0.0f, 0.96f, 0.0f, 0.22f,
        0.0f, -8.5f, 4.0f, 0.0f, 0.55f, 0.14f, MM_O, ES_Normal, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.02f,
        CE_Line, CM_Surprised, CB_None,
    };

    switch (emo) {
        case Emotion::Neutral:
            return kMochiNeutral;
        case Emotion::Happy:
            return kMochiHappy;
        case Emotion::Excited:
            return kMochiExcited;
        case Emotion::Love:
            return kMochiLove;
        case Emotion::Doubt:
            return kMochiDoubt;
        case Emotion::Thinking:
            return kMochiThinking;
        case Emotion::Surprised:
            return kMochiSurprised;
        case Emotion::Shy:
            return kMochiShy;
        case Emotion::Angry:
            return kMochiAngry;
        case Emotion::Sad:
            return kMochiSad;
        case Emotion::Dizzy:
            return kMochiDizzy;
        case Emotion::Sleepy:
            return kMochiSleepy;
    }
    return kMochiNeutral;
}

inline const EmotionPreset& effective_preset(StudioStyle style, Emotion emo)
{
    return (style == StudioStyle::Mochi) ? mochi_preset_for_emotion(emo) : preset_for_emotion(emo);
}

constexpr Emotion kEmotionCycleOrder[12] = {
    Emotion::Neutral,  Emotion::Happy, Emotion::Excited, Emotion::Love,  Emotion::Doubt, Emotion::Thinking,
    Emotion::Surprised, Emotion::Shy,  Emotion::Angry,   Emotion::Sad,   Emotion::Dizzy, Emotion::Sleepy,
};

struct StyleDefaults {
    StudioRgb accent;
    StudioRgb bg;
};

inline StyleDefaults defaults_for_style(StudioStyle style)
{
    switch (style) {
        case StudioStyle::Classic:
            return {{246, 250, 255}, {18, 22, 32}};
        case StudioStyle::Cyber:
            return {{0, 229, 255}, {5, 8, 18}};
        case StudioStyle::Mochi:
            return {{255, 248, 236}, {0, 0, 0}};
    }
    return {{255, 248, 236}, {0, 0, 0}};
}

inline float default_corner_radius_for_style(StudioStyle style)
{
    return (style == StudioStyle::Mochi) ? 20.0f : 16.0f;
}

inline float default_glow_for_style(StudioStyle style)
{
    return (style == StudioStyle::Mochi) ? 0.0f : 1.0f;
}

bool parse_hex_color(const char* hex, StudioRgb& out)
{
    if (!hex) {
        return false;
    }
    while (*hex == ' ' || *hex == '#') {
        ++hex;
    }
    size_t len = strlen(hex);
    if (len == 3) {
        char buf[7] = {hex[0], hex[0], hex[1], hex[1], hex[2], hex[2], '\0'};
        char* end   = nullptr;
        long val    = strtol(buf, &end, 16);
        if (end != buf + 6) {
            return false;
        }
        out = {static_cast<uint8_t>((val >> 16) & 255), static_cast<uint8_t>((val >> 8) & 255),
               static_cast<uint8_t>(val & 255)};
        return true;
    }
    if (len >= 6) {
        char buf[7] = {hex[0], hex[1], hex[2], hex[3], hex[4], hex[5], '\0'};
        char* end   = nullptr;
        long val    = strtol(buf, &end, 16);
        if (end != buf + 6) {
            return false;
        }
        out = {static_cast<uint8_t>((val >> 16) & 255), static_cast<uint8_t>((val >> 8) & 255),
               static_cast<uint8_t>(val & 255)};
        return true;
    }
    return false;
}

bool iequals(const char* a, const char* b)
{
    if (!a || !b) {
        return false;
    }
    while (*a && *b) {
        if (std::tolower(static_cast<unsigned char>(*a)) != std::tolower(static_cast<unsigned char>(*b))) {
            return false;
        }
        ++a;
        ++b;
    }
    return *a == '\0' && *b == '\0';
}

struct Vec2 {
    float x = 0.0f;
    float y = 0.0f;
};

inline void face_aabb_to_screen(float faceCx, float faceCy, float cosR, float sinR, float minFx, float maxFx,
                                float minFy, float maxFy, int& sx0, int& sy0, int& sx1, int& sy1)
{
    const float xs[2] = {minFx, maxFx};
    const float ys[2] = {minFy, maxFy};
    float minX        = 1e9f;
    float minY        = 1e9f;
    float maxX        = -1e9f;
    float maxY        = -1e9f;
    for (int i = 0; i < 2; ++i) {
        for (int j = 0; j < 2; ++j) {
            const float wx = faceCx + xs[i] * cosR - ys[j] * sinR;
            const float wy = faceCy + xs[i] * sinR + ys[j] * cosR;
            if (wx < minX) minX = wx;
            if (wx > maxX) maxX = wx;
            if (wy < minY) minY = wy;
            if (wy > maxY) maxY = wy;
        }
    }
    sx0 = std::max(0, static_cast<int>(std::floorf(minX)) - 1);
    sy0 = std::max(0, static_cast<int>(std::floorf(minY)) - 1);
    sx1 = std::min(StudioAvatar::kWidth - 1, static_cast<int>(std::ceilf(maxX)) + 1);
    sy1 = std::min(StudioAvatar::kHeight - 1, static_cast<int>(std::ceilf(maxY)) + 1);
}

inline void screen_aabb_clamp(float minX, float maxX, float minY, float maxY, int& sx0, int& sy0, int& sx1, int& sy1)
{
    sx0 = std::max(0, static_cast<int>(std::floorf(minX)) - 1);
    sy0 = std::max(0, static_cast<int>(std::floorf(minY)) - 1);
    sx1 = std::min(StudioAvatar::kWidth - 1, static_cast<int>(std::ceilf(maxX)) + 1);
    sy1 = std::min(StudioAvatar::kHeight - 1, static_cast<int>(std::ceilf(maxY)) + 1);
}

STUDIO_ALWAYS_INLINE float sd_round_rect(float px, float py, float hw, float hh, float r)
{
    const float cr = clampf(r, 0.0f, std::min(hw, hh));
    const float qx = std::fabsf(px) - (hw - cr);
    const float qy = std::fabsf(py) - (hh - cr);
    if (qx <= 0.0f || qy <= 0.0f) {
        return std::max(qx, qy) - cr;
    }
    return fast_sqrtf(qx * qx + qy * qy) - cr;
}

struct EllipseInv {
    float invRx;
    float invRy;
    float minR;
};

STUDIO_ALWAYS_INLINE EllipseInv make_ellipse_inv(float rx, float ry)
{
    return {
        rx > 0.1f ? (1.0f / rx) : 0.0f,
        ry > 0.1f ? (1.0f / ry) : 0.0f,
        std::min(rx, ry),
    };
}

STUDIO_ALWAYS_INLINE float sd_ellipse_fast(float px, float py, const EllipseInv& e)
{
    if (e.invRx == 0.0f || e.invRy == 0.0f) {
        return 100.0f;
    }
    const float qx   = px * e.invRx;
    const float qy   = py * e.invRy;
    const float k0sq = qx * qx + qy * qy;
    if (k0sq < 1e-8f) {
        return -e.minR;
    }
    const float invK0 = fast_inv_sqrtf(k0sq);
    const float k0    = k0sq * invK0;
    const float gx    = qx * e.invRx;
    const float gy    = qy * e.invRy;
    const float k1sq  = gx * gx + gy * gy;
    const float invK1 = fast_inv_sqrtf(k1sq > 1e-10f ? k1sq : 1e-10f);
    return k0 * (k0 - 1.0f) * invK1;
}

inline float sd_ellipse(float px, float py, float rx, float ry)
{
    return sd_ellipse_fast(px, py, make_ellipse_inv(rx, ry));
}

STUDIO_ALWAYS_INLINE float dist_seg_sq(float px, float py, Vec2 a, Vec2 b)
{
    const float vx = b.x - a.x;
    const float vy = b.y - a.y;
    const float wx = px - a.x;
    const float wy = py - a.y;
    const float vv = vx * vx + vy * vy;
    float t        = vv > 1e-6f ? (wx * vx + wy * vy) / vv : 0.0f;
    t              = clamp01(t);
    const float dx = wx - vx * t;
    const float dy = wy - vy * t;
    return dx * dx + dy * dy;
}

inline void init_poly_edge_cache(const Vec2* pts, int count, PolyEdgeCache& c)
{
    for (int i = 0, j = count - 1; i < count; j = i++) {
        const Vec2& a  = pts[j];
        const Vec2& b  = pts[i];
        c.ax[i]        = a.x;
        c.ay[i]        = a.y;
        c.ayOther[i]   = b.y;
        c.vx[i]        = b.x - a.x;
        c.vy[i]        = b.y - a.y;
        const float vv = c.vx[i] * c.vx[i] + c.vy[i] * c.vy[i];
        c.invVv[i]     = vv > 1e-6f ? (1.0f / vv) : 0.0f;
        c.slopeXy[i]   = (std::fabsf(c.vy[i]) > 1e-6f) ? (c.vx[i] / c.vy[i]) : 0.0f;
    }
}

STUDIO_ALWAYS_INLINE float sd_poly_cached(float px, float py, int count, const PolyEdgeCache& c)
{
    float minD2 = 1e9f;
    bool inside = false;
    for (int i = 0; i < count; ++i) {
        const float wx = px - c.ax[i];
        const float wy = py - c.ay[i];
        const float t  = clamp01((wx * c.vx[i] + wy * c.vy[i]) * c.invVv[i]);
        const float dx = wx - c.vx[i] * t;
        const float dy = wy - c.vy[i] * t;
        const float d2 = dx * dx + dy * dy;
        if (d2 < minD2) {
            minD2 = d2;
        }
        if (((c.ay[i] > py) != (c.ayOther[i] > py)) && (wx < wy * c.slopeXy[i])) {
            inside = !inside;
        }
    }
    const float d = fast_sqrtf(minD2);
    return inside ? -d : d;
}

float sd_poly(float px, float py, const Vec2* pts, int count)
{
    float minD2 = 1e9f;
    bool inside = false;
    for (int i = 0, j = count - 1; i < count; j = i++) {
        const Vec2& a  = pts[j];
        const Vec2& b  = pts[i];
        const float d2 = dist_seg_sq(px, py, a, b);
        if (d2 < minD2) {
            minD2 = d2;
        }
        if (((a.y > py) != (b.y > py)) && (px < (b.x - a.x) * (py - a.y) / (b.y - a.y) + a.x)) {
            inside = !inside;
        }
    }
    const float d = fast_sqrtf(minD2);
    return inside ? -d : d;
}

void stroke_line_face(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR, float sinR, Vec2 a, Vec2 b,
                      float lineWidth, StudioRgb col, float alpha)
{
    if (alpha <= 0.005f || lineWidth <= 0.2f) {
        return;
    }
    const float halfLw = lineWidth * 0.5f;
    const float pad    = halfLw + 1.5f;
    int sx0, sy0, sx1, sy1;
    face_aabb_to_screen(faceCx, faceCy, cosR, sinR, std::min(a.x, b.x) - pad, std::max(a.x, b.x) + pad,
                        std::min(a.y, b.y) - pad, std::max(a.y, b.y) + pad, sx0, sy0, sx1, sy1);
    sy0 = std::max(sy0, rt.y0);
    sy1 = std::min(sy1, rt.y1);
    if (sy0 > sy1) {
        return;
    }
    const float vx         = b.x - a.x;
    const float vy         = b.y - a.y;
    const float vv         = vx * vx + vy * vy;
    const float invVv      = vv > 1e-6f ? (1.0f / vv) : 0.0f;
    const float maxCheckR2 = (halfLw + 1.2f) * (halfLw + 1.2f);
    const float alpha255   = alpha * 255.0f;

    for (int y = sy0; y <= sy1; ++y) {
        uint16_t* row   = rt.buf + (y - rt.y0) * StudioAvatar::kWidth;
        const float dx0 = (sx0 + 0.5f) - faceCx;
        const float dy0 = (y + 0.5f) - faceCy;
        float fx        = dx0 * cosR + dy0 * sinR;
        float fy        = -dx0 * sinR + dy0 * cosR;
        for (int x = sx0; x <= sx1; ++x) {
            const float wx = fx - a.x;
            const float wy = fy - a.y;
            const float t  = clamp01((wx * vx + wy * vy) * invVv);
            const float dx = wx - vx * t;
            const float dy = wy - vy * t;
            const float d2 = dx * dx + dy * dy;
            if (d2 <= maxCheckR2) {
                const float cov = clamp01(0.5f - (fast_sqrtf(d2) - halfLw));
                if (cov > 0.005f) {
                    blend_row_px(row, x, col, static_cast<int>(cov * alpha255 + 0.5f));
                }
            }
            fx += cosR;
            fy -= sinR;
        }
    }
}

void stroke_polyline_face(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR, float sinR,
                          const Vec2* pts, int count, float lineWidth, StudioRgb col, float alpha, bool closed = false)
{
    if (count < 2 || alpha <= 0.005f || lineWidth <= 0.2f) {
        return;
    }
    if (count == 2 && !closed) {
        stroke_line_face(rt, faceCx, faceCy, cosR, sinR, pts[0], pts[1], lineWidth, col, alpha);
        return;
    }
    const float halfLw = lineWidth * 0.5f;
    float minFx = pts[0].x, maxFx = pts[0].x;
    float minFy = pts[0].y, maxFy = pts[0].y;
    for (int i = 1; i < count; ++i) {
        if (pts[i].x < minFx) minFx = pts[i].x;
        if (pts[i].x > maxFx) maxFx = pts[i].x;
        if (pts[i].y < minFy) minFy = pts[i].y;
        if (pts[i].y > maxFy) maxFy = pts[i].y;
    }
    const float pad = halfLw + 1.5f;
    int sx0, sy0, sx1, sy1;
    face_aabb_to_screen(faceCx, faceCy, cosR, sinR, minFx - pad, maxFx + pad, minFy - pad, maxFy + pad, sx0, sy0, sx1,
                        sy1);
    sy0 = std::max(sy0, rt.y0);
    sy1 = std::min(sy1, rt.y1);
    if (sy0 > sy1) {
        return;
    }
    const float maxCheckR2  = (halfLw + 1.2f) * (halfLw + 1.2f);
    const float solidCoreR2 = (halfLw > 0.55f) ? ((halfLw - 0.55f) * (halfLw - 0.55f)) : -1.0f;
    const int segEnd        = closed ? count : count - 1;
    const float alpha255    = alpha * 255.0f;

    if (rt.work && segEnd <= StudioWorkMem::kMaxCachedSegs) {
        StudioWorkMem& w = *rt.work;
        const float fPad = halfLw + 1.3f;
        for (int i = 0; i < segEnd; ++i) {
            const Vec2& a  = pts[i];
            const Vec2& b  = pts[(i + 1) % count];
            w.seg_ax[i]    = a.x;
            w.seg_ay[i]    = a.y;
            w.seg_vx[i]    = b.x - a.x;
            w.seg_vy[i]    = b.y - a.y;
            const float vv = w.seg_vx[i] * w.seg_vx[i] + w.seg_vy[i] * w.seg_vy[i];
            w.seg_inv_vv[i] = vv > 1e-6f ? (1.0f / vv) : 0.0f;
            w.seg_fx0[i]    = std::min(a.x, b.x) - fPad;
            w.seg_fx1[i]    = std::max(a.x, b.x) + fPad;
            w.seg_fy0[i]    = std::min(a.y, b.y) - fPad;
            w.seg_fy1[i]    = std::max(a.y, b.y) + fPad;
            int tx0, ty0, tx1, ty1;
            face_aabb_to_screen(faceCx, faceCy, cosR, sinR, w.seg_fx0[i], w.seg_fx1[i], w.seg_fy0[i], w.seg_fy1[i], tx0,
                                ty0, tx1, ty1);
            w.seg_sx0[i] = static_cast<int16_t>(tx0);
            w.seg_sx1[i] = static_cast<int16_t>(tx1);
            w.seg_sy0[i] = static_cast<int16_t>(ty0);
            w.seg_sy1[i] = static_cast<int16_t>(ty1);
        }

        for (int y = sy0; y <= sy1; ++y) {
            int rowCnt = 0;
            int rowX0  = sx1 + 1;
            int rowX1  = sx0 - 1;
            for (int i = 0; i < segEnd; ++i) {
                if (y >= w.seg_sy0[i] && y <= w.seg_sy1[i]) {
                    w.row_segs[rowCnt++] = static_cast<uint8_t>(i);
                    if (w.seg_sx0[i] < rowX0) rowX0 = w.seg_sx0[i];
                    if (w.seg_sx1[i] > rowX1) rowX1 = w.seg_sx1[i];
                }
            }
            if (rowCnt == 0) {
                continue;
            }
            rowX0 = std::max(sx0, rowX0);
            rowX1 = std::min(sx1, rowX1);
            if (rowX0 > rowX1) {
                continue;
            }
            uint16_t* row   = rt.buf + (y - rt.y0) * StudioAvatar::kWidth;
            const float dx0 = (rowX0 + 0.5f) - faceCx;
            const float dy0 = (y + 0.5f) - faceCy;
            float fx        = dx0 * cosR + dy0 * sinR;
            float fy        = -dx0 * sinR + dy0 * cosR;
            for (int x = rowX0; x <= rowX1; ++x) {
                float minD2 = maxCheckR2 + 1.0f;
                for (int r = 0; r < rowCnt; ++r) {
                    const int i = w.row_segs[r];
                    if (fx < w.seg_fx0[i] || fx > w.seg_fx1[i] || fy < w.seg_fy0[i] || fy > w.seg_fy1[i]) {
                        continue;
                    }
                    const float wx = fx - w.seg_ax[i];
                    const float wy = fy - w.seg_ay[i];
                    const float t  = clamp01((wx * w.seg_vx[i] + wy * w.seg_vy[i]) * w.seg_inv_vv[i]);
                    const float dx = wx - w.seg_vx[i] * t;
                    const float dy = wy - w.seg_vy[i] * t;
                    const float d2 = dx * dx + dy * dy;
                    if (d2 < minD2) {
                        minD2 = d2;
                    }
                }
                if (minD2 <= solidCoreR2) {
                    blend_row_px(row, x, col, static_cast<int>(alpha255 + 0.5f));
                } else if (minD2 <= maxCheckR2) {
                    const float dist = fast_sqrtf(minD2) - halfLw;
                    const float cov  = clamp01(0.5f - dist);
                    if (cov > 0.005f) {
                        blend_row_px(row, x, col, static_cast<int>(cov * alpha255 + 0.5f));
                    }
                }
                fx += cosR;
                fy -= sinR;
            }
        }
        return;
    }

    for (int y = sy0; y <= sy1; ++y) {
        uint16_t* row   = rt.buf + (y - rt.y0) * StudioAvatar::kWidth;
        const float dx0 = (sx0 + 0.5f) - faceCx;
        const float dy0 = (y + 0.5f) - faceCy;
        float fx        = dx0 * cosR + dy0 * sinR;
        float fy        = -dx0 * sinR + dy0 * cosR;
        for (int x = sx0; x <= sx1; ++x) {
            float minD2 = maxCheckR2 + 1.0f;
            for (int i = 0; i < segEnd; ++i) {
                const Vec2& a  = pts[i];
                const Vec2& b  = pts[(i + 1) % count];
                const float d2 = dist_seg_sq(fx, fy, a, b);
                if (d2 < minD2) {
                    minD2 = d2;
                }
            }
            if (minD2 <= solidCoreR2) {
                blend_row_px(row, x, col, static_cast<int>(alpha255 + 0.5f));
            } else if (minD2 <= maxCheckR2) {
                const float dist = fast_sqrtf(minD2) - halfLw;
                const float cov  = clamp01(0.5f - dist);
                if (cov > 0.005f) {
                    blend_row_px(row, x, col, static_cast<int>(cov * alpha255 + 0.5f));
                }
            }
            fx += cosR;
            fy -= sinR;
        }
    }
}

void stroke_quad_face(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR, float sinR, Vec2 p0, Vec2 p1,
                      Vec2 p2, float lineWidth, StudioRgb col, float alpha)
{
    const float cdx   = p2.x - p0.x;
    const float cdy   = p2.y - p0.y;
    const float lenSq = cdx * cdx + cdy * cdy;
    const int steps   = (lenSq <= 144.0f) ? 2 : (lenSq <= 900.0f ? 4 : 6);
    const float invS  = 1.0f / static_cast<float>(steps);
    Vec2 pts[7];
    for (int i = 0; i <= steps; ++i) {
        const float t = static_cast<float>(i) * invS;
        const float u = 1.0f - t;
        pts[i].x      = u * u * p0.x + 2.0f * u * t * p1.x + t * t * p2.x;
        pts[i].y      = u * u * p0.y + 2.0f * u * t * p1.y + t * t * p2.y;
    }
    stroke_polyline_face(rt, faceCx, faceCy, cosR, sinR, pts, steps + 1, lineWidth, col, alpha);
}

void fill_poly_face(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR, float sinR, const Vec2* pts,
                    int count, StudioRgb col, float alpha)
{
    if (count < 3 || alpha <= 0.005f) {
        return;
    }

    if (rt.work && count <= StudioWorkMem::kMaxPolyVerts) {
        StudioWorkMem& w = *rt.work;
        float minY = 1e9f, maxY = -1e9f;
        for (int i = 0; i < count; ++i) {
            const float sx = faceCx + pts[i].x * cosR - pts[i].y * sinR;
            const float sy = faceCy + pts[i].x * sinR + pts[i].y * cosR;
            w.poly_svx[i]  = sx;
            w.poly_svy[i]  = sy;
            if (sy < minY) minY = sy;
            if (sy > maxY) maxY = sy;
        }
        const int sy0 = std::max(rt.y0, static_cast<int>(std::floorf(minY)));
        const int sy1 = std::min(rt.y1, static_cast<int>(std::floorf(maxY)));
        if (sy0 > sy1) {
            return;
        }
        for (int i = 0, j = count - 1; i < count; j = i++) {
            const float dy   = w.poly_svy[i] - w.poly_svy[j];
            w.poly_inv_dy[i] = (std::fabsf(dy) > 1e-6f) ? ((w.poly_svx[i] - w.poly_svx[j]) / dy) : 0.0f;
        }

        const int alpha255       = static_cast<int>(alpha * 255.0f + 0.5f);
        const bool opaqueAlpha   = alpha255 >= 254;
        const uint16_t solid565  = pack_rgb565_fast(col.r, col.g, col.b);

        for (int py = sy0; py <= sy1; ++py) {
            int rowMinX = StudioAvatar::kWidth;
            int rowMaxX = -1;
            for (int sub = 0; sub < 2; ++sub) {
                const float subY = static_cast<float>(py) + (sub == 0 ? 0.25f : 0.75f);
                int nx           = 0;
                for (int i = 0, j = count - 1; i < count; j = i++) {
                    const float ay = w.poly_svy[j];
                    const float by = w.poly_svy[i];
                    if ((ay <= subY && by > subY) || (by <= subY && ay > subY)) {
                        w.poly_xs[nx++] = w.poly_svx[j] + (subY - ay) * w.poly_inv_dy[i];
                    }
                }
                for (int i = 1; i < nx; ++i) {
                    const float key = w.poly_xs[i];
                    int k           = i - 1;
                    while (k >= 0 && w.poly_xs[k] > key) {
                        w.poly_xs[k + 1] = w.poly_xs[k];
                        --k;
                    }
                    w.poly_xs[k + 1] = key;
                }
                for (int k = 0; k + 1 < nx; k += 2) {
                    const float xStart = std::max(0.0f, w.poly_xs[k]);
                    const float xEnd   = std::min(static_cast<float>(StudioAvatar::kWidth), w.poly_xs[k + 1]);
                    if (xEnd <= xStart) {
                        continue;
                    }
                    const int ix0 = static_cast<int>(xStart);
                    const int ix1 = std::min(StudioAvatar::kWidth - 1, static_cast<int>(std::ceilf(xEnd)) - 1);
                    if (ix0 > ix1) {
                        continue;
                    }
                    if (ix0 < rowMinX) rowMinX = ix0;
                    if (ix1 > rowMaxX) rowMaxX = ix1;
                    if (ix0 == ix1) {
                        const float ov = xEnd - xStart;
                        w.row_cov[ix0] += static_cast<uint16_t>(ov * 128.0f + 0.5f);
                    } else {
                        const float ovL = static_cast<float>(ix0 + 1) - xStart;
                        w.row_cov[ix0] += static_cast<uint16_t>(ovL * 128.0f + 0.5f);
                        for (int x = ix0 + 1; x < ix1; ++x) {
                            w.row_cov[x] += 128;
                        }
                        const float ovR = xEnd - static_cast<float>(ix1);
                        w.row_cov[ix1] += static_cast<uint16_t>(ovR * 128.0f + 0.5f);
                    }
                }
            }
            if (rowMinX <= rowMaxX) {
                uint16_t* row = rt.buf + (py - rt.y0) * StudioAvatar::kWidth;
                for (int x = rowMinX; x <= rowMaxX; ++x) {
                    const uint16_t cov = w.row_cov[x];
                    if (cov > 0) {
                        w.row_cov[x] = 0;
                        if (opaqueAlpha && cov >= 255) {
                            row[x] = solid565;
                        } else {
                            const int a255 = std::min(255, (static_cast<int>(cov) * alpha255 + 128) >> 8);
                            blend_row_px(row, x, col, a255);
                        }
                    }
                }
            }
        }
        return;
    }

    float minFx = pts[0].x, maxFx = pts[0].x;
    float minFy = pts[0].y, maxFy = pts[0].y;
    for (int i = 1; i < count; ++i) {
        if (pts[i].x < minFx) minFx = pts[i].x;
        if (pts[i].x > maxFx) maxFx = pts[i].x;
        if (pts[i].y < minFy) minFy = pts[i].y;
        if (pts[i].y > maxFy) maxFy = pts[i].y;
    }
    int sx0, sy0, sx1, sy1;
    face_aabb_to_screen(faceCx, faceCy, cosR, sinR, minFx - 1.5f, maxFx + 1.5f, minFy - 1.5f, maxFy + 1.5f, sx0, sy0,
                        sx1, sy1);
    sy0 = std::max(sy0, rt.y0);
    sy1 = std::min(sy1, rt.y1);
    if (sy0 > sy1) {
        return;
    }

    const float alpha255 = alpha * 255.0f;
    for (int y = sy0; y <= sy1; ++y) {
        uint16_t* row   = rt.buf + (y - rt.y0) * StudioAvatar::kWidth;
        const float dx0 = (sx0 + 0.5f) - faceCx;
        const float dy0 = (y + 0.5f) - faceCy;
        float fx        = dx0 * cosR + dy0 * sinR;
        float fy        = -dx0 * sinR + dy0 * cosR;
        for (int x = sx0; x <= sx1; ++x) {
            const float d   = sd_poly(fx, fy, pts, count);
            const float cov = clamp01(0.5f - d);
            if (cov > 0.005f) {
                blend_row_px(row, x, col, static_cast<int>(cov * alpha255 + 0.5f));
            }
            fx += cosR;
            fy -= sinR;
        }
    }
}

void fill_round_rect_face(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR, float sinR, float x,
                          float y, float w, float h, float r, StudioRgb col, float alpha)
{
    if (w <= 0.5f || h <= 0.5f || alpha <= 0.005f) {
        return;
    }
    const float cx = x + w * 0.5f;
    const float cy = y + h * 0.5f;
    const float hw = w * 0.5f;
    const float hh = h * 0.5f;
    int sx0, sy0, sx1, sy1;
    face_aabb_to_screen(faceCx, faceCy, cosR, sinR, x - 1.5f, x + w + 1.5f, y - 1.5f, y + h + 1.5f, sx0, sy0, sx1, sy1);
    sy0 = std::max(sy0, rt.y0);
    sy1 = std::min(sy1, rt.y1);
    if (sy0 > sy1) {
        return;
    }
    const float alpha255 = alpha * 255.0f;
    for (int py = sy0; py <= sy1; ++py) {
        uint16_t* row   = rt.buf + (py - rt.y0) * StudioAvatar::kWidth;
        const float dx0 = (sx0 + 0.5f) - faceCx;
        const float dy0 = (py + 0.5f) - faceCy;
        float fx        = dx0 * cosR + dy0 * sinR;
        float fy        = -dx0 * sinR + dy0 * cosR;
        for (int px = sx0; px <= sx1; ++px) {
            const float d   = sd_round_rect(fx - cx, fy - cy, hw, hh, r);
            const float cov = clamp01(0.5f - d);
            if (cov > 0.005f) {
                blend_row_px(row, px, col, static_cast<int>(cov * alpha255 + 0.5f));
            }
            fx += cosR;
            fy -= sinR;
        }
    }
}

void stroke_round_rect_face(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR, float sinR, float x,
                            float y, float w, float h, float r, float lw, StudioRgb col, float alpha)
{
    if (w <= 0.5f || h <= 0.5f || alpha <= 0.005f) {
        return;
    }
    const float cx     = x + w * 0.5f;
    const float cy     = y + h * 0.5f;
    const float hw     = w * 0.5f;
    const float hh     = h * 0.5f;
    const float halfLw = lw * 0.5f;
    const float pad    = halfLw + 1.5f;
    int sx0, sy0, sx1, sy1;
    face_aabb_to_screen(faceCx, faceCy, cosR, sinR, x - pad, x + w + pad, y - pad, y + h + pad, sx0, sy0, sx1, sy1);
    sy0 = std::max(sy0, rt.y0);
    sy1 = std::min(sy1, rt.y1);
    if (sy0 > sy1) {
        return;
    }
    const float alpha255 = alpha * 255.0f;
    for (int py = sy0; py <= sy1; ++py) {
        uint16_t* row   = rt.buf + (py - rt.y0) * StudioAvatar::kWidth;
        const float dx0 = (sx0 + 0.5f) - faceCx;
        const float dy0 = (py + 0.5f) - faceCy;
        float fx        = dx0 * cosR + dy0 * sinR;
        float fy        = -dx0 * sinR + dy0 * cosR;
        for (int px = sx0; px <= sx1; ++px) {
            const float d   = std::fabsf(sd_round_rect(fx - cx, fy - cy, hw, hh, r)) - halfLw;
            const float cov = clamp01(0.5f - d);
            if (cov > 0.005f) {
                blend_row_px(row, px, col, static_cast<int>(cov * alpha255 + 0.5f));
            }
            fx += cosR;
            fy -= sinR;
        }
    }
}

template <bool Outline>
void fill_ellipse_face_impl(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR, float sinR, float cx,
                            float cy, float rx, float ry, float rot, StudioRgb col, float alpha, float lw,
                            StudioRgb strokeCol)
{
    const float ce   = std::cosf(rot);
    const float se   = std::sinf(rot);
    const float padR = Outline ? (lw * 0.5f + 1.8f) : 1.0f;
    const float prx  = rx + padR;
    const float pry  = ry + padR;
    const float ex   = fast_sqrtf(prx * prx * ce * ce + pry * pry * se * se) + 0.5f;
    const float ey   = fast_sqrtf(prx * prx * se * se + pry * pry * ce * ce) + 0.5f;
    int sx0, sy0, sx1, sy1;
    face_aabb_to_screen(faceCx, faceCy, cosR, sinR, cx - ex, cx + ex, cy - ey, cy + ey, sx0, sy0, sx1, sy1);
    sy0 = std::max(sy0, rt.y0);
    sy1 = std::min(sy1, rt.y1);
    if (sy0 > sy1) {
        return;
    }
    const EllipseInv einv = make_ellipse_inv(rx, ry);
    const float maxInv    = std::max(einv.invRx, einv.invRy);
    const float outScale  = 1.0f + (Outline ? (1.5f + lw * 0.5f) : 0.70f) * maxInv;
    const float q2Max     = outScale * outScale;
    const float inScale   = (!Outline && einv.minR > 1.2f) ? std::max(0.0f, 1.0f - 0.65f * maxInv) : 0.0f;
    const float q2Min     = (inScale > 0.0f) ? (inScale * inScale) : -1.0f;
    const float alpha255  = alpha * 255.0f;
    const int fullA255    = static_cast<int>(alpha255 + 0.5f);
    const bool drawFill   = alpha > 0.005f;
    const float halfLw    = lw * 0.5f;

    const float dux   = cosR * ce - sinR * se;
    const float duy   = -cosR * se - sinR * ce;
    const float dqx   = dux * einv.invRx;
    const float dqy   = duy * einv.invRy;
    const float qA    = dqx * dqx + dqy * dqy;
    const float invQA = (qA > 1e-12f) ? (1.0f / qA) : 0.0f;

    for (int py = sy0; py <= sy1; ++py) {
        const float dx0  = (sx0 + 0.5f) - faceCx;
        const float dy0  = (py + 0.5f) - faceCy;
        const float fx0  = dx0 * cosR + dy0 * sinR;
        const float fy0  = -dx0 * sinR + dy0 * cosR;
        const float lx0  = fx0 - cx;
        const float ly0  = fy0 - cy;
        const float qx0  = (lx0 * ce + ly0 * se) * einv.invRx;
        const float qy0  = (-lx0 * se + ly0 * ce) * einv.invRy;
        const float qB   = qx0 * dqx + qy0 * dqy;
        const float qC   = qx0 * qx0 + qy0 * qy0 - q2Max;
        const float disc = qB * qB - qA * qC;
        if (disc <= 0.0f) {
            continue;
        }
        const float sq = std::sqrtf(disc);
        const int xL   = std::max(sx0, sx0 + static_cast<int>(std::floorf((-qB - sq) * invQA)));
        const int xR   = std::min(sx1, sx0 + static_cast<int>(std::ceilf((-qB + sq) * invQA)));
        if (xL > xR) {
            continue;
        }

        uint16_t* row  = rt.buf + (py - rt.y0) * StudioAvatar::kWidth;
        const float dt = static_cast<float>(xL - sx0);
        float fx       = fx0 + dt * cosR;
        float fy       = fy0 - dt * sinR;
        for (int px = xL; px <= xR; ++px) {
            const float lx = fx - cx;
            const float ly = fy - cy;
            const float ux = lx * ce + ly * se;
            const float uy = -lx * se + ly * ce;
            const float qx = ux * einv.invRx;
            const float qy = uy * einv.invRy;
            const float q2 = qx * qx + qy * qy;
            if (q2 <= q2Max) {
                if constexpr (!Outline) {
                    if (q2 < q2Min) {
                        blend_row_px(row, px, col, fullA255);
                    } else {
                        const float d   = sd_ellipse_fast(ux, uy, einv);
                        const float cov = clamp01(0.5f - d);
                        if (cov > 0.005f) {
                            blend_row_px(row, px, col, static_cast<int>(cov * alpha255 + 0.5f));
                        }
                    }
                } else {
                    const float d = sd_ellipse_fast(ux, uy, einv);
                    if (drawFill) {
                        const float cov = clamp01(0.5f - d);
                        if (cov > 0.005f) {
                            blend_row_px(row, px, col, static_cast<int>(cov * alpha255 + 0.5f));
                        }
                    }
                    const float ds   = std::fabsf(d) - halfLw;
                    const float covS = clamp01(0.5f - ds);
                    if (covS > 0.005f) {
                        blend_row_px(row, px, strokeCol, static_cast<int>(covS * 255.0f + 0.5f));
                    }
                }
            }
            fx += cosR;
            fy -= sinR;
        }
    }
}

void fill_ellipse_face(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR, float sinR, float cx,
                       float cy, float rx, float ry, float rot, StudioRgb col, float alpha, bool outline = false,
                       float lw = 2.0f, StudioRgb strokeCol = {})
{
    if (rx <= 0.2f || ry <= 0.2f || (alpha <= 0.005f && !outline)) {
        return;
    }
    if (outline) {
        fill_ellipse_face_impl<true>(rt, faceCx, faceCy, cosR, sinR, cx, cy, rx, ry, rot, col, alpha, lw, strokeCol);
    } else {
        fill_ellipse_face_impl<false>(rt, faceCx, faceCy, cosR, sinR, cx, cy, rx, ry, rot, col, alpha, lw, strokeCol);
    }
}

inline void fill_circle_face(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR, float sinR, float cx,
                             float cy, float r, StudioRgb col, float alpha)
{
    fill_ellipse_face(rt, faceCx, faceCy, cosR, sinR, cx, cy, r, r, 0.0f, col, alpha);
}

void build_star4_poly(float cx, float cy, float rOuter, float rInner, float angle, Vec2 out[8])
{
    const float ca = std::cosf(angle);
    const float sa = std::sinf(angle);
    for (int i = 0; i < 8; ++i) {
        const float r  = (i & 1) == 0 ? rOuter : rInner;
        const float a  = i * (kPi * 0.25f);
        const float px = std::cosf(a) * r;
        const float py = std::sinf(a) * r;
        out[i]         = {cx + px * ca - py * sa, cy + px * sa + py * ca};
    }
}

inline Vec2 cubic_bezier(Vec2 p0, Vec2 p1, Vec2 p2, Vec2 p3, float t)
{
    const float u  = 1.0f - t;
    const float u2 = u * u;
    const float t2 = t * t;
    return {
        u2 * u * p0.x + 3.0f * u2 * t * p1.x + 3.0f * u * t2 * p2.x + t2 * t * p3.x,
        u2 * u * p0.y + 3.0f * u2 * t * p1.y + 3.0f * u * t2 * p2.y + t2 * t * p3.y,
    };
}

void build_heart_poly(float cx, float cy, float size, float angle, Vec2 out[24])
{
    const float s  = size * 0.52f;
    const float ca = std::cosf(angle);
    const float sa = std::sinf(angle);
    auto xform     = [&](Vec2 p) -> Vec2 { return {cx + p.x * ca - p.y * sa, cy + p.x * sa + p.y * ca}; };

    const Vec2 b0 = {0.0f, 0.92f * s};
    const Vec2 b1 = {-1.15f * s, 0.22f * s};
    const Vec2 b2 = {-1.18f * s, -0.78f * s};
    const Vec2 b3 = {-0.45f * s, -0.85f * s};
    const Vec2 c1 = {-0.12f * s, -0.88f * s};
    const Vec2 c2 = {0.0f, -0.52f * s};
    const Vec2 c3 = {0.0f, -0.42f * s};

    int idx = 0;
    for (int i = 0; i < 7; ++i) {
        out[idx++] = xform(cubic_bezier(b0, b1, b2, b3, i / 7.0f));
    }
    for (int i = 0; i < 5; ++i) {
        out[idx++] = xform(cubic_bezier(b3, c1, c2, c3, i / 5.0f));
    }
    for (int i = 0; i < 5; ++i) {
        const Vec2 p = cubic_bezier(b3, c1, c2, c3, 1.0f - i / 5.0f);
        out[idx++]   = xform({-p.x, p.y});
    }
    for (int i = 0; i < 7; ++i) {
        const Vec2 p = cubic_bezier(b0, b1, b2, b3, 1.0f - i / 7.0f);
        out[idx++]   = xform({-p.x, p.y});
    }
}

void build_teardrop_poly(float bx, float dropY, Vec2 out[12])
{
    const Vec2 top = {bx, dropY - 12.0f};
    const Vec2 bot = {bx, dropY + 10.0f};
    int idx        = 0;
    for (int i = 0; i < 6; ++i) {
        out[idx++] = cubic_bezier(top, {bx + 9.0f, dropY - 1.0f}, {bx + 9.0f, dropY + 10.0f}, bot, i / 6.0f);
    }
    for (int i = 0; i < 6; ++i) {
        out[idx++] = cubic_bezier(bot, {bx - 9.0f, dropY + 10.0f}, {bx - 9.0f, dropY - 1.0f}, top, i / 6.0f);
    }
}

// Compact 5x7 ASCII glyph bitmap (columns MSB=row0..row6) for HUD engineering pill
const uint8_t* font5x7_glyph(char ch)
{
    static constexpr uint8_t kSpace[5]  = {0x00, 0x00, 0x00, 0x00, 0x00};
    static constexpr uint8_t kSlash[5]  = {0x20, 0x10, 0x08, 0x04, 0x02};
    static constexpr uint8_t kDash[5]   = {0x08, 0x08, 0x08, 0x08, 0x08};
    static constexpr uint8_t kDot[5]    = {0x00, 0x60, 0x60, 0x00, 0x00};
    static constexpr uint8_t kColon[5]  = {0x00, 0x36, 0x36, 0x00, 0x00};
    static constexpr uint8_t kDigits[10][5] = {
        {0x3E, 0x51, 0x49, 0x45, 0x3E},  // 0
        {0x00, 0x42, 0x7F, 0x40, 0x00},  // 1
        {0x42, 0x61, 0x51, 0x49, 0x46},  // 2
        {0x21, 0x41, 0x45, 0x4B, 0x31},  // 3
        {0x18, 0x14, 0x12, 0x7F, 0x10},  // 4
        {0x27, 0x45, 0x45, 0x45, 0x39},  // 5
        {0x3C, 0x4A, 0x49, 0x49, 0x30},  // 6
        {0x01, 0x71, 0x09, 0x05, 0x03},  // 7
        {0x36, 0x49, 0x49, 0x49, 0x36},  // 8
        {0x06, 0x49, 0x49, 0x29, 0x1E},  // 9
    };
    static constexpr uint8_t kAlpha[26][5] = {
        {0x7E, 0x11, 0x11, 0x11, 0x7E},  // A
        {0x7F, 0x49, 0x49, 0x49, 0x36},  // B
        {0x3E, 0x41, 0x41, 0x41, 0x22},  // C
        {0x7F, 0x41, 0x41, 0x22, 0x1C},  // D
        {0x7F, 0x49, 0x49, 0x49, 0x41},  // E
        {0x7F, 0x09, 0x09, 0x09, 0x01},  // F
        {0x3E, 0x41, 0x49, 0x49, 0x7A},  // G
        {0x7F, 0x08, 0x08, 0x08, 0x7F},  // H
        {0x00, 0x41, 0x7F, 0x41, 0x00},  // I
        {0x20, 0x40, 0x41, 0x3F, 0x01},  // J
        {0x7F, 0x08, 0x14, 0x22, 0x41},  // K
        {0x7F, 0x40, 0x40, 0x40, 0x40},  // L
        {0x7F, 0x02, 0x0C, 0x02, 0x7F},  // M
        {0x7F, 0x04, 0x08, 0x10, 0x7F},  // N
        {0x3E, 0x41, 0x41, 0x41, 0x3E},  // O
        {0x7F, 0x09, 0x09, 0x09, 0x06},  // P
        {0x3E, 0x41, 0x51, 0x21, 0x5E},  // Q
        {0x7F, 0x09, 0x19, 0x29, 0x46},  // R
        {0x46, 0x49, 0x49, 0x49, 0x31},  // S
        {0x01, 0x01, 0x7F, 0x01, 0x01},  // T
        {0x3F, 0x40, 0x40, 0x40, 0x3F},  // U
        {0x1F, 0x20, 0x40, 0x20, 0x1F},  // V
        {0x3F, 0x40, 0x38, 0x40, 0x3F},  // W
        {0x63, 0x14, 0x08, 0x14, 0x63},  // X
        {0x07, 0x08, 0x70, 0x08, 0x07},  // Y
        {0x61, 0x51, 0x49, 0x45, 0x43},  // Z
    };

    const unsigned char uc = static_cast<unsigned char>(std::toupper(static_cast<unsigned char>(ch)));
    if (uc >= 'A' && uc <= 'Z') {
        return kAlpha[uc - 'A'];
    }
    if (uc >= '0' && uc <= '9') {
        return kDigits[uc - '0'];
    }
    if (uc == '/') return kSlash;
    if (uc == '-' || uc == '_') return kDash;
    if (uc == '.') return kDot;
    if (uc == ':') return kColon;
    return kSpace;
}

// Proxy Feature bridges existing StackChan modifiers (Speaking, Imu, WsCallView, Idle) onto StudioAvatar
class StudioEyeFeature : public Feature {
public:
    StudioEyeFeature(StudioAvatar& owner, bool isLeft) : _owner(owner), _is_left(isLeft)
    {
        _weight = 100;
    }

    void setPosition(const uitk::Vector2i& position) override
    {
        Feature::setPosition(position);
        if (_is_left) {
            _owner.onProxyEyeOffsetChanged(position.x, position.y);
        }
    }

    void setWeight(int weight) override
    {
        Feature::setWeight(weight);
        _owner.onProxyEyeWeightChanged(weight);
    }

    void setRotation(int rotation) override
    {
        Feature::setRotation(rotation);
        _owner.onProxyEyeRotationChanged(rotation);
    }

    void setVisible(bool visible) override
    {
        Feature::setVisible(visible);
        _owner.onProxyFeatureVisibilityChanged();
    }

private:
    StudioAvatar& _owner;
    bool _is_left;
};

class StudioMouthFeature : public Feature {
public:
    explicit StudioMouthFeature(StudioAvatar& owner) : _owner(owner)
    {
    }

    void setWeight(int weight) override
    {
        Feature::setWeight(weight);
        _owner.setSpeechWeight(weight);
    }

    void setVisible(bool visible) override
    {
        Feature::setVisible(visible);
        _owner.onProxyFeatureVisibilityChanged();
    }

private:
    StudioAvatar& _owner;
};

}  // namespace

void StudioAvatar::Spring::step(float dt)
{
    constexpr int kSubsteps = 2;
    const float h           = std::min(dt, 0.05f) / kSubsteps;
    for (int i = 0; i < kSubsteps; ++i) {
        const float force = (target - value) * stiffness;
        const float accel = force - velocity * damping;
        velocity += accel * h;
        value += velocity * h;
    }
}

StudioAvatar::~StudioAvatar()
{
    if (_head_pet_conn >= 0) {
        GetHAL().onHeadPetGesture.disconnect(_head_pet_conn);
        _head_pet_conn = -1;
    }
    if (_pannel && _pannel->get()) {
        lv_obj_remove_event_cb(_pannel->get(), lvglPanelEventCb);
    }
    _key_elements.speechBubble.reset();
    _key_elements.mouth.reset();
    _key_elements.rightEye.reset();
    _key_elements.leftEye.reset();
    if (_lv_img) {
        lv_obj_del(_lv_img);
        _lv_img = nullptr;
    }
    _pannel.reset();
    _strip_fb[0] = nullptr;
    _strip_fb[1] = nullptr;
    _work        = nullptr;
    if (_pool_acquired) {
        _pool_acquired = false;
        release_shared_render_pool();
    }
    if (_fb) {
        heap_caps_free(_fb);
        _fb = nullptr;
    }
}

void StudioAvatar::loadNvsState()
{
    nvs_handle_t handle = 0;
    esp_err_t err       = nvs_open(kNvsNs, NVS_READONLY, &handle);
    if (err == ESP_OK) {
        uint8_t style_val = static_cast<uint8_t>(StudioStyle::Mochi);
        if (nvs_get_u8(handle, kNvsStyle, &style_val) == ESP_OK && style_val <= 2) {
            _config.style = static_cast<StudioStyle>(style_val);
        }
        uint8_t track_val = 1;
        if (nvs_get_u8(handle, kNvsTrack, &track_val) == ESP_OK) {
            _tracking_enabled = (track_val != 0);
        }
        nvs_close(handle);
    } else {
        _config.style     = StudioStyle::Mochi;
        _tracking_enabled = true;
    }

    const StyleDefaults sd = defaults_for_style(_config.style);
    if (!_config.hasCustomAccent) {
        _config.accentColor = sd.accent;
    }
    if (!_config.hasCustomBg) {
        _config.bgColor = sd.bg;
    }
    if (!_config.hasCustomCornerRadius) {
        _config.cornerRadius = default_corner_radius_for_style(_config.style);
    }
    if (!_config.hasCustomGlow) {
        _config.glowIntensity = default_glow_for_style(_config.style);
    }
}

void StudioAvatar::saveStyleNvs(StudioStyle style)
{
    nvs_handle_t handle = 0;
    assert(esp_ptr_internal(&handle));
    if (nvs_open(kNvsNs, NVS_READWRITE, &handle) == ESP_OK) {
        nvs_set_u8(handle, kNvsStyle, static_cast<uint8_t>(style));
        nvs_commit(handle);
        nvs_close(handle);
    }
}

void StudioAvatar::saveTrackNvs(bool enabled)
{
    nvs_handle_t handle = 0;
    assert(esp_ptr_internal(&handle));
    if (nvs_open(kNvsNs, NVS_READWRITE, &handle) == ESP_OK) {
        nvs_set_u8(handle, kNvsTrack, enabled ? 1 : 0);
        nvs_commit(handle);
        nvs_close(handle);
    }
}

void StudioAvatar::initSprings()
{
    const EmotionPreset& p = effective_preset(_config.style, _config.emotion);
    _emotion_elapsed       = 0.0f;
    _gazeX.init(0.0f, 320.0f, 26.0f);
    _gazeY.init(0.0f, 320.0f, 26.0f);
    _headYaw.init(0.0f, 42.0f, 11.5f);
    _headPitch.init(0.0f, 42.0f, 11.5f);
    _headRoll.init(0.0f, 56.0f, 13.0f);

    _eyeWL.init(p.eyeWL, 210.0f, 19.0f);
    _eyeWR.init(p.eyeWR, 210.0f, 19.0f);
    _eyeHL.init(p.eyeHL, 210.0f, 19.0f);
    _eyeHR.init(p.eyeHR, 210.0f, 19.0f);
    _radiusMul.init(p.radiusMul, 190.0f, 20.0f);

    _topLidL.init(p.topLidL, 220.0f, 20.0f);
    _topLidR.init(p.topLidR, 220.0f, 20.0f);
    _topTiltL.init(p.topTiltL, 190.0f, 19.0f);
    _topTiltR.init(p.topTiltR, 190.0f, 19.0f);
    _botLidL.init(p.botLidL, 220.0f, 20.0f);
    _botLidR.init(p.botLidR, 220.0f, 20.0f);
    _botArchL.init(p.botArchL, 200.0f, 19.0f);
    _botArchR.init(p.botArchR, 200.0f, 19.0f);

    _pupilScale.init(p.pupilScale, 250.0f, 20.0f);
    _mouthCurve.init(p.mouthCurve, 210.0f, 20.0f);
    _mouthWidth.init(p.mouthWidth, 210.0f, 20.0f);
    _mouthOpen.init(p.mouthOpen, 340.0f, 24.0f);

    _blush.init(p.blush, 120.0f, 16.0f);
    _tear.init(p.tear, 110.0f, 16.0f);
    _anger.init(p.anger, 150.0f, 18.0f);
    _thinking.init(p.thinking, 130.0f, 17.0f);
    _sleepy.init(p.sleepy, 90.0f, 15.0f);
    _bounce.init(p.bounce, 120.0f, 16.0f);

    _starWeight.init(p.eyeShape == ES_Star ? 1.0f : 0.0f, 240.0f, 18.0f);
    _heartWeight.init(p.eyeShape == ES_Heart ? 1.0f : 0.0f, 240.0f, 18.0f);
    _dizzyWeight.init(p.eyeShape == ES_Dizzy ? 1.0f : 0.0f, 240.0f, 18.0f);
    _styleBlend.init(_config.style == StudioStyle::Mochi ? 1.0f : 0.0f, 160.0f, 20.0f);
}

void StudioAvatar::init(lv_obj_t* parent, const lv_font_t* font)
{
    loadNvsState();
    initSprings();
    _last_update_us = static_cast<uint64_t>(esp_timer_get_time());

    const size_t strip_bytes = static_cast<size_t>(kWidth) * kStripH * sizeof(uint16_t);
    if (!_pool_acquired) {
        acquire_shared_render_pool(_work, _strip_fb, strip_bytes);
        _pool_acquired = true;
    }

    const size_t fb_bytes = static_cast<size_t>(kWidth) * kHeight * sizeof(uint16_t);
    _fb = static_cast<uint16_t*>(heap_caps_aligned_alloc(64, fb_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!_fb) {
        ESP_LOGE(kTag, "Failed to allocate PSRAM framebuffer (%zu bytes)", fb_bytes);
    } else {
        std::memset(_fb, 0, fb_bytes);
        esp_cache_msync(_fb, fb_bytes, ESP_CACHE_MSYNC_FLAG_DIR_C2M);
        ESP_LOGI(kTag, "Allocated PSRAM framebuffer: %zu bytes", fb_bytes);
    }

    _pannel = std::make_unique<uitk::lvgl_cpp::Container>(parent);
    _pannel->align(LV_ALIGN_CENTER, 0, 0);
    _pannel->setSize(kWidth, kHeight);
    _pannel->setRadius(0);
    _pannel->setBorderWidth(0);
    _pannel->setPaddingAll(0);
    _pannel->setBgColor(lv_color_make(_config.bgColor.r, _config.bgColor.g, _config.bgColor.b));
    _pannel->removeFlag(LV_OBJ_FLAG_SCROLLABLE);
    _pannel->addFlag(LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(_pannel->get(), lvglPanelEventCb, LV_EVENT_ALL, this);

    std::memset(&_img_dsc, 0, sizeof(_img_dsc));
    _img_dsc.header.magic  = LV_IMAGE_HEADER_MAGIC;
    _img_dsc.header.cf     = LV_COLOR_FORMAT_RGB565;
    _img_dsc.header.w      = kWidth;
    _img_dsc.header.h      = kHeight;
    _img_dsc.header.stride = kWidth * sizeof(uint16_t);
    _img_dsc.data_size     = fb_bytes;
    _img_dsc.data          = reinterpret_cast<const uint8_t*>(_fb);

    _lv_img = lv_image_create(_pannel->get());
    lv_obj_set_size(_lv_img, kWidth, kHeight);
    lv_obj_align(_lv_img, LV_ALIGN_CENTER, 0, 0);
    lv_obj_remove_flag(_lv_img, LV_OBJ_FLAG_CLICKABLE);
    if (_fb) {
        lv_image_set_src(_lv_img, &_img_dsc);
    }

    _key_elements.leftEye  = std::make_unique<StudioEyeFeature>(*this, true);
    _key_elements.rightEye = std::make_unique<StudioEyeFeature>(*this, false);
    _key_elements.mouth    = std::make_unique<StudioMouthFeature>(*this);
    _key_elements.speechBubble =
        std::make_unique<DefaultSpeechBubble>(_pannel->get(), lv_color_white(), lv_color_hex(0x0B101B), font);

    _head_pet_conn = GetHAL().onHeadPetGesture.connect([this](HeadPetGesture gesture) {
        if (gesture == HeadPetGesture::SwipeForward) {
            _pending_head_swipe.store(1, std::memory_order_release);
        } else if (gesture == HeadPetGesture::SwipeBackward) {
            _pending_head_swipe.store(-1, std::memory_order_release);
        }
    });

    if (_fb) {
        renderFrame();
        lv_obj_invalidate(_lv_img);
    }
}

uitk::lvgl_cpp::Container* StudioAvatar::getPanel() const
{
    return _pannel ? _pannel.get() : nullptr;
}

void StudioAvatar::lvglPanelEventCb(lv_event_t* e)
{
    auto* self = static_cast<StudioAvatar*>(lv_event_get_user_data(e));
    if (self) {
        self->handlePanelEvent(e);
    }
}

void StudioAvatar::handlePanelEvent(lv_event_t* e)
{
    const lv_event_code_t code = lv_event_get_code(e);
    lv_indev_t* indev          = lv_event_get_indev(e);
    lv_point_t pt              = {0, 0};
    if (indev) {
        lv_indev_get_point(indev, &pt);
    }

    if (code == LV_EVENT_PRESSED) {
        _touch_active     = true;
        _touch_moved      = false;
        _long_press_fired = false;
        _touch_down_ms    = GetHAL().millis();
        _touch_down_x     = pt.x;
        _touch_down_y     = pt.y;
    } else if (code == LV_EVENT_PRESSING && _touch_active) {
        if (std::abs(pt.x - _touch_down_x) > 18 || std::abs(pt.y - _touch_down_y) > 18) {
            _touch_moved = true;
        }
        const uint32_t held = GetHAL().millis() - _touch_down_ms;
        if (!_touch_moved && !_long_press_fired && held >= 600) {
            _long_press_fired   = true;
            const bool trackOn  = toggleTracking(true);
            mclog::tagInfo(kTag, "long_press x={} y={} dur_ms={} -> tracking={}", static_cast<int>(pt.x),
                           static_cast<int>(pt.y), held, trackOn ? 1 : 0);
            onLongPress.emit();
        }
    } else if (code == LV_EVENT_RELEASED && _touch_active) {
        const uint32_t held = GetHAL().millis() - _touch_down_ms;
        if (!_long_press_fired && !_touch_moved && held < 600) {
            const bool xiaozhi_ready = hal_bridge::is_xiaozhi_mode() && hal_bridge::is_xiaozhi_ready();
            if (!xiaozhi_ready) {
                nextEmotion(true);
            }
            mclog::tagInfo(kTag, "tap x={} y={} dur_ms={} xiaozhi_ready={} -> emotion={}", static_cast<int>(pt.x),
                           static_cast<int>(pt.y), held, xiaozhi_ready ? 1 : 0, emotionHudLabel(_config.emotion));
            onSingleTap.emit();
        }
        _touch_active = false;
    } else if (code == LV_EVENT_PRESS_LOST) {
        _touch_active = false;
    }
}

void StudioAvatar::onProxyFeatureVisibilityChanged()
{
    if (!_lv_img || !_key_elements.leftEye || !_key_elements.rightEye || !_key_elements.mouth) {
        return;
    }
    const bool all_hidden =
        !_key_elements.leftEye->getVisible() && !_key_elements.rightEye->getVisible() &&
        !_key_elements.mouth->getVisible();
    if (all_hidden) {
        lv_obj_add_flag(_lv_img, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_remove_flag(_lv_img, LV_OBJ_FLAG_HIDDEN);
    }
}

void StudioAvatar::onProxyEyeOffsetChanged(int ox, int oy)
{
    _proxy_gaze_x = clampf(static_cast<float>(ox) / 24.0f, -0.6f, 0.6f);
    _proxy_gaze_y = clampf(static_cast<float>(oy) / 20.0f, -0.6f, 0.6f);
}

void StudioAvatar::onProxyEyeWeightChanged(int weight)
{
    // StudioAvatar runs native organic blink at 50 Hz; keep proxy weight tracked cleanly without jarring snaps.
    (void)weight;
}

void StudioAvatar::onProxyEyeRotationChanged(int rotTenthsDeg)
{
    (void)rotTenthsDeg;
}

void StudioAvatar::applyEmotionTargets(Emotion emotion, Emotion prev, bool isEmotionChange)
{
    const bool isMochi     = (_config.style == StudioStyle::Mochi);
    const EmotionPreset& p = effective_preset(_config.style, emotion);

    if (isEmotionChange && emotion != prev) {
        if (emotion == Emotion::Surprised) {
            _pupilScale.velocity -= 2.2f;
            _eyeHL.velocity += 2.0f;
            _eyeHR.velocity += 2.0f;
        } else if (emotion == Emotion::Excited || emotion == Emotion::Love) {
            _eyeWL.velocity += 1.2f;
            _eyeWR.velocity += 1.2f;
        }
    }

    _eyeWL.set(p.eyeWL);
    _eyeWR.set(p.eyeWR);
    _eyeHL.set(p.eyeHL);
    _eyeHR.set(p.eyeHR);
    _radiusMul.set(p.radiusMul);

    _topLidL.set(p.topLidL);
    _topLidR.set(p.topLidR);
    _topTiltL.set(p.topTiltL);
    _topTiltR.set(p.topTiltR);
    _botLidL.set(p.botLidL);
    _botLidR.set(p.botLidR);
    _botArchL.set(p.botArchL);
    _botArchR.set(p.botArchR);

    _pupilScale.set(p.pupilScale);
    _mouthCurve.set(p.mouthCurve);
    _mouthWidth.set(p.mouthWidth);
    if (_external_mouth < 0.0f) {
        _mouthOpen.set(p.mouthOpen);
    }

    _blush.set(isMochi ? 0.0f : p.blush);
    _tear.set(isMochi ? 0.0f : p.tear);
    _anger.set(isMochi ? 0.0f : p.anger);
    _thinking.set(p.thinking);
    _sleepy.set(p.sleepy);
    _bounce.set(p.bounce);

    _starWeight.set(isMochi ? 0.0f : (p.eyeShape == ES_Star ? 1.0f : 0.0f));
    _heartWeight.set(isMochi ? 0.0f : (p.eyeShape == ES_Heart ? 1.0f : 0.0f));
    _dizzyWeight.set(isMochi ? 0.0f : (p.eyeShape == ES_Dizzy ? 1.0f : 0.0f));
}

void StudioAvatar::setEmotion(const Emotion& emotion)
{
    setEmotion(emotion, emotion != _emotion);
}

void StudioAvatar::setEmotion(const Emotion& emotion, bool showHudBanner)
{
    const Emotion prev = _emotion;
    Avatar::setEmotion(emotion);
    _config.emotion = emotion;
    if (emotion != prev) {
        _emotion_elapsed = 0.0f;
    }

    applyEmotionTargets(emotion, prev, true);

    if (showHudBanner) {
        char buf[36];
        std::snprintf(buf, sizeof(buf), "EMO // %s", emotionHudLabel(emotion));
        showHud(buf);
    }
    mclog::tagInfo(kTag, "emotion={}", emotionHudLabel(emotion));
}

void StudioAvatar::setStyle(StudioStyle style, bool persist, bool showHudBanner)
{
    const StudioStyle prevStyle = _config.style;
    _config.style               = style;
    const StyleDefaults d       = defaults_for_style(style);
    if (!_config.hasCustomAccent) {
        _config.accentColor = d.accent;
    }
    if (!_config.hasCustomBg) {
        _config.bgColor = d.bg;
    }
    if (!_config.hasCustomCornerRadius) {
        _config.cornerRadius = default_corner_radius_for_style(style);
    }
    if (!_config.hasCustomGlow) {
        _config.glowIntensity = default_glow_for_style(style);
    }
    if (_pannel) {
        _pannel->setBgColor(lv_color_make(_config.bgColor.r, _config.bgColor.g, _config.bgColor.b));
    }
    _styleBlend.set(style == StudioStyle::Mochi ? 1.0f : 0.0f);
    if (style != prevStyle) {
        _emotion_elapsed = 0.0f;
    }
    applyEmotionTargets(_config.emotion, _config.emotion, false);

    if (persist) {
        saveStyleNvs(style);
    }
    if (showHudBanner) {
        char buf[36];
        std::snprintf(buf, sizeof(buf), "STYLE // %s", styleName(style));
        showHud(buf);
    }
    mclog::tagInfo(kTag, "style={} persist={}", styleName(style), persist ? 1 : 0);
}

void StudioAvatar::nextStyle(bool persist)
{
    const uint8_t next = (static_cast<uint8_t>(_config.style) + 1) % 3;
    setStyle(static_cast<StudioStyle>(next), persist, true);
}

void StudioAvatar::prevStyle(bool persist)
{
    const uint8_t prev = (static_cast<uint8_t>(_config.style) + 2) % 3;
    setStyle(static_cast<StudioStyle>(prev), persist, true);
}

void StudioAvatar::nextEmotion(bool showHudBanner)
{
    int idx = 0;
    for (int i = 0; i < 12; ++i) {
        if (kEmotionCycleOrder[i] == _emotion) {
            idx = i;
            break;
        }
    }
    const Emotion next = kEmotionCycleOrder[(idx + 1) % 12];
    setEmotion(next, showHudBanner);
}

void StudioAvatar::setGazeTarget(float gx, float gy, bool trackingActive)
{
    std::lock_guard<std::mutex> lock(_gaze_mutex);
    if (trackingActive && !_tracking_enabled) {
        _tracking_live = false;
        _input_gaze_x  = 0.0f;
        _input_gaze_y  = 0.0f;
        return;
    }
    _tracking_live = trackingActive;
    _input_gaze_x  = clampf(gx, -1.0f, 1.0f);
    _input_gaze_y  = clampf(gy, -1.0f, 1.0f);
}

void StudioAvatar::setTrackingEnabled(bool enabled, bool persist, bool showHudBanner, bool notifyTracker)
{
    {
        std::lock_guard<std::mutex> lock(_gaze_mutex);
        _tracking_enabled = enabled;
        if (!enabled) {
            _tracking_live = false;
            _input_gaze_x  = 0.0f;
            _input_gaze_y  = 0.0f;
        }
    }
    if (persist) {
        saveTrackNvs(enabled);
    }
    if (notifyTracker) {
        stackchan::tracking::FaceTracker::getInstance().setEnabled(enabled, false);
    }
    if (showHudBanner) {
        showHud(enabled ? "TRACK // ON" : "TRACK // OFF");
    }
}

bool StudioAvatar::toggleTracking(bool persist)
{
    bool nextEnabled = true;
    {
        std::lock_guard<std::mutex> lock(_gaze_mutex);
        nextEnabled = !_tracking_enabled;
    }
    setTrackingEnabled(nextEnabled, persist, true);
    return nextEnabled;
}

void StudioAvatar::setMouthOpen(float level)
{
    if (level < 0.0f) {
        _external_mouth        = -1.0f;
        const EmotionPreset& p = effective_preset(_config.style, _config.emotion);
        _mouthOpen.set(p.mouthOpen);
    } else {
        _external_mouth = clamp01(level);
        _mouthOpen.set(_external_mouth);
    }
}

void StudioAvatar::setSpeechWeight(int weight)
{
    if (weight > 0) {
        _last_speech_ms = GetHAL().millis();
        setMouthOpen(clamp01(static_cast<float>(weight) / 80.0f));
    } else if (_external_mouth >= 0.0f) {
        // Hold active speech envelope briefly through closed syllables; auto-release happens in update()
        _mouthOpen.set(0.0f);
    }
}

void StudioAvatar::setHeadAngles(float yaw, float pitch, float roll, bool immediate)
{
    _external_head = true;
    _target_yaw    = clampf(yaw, -45.0f, 45.0f);
    _target_pitch  = clampf(pitch, -30.0f, 30.0f);
    _target_roll   = clampf(roll, -25.0f, 25.0f);
    if (immediate) {
        _headYaw.snap(_target_yaw);
        _headPitch.snap(_target_pitch);
        _headRoll.snap(_target_roll);
    }
}

void StudioAvatar::clearHeadAngles()
{
    _external_head = false;
}

void StudioAvatar::triggerBlink(bool doubleChance)
{
    if (_blink_active) {
        return;
    }
    const bool isSpeaking = (_external_mouth >= 0.0f) && (_external_mouth > 0.04f || _mouthOpen.value > 0.04f);
    _blink_active         = true;
    _blink_progress       = 0.0f;
    const float sign      = rand01() > 0.5f ? 1.0f : -1.0f;
    _blink_asym_offset    = sign * (0.04f + rand01() * 0.05f);
    _double_blink_queued  = doubleChance && (rand01() < (isSpeaking ? 0.42f : 0.20f));
}

void StudioAvatar::showHud(const char* text, uint32_t durationMs)
{
    if (!text) {
        return;
    }
    std::snprintf(_hud_text, sizeof(_hud_text), "%s", text);
    _hud_total_ms = std::max<uint32_t>(durationMs, 300);
    _hud_until_ms = GetHAL().millis() + _hud_total_ms;
}

bool StudioAvatar::parseStyleString(const char* str, StudioStyle& out)
{
    if (iequals(str, "classic")) {
        out = StudioStyle::Classic;
        return true;
    }
    if (iequals(str, "cyber")) {
        out = StudioStyle::Cyber;
        return true;
    }
    if (iequals(str, "mochi") || iequals(str, "warmdot") || iequals(str, "warm_dot") || iequals(str, "warm-dot")) {
        out = StudioStyle::Mochi;
        return true;
    }
    return false;
}

bool StudioAvatar::parseEmotionString(const char* str, Emotion& out)
{
    if (iequals(str, "neutral")) {
        out = Emotion::Neutral;
        return true;
    }
    if (iequals(str, "happy") || iequals(str, "laughing")) {
        out = Emotion::Happy;
        return true;
    }
    if (iequals(str, "excited")) {
        out = Emotion::Excited;
        return true;
    }
    if (iequals(str, "love")) {
        out = Emotion::Love;
        return true;
    }
    if (iequals(str, "doubt") || iequals(str, "doubtful") || iequals(str, "curious")) {
        out = Emotion::Doubt;
        return true;
    }
    if (iequals(str, "thinking")) {
        out = Emotion::Thinking;
        return true;
    }
    if (iequals(str, "surprised")) {
        out = Emotion::Surprised;
        return true;
    }
    if (iequals(str, "shy")) {
        out = Emotion::Shy;
        return true;
    }
    if (iequals(str, "angry")) {
        out = Emotion::Angry;
        return true;
    }
    if (iequals(str, "sad") || iequals(str, "crying")) {
        out = Emotion::Sad;
        return true;
    }
    if (iequals(str, "dizzy")) {
        out = Emotion::Dizzy;
        return true;
    }
    if (iequals(str, "sleepy")) {
        out = Emotion::Sleepy;
        return true;
    }
    return false;
}

const char* StudioAvatar::styleName(StudioStyle style)
{
    switch (style) {
        case StudioStyle::Classic:
            return "CLASSIC";
        case StudioStyle::Cyber:
            return "CYBER";
        case StudioStyle::Mochi:
            return "MOCHI";
    }
    return "CYBER";
}

const char* StudioAvatar::emotionHudLabel(Emotion emotion)
{
    switch (emotion) {
        case Emotion::Neutral:
            return "NEUTRAL";
        case Emotion::Happy:
            return "HAPPY";
        case Emotion::Excited:
            return "EXCITED";
        case Emotion::Love:
            return "LOVE";
        case Emotion::Doubt:
            return "DOUBT";
        case Emotion::Thinking:
            return "THINKING";
        case Emotion::Surprised:
            return "SURPRISED";
        case Emotion::Shy:
            return "SHY";
        case Emotion::Angry:
            return "ANGRY";
        case Emotion::Sad:
            return "SAD";
        case Emotion::Dizzy:
            return "DIZZY";
        case Emotion::Sleepy:
            return "SLEEPY";
    }
    return "NEUTRAL";
}

bool StudioAvatar::applyPresetJson(const char* jsonStr)
{
    if (!jsonStr) {
        return false;
    }
    ArduinoJson::JsonDocument doc;
    if (ArduinoJson::deserializeJson(doc, jsonStr)) {
        return false;
    }

    ArduinoJson::JsonObject cfgObj = doc.as<ArduinoJson::JsonObject>();
    if (doc["activeConfig"].is<ArduinoJson::JsonObject>()) {
        cfgObj = doc["activeConfig"].as<ArduinoJson::JsonObject>();
    }

    if (cfgObj["style"].is<const char*>()) {
        StudioStyle st;
        if (parseStyleString(cfgObj["style"].as<const char*>(), st)) {
            setStyle(st, true, true);
        }
    }
    if (cfgObj["emotion"].is<const char*>()) {
        Emotion emo;
        if (parseEmotionString(cfgObj["emotion"].as<const char*>(), emo)) {
            setEmotion(emo, true);
        }
    }

    auto read_rgb = [&](const char* key, StudioRgb& target, bool& hasFlag) {
        if (cfgObj[key].is<const char*>()) {
            const char* s = cfgObj[key].as<const char*>();
            if (s[0] == '\0') {
                hasFlag = false;
            } else if (parse_hex_color(s, target)) {
                hasFlag = true;
            }
        }
    };
    read_rgb("accentColor", _config.accentColor, _config.hasCustomAccent);
    read_rgb("faceColor", _config.accentColor, _config.hasCustomAccent);
    read_rgb("bgColor", _config.bgColor, _config.hasCustomBg);
    const StyleDefaults sd = defaults_for_style(_config.style);
    if (!_config.hasCustomAccent) _config.accentColor = sd.accent;
    if (!_config.hasCustomBg) _config.bgColor = sd.bg;
    if (!_config.hasCustomCornerRadius) _config.cornerRadius = default_corner_radius_for_style(_config.style);
    if (!_config.hasCustomGlow) _config.glowIntensity = default_glow_for_style(_config.style);

    if (cfgObj["eyeScale"].is<float>()) _config.eyeScale = clampf(cfgObj["eyeScale"].as<float>(), 0.65f, 1.4f);
    if (cfgObj["eyeSpacing"].is<float>()) _config.eyeSpacing = clampf(cfgObj["eyeSpacing"].as<float>(), 34.0f, 80.0f);
    if (cfgObj["cornerRadius"].is<float>()) {
        _config.cornerRadius          = clampf(cfgObj["cornerRadius"].as<float>(), 2.0f, 34.0f);
        _config.hasCustomCornerRadius = true;
    }
    if (cfgObj["glowIntensity"].is<float>()) {
        _config.glowIntensity = clampf(cfgObj["glowIntensity"].as<float>(), 0.0f, 1.5f);
        _config.hasCustomGlow = true;
    }
    if (cfgObj["autoBlink"].is<bool>()) _config.autoBlink = cfgObj["autoBlink"].as<bool>();
    if (cfgObj["microSaccade"].is<bool>()) _config.microSaccade = cfgObj["microSaccade"].as<bool>();
    if (cfgObj["breathing"].is<bool>()) _config.breathing = cfgObj["breathing"].as<bool>();
    if (cfgObj["autoHeadFollow"].is<bool>()) _config.autoHeadFollow = cfgObj["autoHeadFollow"].as<bool>();
    if (cfgObj["showOverlayMarks"].is<bool>()) _config.showOverlayMarks = cfgObj["showOverlayMarks"].as<bool>();
    if (cfgObj["eyeYOffset"].is<float>()) _config.eyeYOffset = clampf(cfgObj["eyeYOffset"].as<float>(), -25.0f, 25.0f);
    if (cfgObj["mouthYOffset"].is<float>()) _config.mouthYOffset = clampf(cfgObj["mouthYOffset"].as<float>(), -25.0f, 25.0f);
    if (cfgObj["mouthScale"].is<float>()) _config.mouthScale = clampf(cfgObj["mouthScale"].as<float>(), 0.5f, 1.8f);

    if (cfgObj["eyeStyleOverride"].is<const char*>()) {
        const char* ov = cfgObj["eyeStyleOverride"].as<const char*>();
        if (iequals(ov, "auto")) _config.eyeStyleOverride = -1;
        else if (iequals(ov, "dome")) _config.eyeStyleOverride = CE_Dome;
        else if (iequals(ov, "arc")) _config.eyeStyleOverride = CE_Arc;
        else if (iequals(ov, "star")) _config.eyeStyleOverride = CE_Star;
        else if (iequals(ov, "dot")) _config.eyeStyleOverride = CE_Dot;
        else if (iequals(ov, "dizzy")) _config.eyeStyleOverride = CE_Dizzy;
        else if (iequals(ov, "line")) _config.eyeStyleOverride = CE_Line;
        else if (iequals(ov, "squeeze")) _config.eyeStyleOverride = CE_Squeeze;
        else if (iequals(ov, "heart")) _config.eyeStyleOverride = CE_Heart;
    }
    if (cfgObj["mouthStyleOverride"].is<const char*>()) {
        const char* ov = cfgObj["mouthStyleOverride"].as<const char*>();
        if (iequals(ov, "auto")) _config.mouthStyleOverride = -1;
        else if (iequals(ov, "bar")) _config.mouthStyleOverride = CM_Bar;
        else if (iequals(ov, "smile")) _config.mouthStyleOverride = CM_Smile;
        else if (iequals(ov, "open")) _config.mouthStyleOverride = CM_Open;
        else if (iequals(ov, "surprised")) _config.mouthStyleOverride = CM_Surprised;
        else if (iequals(ov, "wave")) _config.mouthStyleOverride = CM_Wave;
        else if (iequals(ov, "cat")) _config.mouthStyleOverride = CM_Cat;
    }
    if (cfgObj["blushStyle"].is<const char*>()) {
        const char* ov = cfgObj["blushStyle"].as<const char*>();
        if (iequals(ov, "auto")) _config.blushStyleOverride = -1;
        else if (iequals(ov, "none")) _config.blushStyleOverride = 0;
        else if (iequals(ov, "oval")) _config.blushStyleOverride = 1;
        else if (iequals(ov, "slashes")) _config.blushStyleOverride = 2;
    }
    if (cfgObj["badgeOverride"].is<const char*>()) {
        const char* ov = cfgObj["badgeOverride"].as<const char*>();
        if (iequals(ov, "auto")) _config.badgeOverride = -1;
        else if (iequals(ov, "none")) _config.badgeOverride = CB_None;
        else if (iequals(ov, "sparkle")) _config.badgeOverride = CB_Sparkle;
        else if (iequals(ov, "heart")) _config.badgeOverride = CB_Heart;
        else if (iequals(ov, "question")) _config.badgeOverride = CB_Question;
        else if (iequals(ov, "sweat")) _config.badgeOverride = CB_Sweat;
        else if (iequals(ov, "anger")) _config.badgeOverride = CB_Anger;
        else if (iequals(ov, "zzz")) _config.badgeOverride = CB_Zzz;
        else if (iequals(ov, "music")) _config.badgeOverride = CB_Music;
    }

    if (doc["gazeX"].is<float>() || doc["gazeY"].is<float>()) {
        float prevGx = 0.0f;
        float prevGy = 0.0f;
        {
            std::lock_guard<std::mutex> lock(_gaze_mutex);
            prevGx = _input_gaze_x;
            prevGy = _input_gaze_y;
        }
        setGazeTarget(doc["gazeX"] | prevGx, doc["gazeY"] | prevGy, false);
    }
    if (doc["mouthOpen"].is<float>()) {
        setMouthOpen(doc["mouthOpen"].as<float>());
    }
    return true;
}

void StudioAvatar::updatePhysics(float dt)
{
    const float safeDt = clampf(dt, 0.001f, 0.05f);
    _time += safeDt;
    _emotion_elapsed += safeDt;

    const EmotionPreset& preset = effective_preset(_config.style, _config.emotion);

    bool trackLive = false;
    float inGx     = 0.0f;
    float inGy     = 0.0f;
    {
        std::lock_guard<std::mutex> lock(_gaze_mutex);
        trackLive = _tracking_live;
        inGx      = _input_gaze_x;
        inGy      = _input_gaze_y;
    }

    // 1. Micro-saccades (softened when locked on a live user so gaze holds steady eye contact)
    if (_config.microSaccade && _config.emotion != Emotion::Dizzy) {
        _saccade_timer -= safeDt;
        if (_saccade_timer <= 0.0f) {
            _saccade_timer  = trackLive ? (1.8f + rand01() * 2.4f) : (0.9f + rand01() * 1.9f);
            const float amp = trackLive
                                  ? ((_config.emotion == Emotion::Sleepy) ? 0.02f : 0.022f)
                                  : ((_config.emotion == Emotion::Sleepy) ? 0.03f : 0.09f);
            _saccade_x      = (rand01() - 0.5f) * 2.0f * amp;
            _saccade_y      = (rand01() - 0.5f) * 2.0f * amp * 0.7f;
        }
    } else {
        _saccade_x = 0.0f;
        _saccade_y = 0.0f;
    }

    // Shy eye evasion drift
    if (_config.emotion == Emotion::Shy) {
        _shy_glance_timer -= safeDt;
        if (_shy_glance_timer <= 0.0f) {
            _shy_glance_timer = 1.4f + rand01() * 1.6f;
            _shy_glance_x     = (_shy_glance_x < 0.0f) ? 0.45f : -0.55f;
        }
    }

    // 2. Blinking (natural 3-5s idle interval; conversational 1.3-2.7s while speaking)
    const bool isSpeaking = (_external_mouth >= 0.0f) && (_external_mouth > 0.04f || _mouthOpen.value > 0.04f);
    if (_config.autoBlink) {
        if (isSpeaking && _blink_timer > 2.2f) {
            _blink_timer = 0.55f + rand01() * 0.85f;
        }
        _blink_timer -= safeDt;
        if (_blink_timer <= 0.0f && !_blink_active) {
            triggerBlink(true);
            const float intervalScale =
                (_config.emotion == Emotion::Sleepy) ? 0.7f : (_config.emotion == Emotion::Excited ? 0.85f : 1.0f);
            _blink_timer = (isSpeaking ? (1.3f + rand01() * 1.4f) : (3.0f + rand01() * 2.2f)) * intervalScale;
        }
    }
    if (_blink_active) {
        const float blinkSpeed = (_config.emotion == Emotion::Sleepy) ? 2.6f : 4.6f;
        _blink_progress += safeDt * blinkSpeed;
        if (_blink_progress >= 1.0f) {
            _blink_active   = false;
            _blink_progress = 0.0f;
            if (_double_blink_queued) {
                _double_blink_queued = false;
                triggerBlink(false);
            }
        }
    }

    // 3. Gaze + Servo Head Follow (eye-lead + delayed head parallax)
    const float extGazeX = trackLive ? inGx : (inGx + _proxy_gaze_x);
    const float extGazeY = trackLive ? inGy : (inGy + _proxy_gaze_y);
    float desiredGazeX   = extGazeX + preset.gazeBiasX + _saccade_x;
    float desiredGazeY   = extGazeY + preset.gazeBiasY + _saccade_y;

    if (_config.emotion == Emotion::Shy && std::fabsf(extGazeX) < 0.15f) {
        desiredGazeX = _shy_glance_x + _saccade_x;
    } else if (_config.emotion == Emotion::Dizzy) {
        desiredGazeX = std::cosf(_time * 4.5f) * 0.18f;
        desiredGazeY = std::sinf(_time * 4.5f) * 0.14f;
    }

    desiredGazeX = clampf(desiredGazeX, -1.1f, 1.1f);
    desiredGazeY = clampf(desiredGazeY, -1.0f, 1.0f);

    const float breathPitch = _config.breathing ? std::sinf(_time * 1.7f) * 1.3f : 0.0f;
    float sleepyNod         = 0.0f;
    if (_config.emotion == Emotion::Sleepy) {
        sleepyNod = std::max(0.0f, std::sinf(_time * 1.15f)) * -7.5f +
                    (std::sinf(_time * 2.3f) > 0.94f ? 5.0f : 0.0f);
    }
    const float dizzySwayYaw  = (_config.emotion == Emotion::Dizzy) ? std::sinf(_time * 2.4f) * 9.0f : 0.0f;
    const float dizzySwayRoll = (_config.emotion == Emotion::Dizzy) ? std::sinf(_time * 3.1f) * 8.5f : 0.0f;

    if (_external_head) {
        _headYaw.set(_target_yaw);
        _headPitch.set(_target_pitch);
        _headRoll.set(_target_roll);
    } else if (_config.autoHeadFollow) {
        const float yawTarget = clampf(extGazeX * 32.0f + preset.headYawBias + dizzySwayYaw, -40.0f, 40.0f);
        const float pitchTarget =
            clampf(-extGazeY * 20.0f + preset.headPitchBias + breathPitch + sleepyNod, -26.0f, 26.0f);
        const float rollTarget = clampf(preset.headRollBias + dizzySwayRoll + extGazeX * 2.5f, -20.0f, 20.0f);
        _headYaw.set(yawTarget);
        _headPitch.set(pitchTarget);
        _headRoll.set(rollTarget);
    } else {
        _headYaw.set(preset.headYawBias + dizzySwayYaw);
        _headPitch.set(preset.headPitchBias + breathPitch + sleepyNod);
        _headRoll.set(preset.headRollBias + dizzySwayRoll);
    }

    const float headLeadX = (!trackLive && _config.autoHeadFollow && !_external_head) ? (_headYaw.value / 32.0f) * 0.28f : 0.0f;
    const float headLeadY = (!trackLive && _config.autoHeadFollow && !_external_head) ? (-_headPitch.value / 20.0f) * 0.24f : 0.0f;
    _gazeX.set(desiredGazeX - headLeadX);
    _gazeY.set(desiredGazeY - headLeadY);

    _gazeX.step(safeDt);
    _gazeY.step(safeDt);
    _headYaw.step(safeDt);
    _headPitch.step(safeDt);
    _headRoll.step(safeDt);
    _eyeWL.step(safeDt);
    _eyeWR.step(safeDt);
    _eyeHL.step(safeDt);
    _eyeHR.step(safeDt);
    _radiusMul.step(safeDt);
    _topLidL.step(safeDt);
    _topLidR.step(safeDt);
    _topTiltL.step(safeDt);
    _topTiltR.step(safeDt);
    _botLidL.step(safeDt);
    _botLidR.step(safeDt);
    _botArchL.step(safeDt);
    _botArchR.step(safeDt);
    _pupilScale.step(safeDt);
    _mouthCurve.step(safeDt);
    _mouthWidth.step(safeDt);
    _mouthOpen.step(safeDt);
    _blush.step(safeDt);
    _tear.step(safeDt);
    _anger.step(safeDt);
    _thinking.step(safeDt);
    _sleepy.step(safeDt);
    _bounce.step(safeDt);
    _starWeight.step(safeDt);
    _heartWeight.step(safeDt);
    _dizzyWeight.step(safeDt);
    _styleBlend.step(safeDt);
}

void StudioAvatar::update()
{
    Avatar::update();

    const int8_t swipe = _pending_head_swipe.exchange(0, std::memory_order_acq_rel);
    if (swipe > 0) {
        nextStyle(true);
        mclog::tagInfo(kTag, "head_swipe dir=FWD -> style={}", styleName(_config.style));
    } else if (swipe < 0) {
        prevStyle(true);
        mclog::tagInfo(kTag, "head_swipe dir=BWD -> style={}", styleName(_config.style));
    }

    if (_external_mouth >= 0.0f && (GetHAL().millis() - _last_speech_ms) > 420 && _mouthOpen.target <= 0.01f) {
        setMouthOpen(-1.0f);
    }

    const uint64_t now_us = static_cast<uint64_t>(esp_timer_get_time());
    float dt              = 0.02f;
    if (_last_update_us != 0 && now_us > _last_update_us) {
        dt = static_cast<float>(now_us - _last_update_us) * 1e-6f;
    }
    _last_update_us = now_us;

    updatePhysics(dt);

    if (!_diag_render_pause && _fb && _lv_img && !lv_obj_has_flag(_lv_img, LV_OBJ_FLAG_HIDDEN) &&
        (_last_live_render_us == 0ULL || now_us - _last_live_render_us >= kLiveRenderIntervalUs)) {
        const uint64_t r0    = static_cast<uint64_t>(esp_timer_get_time());
        renderFrame();
        const uint64_t r1    = static_cast<uint64_t>(esp_timer_get_time());
        _last_render_us      = static_cast<uint32_t>(r1 - r0);
        _last_live_render_us = r1;
        lv_obj_invalidate(_lv_img);
    }
}

void StudioAvatar::stepAndRenderForDiag(float totalSec, float stepDt, bool resetExternalMouth)
{
    if (resetExternalMouth) {
        _external_mouth = -1.0f;
    }

    const float clamped_dt = std::max(stepDt, 0.005f);
    const int steps        = std::max(1, static_cast<int>(std::lroundf(totalSec / clamped_dt)));
    for (int i = 0; i < steps; ++i) {
        updatePhysics(clamped_dt);
    }

    if (_fb && _lv_img && !lv_obj_has_flag(_lv_img, LV_OBJ_FLAG_HIDDEN)) {
        const uint64_t r0 = static_cast<uint64_t>(esp_timer_get_time());
        renderFrame();
        _last_render_us = static_cast<uint32_t>(esp_timer_get_time() - r0);
        lv_obj_invalidate(_lv_img);
    }
}

float StudioAvatar::computeBlinkFactor(float asymShift) const
{
    if (!_blink_active) {
        return 0.0f;
    }
    const float t = clamp01(_blink_progress + asymShift);
    if (t < 0.32f) {
        const float u = t / 0.32f;
        return u * u;
    }
    if (t < 0.44f) {
        return 1.0f;
    }
    const float u = (t - 0.44f) / 0.56f;
    return (1.0f - u) * (1.0f - u);
}

void StudioAvatar::rebuildBgCaches(StudioRgb bgRgb, StudioRgb accentRgb, float ambAlpha)
{
    if (!_work) {
        return;
    }
    StudioWorkMem& w      = *_work;
    const uint64_t qAlpha = static_cast<uint64_t>(clamp01(ambAlpha) * 255.0f);
    const uint64_t key    = (static_cast<uint64_t>(bgRgb.r) << 48) | (static_cast<uint64_t>(bgRgb.g) << 40) |
                         (static_cast<uint64_t>(bgRgb.b) << 32) | (static_cast<uint64_t>(accentRgb.r) << 24) |
                         (static_cast<uint64_t>(accentRgb.g) << 16) | (static_cast<uint64_t>(accentRgb.b) << 8) |
                         qAlpha;
    if (key == w.bg_cache_key) {
        return;
    }
    w.bg_cache_key = key;

    for (int y = 0; y < 4; ++y) {
        for (int x = 0; x < 4; ++x) {
            w.bg_tile[y][x] = pack_rgb565_dither(x, y, bgRgb.r, bgRgb.g, bgRgb.b);
        }
        w.bg_pair0[y] = static_cast<uint32_t>(w.bg_tile[y][0]) | (static_cast<uint32_t>(w.bg_tile[y][1]) << 16);
        w.bg_pair1[y] = static_cast<uint32_t>(w.bg_tile[y][2]) | (static_cast<uint32_t>(w.bg_tile[y][3]) << 16);
    }

    int maxRadIdx = -1;
    for (int i = 0; i < 256; ++i) {
        const float d2 = static_cast<float>(i * 128 + 64);
        const float r  = fast_sqrtf(d2);
        float t        = 0.0f;
        if (r <= 12.0f) {
            t = 1.0f;
        } else if (r < 175.0f) {
            t = 1.0f - (r - 12.0f) / (175.0f - 12.0f);
        }
        const uint8_t a = static_cast<uint8_t>(clamp01(t * ambAlpha) * 255.0f + 0.5f);
        w.radial_lut[i] = a;
        if (a > 0) {
            maxRadIdx = i;
        }
        const int inv = 255 - a;
        const StudioRgb radC{
            div255(accentRgb.r * a + bgRgb.r * inv),
            div255(accentRgb.g * a + bgRgb.g * inv),
            div255(accentRgb.b * a + bgRgb.b * inv),
        };
        uint16_t r565[4];
        for (int b = 0; b < 4; ++b) {
            r565[b] = pack_rgb565_bayer2(static_cast<uint8_t>(b), radC.r, radC.g, radC.b);
        }
        w.radial_pair[0][i] = static_cast<uint32_t>(r565[0]) | (static_cast<uint32_t>(r565[1]) << 16);
        w.radial_pair[1][i] = static_cast<uint32_t>(r565[2]) | (static_cast<uint32_t>(r565[3]) << 16);
    }
    w.max_rad_r2 = (maxRadIdx >= 0) ? std::min(175 * 175, (maxRadIdx + 1) * 128) : 0;
}

void StudioAvatar::renderBackground(const StudioRenderTarget& rt, float faceCx, float faceCy, StudioRgb bgRgb,
                                    StudioRgb accentRgb, float ambAlpha)
{
    (void)accentRgb;
    if (!_work) {
        const uint16_t solid = pack_rgb565_fast(bgRgb.r, bgRgb.g, bgRgb.b);
        const size_t total   = static_cast<size_t>(rt.y1 - rt.y0 + 1) * kWidth;
        for (size_t i = 0; i < total; ++i) {
            rt.buf[i] = solid;
        }
        return;
    }

    const StudioWorkMem& w = *_work;
    const int effR2Max     = w.max_rad_r2;
    const bool hasRadial   = (ambAlpha > 0.004f) && (effR2Max > 0);
    const int gx           = static_cast<int>(faceCx + 0.5f);
    const int gy           = static_cast<int>(faceCy - 8.0f + 0.5f);
    const bool aligned4    = (reinterpret_cast<uintptr_t>(rt.buf) & 3u) == 0;

    auto fill_bg_row = [&](uint16_t* row, int yMod) {
        if (aligned4) {
            uint32_t* row32   = reinterpret_cast<uint32_t*>(row);
            const uint32_t p0 = w.bg_pair0[yMod];
            const uint32_t p1 = w.bg_pair1[yMod];
            for (int x = 0; x < kWidth / 2; x += 2) {
                row32[x]     = p0;
                row32[x + 1] = p1;
            }
        } else {
            const uint16_t* bgR = w.bg_tile[yMod];
            for (int x = 0; x < kWidth; x += 4) {
                row[x]     = bgR[0];
                row[x + 1] = bgR[1];
                row[x + 2] = bgR[2];
                row[x + 3] = bgR[3];
            }
        }
    };

    for (int y = rt.y0; y <= rt.y1; ++y) {
        uint16_t* row  = rt.buf + (y - rt.y0) * kWidth;
        const int yMod = y & 3;
        if (!hasRadial) {
            fill_bg_row(row, yMod);
            continue;
        }
        const int dy  = y - gy;
        const int dy2 = dy * dy;
        if (dy2 >= effR2Max) {
            fill_bg_row(row, yMod);
            continue;
        }
        const int span      = static_cast<int>(fast_sqrtf(static_cast<float>(effR2Max - dy2)));
        const int xL        = std::max(0, gx - span);
        const int xR        = std::min(kWidth - 1, gx + span);
        const uint16_t* bgR = w.bg_tile[yMod];
        const uint32_t p0   = w.bg_pair0[yMod];
        const uint32_t p1   = w.bg_pair1[yMod];
        int x               = 0;
        if (aligned4) {
            const int xL4 = xL & ~3;
            uint32_t* r32 = reinterpret_cast<uint32_t*>(row);
            for (; x < xL4; x += 4) {
                r32[x >> 1]       = p0;
                r32[(x >> 1) + 1] = p1;
            }
        }
        for (; x < xL; ++x) {
            row[x] = bgR[x & 3];
        }
        const int yOdd = y & 1;
        int dx         = xL - gx;
        int d2         = dx * dx + dy2;
        if (aligned4) {
            if ((x & 1) && x <= xR) {
                row[x] = static_cast<uint16_t>(w.radial_pair[yOdd][d2 >> 7] >> 16);
                d2 += (dx << 1) + 1;
                ++dx;
                ++x;
            }
            const int x2End       = (xR + 1) & ~1;
            const uint32_t* rad32 = w.radial_pair[yOdd];
            uint32_t* r32         = reinterpret_cast<uint32_t*>(row);
            int d2Step            = (dx << 2) + 4;
            for (; x < x2End; x += 2) {
                r32[x >> 1] = rad32[d2 >> 7];
                d2 += d2Step;
                d2Step += 8;
                dx += 2;
            }
            if (x <= xR) {
                row[x] = static_cast<uint16_t>(w.radial_pair[yOdd][d2 >> 7]);
                ++x;
            }
        } else {
            const uint32_t* rad32 = w.radial_pair[yOdd];
            for (; x <= xR; ++x) {
                row[x] = static_cast<uint16_t>(rad32[d2 >> 7] >> ((x & 1) << 4));
                d2 += (dx << 1) + 1;
                ++dx;
            }
        }
        while (x < kWidth && (x & 3)) {
            row[x] = bgR[x & 3];
            ++x;
        }
        if (aligned4) {
            uint32_t* r32 = reinterpret_cast<uint32_t*>(row);
            for (; x + 3 < kWidth; x += 4) {
                r32[x >> 1]       = p0;
                r32[(x >> 1) + 1] = p1;
            }
        }
        for (; x < kWidth; ++x) {
            row[x] = bgR[x & 3];
        }
    }
}

void StudioAvatar::renderCheekBlushes(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR, float sinR,
                                      StudioRgb accentRgb, float glow, float halfSpacing, float eyeOffsetX,
                                      float eyeOffsetY, float blushVal)
{
    if (_config.style == StudioStyle::Mochi && _config.blushStyleOverride < 0) {
        return;
    }
    if (_config.blushStyleOverride == 0) {
        return;
    }
    const bool forced       = _config.blushStyleOverride > 0;
    const bool useSlashes   = (_config.blushStyleOverride == 2) ||
                              (_config.blushStyleOverride < 0 && _config.style == StudioStyle::Classic);
    const float val         = forced ? std::max(blushVal, 0.88f) : blushVal;
    if (val <= 0.02f) {
        return;
    }

    const bool isClassic = (_config.style == StudioStyle::Classic);
    if (useSlashes) {
        float alpha = isClassic ? clamp01(((_config.emotion == Emotion::Neutral && !forced) ? 0.35f : val) *
                                          (0.75f + glow * 0.2f))
                                : clamp01(val * 0.9f);
        const float cy = (isClassic ? 19.0f : 29.0f) + eyeOffsetY * 0.55f;
        for (int sIdx = -1; sIdx <= 1; sIdx += 2) {
            const float cx = sIdx * (halfSpacing + 11.0f) + eyeOffsetX * 0.52f;
            for (int k = -1; k <= 1; ++k) {
                const float ox = cx + k * 5.2f;
                stroke_line_face(rt, faceCx, faceCy, cosR, sinR, {ox - 1.8f, cy + 3.2f}, {ox + 2.0f, cy - 3.2f}, 2.6f,
                                 accentRgb, alpha);
            }
        }
        return;
    }

    const float intensity = clampf(val * (0.65f + glow * 0.35f), 0.0f, 1.15f);
    const float baseAlpha = (_config.style == StudioStyle::Mochi) ? 0.55f * intensity : 0.32f * intensity;
    const StudioRgb cheekRgb =
        (_config.style == StudioStyle::Mochi || isClassic) ? StudioRgb{255, 108, 148}
                                                           : mix_rgb({255, 105, 155}, accentRgb, 0.25f);
    const float cy = (isClassic ? 20.0f : 28.0f) + eyeOffsetY * 0.55f;

    for (int sIdx = -1; sIdx <= 1; sIdx += 2) {
        const float cx = sIdx * (halfSpacing + 14.0f) + eyeOffsetX * 0.5f;
        fill_ellipse_face(rt, faceCx, faceCy, cosR, sinR, cx, cy, 17.0f, 9.0f, sIdx * -0.1f, cheekRgb,
                          baseAlpha * 0.45f);
        fill_ellipse_face(rt, faceCx, faceCy, cosR, sinR, cx, cy, 11.0f, 5.5f, sIdx * -0.1f, cheekRgb, baseAlpha);

        if (val > 0.55f) {
            const float lineAlpha = clamp01((val - 0.55f) / 0.45f) * (_config.style == StudioStyle::Mochi ? 0.72f : 0.45f);
            for (int k = -1; k <= 1; ++k) {
                const float ox = cx + k * 5.0f;
                stroke_line_face(rt, faceCx, faceCy, cosR, sinR, {ox - 2.0f, cy + 3.0f}, {ox + 2.5f, cy - 3.5f}, 1.6f,
                                 {255, 145, 180}, lineAlpha);
            }
        }
    }
}

void StudioAvatar::renderClassicOrOverrideEye(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR,
                                              float sinR, const EyeState& eye, int eyeType, StudioRgb accentRgb,
                                              float glow)
{
    const bool isClassic  = (_config.style == StudioStyle::Classic);
    const float sizeScale = isClassic ? 0.52f : 0.85f;
    const float ew        = std::max(12.0f, eye.w * sizeScale);
    const float eh        = std::max(10.0f, eye.h * sizeScale);
    const float glowAlpha = (isClassic ? 0.14f : 0.3f) * glow;
    const bool useGlow    = !isClassic && glow > 0.05f;

    if (eyeType == CE_Star) {
        EyeState se = eye;
        if (isClassic) {
            se.w = ew * 1.4f;
            se.h = eh * 1.4f;
        }
        renderStarEye(rt, faceCx, faceCy, cosR, sinR, se, accentRgb, glow, 1.0f);
        return;
    }
    if (eyeType == CE_Heart) {
        EyeState he = eye;
        if (isClassic) {
            he.w = ew * 1.25f;
            he.h = eh * 1.25f;
        }
        renderHeartEye(rt, faceCx, faceCy, cosR, sinR, he, accentRgb, glow, 1.0f);
        return;
    }
    if (eyeType == CE_Dizzy) {
        EyeState de = eye;
        if (isClassic) {
            de.w = ew * 1.25f;
            de.h = eh * 1.25f;
        }
        renderDizzyEye(rt, faceCx, faceCy, cosR, sinR, de, accentRgb, glow, 1.0f);
        return;
    }

    if (eye.blink > 0.84f && eyeType != CE_Squeeze) {
        const float lineW = ew * 0.92f;
        if (useGlow) {
            fill_round_rect_face(rt, faceCx, faceCy, cosR, sinR, eye.cx - lineW * 0.5f, eye.cy, lineW, 4.0f, 2.0f,
                                 accentRgb, glowAlpha);
        }
        fill_round_rect_face(rt, faceCx, faceCy, cosR, sinR, eye.cx - lineW * 0.5f, eye.cy + 1.0f, lineW, 3.2f, 1.6f,
                             accentRgb, 1.0f);
        return;
    }

    if (eyeType == CE_Line) {
        const float lineW = ew * 0.92f;
        const float lineH = 4.2f * eye.eyeScale;
        if (useGlow) {
            fill_round_rect_face(rt, faceCx, faceCy, cosR, sinR, eye.cx - lineW * 0.5f - 2.0f,
                                 eye.cy - lineH * 0.5f - 2.0f, lineW + 4.0f, lineH + 4.0f, 4.0f, accentRgb,
                                 glowAlpha);
        }
        fill_round_rect_face(rt, faceCx, faceCy, cosR, sinR, eye.cx - lineW * 0.5f, eye.cy - lineH * 0.5f, lineW,
                             lineH, lineH * 0.5f, accentRgb, 1.0f);
        return;
    }

    if (eyeType == CE_Arc) {
        const float squash = 1.0f - eye.blink;
        const float rx     = ew * 0.48f;
        const float endY   = eye.cy + eh * 0.12f;
        const float ctrlY  = eye.cy - eh * 0.58f * squash;
        const float lw     = (isClassic ? 4.4f : 5.2f) * eye.eyeScale;
        if (useGlow) {
            stroke_quad_face(rt, faceCx, faceCy, cosR, sinR, {eye.cx - rx, endY}, {eye.cx, ctrlY},
                             {eye.cx + rx, endY}, lw + 4.0f, accentRgb, glowAlpha);
        }
        stroke_quad_face(rt, faceCx, faceCy, cosR, sinR, {eye.cx - rx, endY}, {eye.cx, ctrlY}, {eye.cx + rx, endY},
                         lw, accentRgb, 1.0f);
        return;
    }

    if (eyeType == CE_Squeeze) {
        const float dir     = static_cast<float>(eye.side < 0 ? 1 : -1);
        const float sw      = ew * 0.36f;
        const float sh      = eh * 0.36f * (1.0f - eye.blink * 0.4f);
        const float lw      = (isClassic ? 4.2f : 5.0f) * eye.eyeScale;
        const Vec2 pts[3]   = {{eye.cx - dir * sw, eye.cy - sh}, {eye.cx + dir * sw, eye.cy}, {eye.cx - dir * sw, eye.cy + sh}};
        if (useGlow) {
            stroke_polyline_face(rt, faceCx, faceCy, cosR, sinR, pts, 3, lw + 4.0f, accentRgb, glowAlpha);
        }
        stroke_polyline_face(rt, faceCx, faceCy, cosR, sinR, pts, 3, lw, accentRgb, 1.0f);
        return;
    }

    if (eyeType == CE_Dot) {
        const float r       = std::min(ew, eh) * 0.38f * clampf(eye.pupilScale < 0.7f ? 0.68f : 1.0f, 0.5f, 1.2f);
        const float ry      = std::max(2.2f, r * (1.0f - eye.blink * 0.88f));
        const bool hasTilt  = std::fabsf(eye.topTilt) > 0.08f;
        const float tanTilt = std::tanf(eye.topTilt);
        const float cosTilt = 1.0f / std::sqrtf(1.0f + tanTilt * tanTilt);
        const float cutY0   = eye.cy - ry * 0.2f;
        const float pad     = r + 5.0f;

        int sx0, sy0, sx1, sy1;
        face_aabb_to_screen(faceCx, faceCy, cosR, sinR, eye.cx - pad, eye.cx + pad, eye.cy - ry - 5.0f,
                            eye.cy + ry + 5.0f, sx0, sy0, sx1, sy1);
        sy0 = std::max(sy0, rt.y0);
        sy1 = std::min(sy1, rt.y1);
        if (sy0 > sy1) {
            return;
        }
        const EllipseInv eDot = make_ellipse_inv(r, ry);
        for (int py = sy0; py <= sy1; ++py) {
            const float dx0 = (sx0 + 0.5f) - faceCx;
            const float dy0 = (py + 0.5f) - faceCy;
            float fx        = dx0 * cosR + dy0 * sinR;
            float fy        = -dx0 * sinR + dy0 * cosR;
            for (int px = sx0; px <= sx1; ++px) {
                float lidMask = 1.0f;
                if (hasTilt) {
                    const float cutY = cutY0 + tanTilt * (fx - eye.cx);
                    lidMask          = clamp01((fy - cutY) * cosTilt + 0.5f);
                }
                if (lidMask > 0.005f) {
                    const float d = sd_ellipse_fast(fx - eye.cx, fy - eye.cy, eDot);
                    if (d <= 0.5f) {
                        blend_px(rt, px, py, accentRgb, clamp01(0.5f - d) * lidMask);
                    } else if (useGlow && d <= 3.5f) {
                        const float cg = clamp01(3.5f - d);
                        if (cg > 0.005f) {
                            blend_px(rt, px, py, accentRgb, cg * glowAlpha * lidMask);
                        }
                    }
                }
                fx += cosR;
                fy -= sinR;
            }
        }
        return;
    }

    // Default CE_Dome: flat-bottomed semicircle dome
    const float domeR     = ew * 0.44f;
    const float domeH     = std::max(2.2f, eh * 0.44f * (1.0f - eye.blink * 0.88f));
    const float baseLineY = eye.cy + eh * 0.14f;
    const bool hasTilt    = std::fabsf(eye.topTilt) > 0.08f;
    const float tanTilt   = std::tanf(eye.topTilt);
    const float cosTilt   = 1.0f / std::sqrtf(1.0f + tanTilt * tanTilt);
    const float cutY0     = baseLineY - domeH * 0.55f;
    const float pad       = domeR + 5.0f;

    int sx0, sy0, sx1, sy1;
    face_aabb_to_screen(faceCx, faceCy, cosR, sinR, eye.cx - pad, eye.cx + pad, baseLineY - domeH - 5.0f,
                        baseLineY + 3.0f, sx0, sy0, sx1, sy1);
    sy0 = std::max(sy0, rt.y0);
    sy1 = std::min(sy1, rt.y1);
    if (sy0 > sy1) {
        return;
    }
    const EllipseInv eDome = make_ellipse_inv(domeR, domeH);
    for (int py = sy0; py <= sy1; ++py) {
        const float dx0 = (sx0 + 0.5f) - faceCx;
        const float dy0 = (py + 0.5f) - faceCy;
        float fx        = dx0 * cosR + dy0 * sinR;
        float fy        = -dx0 * sinR + dy0 * cosR;
        for (int px = sx0; px <= sx1; ++px) {
            float mask = clamp01((baseLineY - fy) + 0.5f);
            if (hasTilt) {
                const float cutY = cutY0 + tanTilt * (fx - eye.cx);
                mask *= clamp01((fy - cutY) * cosTilt + 0.5f);
            }
            if (mask > 0.005f) {
                const float d = sd_ellipse_fast(fx - eye.cx, fy - baseLineY, eDome);
                if (d <= 0.5f) {
                    blend_px(rt, px, py, accentRgb, clamp01(0.5f - d) * mask);
                } else if (useGlow && d <= 3.5f) {
                    const float cg = clamp01(3.5f - d);
                    if (cg > 0.005f) {
                        blend_px(rt, px, py, accentRgb, cg * glowAlpha * mask);
                    }
                }
            }
            fx += cosR;
            fy -= sinR;
        }
    }
}

namespace {

STUDIO_ALWAYS_INLINE bool clip_rotated_box_x(float lx0, float ly0, float cosR, float sinR, float boundX, float boundY,
                                             int tMax, int& tL, int& tR)
{
    float tMin  = 0.0f;
    float tMaxF = static_cast<float>(tMax);
    if (std::fabsf(cosR) < 1e-6f) {
        if (std::fabsf(lx0) > boundX) {
            return false;
        }
    } else {
        const float invC = 1.0f / cosR;
        float a          = (-boundX - lx0) * invC;
        float b          = (boundX - lx0) * invC;
        if (a > b) {
            std::swap(a, b);
        }
        tMin  = std::max(tMin, a);
        tMaxF = std::min(tMaxF, b);
    }
    if (std::fabsf(sinR) < 1e-6f) {
        if (std::fabsf(ly0) > boundY) {
            return false;
        }
    } else {
        const float invS = -1.0f / sinR;
        float a          = (-boundY - ly0) * invS;
        float b          = (boundY - ly0) * invS;
        if (a > b) {
            std::swap(a, b);
        }
        tMin  = std::max(tMin, a);
        tMaxF = std::min(tMaxF, b);
    }
    if (tMin > tMaxF) {
        return false;
    }
    tL = std::max(0, static_cast<int>(std::floorf(tMin)));
    tR = std::min(tMax, static_cast<int>(std::ceilf(tMaxF)));
    return tL <= tR;
}

template <bool HasLids, bool UseGlow>
void renderCyberEyeLoop(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR, float sinR,
                        float eyeCx, float eyeCy, float hw, float hh, float eyeR, float pxOff, float pyOff,
                        float innerHw, float innerHh, float innerR, float ringHw, float ringHh, float ringR,
                        float coreR, float glintX, float glintY, float glintR, float glintMaxR2, float glintMinR2,
                        bool surprised, bool hasTopLid, bool hasBotLid, float tanTilt, float cosTilt, float topBaseY,
                        float hwSpan, float invTwoHw, float botEndY, float botDeltaY, float botSlopeSpan,
                        float invEyeH, bool drawRim, StudioRgb rimC, StudioRgb accentRgb, float glow, float weight,
                        float glowScale, const StudioRgb* gradLut, int gradN, int sx0, int sy0, int sx1, int sy1)
{
    const bool fullWeight  = weight >= 0.996f;
    const float boundX     = hw + (UseGlow ? 7.0f : 1.0f);
    const float boundY     = hh + (UseGlow ? 7.0f : (drawRim ? 2.5f : 1.0f));
    const float solidHalfW = hw - std::max(0.6f, eyeR);
    const float solidHalfH = hh - 0.6f;
    const int tMax         = sx1 - sx0;

    for (int py = sy0; py <= sy1; ++py) {
        const float dx0 = (sx0 + 0.5f) - faceCx;
        const float dy0 = (py + 0.5f) - faceCy;
        const float fx0 = dx0 * cosR + dy0 * sinR;
        const float fy0 = -dx0 * sinR + dy0 * cosR;
        int tL = 0, tR = tMax;
        if (!clip_rotated_box_x(fx0 - eyeCx, fy0 - eyeCy, cosR, sinR, boundX, boundY, tMax, tL, tR)) {
            continue;
        }
        uint16_t* row = rt.buf + (py - rt.y0) * StudioAvatar::kWidth;
        const int xL  = sx0 + tL;
        const int xR  = sx0 + tR;
        float fx      = fx0 + static_cast<float>(tL) * cosR;
        float fy      = fy0 - static_cast<float>(tL) * sinR;
        for (int px = xL; px <= xR; ++px) {
            const float lx = fx - eyeCx;
            const float ly = fy - eyeCy;

            float topCutY = topBaseY;
            float lidMask = 1.0f;
            if constexpr (HasLids) {
                float aTop = 1.0f;
                if (hasTopLid) {
                    topCutY = topBaseY + tanTilt * lx;
                    aTop    = clamp01((ly - topCutY) * cosTilt + 0.5f);
                }
                float aBot = 1.0f;
                if (hasBotLid) {
                    float botCutY = botEndY + 2.0f;
                    float invN    = 1.0f;
                    if (lx >= -hwSpan && lx <= hwSpan) {
                        const float u    = 0.5f + lx * invTwoHw;
                        botCutY          = botEndY + 2.0f * u * (1.0f - u) * botDeltaY;
                        const float dydx = (1.0f - 2.0f * u) * botSlopeSpan;
                        invN             = fast_inv_sqrtf(1.0f + dydx * dydx);
                    }
                    aBot = clamp01((botCutY - ly) * invN + 0.5f);
                }
                lidMask = aTop * aBot;
            }

            if (lidMask > 0.005f) {
                float dBody;
                if (std::fabsf(lx) <= solidHalfW && std::fabsf(ly) <= solidHalfH) {
                    dBody = -1.0f;
                } else {
                    dBody = sd_round_rect(lx, ly, hw, hh, eyeR);
                }
                if (dBody <= 0.6f) {
                    const float cov = (dBody <= -0.6f) ? 1.0f : clamp01(0.5f - dBody);
                    const int gIdx  = static_cast<int>(clamp01((ly + hh) * invEyeH) * (gradN - 1) + 0.5f);
                    StudioRgb col   = gradLut[gIdx];
                    const float ox  = lx - pxOff;
                    const float oy  = ly - pyOff;

                    if (surprised) {
                        if (std::fabsf(ox) <= ringHw + 1.0f && std::fabsf(oy) <= ringHh + 1.0f) {
                            const float dRing = sd_round_rect(ox, oy, ringHw, ringHh, ringR);
                            if (dRing < 0.5f) {
                                col = mix_rgb_u8(col, {5, 16, 36},
                                                 static_cast<int>(89.25f * clamp01(0.5f - dRing) + 0.5f));
                            }
                            if (std::fabsf(ox) <= innerHw + 1.0f && std::fabsf(oy) <= innerHh + 1.0f) {
                                const float dCore = sd_round_rect(ox, oy, innerHw, innerHh, coreR);
                                if (dCore < 0.5f) {
                                    col = mix_rgb_u8(col, {245, 254, 255},
                                                     static_cast<int>(239.7f * clamp01(0.5f - dCore) + 0.5f));
                                }
                            }
                        }
                    } else {
                        if (std::fabsf(ox) <= innerHw + 1.0f && std::fabsf(oy) <= innerHh + 1.0f) {
                            const float dOptic = sd_round_rect(ox, oy, innerHw, innerHh, innerR);
                            if (dOptic < 0.5f) {
                                col = mix_rgb_u8(col, {255, 255, 255},
                                                 static_cast<int>(51.0f * clamp01(0.5f - dOptic) + 0.5f));
                            }
                        }
                        const float dxG = lx - glintX;
                        const float dyG = ly - glintY;
                        const float dG2 = dxG * dxG + dyG * dyG;
                        if (dG2 <= glintMinR2) {
                            col = mix_rgb_u8(col, {255, 255, 255}, 184);
                        } else if (dG2 < glintMaxR2) {
                            const float cg = clamp01(0.5f - (fast_sqrtf(dG2) - glintR));
                            col            = mix_rgb_u8(col, {255, 255, 255}, static_cast<int>(183.6f * cg + 0.5f));
                        }
                    }

                    if (fullWeight && cov >= 0.996f && lidMask >= 0.996f) {
                        row[px] = pack_rgb565_fast(col.r, col.g, col.b);
                    } else {
                        const float outAlpha = cov * lidMask * weight;
                        bool blendedHalo     = false;
                        if constexpr (UseGlow) {
                            if (cov < 0.99f) {
                                const float haloA = glowScale * lidMask;
                                const float effA  = outAlpha + haloA * (1.0f - cov);
                                if (effA > 0.005f) {
                                    const StudioRgb mixC = mix_rgb(accentRgb, col, outAlpha / effA);
                                    blend_row_px(row, px, mixC, static_cast<int>(effA * 255.0f + 0.5f));
                                }
                                blendedHalo = true;
                            }
                        }
                        if (!blendedHalo) {
                            blend_row_px(row, px, col, static_cast<int>(outAlpha * 255.0f + 0.5f));
                        }
                    }
                } else if constexpr (UseGlow) {
                    if (dBody <= 6.8f) {
                        const float a3 = clamp01(3.5f - dBody) * 0.24f * glow;
                        const float a6 = clamp01(6.5f - dBody) * 0.14f * glow;
                        const float ha = (a3 + a6) * lidMask * weight;
                        if (ha > 0.005f) {
                            blend_row_px(row, px, accentRgb, static_cast<int>(ha * 255.0f + 0.5f));
                        }
                    }
                }
            }

            if constexpr (HasLids) {
                if (drawRim && lx >= -hw * 0.96f && lx <= hw * 0.96f) {
                    const float dRim = std::fabsf((ly - topCutY) * cosTilt) - 0.8f;
                    const float cRim = clamp01(0.5f - dRim);
                    if (cRim > 0.005f) {
                        blend_row_px(row, px, rimC, static_cast<int>(0.7f * cRim * weight * 255.0f + 0.5f));
                    }
                }
            }

            fx += cosR;
            fy -= sinR;
        }
    }
}

}  // namespace

void StudioAvatar::renderCyberNormalEye(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR,
                                        float sinR, const EyeState& eye, StudioRgb accentRgb, float glow, float weight)
{
    const float openFrac = clamp01(1.0f - eye.topLid - eye.botLid * (1.0f - eye.botArch * 0.45f));
    if (openFrac < 0.08f || eye.blink > 0.92f) {
        const float lineY     = eye.cy + eye.h * 0.08f;
        const StudioRgb coreC = mix_rgb(accentRgb, {240, 252, 255}, 0.35f);
        stroke_quad_face(rt, faceCx, faceCy, cosR, sinR, {eye.cx - eye.w * 0.46f, lineY}, {eye.cx, lineY + 4.0f},
                         {eye.cx + eye.w * 0.46f, lineY}, 5.5f, accentRgb, 0.35f * glow * weight);
        stroke_quad_face(rt, faceCx, faceCy, cosR, sinR, {eye.cx - eye.w * 0.46f, lineY}, {eye.cx, lineY + 4.0f},
                         {eye.cx + eye.w * 0.46f, lineY}, 2.8f, coreC, 0.95f * weight);
        return;
    }

    const float hw = eye.w * 0.5f;
    const float hh = eye.h * 0.5f;
    const float pad = glow > 0.05f ? 7.5f : 2.0f;

    const StudioRgb brightTop = mix_rgb(accentRgb, {235, 252, 255}, 0.26f);
    const StudioRgb deepBot   = mix_rgb(accentRgb, {6, 28, 56}, 0.22f);

    const float pxOff     = eye.gazeX * 5.2f;
    const float pyOff     = eye.gazeY * 4.2f;
    const float innerHw   = hw * 0.52f * eye.pupilScale;
    const float innerHh   = hh * 0.56f * eye.pupilScale;
    const float innerR    = std::max(4.0f, eye.r * 0.5f);
    const float glintX    = pxOff - eye.w * 0.16f;
    const float glintY    = pyOff - eye.h * 0.18f;
    const float glintR    = std::max(2.5f, eye.w * 0.065f);
    const float glintMaxR2 = (glintR + 0.8f) * (glintR + 0.8f);
    const float glintMinR2 = (glintR > 0.6f) ? ((glintR - 0.6f) * (glintR - 0.6f)) : -1.0f;
    const bool surprised  = eye.pupilScale < 0.72f;

    const float tanTilt      = std::tanf(eye.topTilt);
    const float cosTilt      = 1.0f / std::sqrtf(1.0f + tanTilt * tanTilt);
    const float topBaseY     = -hh + eye.topLid * eye.h;
    const float hwSpan       = hw * 1.12f;
    const float invTwoHw     = 0.5f / hwSpan;
    const float botEndY      = hh - eye.botLid * eye.h + 6.0f;
    const float botPeakY     = hh - eye.botLid * eye.h - eye.botArch * eye.h * 0.92f;
    const float botDeltaY    = botPeakY - botEndY;
    const float botSlopeSpan = botDeltaY / hwSpan;
    const float invEyeH      = 1.0f / std::max(1.0f, eye.h);
    const bool hasTopLid     = eye.topLid > 0.005f;
    const bool hasBotLid     = eye.botLid > 0.005f;
    const bool hasLids       = hasTopLid || hasBotLid;
    const bool drawRim       = eye.topLid > 0.18f && eye.topLid < 0.9f;
    const StudioRgb rimC     = mix_rgb(accentRgb, {255, 255, 255}, 0.45f);
    const bool useGlow       = glow > 0.05f;

    int sx0, sy0, sx1, sy1;
    face_aabb_to_screen(faceCx, faceCy, cosR, sinR, eye.cx - hw - pad, eye.cx + hw + pad, eye.cy - hh - pad,
                        eye.cy + hh + pad, sx0, sy0, sx1, sy1);
    sy0 = std::max(sy0, rt.y0);
    sy1 = std::min(sy1, rt.y1);
    if (sy0 > sy1) {
        return;
    }

    constexpr int kGradN = 32;
    StudioRgb localLut[kGradN];
    StudioRgb* gradLut = localLut;
    if (rt.work != nullptr) {
        const uint32_t lutKey = (static_cast<uint32_t>(accentRgb.r) << 16) |
                                (static_cast<uint32_t>(accentRgb.g) << 8) | static_cast<uint32_t>(accentRgb.b);
        gradLut = rt.work->cyber_grad_lut;
        if (rt.work->cyber_lut_key != lutKey) {
            for (int i = 0; i < kGradN; ++i) {
                const float gt = static_cast<float>(i) * (1.0f / (kGradN - 1));
                gradLut[i]     = (gt < 0.55f) ? mix_rgb(brightTop, accentRgb, gt * (1.0f / 0.55f))
                                              : mix_rgb(accentRgb, deepBot, (gt - 0.55f) * (1.0f / 0.45f));
            }
            rt.work->cyber_lut_key = lutKey;
        }
    } else {
        for (int i = 0; i < kGradN; ++i) {
            const float gt = static_cast<float>(i) * (1.0f / (kGradN - 1));
            gradLut[i]     = (gt < 0.55f) ? mix_rgb(brightTop, accentRgb, gt * (1.0f / 0.55f))
                                          : mix_rgb(accentRgb, deepBot, (gt - 0.55f) * (1.0f / 0.45f));
        }
    }
    const float ringHw    = innerHw * 1.7f;
    const float ringHh    = innerHh * 1.7f;
    const float ringR     = std::max(4.0f, eye.r * 0.45f);
    const float coreR     = std::max(3.0f, eye.r * 0.35f);
    const float glowScale = (0.14f + 0.24f) * glow * weight;

    if (hasLids) {
        if (useGlow) {
            renderCyberEyeLoop<true, true>(rt, faceCx, faceCy, cosR, sinR, eye.cx, eye.cy, hw, hh, eye.r, pxOff, pyOff,
                                           innerHw, innerHh, innerR, ringHw, ringHh, ringR, coreR, glintX, glintY,
                                           glintR, glintMaxR2, glintMinR2, surprised, hasTopLid, hasBotLid, tanTilt,
                                           cosTilt, topBaseY, hwSpan, invTwoHw, botEndY, botDeltaY, botSlopeSpan,
                                           invEyeH, drawRim, rimC, accentRgb, glow, weight, glowScale, gradLut, kGradN,
                                           sx0, sy0, sx1, sy1);
        } else {
            renderCyberEyeLoop<true, false>(rt, faceCx, faceCy, cosR, sinR, eye.cx, eye.cy, hw, hh, eye.r, pxOff,
                                            pyOff, innerHw, innerHh, innerR, ringHw, ringHh, ringR, coreR, glintX,
                                            glintY, glintR, glintMaxR2, glintMinR2, surprised, hasTopLid, hasBotLid,
                                            tanTilt, cosTilt, topBaseY, hwSpan, invTwoHw, botEndY, botDeltaY,
                                            botSlopeSpan, invEyeH, drawRim, rimC, accentRgb, glow, weight, glowScale,
                                            gradLut, kGradN, sx0, sy0, sx1, sy1);
        }
    } else {
        if (useGlow) {
            renderCyberEyeLoop<false, true>(rt, faceCx, faceCy, cosR, sinR, eye.cx, eye.cy, hw, hh, eye.r, pxOff,
                                            pyOff, innerHw, innerHh, innerR, ringHw, ringHh, ringR, coreR, glintX,
                                            glintY, glintR, glintMaxR2, glintMinR2, surprised, false, false, tanTilt,
                                            cosTilt, topBaseY, hwSpan, invTwoHw, botEndY, botDeltaY, botSlopeSpan,
                                            invEyeH, false, rimC, accentRgb, glow, weight, glowScale, gradLut, kGradN,
                                            sx0, sy0, sx1, sy1);
        } else {
            renderCyberEyeLoop<false, false>(rt, faceCx, faceCy, cosR, sinR, eye.cx, eye.cy, hw, hh, eye.r, pxOff,
                                             pyOff, innerHw, innerHh, innerR, ringHw, ringHh, ringR, coreR, glintX,
                                             glintY, glintR, glintMaxR2, glintMinR2, surprised, false, false, tanTilt,
                                             cosTilt, topBaseY, hwSpan, invTwoHw, botEndY, botDeltaY, botSlopeSpan,
                                             invEyeH, false, rimC, accentRgb, glow, weight, glowScale, gradLut, kGradN,
                                             sx0, sy0, sx1, sy1);
        }
    }
}

void StudioAvatar::renderMochiNormalEye(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR,
                                        float sinR, const EyeState& eye, StudioRgb accentRgb, float glow, float weight)
{
    (void)glow;
    const StudioRgb scleraRgb      = _config.hasCustomAccent ? accentRgb : StudioRgb{255, 248, 236};
    constexpr StudioRgb pupilRgb   = {24, 26, 34};
    constexpr StudioRgb glintRgb   = {255, 248, 236};
    const float ew                 = eye.w;
    const float eh                 = eye.h;

    if (_config.emotion == Emotion::Happy) {
        const float w     = ew * 0.90f;
        const float arch  = eh * 0.24f;
        const float thick = std::max(4.6f, ew * 0.13f);
        const float baseY = eye.cy + eh * 0.10f + eye.blink * 3.0f;
        const float ctrlY = baseY - arch * 2.0f * (1.0f - eye.blink * 0.4f);
        stroke_quad_face(rt, faceCx, faceCy, cosR, sinR, {eye.cx - w * 0.5f, baseY}, {eye.cx, ctrlY},
                         {eye.cx + w * 0.5f, baseY}, thick, scleraRgb, weight);
        return;
    }

    if (_config.emotion == Emotion::Love) {
        const float w     = ew * 0.90f;
        const float dip   = eh * 0.14f;
        const float thick = std::max(4.6f, ew * 0.13f);
        const float baseY = eye.cy - eh * 0.04f;
        stroke_quad_face(rt, faceCx, faceCy, cosR, sinR, {eye.cx - w * 0.5f, baseY}, {eye.cx, baseY + dip * 2.0f},
                         {eye.cx + w * 0.5f, baseY}, thick, scleraRgb, weight);
        return;
    }

    if (eye.blink > 0.78f) {
        const float w     = ew * 0.90f;
        const float arch  = eh * 0.14f;
        const float thick = std::max(4.2f, ew * 0.12f);
        const float baseY = eye.cy + eh * 0.07f;
        stroke_quad_face(rt, faceCx, faceCy, cosR, sinR, {eye.cx - w * 0.5f, baseY}, {eye.cx, baseY - arch * 2.0f},
                         {eye.cx + w * 0.5f, baseY}, thick, scleraRgb, weight);
        return;
    }

    const float effTopLid = clamp01(eye.topLid + eye.blink * 0.85f);
    if (effTopLid >= 0.97f) {
        return;
    }

    const float halfW = ew * 0.5f;
    const float halfH = eh * 0.5f;
    const float rad   = std::min(eye.r, std::min(halfW, halfH));

    int sx0, sy0, sx1, sy1;
    face_aabb_to_screen(faceCx, faceCy, cosR, sinR, eye.cx - halfW - 1.5f, eye.cx + halfW + 1.5f,
                        eye.cy - halfH - 1.5f, eye.cy + halfH + 1.5f, sx0, sy0, sx1, sy1);
    sy0 = std::max(sy0, rt.y0);
    sy1 = std::min(sy1, rt.y1);
    if (sy0 > sy1) {
        return;
    }

    const bool hasTopLid  = effTopLid > 0.005f || std::fabsf(eye.topTilt) > 0.005f;
    const bool hasBotLid  = eye.botLid > 0.005f || eye.botArch > 0.005f;
    const float tanTilt   = hasTopLid ? std::tanf(eye.topTilt) : 0.0f;
    const float cosTilt   = hasTopLid ? (1.0f / fast_sqrtf(1.0f + tanTilt * tanTilt)) : 1.0f;
    const float topBaseY  = -halfH + effTopLid * eh;

    const float hwSpan       = halfW + 4.0f;
    const float invTwoHw     = 0.5f / hwSpan;
    const float botEndY      = halfH - eye.botLid * eh + 5.0f * clamp01(eye.botArch);
    const float botPeakY     = halfH - eye.botLid * eh - eye.botArch * eh * 0.24f;
    const float botDeltaY    = botPeakY - botEndY;
    const float botSlopeSpan = 2.0f * botDeltaY / hwSpan;

    const float pupR  = std::max(3.5f, eh * 0.24f * eye.pupilScale);
    const float maxGx = std::max(0.0f, halfW - pupR - 1.4f);
    const float maxGy = std::max(0.0f, halfH - pupR - 1.4f);
    float rawGx       = eye.gazeX * 15.5f;
    float rawGy       = eye.gazeY * 13.0f;
    if (_config.emotion == Emotion::Dizzy) {
        rawGx += static_cast<float>(eye.side) * -5.0f;
        rawGy += static_cast<float>(eye.side) * 3.0f;
    }
    const float pupCx      = clampf(rawGx, -maxGx, maxGx);
    const float pupCy      = clampf(rawGy, -maxGy, maxGy);
    const float pupMaxR2   = (pupR + 0.65f) * (pupR + 0.65f);
    const float pupMinR2   = (pupR > 0.65f) ? ((pupR - 0.65f) * (pupR - 0.65f)) : -1.0f;

    const float glintR     = std::max(1.8f, pupR * 0.34f);
    const float glintCx    = pupCx - pupR * 0.36f;
    const float glintCy    = pupCy - pupR * 0.36f;
    const float glintMaxR2 = (glintR + 0.65f) * (glintR + 0.65f);
    const float glintMinR2 = (glintR > 0.65f) ? ((glintR - 0.65f) * (glintR - 0.65f)) : -1.0f;
    constexpr float kAaInv = 0.9090909f;

    for (int py = sy0; py <= sy1; ++py) {
        uint16_t* row   = rt.buf + (py - rt.y0) * kWidth;
        const float dx0 = (sx0 + 0.5f) - faceCx;
        const float dy0 = (py + 0.5f) - faceCy;
        float lx        = (dx0 * cosR + dy0 * sinR) - eye.cx;
        float ly        = (-dx0 * sinR + dy0 * cosR) - eye.cy;

        for (int px = sx0; px <= sx1; ++px) {
            const float dSclera = sd_round_rect(lx, ly, halfW, halfH, rad);
            if (dSclera < 0.60f) {
                float lidMask = 1.0f;
                if (hasTopLid) {
                    const float topCutY = topBaseY + tanTilt * lx;
                    const float aTop    = clamp01((ly - topCutY) * cosTilt * kAaInv + 0.5f);
                    lidMask *= aTop;
                }
                if (hasBotLid && lidMask > 0.005f) {
                    float botCutY = botEndY;
                    float invN    = 1.0f;
                    if (lx >= -hwSpan && lx <= hwSpan) {
                        const float u    = 0.5f + lx * invTwoHw;
                        botCutY          = botEndY + 4.0f * u * (1.0f - u) * botDeltaY;
                        const float dydx = (1.0f - 2.0f * u) * botSlopeSpan;
                        invN             = fast_inv_sqrtf(1.0f + dydx * dydx);
                    }
                    const float aBot = clamp01((botCutY - ly) * invN * kAaInv + 0.5f);
                    lidMask *= aBot;
                }
                if (lidMask > 0.005f) {
                    const float scleraAlpha  = clamp01(0.5f - dSclera * kAaInv);
                    const float eyeMaskAlpha = scleraAlpha * lidMask * weight;
                    if (eyeMaskAlpha > 0.005f) {
                        StudioRgb col   = scleraRgb;
                        const float pdx = lx - pupCx;
                        const float pdy = ly - pupCy;
                        const float pd2 = pdx * pdx + pdy * pdy;
                        if (pd2 < pupMaxR2) {
                            const float pupAlpha =
                                (pd2 <= pupMinR2) ? 1.0f : clamp01(0.5f - (fast_sqrtf(pd2) - pupR) * kAaInv);
                            const float gdx = lx - glintCx;
                            const float gdy = ly - glintCy;
                            const float gd2 = gdx * gdx + gdy * gdy;
                            float glintAlpha = 0.0f;
                            if (gd2 <= glintMinR2) {
                                glintAlpha = 1.0f;
                            } else if (gd2 < glintMaxR2) {
                                glintAlpha = clamp01(0.5f - (fast_sqrtf(gd2) - glintR) * kAaInv);
                            }
                            const StudioRgb pupCol =
                                mix_rgb_u8(pupilRgb, glintRgb, static_cast<int>(glintAlpha * 255.0f + 0.5f));
                            col = mix_rgb_u8(scleraRgb, pupCol, static_cast<int>(pupAlpha * 255.0f + 0.5f));
                        }

                        if (eyeMaskAlpha >= 0.996f) {
                            row[px] = pack_rgb565_fast(col.r, col.g, col.b);
                        } else {
                            blend_row_px(row, px, col, static_cast<int>(eyeMaskAlpha * 255.0f + 0.5f));
                        }
                    }
                }
            }
            lx += cosR;
            ly -= sinR;
        }
    }
}

void StudioAvatar::renderStarEye(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR, float sinR,
                                 const EyeState& eye, StudioRgb accentRgb, float glow, float weight)
{
    const float scale = weight * (1.0f - eye.blink * 0.82f);
    if (scale < 0.05f) {
        return;
    }
    const float rOuter    = std::min(eye.w, eye.h) * 0.56f * scale;
    const float rInner    = rOuter * 0.42f;
    const float px        = eye.cx + eye.gazeX * 3.5f;
    const float py        = eye.cy + eye.gazeY * 3.0f;
    const float spin      = std::sinf(_time * 3.2f) * 0.14f;
    const float pulse     = 1.0f + std::sinf(_time * 7.5f) * 0.06f;
    const StudioRgb starC = (_config.style == StudioStyle::Cyber) ? mix_rgb(accentRgb, {255, 245, 140}, 0.35f)
                                                                  : StudioRgb{255, 214, 74};

    Vec2 poly[8];
    if (glow > 0.05f) {
        build_star4_poly(px, py, rOuter * 1.2f * pulse, rInner * 1.2f * pulse, spin, poly);
        fill_poly_face(rt, faceCx, faceCy, cosR, sinR, poly, 8, starC, 0.25f * glow * weight);
    }
    build_star4_poly(px, py, rOuter * pulse, rInner * pulse, spin, poly);
    fill_poly_face(rt, faceCx, faceCy, cosR, sinR, poly, 8, starC, weight);
    build_star4_poly(px, py, rOuter * 0.52f * pulse, rInner * 0.46f * pulse, spin, poly);
    fill_poly_face(rt, faceCx, faceCy, cosR, sinR, poly, 8, {255, 255, 255}, 0.92f * weight);

    const float orbX = px + eye.side * rOuter * 0.68f;
    const float orbY = py - rOuter * 0.58f;
    const float orbR = 4.2f * (0.65f + 0.35f * std::sinf(_time * 9.0f + eye.side));
    build_star4_poly(orbX, orbY, orbR, orbR * 0.35f, _time * 2.0f, poly);
    fill_poly_face(rt, faceCx, faceCy, cosR, sinR, poly, 8, {255, 255, 255}, weight);
}

void StudioAvatar::renderHeartEye(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR, float sinR,
                                  const EyeState& eye, StudioRgb accentRgb, float glow, float weight)
{
    const float scale = weight * (1.0f - eye.blink * 0.85f);
    if (scale < 0.05f) {
        return;
    }
    const float beatSin   = std::max(0.0f, std::sinf(_time * 4.5f));
    const float beat      = 1.0f + beatSin * beatSin * beatSin * beatSin * 0.13f;
    const float size      = std::min(eye.w, eye.h) * 0.95f * scale * beat;
    const float px        = eye.cx + eye.gazeX * 3.5f;
    const float py        = eye.cy + eye.gazeY * 3.0f;
    const float tilt      = eye.side * -0.06f;
    const StudioRgb hRgb  = (_config.style == StudioStyle::Cyber) ? mix_rgb(accentRgb, {255, 92, 158}, 0.68f)
                                                                  : StudioRgb{255, 90, 146};

    Vec2 poly[24];
    if (glow > 0.05f) {
        build_heart_poly(px, py, size * 1.18f, tilt, poly);
        fill_poly_face(rt, faceCx, faceCy, cosR, sinR, poly, 24, hRgb, 0.26f * glow * weight);
    }
    build_heart_poly(px, py, size, tilt, poly);
    fill_poly_face(rt, faceCx, faceCy, cosR, sinR, poly, 24, hRgb, weight);
    fill_ellipse_face(rt, faceCx, faceCy, cosR, sinR, px - size * 0.18f, py - size * 0.16f, size * 0.11f,
                      size * 0.07f, -0.5f, {255, 255, 255}, 0.9f * weight);
    fill_circle_face(rt, faceCx, faceCy, cosR, sinR, px + size * 0.14f, py + size * 0.1f, size * 0.045f,
                     {255, 255, 255}, 0.68f * weight);
}

void StudioAvatar::renderDizzyEye(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR, float sinR,
                                  const EyeState& eye, StudioRgb accentRgb, float glow, float weight)
{
    const float maxR = std::min(eye.w, eye.h) * 0.48f * weight;
    if (maxR < 2.0f) {
        return;
    }
    const float startAngle = _time * (eye.side * 6.5f);
    const StudioRgb lineC  = (_config.style == StudioStyle::Cyber) ? mix_rgb(accentRgb, {230, 250, 255}, 0.3f)
                                                                   : StudioRgb{255, 231, 244};
    constexpr int kSteps     = 32;
    constexpr float kStepAng = (2.75f * kTwoPi) / static_cast<float>(kSteps);
    const float cStep        = std::cosf(kStepAng);
    const float sStep        = std::sinf(kStepAng);
    float cCur               = std::cosf(startAngle);
    float sCur               = std::sinf(startAngle);
    const float dr           = maxR * (1.0f / static_cast<float>(kSteps));
    Vec2 pts[kSteps + 1];
    for (int i = 0; i <= kSteps; ++i) {
        const float r = static_cast<float>(i) * dr;
        pts[i]        = {eye.cx + cCur * r, eye.cy + sCur * r};
        const float nc = cCur * cStep - sCur * sStep;
        sCur           = cCur * sStep + sCur * cStep;
        cCur           = nc;
    }
    if (glow > 0.05f) {
        stroke_polyline_face(rt, faceCx, faceCy, cosR, sinR, pts, kSteps + 1, 5.2f, accentRgb, 0.3f * glow * weight);
    }
    stroke_polyline_face(rt, faceCx, faceCy, cosR, sinR, pts, kSteps + 1, 2.8f, lineC, 0.96f * weight);
}

void StudioAvatar::renderEye(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR, float sinR,
                             const EyeState& eye, StudioRgb accentRgb, float glow)
{
    if (!eye.visible) {
        return;
    }
    if (_config.eyeStyleOverride >= 0) {
        renderClassicOrOverrideEye(rt, faceCx, faceCy, cosR, sinR, eye, _config.eyeStyleOverride, accentRgb, glow);
        return;
    }
    if (_config.style == StudioStyle::Classic) {
        const EmotionPreset& p = preset_for_emotion(_config.emotion);
        renderClassicOrOverrideEye(rt, faceCx, faceCy, cosR, sinR, eye, p.classicEye, accentRgb, glow);
        return;
    }

    const float starW    = _starWeight.value;
    const float heartW   = _heartWeight.value;
    const float dizzyW   = _dizzyWeight.value;
    const float specialW = clamp01(starW + heartW + dizzyW);
    const float normalW  = clamp01(1.0f - specialW);

    if (normalW > 0.02f) {
        if (_config.style == StudioStyle::Cyber) {
            renderCyberNormalEye(rt, faceCx, faceCy, cosR, sinR, eye, accentRgb, glow, normalW);
        } else {
            renderMochiNormalEye(rt, faceCx, faceCy, cosR, sinR, eye, accentRgb, glow, normalW);
        }
    }
    if (starW > 0.02f) {
        renderStarEye(rt, faceCx, faceCy, cosR, sinR, eye, accentRgb, glow, starW);
    }
    if (heartW > 0.02f) {
        renderHeartEye(rt, faceCx, faceCy, cosR, sinR, eye, accentRgb, glow, heartW);
    }
    if (dizzyW > 0.02f) {
        renderDizzyEye(rt, faceCx, faceCy, cosR, sinR, eye, accentRgb, glow, dizzyW);
    }
}

void StudioAvatar::renderMouth(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR, float sinR,
                               StudioRgb accentRgb, float glow, float mx, float my)
{
    if (_key_elements.mouth && !_key_elements.mouth->getVisible()) {
        return;
    }
    const float open          = clamp01(_mouthOpen.value);
    const float curve         = _mouthCurve.value;
    const float mScale        = clampf(_config.mouthScale, 0.5f, 1.8f);
    const float width         = 26.0f * _mouthWidth.value * mScale;
    const EmotionPreset& pres = effective_preset(_config.style, _config.emotion);
    const MouthMode mode      = pres.mouthMode;

    int8_t explicitMouth = _config.mouthStyleOverride;
    if (explicitMouth < 0 && _config.style == StudioStyle::Classic) {
        explicitMouth = pres.classicMouth;
    }
    if (explicitMouth >= 0) {
        renderExplicitMouth(rt, faceCx, faceCy, cosR, sinR, explicitMouth, accentRgb, glow, mx, my, open, curve, mScale);
        return;
    }

    auto stroke_wavy = [&](float w, float amp, StudioRgb gCol, float gAlpha, StudioRgb sCol, float sAlpha) {
        constexpr int kSteps = 16;
        Vec2 pts[kSteps + 1];
        const float hw = w * 0.5f;
        for (int i = 0; i <= kSteps; ++i) {
            const float t = static_cast<float>(i) / kSteps;
            pts[i]        = {lerpf(mx - hw, mx + hw, t), my + 2.0f + std::sinf(t * kPi * 3.0f + _time * 4.0f) * amp};
        }
        if (gAlpha > 0.01f) {
            stroke_polyline_face(rt, faceCx, faceCy, cosR, sinR, pts, kSteps + 1, 5.0f, gCol, gAlpha);
        }
        stroke_polyline_face(rt, faceCx, faceCy, cosR, sinR, pts, kSteps + 1, 2.5f, sCol, sAlpha);
    };

    // Active Cyber 5-bar voice equalizer waveform during speech
    if (_config.style == StudioStyle::Cyber && _external_mouth >= 0.0f && open > 0.04f) {
        constexpr int kBars = 5;
        const float barW    = 4.2f * mScale;
        const float gap     = 3.5f * mScale;
        const float totalW  = kBars * barW + (kBars - 1) * gap;
        const float startX  = mx - totalW * 0.5f;
        const StudioRgb coreC = mix_rgb(accentRgb, {235, 252, 255}, 0.35f);

        for (int i = 0; i < kBars; ++i) {
            const float cDist = std::fabsf(static_cast<float>(i - 2));
            const float env   = 1.0f - cDist * 0.22f;
            const float wave  = 0.62f + 0.38f * std::sinf(_time * 22.0f + i * 1.45f);
            const float bh    = std::max(3.5f, open * 26.0f * env * wave * mScale);
            const float bx    = startX + i * (barW + gap);
            const float by    = my - bh * 0.5f;
            if (glow > 0.05f) {
                fill_round_rect_face(rt, faceCx, faceCy, cosR, sinR, bx - 1.5f, by - 1.5f, barW + 3.0f, bh + 3.0f,
                                     3.0f, accentRgb, 0.25f * glow);
            }
            fill_round_rect_face(rt, faceCx, faceCy, cosR, sinR, bx, by, barW, bh, 2.2f, coreC, 0.96f);
        }
        return;
    }

    if (_config.style == StudioStyle::Cyber) {
        const StudioRgb strokeC = mix_rgb(accentRgb, {235, 252, 255}, 0.32f);
        const float glowA       = 0.32f * glow;

        if (mode == MM_O || (open > 0.45f && curve >= -0.2f)) {
            const float rx = (5.5f + open * 6.5f) * mScale;
            const float ry = (3.5f + open * 10.5f) * mScale;
            if (glow > 0.05f) {
                fill_ellipse_face(rt, faceCx, faceCy, cosR, sinR, mx, my + 2.0f, rx + 3.0f, ry + 3.0f, 0.0f,
                                  accentRgb, 0.2f * glow);
            }
            fill_ellipse_face(rt, faceCx, faceCy, cosR, sinR, mx, my + 2.0f, rx, ry, 0.0f, {9, 22, 43}, 1.0f, true,
                              2.6f, strokeC);
            return;
        }
        if (mode == MM_Wavy) {
            stroke_wavy(width, 2.8f, accentRgb, glowA, strokeC, 0.95f);
            return;
        }
        if (mode == MM_Pout) {
            const float hw   = width * 0.5f;
            const Vec2 pts[4] = {
                {mx - hw, my + 5.0f},
                {mx - hw * 0.33f, my - 1.0f},
                {mx + hw * 0.33f, my + 3.0f},
                {mx + hw, my - 2.0f},
            };
            if (glowA > 0.01f) {
                stroke_polyline_face(rt, faceCx, faceCy, cosR, sinR, pts, 4, 5.5f, accentRgb, glowA);
            }
            stroke_polyline_face(rt, faceCx, faceCy, cosR, sinR, pts, 4, 2.8f, strokeC, 0.95f);
            return;
        }

        const float hw   = width * 0.5f;
        const float bend = curve * 11.0f * mScale;
        if (open > 0.14f) {
            // Open cyber D-smile polygon
            Vec2 poly[18];
            for (int i = 0; i <= 8; ++i) {
                const float t = static_cast<float>(i) / 8.0f;
                const float u = 1.0f - t;
                poly[i]       = {
                    lerpf(mx - hw, mx + hw, t),
                    u * u * (my - 2.0f) + 2.0f * u * t * (my + 2.0f + bend * 0.4f) + t * t * (my - 2.0f),
                };
            }
            for (int i = 0; i <= 8; ++i) {
                const float t = static_cast<float>(i) / 8.0f;
                const float u = 1.0f - t;
                poly[9 + i]   = {
                    lerpf(mx + hw, mx - hw, t),
                    u * u * (my - 2.0f) + 2.0f * u * t * (my + 8.0f + open * 18.0f * mScale) + t * t * (my - 2.0f),
                };
            }
            fill_poly_face(rt, faceCx, faceCy, cosR, sinR, poly, 18, accentRgb, 0.22f);
            stroke_polyline_face(rt, faceCx, faceCy, cosR, sinR, poly, 18, 2.6f, strokeC, 0.95f, true);
        } else {
            if (glow > 0.05f) {
                stroke_quad_face(rt, faceCx, faceCy, cosR, sinR, {mx - hw, my}, {mx, my + bend}, {mx + hw, my}, 5.4f,
                                 accentRgb, glowA);
            }
            stroke_quad_face(rt, faceCx, faceCy, cosR, sinR, {mx - hw, my}, {mx, my + bend}, {mx + hw, my}, 2.6f,
                             strokeC, 0.95f);
        }
        return;
    }

    // Mochi (Style C Warm Dot) mouth: pure warm-white lines & dark-interior capsules (zero pink tongue)
    const StudioRgb lineC     = _config.hasCustomAccent ? accentRgb : StudioRgb{255, 248, 236};
    constexpr StudioRgb cavC  = {24, 26, 34};

    if (mode == MM_O && (_external_mouth < 0.0f || open <= 0.55f)) {
        const float effOpen = std::max(open, 0.14f);
        const float rx      = (4.8f + effOpen * 7.5f) * mScale;
        const float ry      = (4.5f + effOpen * 10.0f) * mScale;
        fill_ellipse_face(rt, faceCx, faceCy, cosR, sinR, mx, my + 2.0f, rx, ry, 0.0f, {0, 0, 0}, 1.0f, true, 2.8f,
                          lineC);
        return;
    }

    if (open > 0.10f) {
        if (curve > 0.35f && _external_mouth < 0.0f) {
            const float hw   = std::max(width * 0.45f, (10.5f + open * 6.0f) * mScale);
            const float drop = (5.5f + open * 15.0f) * mScale;
            Vec2 poly[18];
            for (int i = 0; i <= 8; ++i) {
                const float t = static_cast<float>(i) / 8.0f;
                const float u = 1.0f - t;
                poly[i]       = {
                    lerpf(mx - hw, mx + hw, t),
                    u * u * (my - 2.0f) + 2.0f * u * t * (my + 1.0f) + t * t * (my - 2.0f),
                };
            }
            for (int i = 0; i <= 8; ++i) {
                const float t = static_cast<float>(i) / 8.0f;
                const float u = 1.0f - t;
                poly[9 + i]   = {
                    lerpf(mx + hw, mx - hw, t),
                    u * u * (my - 2.0f) + 2.0f * u * t * (my + drop) + t * t * (my - 2.0f),
                };
            }
            fill_poly_face(rt, faceCx, faceCy, cosR, sinR, poly, 18, cavC, 1.0f);
            stroke_polyline_face(rt, faceCx, faceCy, cosR, sinR, poly, 18, 2.8f, lineC, 1.0f, true);
        } else {
            const float capW = std::max(14.0f, (14.0f + (1.0f - open) * 8.0f) * mScale);
            const float capH = std::max(6.0f, (4.5f + open * 16.0f) * mScale);
            const float capR = std::min(capW, capH) * 0.48f;
            const float capX = mx - capW * 0.5f;
            const float capY = my - capH * 0.45f + 1.0f;
            fill_round_rect_face(rt, faceCx, faceCy, cosR, sinR, capX, capY, capW, capH, capR, cavC, 1.0f);
            stroke_round_rect_face(rt, faceCx, faceCy, cosR, sinR, capX, capY, capW, capH, capR, 2.8f, lineC, 1.0f);
        }
        return;
    }

    if (mode == MM_Wavy) {
        stroke_wavy(width * 0.85f, 2.2f, lineC, 0.0f, lineC, 1.0f);
        return;
    }

    if (mode == MM_Pout) {
        const float hw = width * 0.44f;
        stroke_line_face(rt, faceCx, faceCy, cosR, sinR, {mx - hw, my + 1.0f}, {mx + hw, my + 1.0f}, 3.0f, lineC, 1.0f);
        return;
    }

    if (_config.emotion == Emotion::Thinking) {
        const float hw = width * 0.42f;
        stroke_line_face(rt, faceCx, faceCy, cosR, sinR, {mx + 3.0f - hw, my}, {mx + 3.0f + hw, my}, 2.8f, lineC, 1.0f);
        return;
    }

    const float hw = width * 0.44f;
    if (curve < -0.15f) {
        const float lift = std::fabsf(curve) * 9.0f * mScale;
        stroke_quad_face(rt, faceCx, faceCy, cosR, sinR, {mx - hw, my + 2.5f}, {mx, my + 2.5f - lift},
                         {mx + hw, my + 2.5f}, 2.8f, lineC, 1.0f);
    } else {
        const float dip = (2.5f + std::max(0.0f, curve) * 8.0f) * mScale;
        stroke_quad_face(rt, faceCx, faceCy, cosR, sinR, {mx - hw, my - 1.0f}, {mx, my - 1.0f + dip},
                         {mx + hw, my - 1.0f}, 2.8f, lineC, 1.0f);
    }
}

void StudioAvatar::renderExplicitMouth(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR, float sinR,
                                       int mouthType, StudioRgb accentRgb, float glow, float mx, float my, float open,
                                       float curve, float mScale)
{
    (void)curve;
    const bool isClassic  = (_config.style == StudioStyle::Classic);
    const float strokeA   = 0.98f;
    const float glowA     = (isClassic ? 0.14f : 0.3f) * glow;
    const bool useGlow    = !isClassic && glow > 0.05f;
    const float speakOpen = (_external_mouth >= 0.0f) ? open : std::max(0.0f, open - 0.18f);

    if (mouthType == CM_Bar) {
        const float barW = 46.0f * mScale;
        const float barH = 5.2f * mScale;
        if (_external_mouth >= 0.0f && open > 0.05f) {
            const float dynW = barW * (0.62f + 0.25f * (1.0f - open));
            const float dynH = barH + open * 16.0f * mScale;
            if (useGlow) {
                fill_round_rect_face(rt, faceCx, faceCy, cosR, sinR, mx - dynW * 0.5f - 2.0f,
                                     my - dynH * 0.5f - 2.0f, dynW + 4.0f, dynH + 4.0f, dynH * 0.5f, accentRgb,
                                     glowA);
            }
            stroke_round_rect_face(rt, faceCx, faceCy, cosR, sinR, mx - dynW * 0.5f, my - dynH * 0.5f, dynW, dynH,
                                   dynH * 0.5f, 3.2f, accentRgb, strokeA);
            return;
        }
        if (useGlow) {
            fill_round_rect_face(rt, faceCx, faceCy, cosR, sinR, mx - barW * 0.5f - 2.0f, my - barH * 0.5f - 2.0f,
                                 barW + 4.0f, barH + 4.0f, barH, accentRgb, glowA);
        }
        fill_round_rect_face(rt, faceCx, faceCy, cosR, sinR, mx - barW * 0.5f, my - barH * 0.5f, barW, barH,
                             barH * 0.5f, accentRgb, strokeA);
        return;
    }

    if (mouthType == CM_Smile) {
        const float hw   = 16.0f * mScale;
        const float bend = 10.0f * mScale;
        if (speakOpen > 0.14f) {
            Vec2 poly[18];
            for (int i = 0; i <= 8; ++i) {
                const float t = static_cast<float>(i) / 8.0f;
                const float u = 1.0f - t;
                poly[i]       = {lerpf(mx - hw, mx + hw, t),
                                 u * u * (my - 2.0f) + 2.0f * u * t * (my + 1.0f) + t * t * (my - 2.0f)};
            }
            for (int i = 0; i <= 8; ++i) {
                const float t = static_cast<float>(i) / 8.0f;
                const float u = 1.0f - t;
                poly[9 + i] = {lerpf(mx + hw, mx - hw, t),
                               u * u * (my - 2.0f) + 2.0f * u * t * (my + 8.0f + speakOpen * 18.0f * mScale) +
                                   t * t * (my - 2.0f)};
            }
            fill_poly_face(rt, faceCx, faceCy, cosR, sinR, poly, 18, isClassic ? StudioRgb{45, 26, 43} : accentRgb,
                           isClassic ? 1.0f : 0.22f);
            stroke_polyline_face(rt, faceCx, faceCy, cosR, sinR, poly, 18, 3.2f, accentRgb, strokeA, true);
        } else {
            if (useGlow) {
                stroke_quad_face(rt, faceCx, faceCy, cosR, sinR, {mx - hw, my - 2.0f}, {mx, my + bend},
                                 {mx + hw, my - 2.0f}, 6.0f, accentRgb, glowA);
            }
            stroke_quad_face(rt, faceCx, faceCy, cosR, sinR, {mx - hw, my - 2.0f}, {mx, my + bend},
                             {mx + hw, my - 2.0f}, 3.4f, accentRgb, strokeA);
        }
        return;
    }

    if (mouthType == CM_Cat) {
        const float hw  = 14.0f * mScale;
        const float dip = 6.5f * mScale;
        if (speakOpen > 0.16f) {
            const float rx = (8.0f + speakOpen * 5.0f) * mScale;
            const float ry = (4.0f + speakOpen * 10.0f) * mScale;
            fill_ellipse_face(rt, faceCx, faceCy, cosR, sinR, mx, my + 2.0f, rx, ry, 0.0f, {75, 24, 46}, 1.0f, true,
                              3.0f, accentRgb);
            return;
        }
        if (useGlow) {
            stroke_quad_face(rt, faceCx, faceCy, cosR, sinR, {mx - hw, my - 1.0f}, {mx - hw * 0.5f, my + dip},
                             {mx, my}, 5.5f, accentRgb, glowA);
            stroke_quad_face(rt, faceCx, faceCy, cosR, sinR, {mx, my}, {mx + hw * 0.5f, my + dip},
                             {mx + hw, my - 1.0f}, 5.5f, accentRgb, glowA);
        }
        stroke_quad_face(rt, faceCx, faceCy, cosR, sinR, {mx - hw, my - 1.0f}, {mx - hw * 0.5f, my + dip}, {mx, my},
                         3.0f, accentRgb, strokeA);
        stroke_quad_face(rt, faceCx, faceCy, cosR, sinR, {mx, my}, {mx + hw * 0.5f, my + dip}, {mx + hw, my - 1.0f},
                         3.0f, accentRgb, strokeA);
        return;
    }

    if (mouthType == CM_Open) {
        const float rx = (12.0f + open * 4.0f) * mScale;
        const float ry = (7.0f + open * 10.0f) * mScale;
        Vec2 poly[20];
        for (int i = 0; i < 6; ++i) {
            const float t = static_cast<float>(i) / 5.0f;
            const float u = 1.0f - t;
            poly[i]       = {lerpf(mx - rx, mx + rx, t),
                             u * u * (my - 3.0f) + 2.0f * u * t * (my - 1.0f) + t * t * (my - 3.0f)};
        }
        for (int i = 0; i < 7; ++i) {
            const float t = static_cast<float>(i) / 6.0f;
            const float u = 1.0f - t;
            poly[6 + i]   = {
                u * u * (mx + rx) + 2.0f * u * t * (mx + rx * 0.85f) + t * t * mx,
                u * u * (my - 3.0f) + 2.0f * u * t * (my + ry * 1.4f) + t * t * (my + ry * 1.4f),
            };
        }
        for (int i = 0; i < 7; ++i) {
            const float t = static_cast<float>(i) / 6.0f;
            const float u = 1.0f - t;
            poly[13 + i]  = {
                u * u * mx + 2.0f * u * t * (mx - rx * 0.85f) + t * t * (mx - rx),
                u * u * (my + ry * 1.4f) + 2.0f * u * t * (my + ry * 1.4f) + t * t * (my - 3.0f),
            };
        }
        const float tongY  = my + ry * 0.85f + 2.0f;
        const float tongRx = rx * 0.72f;
        const float tongRy = ry * 0.58f;
        int sx0, sy0, sx1, sy1;
        face_aabb_to_screen(faceCx, faceCy, cosR, sinR, mx - rx - 3.0f, mx + rx + 3.0f, my - 6.0f,
                            my + ry * 1.5f + 4.0f, sx0, sy0, sx1, sy1);
        sy0 = std::max(sy0, rt.y0);
        sy1 = std::min(sy1, rt.y1);
        if (sy0 > sy1) {
            return;
        }
        const EllipseInv eTong = make_ellipse_inv(tongRx, tongRy);
        PolyEdgeCache* edgePtr = rt.work ? &rt.work->edge_cache : nullptr;
        if (edgePtr) {
            init_poly_edge_cache(poly, 20, *edgePtr);
        }
        for (int py = sy0; py <= sy1; ++py) {
            uint16_t* row   = rt.buf + (py - rt.y0) * kWidth;
            const float dx0 = (sx0 + 0.5f) - faceCx;
            const float dy0 = (py + 0.5f) - faceCy;
            float fx        = dx0 * cosR + dy0 * sinR;
            float fy        = -dx0 * sinR + dy0 * cosR;
            for (int px = sx0; px <= sx1; ++px) {
                const float dm = edgePtr ? sd_poly_cached(fx, fy, 20, *edgePtr) : sd_poly(fx, fy, poly, 20);
                const float cm = clamp01(0.5f - dm);
                if (cm > 0.005f) {
                    StudioRgb c     = {75, 24, 46};
                    const float tdx = fx - mx;
                    const float tdy = fy - tongY;
                    if (std::fabsf(tdx) <= tongRx + 1.0f && std::fabsf(tdy) <= tongRy + 1.0f) {
                        const float dtg = sd_ellipse_fast(tdx, tdy, eTong);
                        if (dtg < 0.5f) {
                            c = mix_rgb_u8(c, {255, 121, 168}, static_cast<int>(clamp01(0.5f - dtg) * 255.0f + 0.5f));
                        }
                    }
                    blend_row_px(row, px, c, static_cast<int>(cm * 255.0f + 0.5f));
                }
                const float cOut = clamp01(0.5f - (std::fabsf(dm) - 1.5f));
                if (cOut > 0.005f) {
                    blend_row_px(row, px, accentRgb, static_cast<int>(cOut * strokeA * 255.0f + 0.5f));
                }
                fx += cosR;
                fy -= sinR;
            }
        }
        return;
    }

    if (mouthType == CM_Wave) {
        constexpr int kSteps = 16;
        Vec2 pts[kSteps + 1];
        const float hw = 15.0f * mScale;
        for (int i = 0; i <= kSteps; ++i) {
            const float t = static_cast<float>(i) / kSteps;
            pts[i]        = {lerpf(mx - hw, mx + hw, t), my + 1.0f + std::sinf(t * kPi * 3.0f + _time * 4.0f) * 2.8f};
        }
        if (useGlow) {
            stroke_polyline_face(rt, faceCx, faceCy, cosR, sinR, pts, kSteps + 1, 5.0f, accentRgb, glowA);
        }
        stroke_polyline_face(rt, faceCx, faceCy, cosR, sinR, pts, kSteps + 1, 2.5f, accentRgb, strokeA);
        return;
    }

    // CM_Surprised ('o')
    const float rx = (6.5f + std::max(open, 0.25f) * 6.5f) * mScale;
    const float ry = (5.0f + std::max(open, 0.25f) * 9.5f) * mScale;
    if (useGlow) {
        fill_ellipse_face(rt, faceCx, faceCy, cosR, sinR, mx, my + 1.0f, rx + 3.0f, ry + 3.0f, 0.0f, accentRgb,
                          glowA);
    }
    fill_ellipse_face(rt, faceCx, faceCy, cosR, sinR, mx, my + 1.0f, rx, ry, 0.0f,
                      isClassic ? StudioRgb{11, 14, 22} : StudioRgb{9, 22, 43}, 1.0f, true, 3.0f, accentRgb);
}

void StudioAvatar::renderOverlays(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR, float sinR,
                                  StudioRgb accentRgb, float glow, const EyeState& leftEye, const EyeState& rightEye)
{
    auto overlaps_strip = [&](float minFx, float maxFx, float minFy, float maxFy) -> bool {
        int sx0, sy0, sx1, sy1;
        face_aabb_to_screen(faceCx, faceCy, cosR, sinR, minFx, maxFx, minFy, maxFy, sx0, sy0, sx1, sy1);
        return sy0 <= rt.y1 && sy1 >= rt.y0;
    };

    if (_config.style == StudioStyle::Mochi) {
        if (_config.showOverlayMarks && _config.badgeOverride < 0) {
            constexpr StudioRgb markC = {255, 232, 200};
            const float mx            = rightEye.cx + rightEye.w * 0.5f + 12.0f;
            const float my            = rightEye.cy - rightEye.h * 0.5f - 2.0f;

            if (_config.emotion == Emotion::Surprised && _emotion_elapsed < 0.72f) {
                const float alpha =
                    (_emotion_elapsed > 0.48f) ? clamp01(1.0f - (_emotion_elapsed - 0.48f) / 0.24f) : 1.0f;
                if (alpha > 0.02f && overlaps_strip(mx - 6.0f, mx + 6.0f, my - 18.0f, my + 16.0f)) {
                    stroke_line_face(rt, faceCx, faceCy, cosR, sinR, {mx, my - 13.0f}, {mx, my + 2.0f}, 3.6f, markC,
                                     alpha);
                    fill_circle_face(rt, faceCx, faceCy, cosR, sinR, mx, my + 9.5f, 2.2f, markC, alpha);
                }
            } else if (_config.emotion == Emotion::Doubt && _emotion_elapsed < 1.32f) {
                const float alpha =
                    (_emotion_elapsed > 0.96f) ? clamp01(1.0f - (_emotion_elapsed - 0.96f) / 0.36f) : 1.0f;
                if (alpha > 0.02f && overlaps_strip(mx - 10.0f, mx + 10.0f, my - 17.0f, my + 14.0f)) {
                    Vec2 arcPts[12];
                    for (int i = 0; i < 10; ++i) {
                        const float t = static_cast<float>(i) / 9.0f;
                        const float a = lerpf(kPi * 1.05f, kTwoPi + kPi * 0.25f, t);
                        arcPts[i]     = {mx + std::cosf(a) * 5.8f, (my - 7.0f) + std::sinf(a) * 5.8f};
                    }
                    arcPts[10] = {mx + 0.4f, my + 0.5f};
                    arcPts[11] = {mx, my + 3.5f};
                    stroke_polyline_face(rt, faceCx, faceCy, cosR, sinR, arcPts, 12, 3.0f, markC, alpha);
                    fill_circle_face(rt, faceCx, faceCy, cosR, sinR, mx, my + 9.5f, 2.0f, markC, alpha);
                }
            } else if (_config.emotion == Emotion::Thinking) {
                if (!(_external_mouth >= 0.0f && _mouthOpen.value > 0.05f)) {
                    const float tx = rightEye.cx + rightEye.w * 0.5f + 2.0f;
                    const float ty = rightEye.cy - rightEye.h * 0.5f - 10.0f;
                    if (overlaps_strip(tx - 6.0f, tx + 28.0f, ty - 9.0f, ty + 6.0f)) {
                        for (int i = 0; i < 3; ++i) {
                            const float wave = 0.5f + 0.5f * std::sinf(_time * 4.5f - i * 0.95f);
                            const float r    = 2.6f + wave * 1.4f;
                            const float x    = tx + i * 11.0f;
                            const float y    = ty - wave * 3.0f;
                            fill_circle_face(rt, faceCx, faceCy, cosR, sinR, x, y, r, markC, 0.48f + wave * 0.52f);
                        }
                    }
                }
            } else if (_config.emotion == Emotion::Sleepy) {
                const float zx0 = rightEye.cx + rightEye.w * 0.5f + 6.0f;
                const float zy0 = rightEye.cy - rightEye.h * 0.5f + 4.0f;
                if (overlaps_strip(zx0 - 10.0f, zx0 + 30.0f, zy0 - 44.0f, zy0 + 12.0f)) {
                    for (int i = 0; i < 2; ++i) {
                        const float phase = std::fmodf(_time * 0.45f + i * 0.48f, 1.0f);
                        const float zx    = zx0 + i * 11.0f + std::sinf(phase * kTwoPi) * 2.5f;
                        const float zy    = zy0 - phase * 24.0f - i * 7.0f;
                        const float sz    = (i == 0 ? 7.5f : 10.5f) + phase * 2.5f;
                        const float a =
                            (phase < 0.18f ? phase / 0.18f : (phase > 0.72f ? (1.0f - phase) / 0.28f : 1.0f)) *
                            (i == 0 ? 0.72f : 0.94f);
                        const Vec2 pts[4] = {
                            {zx - sz * 0.4f, zy - sz * 0.4f},
                            {zx + sz * 0.4f, zy - sz * 0.4f},
                            {zx - sz * 0.4f, zy + sz * 0.4f},
                            {zx + sz * 0.4f, zy + sz * 0.4f},
                        };
                        stroke_polyline_face(rt, faceCx, faceCy, cosR, sinR, pts, 4, 2.0f + i * 0.4f, markC, a);
                    }
                }
            }
        }
        return;
    }

    const float tear = _tear.value;
    if (tear > 0.05f) {
        const StudioRgb tearC =
            (_config.style == StudioStyle::Cyber) ? mix_rgb(accentRgb, {165, 235, 255}, 0.65f) : StudioRgb{123, 223, 255};
        const EyeState* eyes[2] = {&leftEye, &rightEye};
        for (int e = 0; e < 2; ++e) {
            const EyeState& eye = *eyes[e];
            if (!eye.visible) continue;
            const float rimY = eye.cy + eye.h * 0.36f;
            if (!overlaps_strip(eye.cx - eye.w * 0.35f - 4.0f, eye.cx + eye.w * 0.35f + 4.0f, rimY - 6.0f,
                                rimY + 34.0f)) {
                continue;
            }
            fill_ellipse_face(rt, faceCx, faceCy, cosR, sinR, eye.cx, rimY, eye.w * 0.3f, 3.2f, 0.0f, tearC,
                              0.92f * tear);
            const float phase = std::fmodf(_time * 0.9f + (eye.side > 0 ? 0.45f : 0.0f), 1.0f);
            const float dropX = eye.cx + eye.side * eye.w * 0.25f;
            const float dropY = rimY + 4.0f + phase * 24.0f;
            const float dropA = (phase < 0.7f ? 1.0f : 1.0f - (phase - 0.7f) / 0.3f) * tear;
            fill_circle_face(rt, faceCx, faceCy, cosR, sinR, dropX, dropY, 3.6f, tearC, 0.92f * dropA);
            const Vec2 tri[3] = {{dropX - 3.3f, dropY - 0.5f}, {dropX + 3.3f, dropY - 0.5f}, {dropX, dropY - 7.0f}};
            fill_poly_face(rt, faceCx, faceCy, cosR, sinR, tri, 3, tearC, 0.92f * dropA);
            fill_circle_face(rt, faceCx, faceCy, cosR, sinR, dropX - 1.0f, dropY - 1.0f, 1.1f, {255, 255, 255},
                             dropA);
        }
    }

    const float anger = _anger.value;
    if (anger > 0.05f && _config.style != StudioStyle::Classic) {
        const float ax = rightEye.cx + rightEye.w * 0.52f + 8.0f;
        const float ay = rightEye.cy - rightEye.h * 0.54f - 4.0f;
        if (overlaps_strip(ax - 12.0f, ax + 12.0f, ay - 12.0f, ay + 12.0f)) {
            const float pulse   = 1.0f + std::sinf(_time * 12.0f) * 0.14f;
            const StudioRgb col = (_config.style == StudioStyle::Mochi) ? StudioRgb{255, 94, 126}
                                                                        : mix_rgb(accentRgb, {255, 90, 90}, 0.7f);
            for (int k = 0; k < 4; ++k) {
                const float a  = k * (kPi * 0.5f) + 0.35f;
                const float ca = std::cosf(a);
                const float sa = std::sinf(a);
                auto rotPt     = [&](float px, float py) -> Vec2 {
                    const float sx = px * pulse;
                    const float sy = py * pulse;
                    return {ax + sx * ca - sy * sa, ay + sx * sa + sy * ca};
                };
                stroke_quad_face(rt, faceCx, faceCy, cosR, sinR, rotPt(3.0f, 8.0f), rotPt(3.5f, 3.5f),
                                 rotPt(8.0f, 3.0f), 2.6f, col, anger * 0.95f);
            }
        }
    }

    const float thinking = _thinking.value;
    if (thinking > 0.05f && overlaps_strip(80.0f, 124.0f, -78.0f, -58.0f)) {
        const StudioRgb dotRgb = (_config.style == StudioStyle::Cyber) ? accentRgb : StudioRgb{255, 215, 240};
        for (int i = 0; i < 3; ++i) {
            const float wave = 0.5f + 0.5f * std::sinf(_time * 4.5f - i * 0.95f);
            const float r    = 2.8f + wave * 2.1f;
            const float x    = 88.0f + i * 13.0f;
            const float y    = -66.0f - wave * 3.5f;
            if (glow > 0.05f && _config.style != StudioStyle::Classic) {
                fill_circle_face(rt, faceCx, faceCy, cosR, sinR, x, y, r + 2.5f, dotRgb, 0.22f * glow * thinking);
            }
            fill_circle_face(rt, faceCx, faceCy, cosR, sinR, x, y, r, dotRgb, (0.45f + wave * 0.55f) * thinking);
        }
    }

    const float sleepy = _sleepy.value;
    if (sleepy > 0.05f && _config.style != StudioStyle::Classic && overlaps_strip(82.0f, 128.0f, -92.0f, -30.0f)) {
        const StudioRgb zCol = (_config.style == StudioStyle::Cyber) ? mix_rgb(accentRgb, {220, 245, 255}, 0.4f)
                                                                     : StudioRgb{196, 218, 255};
        for (int i = 0; i < 3; ++i) {
            const float phase = std::fmodf(_time * 0.48f + i * 0.33f, 1.0f);
            const float zx    = 92.0f + i * 11.0f + std::sinf(phase * kTwoPi) * 4.0f;
            const float zy    = -40.0f - phase * 42.0f;
            const float sz    = 9.0f + phase * 6.0f;
            const float a     = (phase < 0.2f ? phase / 0.2f : (phase > 0.72f ? (1.0f - phase) / 0.28f : 1.0f)) *
                            sleepy * 0.92f;
            const Vec2 pts[4] = {
                {zx - sz * 0.4f, zy - sz * 0.4f},
                {zx + sz * 0.4f, zy - sz * 0.4f},
                {zx - sz * 0.4f, zy + sz * 0.4f},
                {zx + sz * 0.4f, zy + sz * 0.4f},
            };
            stroke_polyline_face(rt, faceCx, faceCy, cosR, sinR, pts, 4, 2.0f + phase * 0.6f, zCol, a);
        }
    }

    const float heartW = _heartWeight.value;
    if (heartW > 0.25f && _config.style != StudioStyle::Classic && overlaps_strip(-124.0f, 124.0f, -82.0f, -32.0f)) {
        for (int i = 0; i < 2; ++i) {
            const float phase = std::fmodf(_time * 0.65f + i * 0.5f, 1.0f);
            const float hx    = (i == 0 ? -108.0f : 108.0f) + std::sinf(phase * 5.0f) * 4.0f;
            const float hy    = -44.0f - phase * 26.0f;
            const float a     = (phase < 0.25f ? phase / 0.25f : 1.0f - (phase - 0.25f) / 0.75f) * heartW * 0.85f;
            Vec2 poly[24];
            build_heart_poly(hx, hy, 10.0f + phase * 3.0f, (i == 0 ? -0.2f : 0.2f), poly);
            fill_poly_face(rt, faceCx, faceCy, cosR, sinR, poly, 24, {255, 118, 172}, a);
        }
    }
}

void StudioAvatar::renderCornerBadge(const StudioRenderTarget& rt, StudioRgb accentRgb, float glow)
{
    if (rt.y0 > 84 || rt.y1 < 10) {
        return;
    }
    int8_t badge = _config.badgeOverride;
    if (badge < 0) {
        if (_config.style != StudioStyle::Classic) {
            return;
        }
        badge = preset_for_emotion(_config.emotion).classicBadge;
    }
    if (badge <= CB_None) {
        return;
    }

    const float bx = 266.0f;
    const float by = 44.0f + std::sinf(_time * 2.8f) * 2.2f;

    // Screen-space (cosR=1, sinR=0, origin=0,0)
    if (badge == CB_Heart) {
        const float bSin  = std::max(0.0f, std::sinf(_time * 3.8f));
        const float pulse = 1.0f + bSin * bSin * bSin * bSin * 0.1f;
        Vec2 poly[24];
        if (glow > 0.05f && _config.style != StudioStyle::Classic) {
            build_heart_poly(bx, by, 26.0f * pulse, 0.04f, poly);
            fill_poly_face(rt, 0.0f, 0.0f, 1.0f, 0.0f, poly, 24, {255, 126, 182}, 0.28f);
        }
        build_heart_poly(bx, by, 23.0f * pulse, 0.04f, poly);
        fill_poly_face(rt, 0.0f, 0.0f, 1.0f, 0.0f, poly, 24, {255, 126, 182}, 1.0f);
    } else if (badge == CB_Sparkle) {
        const float pulse = 1.0f + std::sinf(_time * 5.2f) * 0.12f;
        Vec2 poly[8];
        build_star4_poly(bx, by, 13.0f * pulse, 4.8f * pulse, std::sinf(_time * 2.0f) * 0.15f, poly);
        fill_poly_face(rt, 0.0f, 0.0f, 1.0f, 0.0f, poly, 8, {255, 217, 90}, 1.0f);
        build_star4_poly(bx - 14.0f, by + 10.0f, 5.5f, 2.0f, 0.3f, poly);
        fill_poly_face(rt, 0.0f, 0.0f, 1.0f, 0.0f, poly, 8, {255, 246, 184}, 1.0f);
    } else if (badge == CB_Zzz) {
        for (int i = 0; i < 3; ++i) {
            const float phase = std::fmodf(_time * 0.45f + i * 0.33f, 1.0f);
            const float zx    = bx - 8.0f + i * 9.0f + std::sinf(phase * 6.0f) * 2.0f;
            const float zy    = by + 10.0f - phase * 24.0f;
            const float sz    = 7.0f + phase * 4.5f;
            const float a     = (phase < 0.2f ? phase / 0.2f : (phase > 0.72f ? (1.0f - phase) / 0.28f : 1.0f));
            const Vec2 pts[4] = {{zx - sz * 0.4f, zy - sz * 0.4f},
                                 {zx + sz * 0.4f, zy - sz * 0.4f},
                                 {zx - sz * 0.4f, zy + sz * 0.4f},
                                 {zx + sz * 0.4f, zy + sz * 0.4f}};
            stroke_polyline_face(rt, 0.0f, 0.0f, 1.0f, 0.0f, pts, 4, 2.0f, {176, 208, 255}, a);
        }
    } else if (badge == CB_Question) {
        Vec2 arcPts[12];
        for (int i = 0; i < 10; ++i) {
            const float t = static_cast<float>(i) / 9.0f;
            const float a = lerpf(kPi * 1.05f, kTwoPi + kPi * 0.22f, t);
            arcPts[i]     = {bx + std::cosf(a) * 6.5f, (by - 4.0f) + std::sinf(a) * 6.5f};
        }
        arcPts[10] = {bx + 0.5f, by + 3.5f};
        arcPts[11] = {bx, by + 7.0f};
        stroke_polyline_face(rt, 0.0f, 0.0f, 1.0f, 0.0f, arcPts, 12, 3.0f, {124, 230, 255}, 1.0f);
        fill_circle_face(rt, 0.0f, 0.0f, 1.0f, 0.0f, bx, by + 13.0f, 2.0f, {124, 230, 255}, 1.0f);
    } else if (badge == CB_Anger) {
        const float pulse = 1.0f + std::sinf(_time * 12.0f) * 0.12f;
        for (int k = 0; k < 4; ++k) {
            const float a  = k * (kPi * 0.5f) + 0.35f;
            const float ca = std::cosf(a);
            const float sa = std::sinf(a);
            auto rotPt     = [&](float px, float py) -> Vec2 {
                const float sx = px * pulse;
                const float sy = py * pulse;
                return {bx + sx * ca - sy * sa, by + sx * sa + sy * ca};
            };
            stroke_quad_face(rt, 0.0f, 0.0f, 1.0f, 0.0f, rotPt(3.0f, 8.5f), rotPt(3.5f, 3.5f), rotPt(8.5f, 3.0f),
                             2.8f, {255, 94, 126}, 1.0f);
        }
    } else if (badge == CB_Sweat) {
        const float dropY = by + std::sinf(_time * 3.5f) * 3.5f;
        Vec2 poly[12];
        build_teardrop_poly(bx, dropY, poly);
        fill_poly_face(rt, 0.0f, 0.0f, 1.0f, 0.0f, poly, 12, {114, 216, 255}, 1.0f);
        fill_circle_face(rt, 0.0f, 0.0f, 1.0f, 0.0f, bx - 2.2f, dropY + 2.5f, 1.8f, {255, 255, 255}, 1.0f);
    } else if (badge == CB_Music) {
        const float tilt = std::sinf(_time * 5.0f) * 0.1f;
        const StudioRgb noteC = (_config.style == StudioStyle::Classic) ? StudioRgb{255, 213, 107} : accentRgb;
        fill_ellipse_face(rt, bx, by, std::cosf(tilt), std::sinf(tilt), -6.0f, 8.0f, 4.6f, 3.4f, -0.35f, noteC, 1.0f);
        fill_ellipse_face(rt, bx, by, std::cosf(tilt), std::sinf(tilt), 6.0f, 6.0f, 4.6f, 3.4f, -0.35f, noteC, 1.0f);
        const Vec2 stem[4] = {{-2.2f, 7.5f}, {-2.2f, -9.0f}, {9.8f, -11.0f}, {9.8f, 5.5f}};
        stroke_polyline_face(rt, bx, by, std::cosf(tilt), std::sinf(tilt), stem, 4, 2.4f, noteC, 1.0f);
    }
}

void StudioAvatar::renderHudPill(const StudioRenderTarget& rt)
{
    if (_hud_text[0] == '\0' || _hud_until_ms == 0) {
        return;
    }
    const uint32_t now = GetHAL().millis();
    if (static_cast<int32_t>(_hud_until_ms - now) <= 0) {
        _hud_until_ms = 0;
        _hud_text[0]  = '\0';
        return;
    }
    if (rt.y0 > 29) {
        return;
    }

    const uint32_t rem = _hud_until_ms - now;
    const float alpha  = (rem < kHudFadeMs) ? static_cast<float>(rem) / kHudFadeMs : 1.0f;
    const int len      = static_cast<int>(strlen(_hud_text));
    const float x      = 10.0f;
    const float y      = 10.0f;
    const float w      = static_cast<float>(len * 6 - 1 + 14);
    const float h      = 17.0f;

    fill_round_rect_face(rt, 0.0f, 0.0f, 1.0f, 0.0f, x, y, w, h, 4.0f, {12, 16, 24}, 0.86f * alpha);
    stroke_round_rect_face(rt, 0.0f, 0.0f, 1.0f, 0.0f, x, y, w, h, 4.0f, 1.0f, {205, 218, 232}, 0.9f * alpha);

    const int tx               = 17;
    const int ty               = 15;
    const StudioRgb textCol    = {240, 246, 252};
    for (int i = 0; i < len; ++i) {
        const uint8_t* g = font5x7_glyph(_hud_text[i]);
        const int cx     = tx + i * 6;
        for (int col = 0; col < 5; ++col) {
            const uint8_t bits = g[col];
            for (int row = 0; row < 7; ++row) {
                if ((bits >> row) & 1u) {
                    blend_px(rt, cx + col, ty + row, textCol, alpha);
                }
            }
        }
    }
}

void StudioAvatar::renderFrame()
{
    if (!_fb) {
        return;
    }

    const bool isClassic   = (_config.style == StudioStyle::Classic);
    const bool isMochi     = (_config.style == StudioStyle::Mochi);
    const StudioRgb accent = _config.accentColor;
    const StudioRgb bgRgb  = _config.bgColor;
    const float glow       = clampf(_config.glowIntensity, 0.0f, 1.5f);

    const float gazeX      = _gazeX.value;
    const float gazeY      = _gazeY.value;
    const float breathY    = _config.breathing ? std::sinf(_time * 1.7f) * 1.4f : 0.0f;
    const float bounceVal  = _bounce.value;
    const float bounceY    = (bounceVal > 0.02f)
                                 ? -std::fabsf(std::sinf(_time * (_config.emotion == Emotion::Excited ? 8.5f : 4.8f))) *
                                       bounceVal * 5.2f
                                 : 0.0f;
    const float angerX     = (_anger.value > 0.1f) ? std::sinf(_time * 36.0f) * _anger.value * 0.9f : 0.0f;

    const float faceCx     = kWidth * 0.5f + (_headYaw.value / 35.0f) * 6.0f + angerX;
    const float faceCy     = (isClassic ? 116.0f : 114.0f) + (-_headPitch.value / 22.0f) * 5.0f + breathY + bounceY;
    const float rollRad    = _headRoll.value * (kPi / 180.0f);
    const float cosR       = std::cosf(rollRad);
    const float sinR       = std::sinf(rollRad);

    // 1. Acquire shared SRAM work/strip pool and precompute background LUT once per frame
    SharedAsyncMcp& mcp = get_shared_async_mcp();
    std::lock_guard<std::mutex> poolLock(mcp.mtx);
    float ambAlpha = 0.0f;
    if (isMochi && !_config.hasCustomBg && _config.glowIntensity <= 0.02f) {
        ambAlpha = 0.0f;
    } else if (!isClassic || glow > 0.05f) {
        ambAlpha = (isClassic ? 0.028f : (_config.style == StudioStyle::Cyber ? 0.085f : 0.065f)) * glow;
    }
    rebuildBgCaches(bgRgb, accent, ambAlpha);
    _last_bg0 = _work ? _work->bg_tile[0][0] : pack_rgb565_fast(bgRgb.r, bgRgb.g, bgRgb.b);

    // 2. Blink & Eye Metrics
    const float blinkL      = computeBlinkFactor(-_blink_asym_offset);
    const float blinkR      = computeBlinkFactor(_blink_asym_offset);
    const float eyeScale    = clampf(_config.eyeScale, 0.65f, 1.4f);
    const float halfSpacing = clampf(_config.eyeSpacing, 34.0f, 80.0f);
    const float eyeYOff     = clampf(_config.eyeYOffset, -25.0f, 25.0f);
    const float mouthYOff   = clampf(_config.mouthYOffset, -25.0f, 25.0f);
    const float baseW       = 58.0f * eyeScale;
    const float baseH       = 64.0f * eyeScale;
    const float baseR       = clampf(_config.cornerRadius * _radiusMul.value * eyeScale, 2.0f, 34.0f);

    const float eyeOffX     = gazeX * (isClassic ? 10.0f : (isMochi ? 14.5f : 11.5f));
    const float eyeOffY     = gazeY * (isClassic ? 7.5f : (isMochi ? 10.5f : 8.5f));
    const float eyeBaseY    = (isClassic ? -4.0f : -12.0f) + eyeYOff;

    EyeState leftEye{
        -1,
        -halfSpacing + eyeOffX,
        eyeBaseY + eyeOffY,
        baseW * _eyeWL.value,
        baseH * _eyeHL.value,
        baseR,
        eyeScale,
        clamp01(_topLidL.value + blinkL * (1.0f - _topLidL.value)),
        _topTiltL.value,
        clamp01(_botLidL.value + blinkL * 0.28f * (1.0f - _botLidL.value)),
        _botArchL.value,
        blinkL,
        gazeX,
        gazeY,
        _pupilScale.value,
        _key_elements.leftEye ? _key_elements.leftEye->getVisible() : true,
    };

    EyeState rightEye{
        1,
        halfSpacing + eyeOffX,
        eyeBaseY + eyeOffY,
        baseW * _eyeWR.value,
        baseH * _eyeHR.value,
        baseR,
        eyeScale,
        clamp01(_topLidR.value + blinkR * (1.0f - _topLidR.value)),
        -_topTiltR.value,
        clamp01(_botLidR.value + blinkR * 0.28f * (1.0f - _botLidR.value)),
        _botArchR.value,
        blinkR,
        gazeX,
        gazeY,
        _pupilScale.value,
        _key_elements.rightEye ? _key_elements.rightEye->getVisible() : true,
    };

    const float mouthBaseY = (isClassic ? 22.0f : 44.0f) + mouthYOff;
    const float blushVal   = _blush.value;
    const float mouthX     = eyeOffX * 0.38f;
    const float mouthY     = mouthBaseY + eyeOffY * 0.35f;

    // Precompute screen Y bounding intervals so out-of-band strips skip eye/mouth/blush/overlay setup
    int dummyX0 = 0, dummyX1 = 0;
    int cheekSy0 = 1, cheekSy1 = 0;
    const bool hasCheek = (!isMochi || _config.blushStyleOverride > 0) && (_config.blushStyleOverride != 0) &&
                          (_config.blushStyleOverride > 0 || blushVal > 0.02f);
    if (hasCheek) {
        const float cheekCy   = (isClassic ? 20.0f : 28.0f) + (eyeOffY + eyeYOff) * 0.55f;
        const float cheekSpan = halfSpacing + 36.0f + std::fabsf(eyeOffX) * 0.55f;
        face_aabb_to_screen(faceCx, faceCy, cosR, sinR, -cheekSpan, cheekSpan, cheekCy - 18.0f, cheekCy + 18.0f,
                            dummyX0, cheekSy0, dummyX1, cheekSy1);
    }

    int lEyeSy0 = 1, lEyeSy1 = 0;
    if (leftEye.visible) {
        const float lPad = std::max(leftEye.w, leftEye.h) * 0.72f + 16.0f;
        face_aabb_to_screen(faceCx, faceCy, cosR, sinR, leftEye.cx - lPad, leftEye.cx + lPad, leftEye.cy - lPad,
                            leftEye.cy + lPad, dummyX0, lEyeSy0, dummyX1, lEyeSy1);
    }

    int rEyeSy0 = 1, rEyeSy1 = 0;
    if (rightEye.visible) {
        const float rPad = std::max(rightEye.w, rightEye.h) * 0.72f + 16.0f;
        face_aabb_to_screen(faceCx, faceCy, cosR, sinR, rightEye.cx - rPad, rightEye.cx + rPad, rightEye.cy - rPad,
                            rightEye.cy + rPad, dummyX0, rEyeSy0, dummyX1, rEyeSy1);
    }

    int mouthSy0 = 1, mouthSy1 = 0;
    const bool hasMouth = !_key_elements.mouth || _key_elements.mouth->getVisible();
    if (hasMouth) {
        const float mScale = clampf(_config.mouthScale, 0.5f, 1.8f);
        const float mPadX  = 65.0f * mScale + 10.0f;
        face_aabb_to_screen(faceCx, faceCy, cosR, sinR, mouthX - mPadX, mouthX + mPadX, mouthY - 40.0f * mScale - 10.0f,
                            mouthY + 58.0f * mScale + 10.0f, dummyX0, mouthSy0, dummyX1, mouthSy1);
    }

    const bool hasMochiMark =
        isMochi && _config.badgeOverride < 0 &&
        ((_config.emotion == Emotion::Surprised && _emotion_elapsed < 0.72f) ||
         (_config.emotion == Emotion::Doubt && _emotion_elapsed < 1.32f) || (_config.emotion == Emotion::Thinking) ||
         (_config.emotion == Emotion::Sleepy));
    const bool hasOverlays =
        _config.showOverlayMarks &&
        (hasMochiMark || _tear.value > 0.05f || (_anger.value > 0.05f && !isClassic) || _thinking.value > 0.05f ||
         (_sleepy.value > 0.05f && !isClassic) || (_heartWeight.value > 0.25f && !isClassic));

    StudioRenderProfile prof{};
    const bool hasStrip = (_strip_fb[0] != nullptr);
    const bool wantDma  = hasStrip && (_strip_fb[1] != nullptr) && ensure_async_mcp_ready();
    prof.mcp_err        = (hasStrip && _strip_fb[1] != nullptr) ? static_cast<int32_t>(mcp.install_err) : 0;
    bool useDma         = false;
    bool dmaInFlight    = false;
    bool needFinalM2c   = false;
    bool cpuFallbackUsed = !hasStrip;
    int stripIdx        = 0;

    if (wantDma) {
        while (xSemaphoreTake(mcp.sem, 0) == pdTRUE) {
        }
        useDma = true;
    }

    auto waitPendingDma = [&](int dmaEndBy) {
        if (!dmaInFlight) {
            return true;
        }
        const uint64_t tw0    = static_cast<uint64_t>(esp_timer_get_time());
        const BaseType_t took = xSemaphoreTake(mcp.sem, pdMS_TO_TICKS(100));
        const uint64_t tw1    = static_cast<uint64_t>(esp_timer_get_time());
        prof.wait_us += static_cast<uint32_t>(tw1 - tw0);
        if (took != pdTRUE) {
            ESP_LOGW(kTag, "GDMA strip memcpy timeout (end_by=%d)", dmaEndBy);
            dmaInFlight = false;
            return false;
        }
        dmaInFlight = false;
        return true;
    };

    // 3. Render in horizontal scanline bands in internal SRAM, then DMA/burst memcpy to PSRAM framebuffer
    for (int by = 0; by < kHeight; by += kStripH, ++stripIdx) {
        const int rows     = std::min(kStripH, kHeight - by);
        const int stripY1  = by + rows - 1;
        uint16_t* stripBuf = hasStrip ? _strip_fb[useDma ? (stripIdx & 1) : 0] : (_fb + by * kWidth);
        const StudioRenderTarget rt{
            stripBuf,
            by,
            stripY1,
            _work,
        };
        const uint64_t tb0 = static_cast<uint64_t>(esp_timer_get_time());
        renderBackground(rt, faceCx, faceCy, bgRgb, accent, ambAlpha);
        const uint64_t tb1 = static_cast<uint64_t>(esp_timer_get_time());
        prof.bg_us += static_cast<uint32_t>(tb1 - tb0);

        if (hasCheek && cheekSy0 <= stripY1 && cheekSy1 >= by) {
            renderCheekBlushes(rt, faceCx, faceCy, cosR, sinR, accent, glow, halfSpacing, eyeOffX, eyeOffY + eyeYOff,
                               blushVal);
        }
        const uint64_t tc1 = static_cast<uint64_t>(esp_timer_get_time());
        prof.cheek_us += static_cast<uint32_t>(tc1 - tb1);

        if (leftEye.visible && lEyeSy0 <= stripY1 && lEyeSy1 >= by) {
            renderEye(rt, faceCx, faceCy, cosR, sinR, leftEye, accent, glow);
        }
        if (rightEye.visible && rEyeSy0 <= stripY1 && rEyeSy1 >= by) {
            renderEye(rt, faceCx, faceCy, cosR, sinR, rightEye, accent, glow);
        }
        const uint64_t te1 = static_cast<uint64_t>(esp_timer_get_time());
        prof.eye_us += static_cast<uint32_t>(te1 - tc1);

        if (hasMouth && mouthSy0 <= stripY1 && mouthSy1 >= by) {
            renderMouth(rt, faceCx, faceCy, cosR, sinR, accent, glow, mouthX, mouthY);
        }
        const uint64_t tm1 = static_cast<uint64_t>(esp_timer_get_time());
        prof.mouth_us += static_cast<uint32_t>(tm1 - te1);

        if (_config.showOverlayMarks) {
            if (hasOverlays) {
                renderOverlays(rt, faceCx, faceCy, cosR, sinR, accent, glow, leftEye, rightEye);
            }
            if (by <= 84) {
                renderCornerBadge(rt, accent, glow);
            }
        }
        if (by <= 29) {
            renderHudPill(rt);
        }
        const uint64_t to1 = static_cast<uint64_t>(esp_timer_get_time());
        prof.overlay_us += static_cast<uint32_t>(to1 - tm1);

        if (hasStrip) {
            const size_t copyBytes = static_cast<size_t>(rows) * kWidth * sizeof(uint16_t);
            if (useDma) {
                if (!waitPendingDma(by)) {
                    if (by > 0) {
                        esp_cache_msync(_fb, static_cast<size_t>(by) * kWidth * sizeof(uint16_t),
                                        ESP_CACHE_MSYNC_FLAG_DIR_M2C);
                    }
                    useDma          = false;
                    needFinalM2c    = false;
                    cpuFallbackUsed = true;
                    std::memcpy(_fb + by * kWidth, stripBuf, copyBytes);
                } else {
                    const esp_err_t mcpErr =
                        esp_async_memcpy(mcp.hdl, _fb + by * kWidth, stripBuf, copyBytes, on_mcp_done, mcp.sem);
                    if (mcpErr == ESP_OK) {
                        dmaInFlight   = true;
                        needFinalM2c  = true;
                        prof.dma_used = 1;
                    } else {
                        prof.mcp_err = static_cast<int32_t>(mcpErr);
                        ESP_LOGW(kTag, "GDMA strip memcpy err=%d at by=%d, falling back to CPU memcpy",
                                 static_cast<int>(mcpErr), by);
                        if (by > 0) {
                            esp_cache_msync(_fb, static_cast<size_t>(by) * kWidth * sizeof(uint16_t),
                                            ESP_CACHE_MSYNC_FLAG_DIR_M2C);
                        }
                        useDma          = false;
                        needFinalM2c    = false;
                        cpuFallbackUsed = true;
                        std::memcpy(_fb + by * kWidth, stripBuf, copyBytes);
                    }
                }
            } else {
                cpuFallbackUsed = true;
                std::memcpy(_fb + by * kWidth, stripBuf, copyBytes);
            }
        }
        const uint64_t tp1 = static_cast<uint64_t>(esp_timer_get_time());
        prof.memcpy_us += static_cast<uint32_t>(tp1 - to1);
    }

    if (dmaInFlight || needFinalM2c) {
        const uint64_t tf0 = static_cast<uint64_t>(esp_timer_get_time());
        waitPendingDma(kHeight);
        if (needFinalM2c) {
            esp_cache_msync(_fb, static_cast<size_t>(kWidth) * kHeight * sizeof(uint16_t),
                            ESP_CACHE_MSYNC_FLAG_DIR_M2C);
        }
        const uint64_t tf1 = static_cast<uint64_t>(esp_timer_get_time());
        prof.memcpy_us += static_cast<uint32_t>(tf1 - tf0);
    }
    if (cpuFallbackUsed) {
        const uint64_t tf0 = static_cast<uint64_t>(esp_timer_get_time());
        esp_cache_msync(_fb, static_cast<size_t>(kWidth) * kHeight * sizeof(uint16_t),
                        ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_INVALIDATE);
        const uint64_t tf1 = static_cast<uint64_t>(esp_timer_get_time());
        prof.memcpy_us += static_cast<uint32_t>(tf1 - tf0);
    }
    _last_profile = prof;
}

void StudioAvatar::getGazeState(float& gx, float& gy, float& targetGx, float& targetGy) const
{
    gx       = _gazeX.value;
    gy       = _gazeY.value;
    targetGx = _gazeX.target;
    targetGy = _gazeY.target;
}

void StudioAvatar::computeFrameStats(uint32_t& fnv1aHash, uint32_t& nonBgPixels, uint16_t& minRgb565,
                                     uint16_t& maxRgb565) const
{
    if (!_fb) {
        fnv1aHash   = 0;
        nonBgPixels = 0;
        minRgb565   = 0;
        maxRgb565   = 0;
        return;
    }

    uint32_t h           = 2166136261u;
    uint32_t diff_cnt    = 0;
    uint16_t lo          = 0xFFFFu;
    uint16_t hi          = 0x0000u;
    const uint16_t bg0   = _last_bg0;
    constexpr size_t kN  = static_cast<size_t>(kWidth) * kHeight;

    for (size_t i = 0; i < kN; ++i) {
        const uint16_t px = _fb[i];
        h ^= static_cast<uint32_t>(px & 0xFFu);
        h *= 16777619u;
        h ^= static_cast<uint32_t>(px >> 8);
        h *= 16777619u;
        if (px != bg0) {
            ++diff_cnt;
        }
        if (px < lo) {
            lo = px;
        }
        if (px > hi) {
            hi = px;
        }
    }

    fnv1aHash   = h;
    nonBgPixels = diff_cnt;
    minRgb565   = lo;
    maxRgb565   = hi;
}

}  // namespace stackchan::avatar
