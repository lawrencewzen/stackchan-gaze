/*
 * Copyright (c) 2026 Lawrence
 *
 * SPDX-License-Identifier: MIT
 */
#include "face_tracker.h"
#include "face_tracker_math.h"

#include <esp_heap_caps.h>
#include <esp_memory_utils.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/idf_additions.h>
#include <freertos/task.h>
#include <human_face_detect.hpp>
#include <linux/videodev2.h>
#include <mooncake_log.h>
#include <nvs.h>
#include <nvs_flash.h>

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstring>
#include <list>
#include <memory>
#include <new>

#include "hal/board/hal_bridge.h"
#include "hal/board/stackchan_camera.h"
#include "hal/hal.h"
#include "stackchan/avatar/skins/studio/studio_avatar.h"
#include "stackchan/modifiers/idle_motion.h"
#include "stackchan/stackchan.h"

namespace stackchan::tracking {

namespace {

constexpr const char* kTag      = "FaceTrack";
constexpr const char* kNvsNs    = "studio";
constexpr const char* kNvsTrack = "track";
constexpr const char* kNvsInvX  = "inv_x";
constexpr const char* kNvsInvY  = "inv_y";

// Model native input size for HumanFaceDetect MSR (160x120 RGB888) and MNP crop frame (320x240 RGB888)
constexpr int kDetWidth              = 160;
constexpr int kDetHeight             = 120;
constexpr size_t kRgbBufBytes        = static_cast<size_t>(kDetWidth) * kDetHeight * 3;
constexpr int kFullWidth             = 320;
constexpr int kFullHeight            = 240;
constexpr size_t kFullRgbBufBytes    = static_cast<size_t>(kFullWidth) * kFullHeight * 3;
constexpr size_t kRawFrameMaxBytes   = static_cast<size_t>(kFullWidth) * kFullHeight * 2;
constexpr float kMsrScoreThresh      = 0.27f;
constexpr float kMnpScoreThresh      = 0.30f;
constexpr size_t kMaxMnpCandidates   = 2;
constexpr int kMnpRoiMarginPx        = 6;
constexpr int kFastPathBaseStreak    = 8;
constexpr int kFastPathHighConfStreak = 16;
constexpr float kFastPathHighConfScore = 0.65f;
constexpr float kFastPathMinScore    = 0.46f;
constexpr int64_t kExposureMidpointLagUs = 25000;
constexpr int64_t kDqWaitFreshThreshUs   = 14000;
constexpr int64_t kMaxCachedFrameAgeUs   = 75000;
constexpr uint32_t kTaskStackSz      = 12288;
constexpr int64_t kMinYieldMs        = 20;  // >= 2 ticks at 100 Hz for capture retry backoff
constexpr int64_t kActiveYieldMs       = 10;  // 1 tick at 100 Hz during active tracking
constexpr int64_t kActiveBreathYieldMs = 20;  // periodic 2-tick breather every 8 active frames
constexpr int64_t kIdleSearchYieldMs   = 35;  // lower cadence after prolonged no-face idle
constexpr int64_t kIdleSearchEnterUs   = 5000000;
constexpr int64_t kSyntheticPeriodMs = 50;

// GC0308 estimated effective FOV (deg) used to keep One-Euro derivative in deg/s units
constexpr float kCamFovXDeg = 48.0f;
constexpr float kCamFovYDeg = 36.0f;

// One-Euro filter tuning (Casiez et al., deg-scale): rock-steady lock + agile saccades
constexpr float kOneEuroMinCutoff = 1.6f;
constexpr float kOneEuroBeta      = 0.24f;
constexpr float kOneEuroDCutoff   = 1.4f;

// 50 Hz biological eye-neck pursuit parameters
constexpr float kServoDeadzoneNorm      = 0.014f;    // fine bullseye deadzone during active pursuit
constexpr float kSettleNormX            = 0.032f;    // inner latch box X (+/-1.8 deg)
constexpr float kSettleNormY            = 0.036f;    // inner latch box Y (+/-1.6 deg)
constexpr float kBreakoutNormX          = 0.068f;    // outer comfort box X (+/-3.9 deg)
constexpr float kBreakoutNormY          = 0.075f;    // outer comfort box Y (+/-3.4 deg)
constexpr float kFastBreakoutRawNorm    = 0.115f;    // immediate wakeup on brisk step
constexpr uint8_t kSettleHoldTicks      = 3;         // 60 ms settled in inner box to latch quiet mode
constexpr float kYawMin                 = -1200.0f;  // -120.0 deg
constexpr float kYawMax                 = 1200.0f;   // +120.0 deg
constexpr float kPitchMin               = 50.0f;     // +5.0 deg
constexpr float kPitchMax               = 820.0f;    // +82.0 deg
constexpr float kNeutralYaw             = 0.0f;
constexpr float kNeutralPitch           = 360.0f;    // +36.0 deg seated-human eye-level attitude
constexpr float kOffNeutralThresholdDeg = 5.0f;
constexpr int   kMaxNeutralRetries      = 2;

constexpr float kOmegaYaw               = 8.4f;      // rad/s 2nd-order pursuit bandwidth
constexpr float kOmegaPitch             = 6.6f;
constexpr float kPursuitDamping         = 1.12f;     // slightly overdamped -> cushioned zero-overshoot settle
constexpr float kMaxYawAccel            = 3600.0f;   // 360.0 deg/s^2 soft ease-in & braking
constexpr float kMaxPitchAccel          = 2400.0f;   // 240.0 deg/s^2
constexpr float kMaxYawRate             = 1600.0f;   // 160.0 deg/s
constexpr float kMaxPitchRate           = 1050.0f;   // 105.0 deg/s
constexpr float kMaxServoLead           = 280.0f;    // 28.0 deg ahead of current animated angle
constexpr float kServoPhysTauYawS         = 0.052f;    // first-order physical servo lag time constant (Yaw)
constexpr float kServoPhysTauPitchS       = 0.055f;    // first-order physical servo lag time constant (Pitch)
constexpr float kServoPhysMaxRateTenths   = 2200.0f;   // 220.0 deg/s physical servo rate bound
constexpr float kNeutralStiffness         = 18.0f;     // gentle ease-out return to neutral
constexpr float kNeutralDamping           = 9.0f;
constexpr float kSearchReturnMaxRateYaw   = 480.0f;
constexpr float kSearchReturnMaxRatePitch = 320.0f;
constexpr float kSearchReturnMaxAccel     = 1200.0f;

constexpr float kFreshFaceTimeoutS     = 0.65f;
constexpr float kCoastEndS             = 1.15f;
constexpr float kRealFreshFaceTimeoutS = 0.42f;     // real camera grace window
constexpr float kRealCoastEndS         = 0.62f;
constexpr float kRealCalmHoldEndS      = 1.00f;
constexpr float kCalmHoldEndS          = 5.00f;
constexpr float kIdleWaitBeforeHomeS = 1.50f;
constexpr int64_t kTelemetryPeriodUs = 2000000;

inline void yuvToRgbBt601(int y, int u, int v, uint8_t* dst)
{
    // BT.601 integer matrix matching esp-dl dl_image_color_common.hpp
    const int y14 = y * 16384;
    const int cb  = u - 128;
    const int cr  = v - 128;
    dst[0]        = clipU8((y14 + 22987 * cr + 8192) >> 14);
    dst[1]        = clipU8((y14 - 5636 * cb - 11698 * cr + 8192) >> 14);
    dst[2]        = clipU8((y14 + 29049 * cb + 8192) >> 14);
}

bool convertFrameToRgb888(const uint8_t* src, size_t len, int srcW, int srcH, int format, uint8_t* detDst,
                          const uint8_t* yLut = nullptr)
{
    if (!src || !detDst || srcW < kDetWidth || srcH < kDetHeight) {
        return false;
    }

    const bool is_yuyv = (format == static_cast<int>(V4L2_PIX_FMT_YUYV));
    const bool is_uyvy = (format == static_cast<int>(V4L2_PIX_FMT_UYVY));
    if (is_yuyv || is_uyvy) {
        if ((srcW & 1) != 0) {
            return false;
        }
        const size_t expected = static_cast<size_t>(srcW) * srcH * 2;
        if (len < expected) {
            return false;
        }
        const int yOff0 = is_yuyv ? 0 : 1;
        const int uOff  = is_yuyv ? 1 : 0;
        const int yOff1 = is_yuyv ? 2 : 3;
        const int vOff  = is_yuyv ? 3 : 2;

        // Fast 2x box-averaged luma downsample for default GC0308 320x240 -> 160x120
        if (srcW == kDetWidth * 2 && srcH == kDetHeight * 2) {
            const size_t row_stride = static_cast<size_t>(srcW) * 2;
            uint8_t* out            = detDst;
            for (int dy = 0; dy < kDetHeight; ++dy) {
                const uint8_t* row0 = src + static_cast<size_t>(dy * 2) * row_stride;
                const uint8_t* row1 = row0 + row_stride;
                for (int dx = 0; dx < kDetWidth; ++dx) {
                    const size_t idx = static_cast<size_t>(dx) * 4;
                    const int y_avg =
                        (static_cast<int>(row0[idx + yOff0]) + static_cast<int>(row0[idx + yOff1]) +
                         static_cast<int>(row1[idx + yOff0]) + static_cast<int>(row1[idx + yOff1]) + 2) >>
                        2;
                    const int y_mapped = yLut ? static_cast<int>(yLut[static_cast<uint8_t>(y_avg)]) : y_avg;
                    const int u_val    = (static_cast<int>(row0[idx + uOff]) + static_cast<int>(row1[idx + uOff])) >> 1;
                    const int v_val    = (static_cast<int>(row0[idx + vOff]) + static_cast<int>(row1[idx + vOff])) >> 1;
                    yuvToRgbBt601(y_mapped, u_val, v_val, out);
                    out += 3;
                }
            }
            return true;
        }

        // General YUYV/UYVY nearest-macropixel fallback for non-320x240 sensor modes
        uint8_t* out = detDst;
        for (int dy = 0; dy < kDetHeight; ++dy) {
            const int sy       = (dy * srcH) / kDetHeight;
            const uint8_t* row = src + static_cast<size_t>(sy) * srcW * 2;
            for (int dx = 0; dx < kDetWidth; ++dx) {
                const int sx       = (dx * srcW) / kDetWidth;
                const int pair     = (sx & ~1);
                const size_t i     = static_cast<size_t>(pair) * 2;
                const int y_val    = (sx & 1) ? row[i + yOff1] : row[i + yOff0];
                const int y_mapped = yLut ? static_cast<int>(yLut[static_cast<uint8_t>(y_val)]) : y_val;
                yuvToRgbBt601(y_mapped, row[i + uOff], row[i + vOff], out);
                out += 3;
            }
        }
        return true;
    }

    if (format == static_cast<int>(V4L2_PIX_FMT_RGB565)) {
        const size_t expected = static_cast<size_t>(srcW) * srcH * 2;
        if (len < expected) {
            return false;
        }
        uint8_t* out = detDst;
        for (int dy = 0; dy < kDetHeight; ++dy) {
            const int sy       = (dy * srcH) / kDetHeight;
            const uint8_t* row = src + static_cast<size_t>(sy) * srcW * 2;
            for (int dx = 0; dx < kDetWidth; ++dx) {
                const int sx      = (dx * srcW) / kDetWidth;
                const size_t idx  = static_cast<size_t>(sx) * 2;
                const uint16_t px = static_cast<uint16_t>(row[idx]) | (static_cast<uint16_t>(row[idx + 1]) << 8);
                const uint8_t r5  = static_cast<uint8_t>((px >> 11) & 0x1F);
                const uint8_t g6  = static_cast<uint8_t>((px >> 5) & 0x3F);
                const uint8_t b5  = static_cast<uint8_t>(px & 0x1F);
                out[0]            = static_cast<uint8_t>((r5 << 3) | (r5 >> 2));
                out[1]            = static_cast<uint8_t>((g6 << 2) | (g6 >> 4));
                out[2]            = static_cast<uint8_t>((b5 << 3) | (b5 >> 2));
                out += 3;
            }
        }
        return true;
    }

    return false;
}

bool isSupportedFrame(int srcW, int srcH, size_t len, int format)
{
    if (srcW < kDetWidth || srcH < kDetHeight) {
        return false;
    }
    const bool is_yuyv = (format == static_cast<int>(V4L2_PIX_FMT_YUYV));
    const bool is_uyvy = (format == static_cast<int>(V4L2_PIX_FMT_UYVY));
    if (is_yuyv || is_uyvy) {
        if ((srcW & 1) != 0) {
            return false;
        }
        return len >= static_cast<size_t>(srcW) * srcH * 2;
    }
    if (format == static_cast<int>(V4L2_PIX_FMT_RGB565)) {
        return len >= static_cast<size_t>(srcW) * srcH * 2;
    }
    return false;
}

bool computeRawYuvLumaStats(const uint8_t* src, size_t len, int srcW, int srcH, int format, uint8_t& lumaMin,
                            uint8_t& lumaMax, float& lumaMean, float& lumaStd)
{
    const bool is_yuyv = (format == static_cast<int>(V4L2_PIX_FMT_YUYV));
    const bool is_uyvy = (format == static_cast<int>(V4L2_PIX_FMT_UYVY));
    if (!src || (!is_yuyv && !is_uyvy) || (srcW & 1) != 0 || srcW <= 0 || srcH <= 0 ||
        len < static_cast<size_t>(srcW) * srcH * 2) {
        return false;
    }

    const int yOff            = is_yuyv ? 0 : 1;
    const size_t row_stride   = static_cast<size_t>(srcW) * 2;
    const int step_y          = std::max(1, srcH / 60);
    const int step_x          = std::max(2, srcW / 80);
    uint8_t lo                = 255;
    uint8_t hi                = 0;
    uint64_t sum              = 0;
    uint64_t sum2             = 0;
    size_t n                  = 0;

    for (int y = 0; y < srcH; y += step_y) {
        const uint8_t* row = src + static_cast<size_t>(y) * row_stride;
        for (int x = 0; x < srcW; x += step_x) {
            const uint8_t u8 = row[static_cast<size_t>(x) * 2 + yOff];
            if (u8 < lo) lo = u8;
            if (u8 > hi) hi = u8;
            sum += u8;
            sum2 += static_cast<uint64_t>(u8) * u8;
            ++n;
        }
    }

    if (n == 0) {
        return false;
    }
    const float mean = static_cast<float>(sum) / static_cast<float>(n);
    const float ex2  = static_cast<float>(sum2) / static_cast<float>(n);
    lumaMin          = lo;
    lumaMax          = hi;
    lumaMean         = mean;
    lumaStd          = std::sqrtf(std::max(0.0f, ex2 - mean * mean));
    return true;
}

bool computeMnpSquareRoiUnion(const std::list<dl::detect::result_t>& candidates, int marginPx, int& outX1,
                              int& outY1, int& outX2, int& outY2)
{
    int min_x1 = kFullWidth;
    int min_y1 = kFullHeight;
    int max_x2 = 0;
    int max_y2 = 0;
    bool valid = false;

    for (const auto& c : candidates) {
        if (c.box.size() < 4) {
            continue;
        }
        const int cx   = (c.box[0] + c.box[2]) >> 1;
        const int cy   = (c.box[1] + c.box[3]) >> 1;
        const int side = std::max(c.box[2] - c.box[0], c.box[3] - c.box[1]);
        const int sqx1 = std::max(0, std::min(kFullWidth - 1, cx - (side >> 1)));
        const int sqy1 = std::max(0, std::min(kFullHeight - 1, cy - (side >> 1)));
        const int sqx2 = std::max(0, std::min(kFullWidth - 1, (cx - (side >> 1)) + side));
        const int sqy2 = std::max(0, std::min(kFullHeight - 1, (cy - (side >> 1)) + side));

        min_x1 = std::min(min_x1, std::max(0, sqx1 - marginPx));
        min_y1 = std::min(min_y1, std::max(0, sqy1 - marginPx));
        max_x2 = std::max(max_x2, std::min(kFullWidth, sqx2 + 1 + marginPx));
        max_y2 = std::max(max_y2, std::min(kFullHeight, sqy2 + 1 + marginPx));
        valid  = true;
    }

    if (!valid || max_x2 <= min_x1 || max_y2 <= min_y1) {
        return false;
    }
    outX1 = min_x1;
    outY1 = min_y1;
    outX2 = max_x2;
    outY2 = max_y2;
    return true;
}

bool convertRoiToFullRgb888(const uint8_t* src, size_t len, int srcW, int srcH, int format, int roiX1, int roiY1,
                            int roiX2, int roiY2, uint8_t* fullDst, const uint8_t* yLut = nullptr)
{
    if (!src || !fullDst || srcW < kDetWidth || srcH < kDetHeight) {
        return false;
    }

    const int rx1 = std::max(0, std::min(kFullWidth, roiX1)) & ~1;
    const int rx2 = std::max(0, std::min(kFullWidth, (roiX2 + 1) & ~1));
    const int ry1 = std::max(0, std::min(kFullHeight, roiY1));
    const int ry2 = std::max(0, std::min(kFullHeight, roiY2));
    if (rx2 <= rx1 || ry2 <= ry1) {
        return false;
    }

    const size_t full_rgb_stride = static_cast<size_t>(kFullWidth) * 3;
    const bool is_yuyv           = (format == static_cast<int>(V4L2_PIX_FMT_YUYV));
    const bool is_uyvy           = (format == static_cast<int>(V4L2_PIX_FMT_UYVY));
    if (is_yuyv || is_uyvy) {
        if ((srcW & 1) != 0) {
            return false;
        }
        const size_t expected = static_cast<size_t>(srcW) * srcH * 2;
        if (len < expected) {
            return false;
        }
        const int yOff0 = is_yuyv ? 0 : 1;
        const int uOff  = is_yuyv ? 1 : 0;
        const int yOff1 = is_yuyv ? 2 : 3;
        const int vOff  = is_yuyv ? 3 : 2;

        if (srcW == kFullWidth && srcH == kFullHeight) {
            const int pair_start    = rx1 >> 1;
            const int pair_end      = rx2 >> 1;
            const size_t src_stride = static_cast<size_t>(kFullWidth) * 2;
            for (int y = ry1; y < ry2; ++y) {
                const uint8_t* row = src + static_cast<size_t>(y) * src_stride;
                uint8_t* out       = fullDst + static_cast<size_t>(y) * full_rgb_stride + static_cast<size_t>(rx1) * 3;
                for (int p = pair_start; p < pair_end; ++p) {
                    const size_t i  = static_cast<size_t>(p) * 4;
                    const int cb    = static_cast<int>(row[i + uOff]) - 128;
                    const int cr    = static_cast<int>(row[i + vOff]) - 128;
                    const int c_r   = 22987 * cr + 8192;
                    const int c_g   = -5636 * cb - 11698 * cr + 8192;
                    const int c_b   = 29049 * cb + 8192;
                    const int y0    = yLut ? static_cast<int>(yLut[row[i + yOff0]]) : static_cast<int>(row[i + yOff0]);
                    const int y1    = yLut ? static_cast<int>(yLut[row[i + yOff1]]) : static_cast<int>(row[i + yOff1]);
                    const int y0_14 = y0 << 14;
                    const int y1_14 = y1 << 14;
                    out[0]          = clipU8((y0_14 + c_r) >> 14);
                    out[1]          = clipU8((y0_14 + c_g) >> 14);
                    out[2]          = clipU8((y0_14 + c_b) >> 14);
                    out[3]          = clipU8((y1_14 + c_r) >> 14);
                    out[4]          = clipU8((y1_14 + c_g) >> 14);
                    out[5]          = clipU8((y1_14 + c_b) >> 14);
                    out += 6;
                }
            }
            return true;
        }

        for (int dy = ry1; dy < ry2; ++dy) {
            const int sy       = (dy * srcH) / kFullHeight;
            const uint8_t* row = src + static_cast<size_t>(sy) * srcW * 2;
            uint8_t* out       = fullDst + static_cast<size_t>(dy) * full_rgb_stride + static_cast<size_t>(rx1) * 3;
            for (int dx = rx1; dx < rx2; ++dx) {
                const int sx       = (dx * srcW) / kFullWidth;
                const int pair     = (sx & ~1);
                const size_t i     = static_cast<size_t>(pair) * 2;
                const int y_val    = (sx & 1) ? row[i + yOff1] : row[i + yOff0];
                const int y_mapped = yLut ? static_cast<int>(yLut[static_cast<uint8_t>(y_val)]) : y_val;
                yuvToRgbBt601(y_mapped, row[i + uOff], row[i + vOff], out);
                out += 3;
            }
        }
        return true;
    }

    if (format == static_cast<int>(V4L2_PIX_FMT_RGB565)) {
        const size_t expected = static_cast<size_t>(srcW) * srcH * 2;
        if (len < expected) {
            return false;
        }
        for (int dy = ry1; dy < ry2; ++dy) {
            const int sy       = (dy * srcH) / kFullHeight;
            const uint8_t* row = src + static_cast<size_t>(sy) * srcW * 2;
            uint8_t* out       = fullDst + static_cast<size_t>(dy) * full_rgb_stride + static_cast<size_t>(rx1) * 3;
            for (int dx = rx1; dx < rx2; ++dx) {
                const int sx      = (dx * srcW) / kFullWidth;
                const size_t idx  = static_cast<size_t>(sx) * 2;
                const uint16_t px = static_cast<uint16_t>(row[idx]) | (static_cast<uint16_t>(row[idx + 1]) << 8);
                const uint8_t r5  = static_cast<uint8_t>((px >> 11) & 0x1F);
                const uint8_t g6  = static_cast<uint8_t>((px >> 5) & 0x3F);
                const uint8_t b5  = static_cast<uint8_t>(px & 0x1F);
                out[0]            = static_cast<uint8_t>((r5 << 3) | (r5 >> 2));
                out[1]            = static_cast<uint8_t>((g6 << 2) | (g6 >> 4));
                out[2]            = static_cast<uint8_t>((b5 << 3) | (b5 >> 2));
                out += 3;
            }
        }
        return true;
    }

    return false;
}

/**
 * @brief Reject degenerate boxes or unphysical 5-landmark geometry from background false positives.
 */
bool isPlausibleFace(const dl::detect::result_t& res)
{
    if (res.box.size() < 4) {
        return false;
    }
    const int x1 = std::max(0, std::min(kFullWidth - 1, res.box[0]));
    const int y1 = std::max(0, std::min(kFullHeight - 1, res.box[1]));
    const int x2 = std::max(0, std::min(kFullWidth - 1, res.box[2]));
    const int y2 = std::max(0, std::min(kFullHeight - 1, res.box[3]));
    const int bw = x2 - x1;
    const int bh = y2 - y1;
    if (bw < 12 || bh < 12 || bw > 300 || bh > 239) {
        return false;
    }
    const float aspect = static_cast<float>(bw) / static_cast<float>(bh);
    if (aspect < 0.40f || aspect > 2.35f) {
        return false;
    }

    if (res.keypoint.size() >= 10) {
        const float margin_x = 0.45f * static_cast<float>(bw);
        const float margin_y = 0.45f * static_cast<float>(bh);
        const float min_kx   = static_cast<float>(x1) - margin_x;
        const float max_kx   = static_cast<float>(x2) + margin_x;
        const float min_ky   = static_cast<float>(y1) - margin_y;
        const float max_ky   = static_cast<float>(y2) + margin_y;
        for (int kp = 0; kp < 5; ++kp) {
            const float kx = static_cast<float>(res.keypoint[2 * kp]);
            const float ky = static_cast<float>(res.keypoint[2 * kp + 1]);
            if (kx < min_kx || kx > max_kx || ky < min_ky || ky > max_ky) {
                return false;
            }
        }
        // Espressif MNP keypoint order: [L_eye(0,1), L_mouth(2,3), nose(4,5), R_eye(6,7), R_mouth(8,9)]
        const float eye_mid_y   = 0.5f * static_cast<float>(res.keypoint[1] + res.keypoint[7]);
        const float nose_y      = static_cast<float>(res.keypoint[5]);
        const float mouth_mid_y = 0.5f * static_cast<float>(res.keypoint[3] + res.keypoint[9]);
        const float fbh         = static_cast<float>(bh);
        if (mouth_mid_y <= eye_mid_y + 0.04f * fbh) {
            return false;
        }
        if (nose_y < eye_mid_y - 0.18f * fbh || nose_y > mouth_mid_y + 0.18f * fbh) {
            return false;
        }
    }

    return true;
}

void selectBestFace(const std::list<dl::detect::result_t>& results, bool hasPrevFace, float predNormX,
                    float predNormY, float prevArea, uint16_t& outCnt, float& outMax,
                    const dl::detect::result_t*& outFace, float& outCx, float& outCy, float& outArea)
{
    outCnt           = 0;
    outMax           = 0.0f;
    outFace          = nullptr;
    outArea          = 0.0f;
    float bestWeight = -1.0f;

    for (const auto& res : results) {
        if (!isPlausibleFace(res)) {
            continue;
        }
        if (outCnt < 65535u) {
            outCnt++;
        }
        if (res.score > outMax) {
            outMax = res.score;
        }
        const int x1     = std::max(0, std::min(kFullWidth - 1, res.box[0]));
        const int y1     = std::max(0, std::min(kFullHeight - 1, res.box[1]));
        const int x2     = std::max(0, std::min(kFullWidth - 1, res.box[2]));
        const int y2     = std::max(0, std::min(kFullHeight - 1, res.box[3]));
        const float area = static_cast<float>((x2 - x1) * (y2 - y1));
        if (area <= 0.0f) {
            continue;
        }

        float rx = 0.0f;
        float ry = 0.0f;
        if (res.keypoint.size() >= 10) {
            int kps[10];
            for (int i = 0; i < 10; ++i) {
                kps[i] = res.keypoint[i];
            }
            computeFaceAnchorNorm(x1, y1, x2, y2, kFullWidth, kFullHeight, kps, true, rx, ry);
        } else {
            computeFaceAnchorNorm(x1, y1, x2, y2, kFullWidth, kFullHeight, nullptr, false, rx, ry);
        }

        const float weight =
            computeFaceSelectionWeight(area, res.score, hasPrevFace, rx, ry, predNormX, predNormY, prevArea);
        if (weight > bestWeight) {
            bestWeight = weight;
            outFace    = &res;
            outCx      = rx;
            outCy      = ry;
            outArea    = area;
        }
    }
}

/**
 * @brief Build an MNP candidate box clipped cleanly to image bounds without shifting edge centers inward.
 */
dl::detect::result_t makeClippedCandidate(float cx, float cy, float halfW, float halfH, int maxW, int maxH)
{
    const float hw = std::max(10.0f, halfW);
    const float hh = std::max(10.0f, halfH);

    dl::detect::result_t cand;
    cand.category = 0;
    cand.score    = 1.0f;
    cand.box      = {
        static_cast<int>(std::lround(cx - hw)),
        static_cast<int>(std::lround(cy - hh)),
        static_cast<int>(std::lround(cx + hw)),
        static_cast<int>(std::lround(cy + hh)),
    };
    cand.limit_box(maxW, maxH);
    return cand;
}

bool runMnpOnCandidates(human_face_detect::MNP& mnpDet, dl::image::img_t& fullImg, const uint8_t* rawBuf,
                        size_t frameLen, int frameW, int frameH, int frameFmt, uint8_t* fullBuf,
                        const uint8_t* yLut, std::list<dl::detect::result_t>& candidates, bool hasPrevFace,
                        float predNormX, float predNormY, float prevArea, float minScore, uint16_t& outMnpCnt,
                        float& outMnpMax, dl::detect::result_t& outFace, float& outCx, float& outCy, float& outArea)
{
    int roi_x1 = 0, roi_y1 = 0, roi_x2 = 0, roi_y2 = 0;
    if (candidates.empty() ||
        !computeMnpSquareRoiUnion(candidates, kMnpRoiMarginPx, roi_x1, roi_y1, roi_x2, roi_y2) ||
        !convertRoiToFullRgb888(rawBuf, frameLen, frameW, frameH, frameFmt, roi_x1, roi_y1, roi_x2, roi_y2, fullBuf,
                                yLut)) {
        return false;
    }

    auto& results                  = mnpDet.run(fullImg, candidates);
    const dl::detect::result_t* fp = nullptr;
    selectBestFace(results, hasPrevFace, predNormX, predNormY, prevArea, outMnpCnt, outMnpMax, fp, outCx, outCy,
                   outArea);
    if (!fp || fp->score < minScore || fp->box.size() < 4) {
        return false;
    }

    const int fx1 = std::max(0, std::min(kFullWidth - 1, fp->box[0]));
    const int fy1 = std::max(0, std::min(kFullHeight - 1, fp->box[1]));
    const int fx2 = std::max(0, std::min(kFullWidth - 1, fp->box[2]));
    const int fy2 = std::max(0, std::min(kFullHeight - 1, fp->box[3]));
    if (fx2 <= fx1 || fy2 <= fy1) {
        return false;
    }
    outFace = *fp;
    return true;
}

inline void stepPursuitAxis(float target, float& cmd, float& vel, float omega, float damping, float maxAccel,
                            float maxRate, float minPos, float maxPos, float curAnimated, float dt)
{
    const float pos_err   = target - cmd;
    const float accel_raw = omega * omega * pos_err - 2.0f * damping * omega * vel;
    const float accel     = clampf(accel_raw, -maxAccel, maxAccel);
    vel                   = clampf(vel + accel * dt, -maxRate, maxRate);
    const float next_cmd  = cmd + vel * dt;
    cmd                   = clampf(next_cmd, minPos, maxPos);
    cmd                   = clampf(cmd, curAnimated - kMaxServoLead, curAnimated + kMaxServoLead);
    cmd                   = clampf(cmd, minPos, maxPos);
    if ((cmd <= minPos && vel < 0.0f) || (cmd >= maxPos && vel > 0.0f)) {
        vel = 0.0f;
    }
}

void computeLumaStats(const uint8_t* rgb, int width, int height, uint8_t& lumaMin, uint8_t& lumaMax, float& lumaMean,
                      float& lumaStd)
{
    if (!rgb || width <= 0 || height <= 0) {
        lumaMin  = 0;
        lumaMax  = 0;
        lumaMean = 0.0f;
        lumaStd  = 0.0f;
        return;
    }

    const size_t n = static_cast<size_t>(width) * height;
    uint8_t lo     = 255;
    uint8_t hi     = 0;
    uint64_t sum   = 0;
    uint64_t sum2  = 0;

    for (size_t i = 0; i < n; ++i) {
        const size_t idx = i * 3;
        const uint32_t y = (77u * rgb[idx] + 150u * rgb[idx + 1] + 29u * rgb[idx + 2]) >> 8;
        const uint8_t u8 = static_cast<uint8_t>(y > 255u ? 255u : y);
        if (u8 < lo) lo = u8;
        if (u8 > hi) hi = u8;
        sum += u8;
        sum2 += static_cast<uint64_t>(u8) * u8;
    }

    const float mean = static_cast<float>(sum) / static_cast<float>(n);
    const float ex2  = static_cast<float>(sum2) / static_cast<float>(n);
    const float var  = std::max(0.0f, ex2 - mean * mean);

    lumaMin  = lo;
    lumaMax  = hi;
    lumaMean = mean;
    lumaStd  = std::sqrtf(var);
}

}  // namespace

FaceTracker& FaceTracker::getInstance()
{
    static FaceTracker instance;
    return instance;
}

void FaceTracker::start()
{
    bool expected = false;
    if (!_started.compare_exchange_strong(expected, true)) {
        return;
    }

    loadNvsSettings();

    {
        std::lock_guard<std::mutex> lock(_state_mutex);
        _vision.enabled_at_us = _enabled.load() ? esp_timer_get_time() : 0;
    }

    // Pin vision inference to Core 0 with stack strictly allocated in PSRAM (0 B internal SRAM stack)
    TaskHandle_t handle = nullptr;
    BaseType_t ok       = xTaskCreatePinnedToCoreWithCaps(visionTaskTrampoline, "face_tracker", kTaskStackSz, this, 1,
                                                          &handle, 0, MALLOC_CAP_SPIRAM);
    if (ok != pdPASS) {
        mclog::tagError(kTag, "failed to create PSRAM face_tracker task");
        _started.store(false);
        return;
    }
    _task_handle = handle;
    mclog::tagInfo(kTag, "started Core0 PSRAM task (on={} inv_x={} inv_y={})", _enabled.load() ? 1 : 0,
                   _invert_x.load() ? 1 : 0, _invert_y.load() ? 1 : 0);
}

void FaceTracker::loadNvsSettings()
{
    nvs_handle_t handle;
    if (nvs_open(kNvsNs, NVS_READONLY, &handle) != ESP_OK) {
        _enabled.store(true);
        _invert_x.store(false);
        _invert_y.store(true);
        return;
    }

    uint8_t track_val = 1;
    if (nvs_get_u8(handle, kNvsTrack, &track_val) == ESP_OK) {
        _enabled.store(track_val != 0);
    }

    uint8_t inv_x_val = 0;
    if (nvs_get_u8(handle, kNvsInvX, &inv_x_val) == ESP_OK) {
        _invert_x.store(inv_x_val != 0);
    }

    uint8_t inv_y_val = 1;
    if (nvs_get_u8(handle, kNvsInvY, &inv_y_val) == ESP_OK) {
        _invert_y.store(inv_y_val != 0);
    }

    nvs_close(handle);
}

void FaceTracker::saveBoolNvs(const char* key, bool value)
{
    nvs_handle_t handle;
    assert(esp_ptr_internal(&handle));
    if (nvs_open(kNvsNs, NVS_READWRITE, &handle) == ESP_OK) {
        nvs_set_u8(handle, key, value ? 1 : 0);
        nvs_commit(handle);
        nvs_close(handle);
    }
}

void FaceTracker::setEnabled(bool enabled, bool persist)
{
    const bool prev = _enabled.exchange(enabled);
    if (persist) {
        saveBoolNvs(kNvsTrack, enabled);
    }

    if (enabled != prev) {
        std::lock_guard<std::mutex> lock(_state_mutex);
        _vision.has_face      = false;
        _vision.last_seen_us  = 0;
        _vision.enabled_at_us = enabled ? esp_timer_get_time() : 0;
        if (!enabled) {
            _vision.raw_x        = 0.0f;
            _vision.raw_y        = 0.0f;
            _vision.filt_x       = 0.0f;
            _vision.filt_y       = 0.0f;
            _vision.fps          = 0.0f;
            _vision.infer_ms     = 0.0f;
            _vision.last_msr_cnt = 0;
            _vision.last_msr_max = 0.0f;
            _vision.last_mnp_cnt = 0;
            _vision.last_mnp_max = 0.0f;
            _vision.clearOverlays();
        }
        mclog::tagInfo(kTag, "tracking {}", enabled ? "enabled" : "disabled");
    }
}

bool FaceTracker::isEnabled() const
{
    return _enabled.load();
}

void FaceTracker::setInvert(bool invertX, bool invertY, bool persist)
{
    _invert_x.store(invertX);
    _invert_y.store(invertY);
    if (persist) {
        saveBoolNvs(kNvsInvX, invertX);
        saveBoolNvs(kNvsInvY, invertY);
    }
    mclog::tagInfo(kTag, "axis invert set: inv_x={} inv_y={}", invertX ? 1 : 0, invertY ? 1 : 0);
}

bool FaceTracker::getInvertX() const
{
    return _invert_x.load();
}

bool FaceTracker::getInvertY() const
{
    return _invert_y.load();
}

void FaceTracker::setIdleMotionModifierId(int modifierId)
{
    _idle_modifier_id.store(modifierId);
}

void FaceTracker::pauseServoControlForMs(uint32_t durationMs)
{
    _pause_until_ms.store(GetHAL().millis() + durationMs);
}

FaceTracker::Telemetry FaceTracker::getTelemetry() const
{
    std::lock_guard<std::mutex> lock(_state_mutex);
    Telemetry t;
    t.started          = _started.load();
    t.enabled          = _enabled.load();
    t.invert_x         = _invert_x.load();
    t.invert_y         = _invert_y.load();
    t.has_face         = _vision.has_face;
    t.synthetic_active = _synthetic_active.load();
    t.returned_neutral = _ctrl.returned_neutral;
    t.frames_captured  = _vision.frames_captured;
    t.update_count     = _ctrl.update_count;
    t.cam_w            = _vision.cam_w;
    t.cam_h            = _vision.cam_h;
    t.cam_fmt          = _vision.cam_fmt;
    t.luma_min         = _vision.luma_min;
    t.luma_max         = _vision.luma_max;
    t.luma_mean        = _vision.luma_mean;
    t.luma_std         = _vision.luma_std;
    t.fps              = _vision.fps;
    t.infer_ms         = _vision.infer_ms;
    t.raw_x            = _vision.raw_x;
    t.raw_y            = _vision.raw_y;
    t.filt_x           = _vision.filt_x;
    t.filt_y           = _vision.filt_y;
    t.gaze_x           = _ctrl.gaze_x;
    t.gaze_y           = _ctrl.gaze_y;
    t.cmd_yaw          = _ctrl.cmd_yaw;
    t.cmd_pitch        = _ctrl.cmd_pitch;
    t.cur_yaw_deg      = _ctrl.cur_yaw_deg;
    t.cur_pitch_deg    = _ctrl.cur_pitch_deg;
    t.loop_50hz_hz     = _ctrl.loop_50hz_hz;
    t.msr_cnt          = _vision.last_msr_cnt;
    t.msr_max          = _vision.last_msr_max;
    t.mnp_cnt          = _vision.last_mnp_cnt;
    t.mnp_max          = _vision.last_mnp_max;
    t.has_msr_box      = _vision.has_msr_box;
    for (int i = 0; i < 4; ++i) {
        t.msr_box[i]   = _vision.msr_box[i];
        t.face_box[i]  = _vision.face_box[i];
    }
    t.has_face_box     = _vision.has_face_box;
    t.has_kps          = _vision.has_kps;
    for (int i = 0; i < 10; ++i) {
        t.face_kps[i]  = _vision.face_kps[i];
    }
    t.track_phase      = _ctrl.track_phase;
    return t;
}

bool FaceTracker::probeCamera(Telemetry& out)
{
    auto* camera = hal_bridge::board_get_camera();
    if (!camera) {
        out = getTelemetry();
        return false;
    }

    uint8_t* tmp_rgb = static_cast<uint8_t*>(heap_caps_malloc(kRgbBufBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!tmp_rgb) {
        out = getTelemetry();
        return false;
    }

    bool captured = false;
    int w         = 0;
    int h         = 0;
    int fmt       = 0;

    for (int attempt = 0; attempt < 10 && !captured; ++attempt) {
        {
            auto frame_lock = camera->TryLockFrame();
            if (frame_lock.owns_lock() && camera->StreamCaptures()) {
                fmt      = camera->GetFrameFormat();
                w        = camera->GetFrameWidth();
                h        = camera->GetFrameHeight();
                captured = convertFrameToRgb888(camera->GetFrameData(), camera->GetFrameSize(), w, h, fmt, tmp_rgb);
            }
        }
        if (!captured) {
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }

    if (captured) {
        uint8_t l_min = 0;
        uint8_t l_max = 0;
        float l_mean  = 0.0f;
        float l_std   = 0.0f;
        computeLumaStats(tmp_rgb, kDetWidth, kDetHeight, l_min, l_max, l_mean, l_std);

        std::lock_guard<std::mutex> lock(_state_mutex);
        _vision.frames_captured++;
        _vision.cam_w     = w;
        _vision.cam_h     = h;
        _vision.cam_fmt   = static_cast<uint32_t>(fmt);
        _vision.luma_min  = l_min;
        _vision.luma_max  = l_max;
        _vision.luma_mean = l_mean;
        _vision.luma_std  = l_std;
    }

    heap_caps_free(tmp_rgb);
    out = getTelemetry();
    return captured;
}

void FaceTracker::setSyntheticFace(bool active, bool hasFace, float errX, float errY)
{
    _synthetic_active.store(active);
    std::lock_guard<std::mutex> lock(_state_mutex);
    _vision.last_msr_cnt = 0;
    _vision.last_msr_max = 0.0f;
    _vision.last_mnp_cnt = 0;
    _vision.last_mnp_max = 0.0f;
    _vision.clearOverlays();
    if (!active) {
        _vision.has_face     = false;
        _vision.raw_x        = 0.0f;
        _vision.raw_y        = 0.0f;
        _vision.filt_x       = 0.0f;
        _vision.filt_y       = 0.0f;
        _vision.last_seen_us = 0;
        return;
    }

    const int64_t now_us = esp_timer_get_time();
    if (hasFace) {
        _vision.has_face     = true;
        _vision.raw_x        = clampf(errX, -0.5f, 0.5f);
        _vision.raw_y        = clampf(errY, -0.5f, 0.5f);
        _vision.filt_x       = _vision.raw_x;
        _vision.filt_y       = _vision.raw_y;
        _vision.capture_us   = now_us;
        _vision.last_seen_us = now_us;
        _vision.vision_seq++;
        if (_vision.enabled_at_us == 0) {
            _vision.enabled_at_us = now_us;
        }
    } else {
        if (_vision.has_face) {
            _vision.last_seen_us = now_us;
        }
        _vision.has_face = false;
    }
}

void FaceTracker::recordPoseSample(int64_t ts_us, float yaw, float pitch)
{
    std::lock_guard<std::mutex> lock(_state_mutex);
    _pose_ring[_pose_head] = {ts_us, yaw, pitch};
    _pose_head             = (_pose_head + 1) % kPoseHistorySize;
    if (_pose_count < kPoseHistorySize) {
        ++_pose_count;
    }
}

void FaceTracker::lookupPoseAt(int64_t ts_us, float fallbackYaw, float fallbackPitch, float& outYaw,
                               float& outPitch) const
{
    std::lock_guard<std::mutex> lock(_state_mutex);
    if (_pose_count == 0) {
        outYaw   = fallbackYaw;
        outPitch = fallbackPitch;
        return;
    }

    const size_t oldest     = (_pose_head + kPoseHistorySize - _pose_count) % kPoseHistorySize;
    const PoseSample& first = _pose_ring[oldest];
    if (ts_us <= first.ts_us || _pose_count == 1) {
        outYaw   = first.yaw;
        outPitch = first.pitch;
        return;
    }

    for (size_t i = 1; i < _pose_count; ++i) {
        const PoseSample& a = _pose_ring[(oldest + i - 1) % kPoseHistorySize];
        const PoseSample& b = _pose_ring[(oldest + i) % kPoseHistorySize];
        if (ts_us <= b.ts_us) {
            const int64_t span = b.ts_us - a.ts_us;
            if (span <= 0) {
                outYaw   = b.yaw;
                outPitch = b.pitch;
            } else {
                const float t = clampf(static_cast<float>(ts_us - a.ts_us) / static_cast<float>(span), 0.0f, 1.0f);
                outYaw        = a.yaw + (b.yaw - a.yaw) * t;
                outPitch      = a.pitch + (b.pitch - a.pitch) * t;
            }
            return;
        }
    }

    const PoseSample& last = _pose_ring[(oldest + _pose_count - 1) % kPoseHistorySize];
    outYaw                 = last.yaw;
    outPitch               = last.pitch;
}

void FaceTracker::syncIdleModifier(StackChan& stackchan, bool pause)
{
    const int mod_id = _idle_modifier_id.load();
    if (mod_id < 0) {
        return;
    }
    auto mod_lock = stackchan.lockModifiers();
    auto* mod     = stackchan.getModifier(mod_id);
    if (!mod) {
        _idle_modifier_id.store(-1);
        return;
    }
    auto* idle = static_cast<IdleMotionModifier*>(mod);
    if (pause) {
        idle->pause();
    } else {
        idle->resume();
    }
}

void FaceTracker::visionTaskTrampoline(void* param)
{
    static_cast<FaceTracker*>(param)->visionTaskLoop();
    vTaskDelete(nullptr);
}

void FaceTracker::visionTaskLoop()
{
    // Allocate PSRAM buffers: 160x120 MSR RGB888, 320x240 MNP RGB888, and raw frame snapshot (0 B internal SRAM)
    uint8_t* rgb_buf  = static_cast<uint8_t*>(heap_caps_malloc(kRgbBufBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    uint8_t* full_buf = static_cast<uint8_t*>(heap_caps_malloc(kFullRgbBufBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    size_t raw_cap    = kRawFrameMaxBytes;
    uint8_t* raw_buf  = static_cast<uint8_t*>(heap_caps_malloc(raw_cap, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!rgb_buf || !full_buf || !raw_buf) {
        mclog::tagError(kTag, "PSRAM alloc failed ({} + {} + {} B)", kRgbBufBytes, kFullRgbBufBytes, raw_cap);
        if (rgb_buf) {
            heap_caps_free(rgb_buf);
        }
        if (full_buf) {
            heap_caps_free(full_buf);
        }
        if (raw_buf) {
            heap_caps_free(raw_buf);
        }
        return;
    }

    std::unique_ptr<human_face_detect::MSR> msr_det;
    std::unique_ptr<human_face_detect::MNP> mnp_det;
    OneEuroFilter filter_x(kOneEuroMinCutoff, kOneEuroBeta, kOneEuroDCutoff);
    OneEuroFilter filter_y(kOneEuroMinCutoff, kOneEuroBeta, kOneEuroDCutoff);

    bool has_prev_face        = false;
    float prev_raw_x          = 0.0f;
    float prev_raw_y          = 0.0f;
    float prev_face_area      = 0.0f;
    int64_t prev_cap_us       = 0;
    int64_t last_qbuf_us      = 0;
    int64_t last_det_us       = 0;
    int64_t last_face_seen_us = 0;
    int64_t last_fps_us       = esp_timer_get_time();
    float ema_fps             = 0.0f;
    float ema_infer_ms        = 0.0f;
    bool logged_fmt           = false;
    bool has_track_roi        = false;
    int track_box[4]          = {0, 0, 0, 0};
    float roi_vx              = 0.0f;
    float roi_vy              = 0.0f;
    int64_t track_cap_us      = 0;
    float track_yaw           = 0.0f;
    float track_pitch         = kNeutralPitch;
    int fast_path_streak      = 0;
    float last_mnp_score      = 0.0f;
    bool has_pending_msr      = false;
    float pending_msr_cx      = 0.0f;
    float pending_msr_cy      = 0.0f;
    uint32_t active_loop_cnt  = 0;
    LumaLiftLevel luma_level  = LumaLiftLevel::Identity;

    while (true) {
        if (!_enabled.load()) {
            filter_x.reset();
            filter_y.reset();
            has_prev_face     = false;
            prev_face_area    = 0.0f;
            prev_cap_us       = 0;
            last_qbuf_us      = 0;
            has_track_roi     = false;
            has_pending_msr   = false;
            roi_vx            = 0.0f;
            roi_vy            = 0.0f;
            track_cap_us      = 0;
            fast_path_streak  = 0;
            last_mnp_score    = 0.0f;
            last_det_us       = 0;
            last_face_seen_us = 0;
            ema_fps           = 0.0f;
            ema_infer_ms      = 0.0f;
            active_loop_cnt   = 0;
            luma_level        = LumaLiftLevel::Identity;
            vTaskDelay(pdMS_TO_TICKS(80));
            continue;
        }

        auto* camera = hal_bridge::board_get_camera();
        if (!camera) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        if (!msr_det || !mnp_det) {
            mclog::tagInfo(kTag, "loading HumanFaceDetect MSR({:.2f}) + MNP({:.2f}) into PSRAM", kMsrScoreThresh,
                           kMnpScoreThresh);
            msr_det.reset(new (std::nothrow)
                              human_face_detect::MSR("human_face_detect_msr_s8_v1.espdl", kMsrScoreThresh, 0.5f));
            mnp_det.reset(new (std::nothrow)
                              human_face_detect::MNP("human_face_detect_mnp_s8_v1.espdl", kMnpScoreThresh, 0.5f));
            if (!msr_det || !mnp_det) {
                mclog::tagError(kTag, "failed to allocate HumanFaceDetect MSR/MNP models");
                msr_det.reset();
                mnp_det.reset();
                heap_caps_free(rgb_buf);
                heap_caps_free(full_buf);
                heap_caps_free(raw_buf);
                return;
            }
        }

        bool snapped     = false;
        int frame_fmt    = 0;
        int frame_w      = 0;
        int frame_h      = 0;
        size_t frame_len = 0;
        int64_t cap_us   = 0;

        {
            // Snapshot raw frame under try-lock (<1 ms) so Xiaozhi Capture()/SNAP_CAM never stall
            auto frame_lock = camera->TryLockFrame();
            if (frame_lock.owns_lock()) {
                const int64_t t_before_dq = esp_timer_get_time();
                if (camera->StreamCaptures()) {
                    const int64_t t_after_dq = esp_timer_get_time();
                    const int64_t dq_wait_us = t_after_dq - t_before_dq;
                    if (dq_wait_us >= kDqWaitFreshThreshUs || last_qbuf_us == 0) {
                        cap_us = t_after_dq - kExposureMidpointLagUs;
                    } else {
                        const int64_t est = last_qbuf_us + kExposureMidpointLagUs;
                        cap_us            = std::max(t_after_dq - kMaxCachedFrameAgeUs,
                                                     std::min(t_after_dq - kExposureMidpointLagUs, est));
                    }
                    last_qbuf_us         = t_after_dq;
                    frame_fmt            = camera->GetFrameFormat();
                    frame_w              = camera->GetFrameWidth();
                    frame_h              = camera->GetFrameHeight();
                    frame_len            = camera->GetFrameSize();
                    const uint8_t* fdata = camera->GetFrameData();
                    if (fdata && isSupportedFrame(frame_w, frame_h, frame_len, frame_fmt)) {
                        if (frame_len > raw_cap) {
                            uint8_t* bigger = static_cast<uint8_t*>(
                                heap_caps_realloc(raw_buf, frame_len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
                            if (bigger) {
                                raw_buf = bigger;
                                raw_cap = frame_len;
                            }
                        }
                        if (frame_len <= raw_cap) {
                            std::memcpy(raw_buf, fdata, frame_len);
                            snapped = true;
                        }
                    }
                }
            }
        }

        if (!snapped) {
            vTaskDelay(std::max<TickType_t>(1, pdMS_TO_TICKS(kMinYieldMs)));
            continue;
        }

        uint8_t l_min        = 0;
        uint8_t l_max        = 0;
        float l_mean         = 0.0f;
        float l_std          = 0.0f;
        bool has_det_rgb     = false;
        const uint8_t* y_lut = nullptr;
        if (!computeRawYuvLumaStats(raw_buf, frame_len, frame_w, frame_h, frame_fmt, l_min, l_max, l_mean, l_std)) {
            y_lut = selectAdaptiveLumaLut(128.0f, 0.0f, luma_level);
            if (!convertFrameToRgb888(raw_buf, frame_len, frame_w, frame_h, frame_fmt, rgb_buf, y_lut)) {
                vTaskDelay(std::max<TickType_t>(1, pdMS_TO_TICKS(kMinYieldMs)));
                continue;
            }
            has_det_rgb = true;
            computeLumaStats(rgb_buf, kDetWidth, kDetHeight, l_min, l_max, l_mean, l_std);
        } else {
            y_lut = selectAdaptiveLumaLut(l_mean, l_std, luma_level);
        }

        if (!logged_fmt) {
            logged_fmt = true;
            mclog::tagInfo(kTag, "camera stream {}x{} fourcc=0x{:08x} -> MSR {}x{} + MNP {}x{} RGB888", frame_w,
                           frame_h, static_cast<uint32_t>(frame_fmt), kDetWidth, kDetHeight, kFullWidth, kFullHeight);
        }

        if (_synthetic_active.load()) {
            has_track_roi    = false;
            fast_path_streak = 0;
            last_mnp_score   = 0.0f;
            {
                std::lock_guard<std::mutex> lock(_state_mutex);
                _vision.frames_captured++;
                _vision.cam_w     = frame_w;
                _vision.cam_h     = frame_h;
                _vision.cam_fmt   = static_cast<uint32_t>(frame_fmt);
                _vision.luma_min  = l_min;
                _vision.luma_max  = l_max;
                _vision.luma_mean = l_mean;
                _vision.luma_std  = l_std;
            }
            vTaskDelay(pdMS_TO_TICKS(kSyntheticPeriodMs));
            continue;
        }

        // HumanFaceDetect ImagePreprocessor enables rgb_swap=true, so pass native RGB888 bytes
        dl::image::img_t det_img = {
            .data     = rgb_buf,
            .width    = static_cast<uint16_t>(kDetWidth),
            .height   = static_cast<uint16_t>(kDetHeight),
            .pix_type = dl::image::DL_IMAGE_PIX_TYPE_RGB888,
        };
        dl::image::img_t full_img = {
            .data     = full_buf,
            .width    = static_cast<uint16_t>(kFullWidth),
            .height   = static_cast<uint16_t>(kFullHeight),
            .pix_type = dl::image::DL_IMAGE_PIX_TYPE_RGB888,
        };

        const int64_t infer_start_us = esp_timer_get_time();

        uint16_t msr_cnt    = 0;
        float msr_max       = 0.0f;
        bool has_msr_box    = false;
        int16_t msr_box[4]  = {0, 0, 0, 0};
        uint16_t mnp_cnt    = 0;
        float mnp_max       = 0.0f;

        bool has_best_face  = false;
        dl::detect::result_t best_face_copy;
        float best_cx       = 0.0f;
        float best_cy       = 0.0f;
        float best_area     = 0.0f;
        bool used_fast_path = false;
        bool msr_only_hit   = false;

        float frame_yaw   = track_yaw;
        float frame_pitch = track_pitch;
        lookupPoseAt(cap_us, track_yaw, track_pitch, frame_yaw, frame_pitch);

        const bool inv_x_now = _invert_x.load();
        const bool inv_y_now = _invert_y.load();
        float pred_norm_x    = prev_raw_x;
        float pred_norm_y    = prev_raw_y;
        if (has_prev_face && prev_cap_us > 0) {
            float prev_yaw   = frame_yaw;
            float prev_pitch = frame_pitch;
            lookupPoseAt(prev_cap_us, frame_yaw, frame_pitch, prev_yaw, prev_pitch);
            const float d_yaw_pred   = frame_yaw - prev_yaw;
            const float d_pitch_pred = frame_pitch - prev_pitch;
            const float cam_dx_norm  = -(d_yaw_pred * 0.1f / kCamFovXDeg) * (inv_x_now ? -1.0f : 1.0f);
            const float cam_dy_norm  = (d_pitch_pred * 0.1f / kCamFovYDeg) * (inv_y_now ? 1.0f : -1.0f);
            pred_norm_x              = clampf(prev_raw_x + cam_dx_norm, -0.5f, 0.5f);
            pred_norm_y              = clampf(prev_raw_y + cam_dy_norm, -0.5f, 0.5f);
        }

        const int max_streak =
            (last_mnp_score >= kFastPathHighConfScore) ? kFastPathHighConfStreak : kFastPathBaseStreak;

        // 1. Temporal MNP ROI fast-path: predict box center from neck delta + world velocity, clipped without center shift
        if (has_track_roi && fast_path_streak < max_streak) {
            const float box_cx   = static_cast<float>(track_box[0] + track_box[2]) * 0.5f;
            const float box_cy   = static_cast<float>(track_box[1] + track_box[3]) * 0.5f;
            const float dt_track =
                (track_cap_us > 0 && cap_us > track_cap_us)
                    ? clampf(static_cast<float>(cap_us - track_cap_us) * 1e-6f, 0.0f, 0.25f)
                    : 0.0f;
            const float d_yaw   = frame_yaw - track_yaw;
            const float d_pitch = frame_pitch - track_pitch;
            const float cam_dx =
                -(d_yaw * 0.1f / kCamFovXDeg) * static_cast<float>(kFullWidth) * (inv_x_now ? -1.0f : 1.0f);
            const float cam_dy =
                (d_pitch * 0.1f / kCamFovYDeg) * static_cast<float>(kFullHeight) * (inv_y_now ? 1.0f : -1.0f);
            const float vel_dx       = clampf(roi_vx * dt_track * 0.85f, -56.0f, 56.0f);
            const float vel_dy       = clampf(roi_vy * dt_track * 0.85f, -40.0f, 40.0f);
            const float pred_cx      = clampf(box_cx + cam_dx + vel_dx, 0.0f, static_cast<float>(kFullWidth - 1));
            const float pred_cy      = clampf(box_cy + cam_dy + vel_dy, 0.0f, static_cast<float>(kFullHeight - 1));
            const float speed_px     = std::hypot(roi_vx, roi_vy);
            const float expand_ratio = clampf(1.22f + speed_px * 0.00045f, 1.22f, 1.48f);
            const float half_sz =
                clampf(std::max(static_cast<float>(track_box[2] - track_box[0]),
                                static_cast<float>(track_box[3] - track_box[1])) *
                           0.5f * expand_ratio,
                       22.0f, 96.0f);

            std::list<dl::detect::result_t> mnp_candidates;
            mnp_candidates.push_back(
                makeClippedCandidate(pred_cx, pred_cy, half_sz, half_sz, kFullWidth, kFullHeight));

            if (runMnpOnCandidates(*mnp_det, full_img, raw_buf, frame_len, frame_w, frame_h, frame_fmt, full_buf, y_lut,
                                   mnp_candidates, has_prev_face, pred_norm_x, pred_norm_y, prev_face_area,
                                   kFastPathMinScore, mnp_cnt, mnp_max, best_face_copy, best_cx, best_cy, best_area)) {
                has_best_face   = true;
                used_fast_path  = true;
                has_pending_msr = false;
                fast_path_streak++;
                msr_cnt     = 0;
                msr_max     = 0.0f;
                has_msr_box = false;
            } else {
                has_track_roi    = false;
                roi_vx           = 0.0f;
                roi_vy           = 0.0f;
                fast_path_streak = 0;
                last_mnp_score   = 0.0f;
                mnp_cnt          = 0;
                mnp_max          = 0.0f;
                best_cx          = 0.0f;
                best_cy          = 0.0f;
                best_area        = 0.0f;
            }
        }

        // 2. Full-frame MSR + ROI-only MNP capture / periodic reacquisition + 2-frame consistent MSR fallback
        if (!used_fast_path) {
            if (!has_det_rgb) {
                has_det_rgb = convertFrameToRgb888(raw_buf, frame_len, frame_w, frame_h, frame_fmt, rgb_buf, y_lut);
            }
            if (has_det_rgb) {
                auto& msr_raw        = msr_det->run(det_img);
                msr_cnt              = static_cast<uint16_t>(std::min<size_t>(msr_raw.size(), 65535u));
                float best_msr_score = -1.0f;
                std::list<dl::detect::result_t> mnp_candidates;
                for (const auto& r : msr_raw) {
                    if (r.score > msr_max) {
                        msr_max = r.score;
                    }
                    if (r.box.size() < 4) {
                        continue;
                    }
                    const float msr_cx = static_cast<float>(r.box[0] + r.box[2]) * (0.5f * kFullWidth / kDetWidth);
                    const float msr_cy = static_cast<float>(r.box[1] + r.box[3]) * (0.5f * kFullHeight / kDetHeight);
                    const float msr_hw = static_cast<float>(r.box[2] - r.box[0]) * (0.5f * kFullWidth / kDetWidth);
                    const float msr_hh = static_cast<float>(r.box[3] - r.box[1]) * (0.5f * kFullHeight / kDetHeight);
                    dl::detect::result_t c =
                        makeClippedCandidate(msr_cx, msr_cy, msr_hw, msr_hh, kFullWidth, kFullHeight);
                    c.score = r.score;
                    if (c.box[2] > c.box[0] && c.box[3] > c.box[1]) {
                        if (c.score > best_msr_score) {
                            best_msr_score = c.score;
                            has_msr_box    = true;
                            msr_box[0]     = clampCoord(c.box[0], kFullWidth - 1);
                            msr_box[1]     = clampCoord(c.box[1], kFullHeight - 1);
                            msr_box[2]     = clampCoord(c.box[2], kFullWidth - 1);
                            msr_box[3]     = clampCoord(c.box[3], kFullHeight - 1);
                        }
                        mnp_candidates.push_back(std::move(c));
                    }
                }
                if (mnp_candidates.size() > kMaxMnpCandidates) {
                    mnp_candidates.sort(dl::detect::greater_box);
                    mnp_candidates.resize(kMaxMnpCandidates);
                }

                if (runMnpOnCandidates(*mnp_det, full_img, raw_buf, frame_len, frame_w, frame_h, frame_fmt, full_buf,
                                       y_lut, mnp_candidates, has_prev_face, pred_norm_x, pred_norm_y, prev_face_area,
                                       kMnpScoreThresh, mnp_cnt, mnp_max, best_face_copy, best_cx, best_cy,
                                       best_area)) {
                    has_best_face    = true;
                    fast_path_streak = 0;
                    has_pending_msr  = false;
                } else {
                    const float msr_fallback_min = has_prev_face ? 0.28f : 0.34f;
                    if (has_msr_box && best_msr_score >= msr_fallback_min) {
                        const int cand_w = msr_box[2] - msr_box[0];
                        const int cand_h = msr_box[3] - msr_box[1];
                        float mcx        = 0.0f;
                        float mcy        = 0.0f;
                        computeFaceAnchorNorm(msr_box[0], msr_box[1], msr_box[2], msr_box[3], kFullWidth, kFullHeight,
                                              nullptr, false, mcx, mcy);
                        if (cand_w >= 18 && cand_h >= 18 && cand_w <= 260 && cand_h <= 236) {
                            const bool near_prev =
                                has_prev_face &&
                                ((std::fabsf(mcx - pred_norm_x) < 0.22f && std::fabsf(mcy - pred_norm_y) < 0.22f) ||
                                 best_msr_score >= 0.36f);
                            const bool consistent_new = has_pending_msr &&
                                                        std::fabsf(mcx - pending_msr_cx) < 0.16f &&
                                                        std::fabsf(mcy - pending_msr_cy) < 0.16f;
                            if (near_prev || consistent_new) {
                                has_best_face        = true;
                                msr_only_hit         = true;
                                best_cx              = mcx;
                                best_cy              = mcy;
                                best_area            = static_cast<float>(cand_w * cand_h);
                                best_face_copy.score = best_msr_score;
                                best_face_copy.box   = {msr_box[0], msr_box[1], msr_box[2], msr_box[3]};
                                best_face_copy.keypoint.clear();
                                fast_path_streak = 0;
                                has_pending_msr  = false;
                            } else {
                                has_pending_msr = true;
                                pending_msr_cx  = mcx;
                                pending_msr_cy  = mcy;
                            }
                        } else {
                            has_pending_msr = false;
                        }
                    } else {
                        has_pending_msr = false;
                    }
                }
            }
        }

        const int64_t infer_end_us = esp_timer_get_time();
        const float infer_ms       = static_cast<float>(infer_end_us - infer_start_us) * 0.001f;
        ema_infer_ms               = (ema_infer_ms <= 0.1f) ? infer_ms : (0.75f * ema_infer_ms + 0.25f * infer_ms);

        const float fps_dt_s = static_cast<float>(infer_end_us - last_fps_us) * 1e-6f;
        last_fps_us          = infer_end_us;
        if (fps_dt_s > 0.005f) {
            const float inst_fps = 1.0f / fps_dt_s;
            ema_fps              = (ema_fps <= 0.1f) ? inst_fps : (0.85f * ema_fps + 0.15f * inst_fps);
        }

        if (has_best_face) {
            const float raw_x = clampf(best_cx, -0.5f, 0.5f);
            const float raw_y = clampf(best_cy, -0.5f, 0.5f);

            const bool reset_filter = (last_det_us == 0) || ((infer_end_us - last_det_us) > 600000);
            float det_dt_s          = (last_det_us > 0) ? (static_cast<float>(infer_end_us - last_det_us) * 1e-6f)
                                                        : 0.055f;
            det_dt_s                = clampf(det_dt_s, 0.01f, 0.25f);
            last_det_us             = infer_end_us;
            last_face_seen_us       = infer_end_us;

            if (reset_filter) {
                filter_x.reset();
                filter_y.reset();
            }

            // Convert normalized offset to angular degrees for Casiez One-Euro tuning, then normalize back
            const float filt_deg_x = filter_x.filter(raw_x * kCamFovXDeg, det_dt_s);
            const float filt_deg_y = filter_y.filter(raw_y * kCamFovYDeg, det_dt_s);
            const float filt_x     = clampf(filt_deg_x / kCamFovXDeg, -0.5f, 0.5f);
            const float filt_y     = clampf(filt_deg_y / kCamFovYDeg, -0.5f, 0.5f);

            has_prev_face  = true;
            prev_raw_x     = raw_x;
            prev_raw_y     = raw_y;
            prev_cap_us    = cap_us;
            prev_face_area = best_area;
            last_mnp_score = msr_only_hit ? 0.0f : best_face_copy.score;

            bool has_face_box    = false;
            int16_t face_box[4]  = {0, 0, 0, 0};
            if (best_face_copy.box.size() >= 4) {
                has_face_box = true;
                face_box[0]  = clampCoord(best_face_copy.box[0], kFullWidth - 1);
                face_box[1]  = clampCoord(best_face_copy.box[1], kFullHeight - 1);
                face_box[2]  = clampCoord(best_face_copy.box[2], kFullWidth - 1);
                face_box[3]  = clampCoord(best_face_copy.box[3], kFullHeight - 1);
                if (!msr_only_hit && face_box[2] > face_box[0] && face_box[3] > face_box[1]) {
                    if (has_track_roi && track_cap_us > 0 && cap_us > track_cap_us) {
                        const float dt_v = static_cast<float>(cap_us - track_cap_us) * 1e-6f;
                        if (dt_v > 0.01f && dt_v < 0.25f) {
                            const float prev_cx     = static_cast<float>(track_box[0] + track_box[2]) * 0.5f;
                            const float prev_cy     = static_cast<float>(track_box[1] + track_box[3]) * 0.5f;
                            const float cur_cx      = static_cast<float>(face_box[0] + face_box[2]) * 0.5f;
                            const float cur_cy      = static_cast<float>(face_box[1] + face_box[3]) * 0.5f;
                            const float d_yaw_act   = frame_yaw - track_yaw;
                            const float d_pitch_act = frame_pitch - track_pitch;
                            const float cam_dx_act =
                                -(d_yaw_act * 0.1f / kCamFovXDeg) * static_cast<float>(kFullWidth) *
                                (inv_x_now ? -1.0f : 1.0f);
                            const float cam_dy_act =
                                (d_pitch_act * 0.1f / kCamFovYDeg) * static_cast<float>(kFullHeight) *
                                (inv_y_now ? 1.0f : -1.0f);
                            const float inst_vx =
                                clampf(((cur_cx - prev_cx) - cam_dx_act) / dt_v, -600.0f, 600.0f);
                            const float inst_vy =
                                clampf(((cur_cy - prev_cy) - cam_dy_act) / dt_v, -450.0f, 450.0f);
                            roi_vx              = 0.5f * roi_vx + 0.5f * inst_vx;
                            roi_vy              = 0.5f * roi_vy + 0.5f * inst_vy;
                        } else {
                            roi_vx = 0.0f;
                            roi_vy = 0.0f;
                        }
                    } else {
                        roi_vx = 0.0f;
                        roi_vy = 0.0f;
                    }
                    track_box[0]  = face_box[0];
                    track_box[1]  = face_box[1];
                    track_box[2]  = face_box[2];
                    track_box[3]  = face_box[3];
                    track_cap_us  = cap_us;
                    track_yaw     = frame_yaw;
                    track_pitch   = frame_pitch;
                    has_track_roi = true;
                } else {
                    has_track_roi    = false;
                    roi_vx           = 0.0f;
                    roi_vy           = 0.0f;
                    fast_path_streak = 0;
                }
            } else {
                has_track_roi    = false;
                roi_vx           = 0.0f;
                roi_vy           = 0.0f;
                fast_path_streak = 0;
            }

            bool has_kps         = false;
            int16_t face_kps[10] = {0};
            if (best_face_copy.keypoint.size() >= 10) {
                has_kps = true;
                for (int kp = 0; kp < 5; ++kp) {
                    face_kps[2 * kp]     = clampCoord(best_face_copy.keypoint[2 * kp], kFullWidth - 1);
                    face_kps[2 * kp + 1] = clampCoord(best_face_copy.keypoint[2 * kp + 1], kFullHeight - 1);
                }
            }

            if (_enabled.load() && !_synthetic_active.load()) {
                std::lock_guard<std::mutex> lock(_state_mutex);
                if (_enabled.load() && !_synthetic_active.load()) {
                    _vision.has_face        = true;
                    _vision.raw_x           = raw_x;
                    _vision.raw_y           = raw_y;
                    _vision.filt_x          = filt_x;
                    _vision.filt_y          = filt_y;
                    _vision.fps             = ema_fps;
                    _vision.infer_ms        = ema_infer_ms;
                    _vision.capture_us      = cap_us;
                    _vision.last_seen_us    = infer_end_us;
                    _vision.frames_captured++;
                    _vision.vision_seq++;
                    _vision.cam_w           = frame_w;
                    _vision.cam_h           = frame_h;
                    _vision.cam_fmt         = static_cast<uint32_t>(frame_fmt);
                    _vision.luma_min        = l_min;
                    _vision.luma_max        = l_max;
                    _vision.luma_mean       = l_mean;
                    _vision.luma_std        = l_std;
                    _vision.last_msr_cnt    = msr_cnt;
                    _vision.last_msr_max    = msr_max;
                    _vision.last_mnp_cnt    = mnp_cnt;
                    _vision.last_mnp_max    = mnp_max;
                    _vision.has_msr_box     = has_msr_box;
                    _vision.has_face_box    = has_face_box;
                    _vision.has_kps         = has_kps;
                    for (int i = 0; i < 4; ++i) {
                        _vision.msr_box[i]  = has_msr_box ? msr_box[i] : 0;
                        _vision.face_box[i] = has_face_box ? face_box[i] : 0;
                    }
                    for (int i = 0; i < 10; ++i) {
                        _vision.face_kps[i] = has_kps ? face_kps[i] : 0;
                    }
                }
            }
        } else {
            has_track_roi    = false;
            roi_vx           = 0.0f;
            roi_vy           = 0.0f;
            fast_path_streak = 0;
            last_mnp_score   = 0.0f;
            if (has_prev_face && last_det_us > 0 && (infer_end_us - last_det_us) > 1000000) {
                has_prev_face  = false;
                prev_cap_us    = 0;
                prev_face_area = 0.0f;
            }
            if (_enabled.load() && !_synthetic_active.load()) {
                std::lock_guard<std::mutex> lock(_state_mutex);
                if (_enabled.load() && !_synthetic_active.load()) {
                    _vision.has_face        = false;
                    _vision.fps             = ema_fps;
                    _vision.infer_ms        = ema_infer_ms;
                    _vision.frames_captured++;
                    _vision.cam_w           = frame_w;
                    _vision.cam_h           = frame_h;
                    _vision.cam_fmt         = static_cast<uint32_t>(frame_fmt);
                    _vision.luma_min        = l_min;
                    _vision.luma_max        = l_max;
                    _vision.luma_mean       = l_mean;
                    _vision.luma_std        = l_std;
                    _vision.last_msr_cnt    = msr_cnt;
                    _vision.last_msr_max    = msr_max;
                    _vision.last_mnp_cnt    = mnp_cnt;
                    _vision.last_mnp_max    = mnp_max;
                    _vision.clearOverlays();
                    if (has_msr_box) {
                        _vision.has_msr_box = true;
                        for (int i = 0; i < 4; ++i) {
                            _vision.msr_box[i] = msr_box[i];
                        }
                    }
                }
            }
        }

        active_loop_cnt++;
        const bool recent_face =
            has_best_face || (last_face_seen_us > 0 && (infer_end_us - last_face_seen_us) <= kIdleSearchEnterUs);
        int64_t yield_ms = kIdleSearchYieldMs;
        if (recent_face) {
            yield_ms = ((active_loop_cnt & 0x7u) == 0u) ? kActiveBreathYieldMs : kActiveYieldMs;
        }
        vTaskDelay(std::max<TickType_t>(1, pdMS_TO_TICKS(yield_ms)));
    }
}

void FaceTracker::update50Hz(StackChan& stackchan, bool allowServoWrite)
{
    static OneEuroFilter world_yaw_filter(1.5f, 0.035f, 1.4f);
    static OneEuroFilter world_pitch_filter(1.5f, 0.035f, 1.4f);

    const int64_t now_us = esp_timer_get_time();
    float dt             = (_last_update_us > 0) ? static_cast<float>(now_us - _last_update_us) * 1e-6f : 0.02f;
    if (_last_update_us > 0 && dt < 0.008f) {
        return;  // Avoid double-stepping if called more frequently than ~125 Hz
    }
    _last_update_us = now_us;
    dt              = clampf(dt, 0.005f, 0.1f);

    if (_hz_window_start_us == 0) {
        _hz_window_start_us = now_us;
    }
    _hz_window_count++;
    _total_update_cnt++;
    const int64_t hz_elapsed = now_us - _hz_window_start_us;
    if (hz_elapsed >= 1000000) {
        _loop_50hz_hz       = static_cast<float>(_hz_window_count) * 1e6f / static_cast<float>(hz_elapsed);
        _hz_window_count    = 0;
        _hz_window_start_us = now_us;
    }

    const bool enabled = _enabled.load();
    const bool inv_x   = _invert_x.load();
    const bool inv_y   = _invert_y.load();

    SharedVisionState snap;
    {
        std::lock_guard<std::mutex> lock(_state_mutex);
        snap = _vision;
    }
    if (_synthetic_active.load() && snap.has_face) {
        snap.last_seen_us = now_us;
    }

    auto emit_telemetry = [&](bool active_face, float err_x, float err_y, float yaw_deg, float pitch_deg) {
        if (_last_log_us == 0 || (now_us - _last_log_us) >= kTelemetryPeriodUs) {
            _last_log_us            = now_us;
            const size_t dma_free   = heap_caps_get_free_size(MALLOC_CAP_DMA);
            const size_t sram_free  = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
            const size_t psram_free = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
            mclog::tagInfo(kTag,
                           "on={} fps={:.1f} infer_ms={:.1f} has_face={} msr=({},{:.2f}) mnp=({},{:.2f}) "
                           "filt_x={:.2f} filt_y={:.2f} gx={:.2f} gy={:.2f} yaw={:.1f} pitch={:.1f} "
                           "dma_free={}B sram_free={}B psram_free={}B",
                           enabled ? 1 : 0, snap.fps, snap.infer_ms, active_face ? 1 : 0,
                           static_cast<unsigned>(snap.last_msr_cnt), snap.last_msr_max,
                           static_cast<unsigned>(snap.last_mnp_cnt), snap.last_mnp_max, err_x, err_y, _cur_gx,
                           _cur_gy, yaw_deg, pitch_deg, dma_free, sram_free, psram_free);
        }
    };

    auto publish_ctrl = [&](float yaw_deg, float pitch_deg, uint8_t phase) {
        std::lock_guard<std::mutex> lock(_state_mutex);
        _ctrl.returned_neutral = _returned_neutral;
        _ctrl.track_phase      = phase;
        _ctrl.update_count     = _total_update_cnt;
        _ctrl.gaze_x           = _cur_gx;
        _ctrl.gaze_y           = _cur_gy;
        _ctrl.cmd_yaw          = _cmd_yaw;
        _ctrl.cmd_pitch        = _cmd_pitch;
        _ctrl.cur_yaw_deg      = yaw_deg;
        _ctrl.cur_pitch_deg    = pitch_deg;
        _ctrl.loop_50hz_hz     = _loop_50hz_hz;
    };

    // Handle transition back to disabled state cleanly once
    if (!enabled) {
        _had_active_face    = false;
        _has_target         = false;
        _target_vel_yaw     = 0.0f;
        _target_vel_pitch   = 0.0f;
        _last_target_cap_us = 0;
        _last_target_rx_us  = 0;
        _reset_world_filter = true;
        _neck_anchored      = false;
        _settle_streak      = 0;
        _last_vision_seq    = 0;
        if (_was_enabled) {
            _was_enabled            = false;
            _last_idle_pose_sync_us = 0;
            _vel_yaw                = 0.0f;
            _vel_pitch              = 0.0f;
            _cur_gx                 = 0.0f;
            _cur_gy                 = 0.0f;
            {
                std::lock_guard<std::mutex> lock(_state_mutex);
                _pose_head  = 0;
                _pose_count = 0;
            }
            syncIdleModifier(stackchan, false);
            stackchan.setStudioGazeTarget(0.0f, 0.0f, false);
            if (stackchan.hasMotion()) {
                auto& motion     = stackchan.motion();
                auto motion_lock = motion.scopedLock();
                motion.setAutoAngleSyncEnabled(true);
                motion.setAutoTorqueReleaseEnabled(true);
            }
        }
        float yaw_deg   = 0.0f;
        float pitch_deg = 0.0f;
        if (stackchan.hasMotion()) {
            auto& motion       = stackchan.motion();
            auto motion_lock   = motion.scopedLock();
            const bool sync_hw = (_last_idle_pose_sync_us == 0) || ((now_us - _last_idle_pose_sync_us) >= 500000LL);
            int cur_y          = 0;
            int cur_p          = 0;
            if (sync_hw) {
                _last_idle_pose_sync_us = now_us;
                cur_y                   = motion.getCurrentYawAngle();
                cur_p                   = motion.getCurrentPitchAngle();
            } else {
                cur_y = motion.yawServo().getAnimatedAngle();
                cur_p = motion.pitchServo().getAnimatedAngle();
            }
            _est_phys_yaw   = static_cast<float>(cur_y);
            _est_phys_pitch = static_cast<float>(cur_p);
            yaw_deg         = cur_y * 0.1f;
            pitch_deg       = cur_p * 0.1f;
        }
        emit_telemetry(false, 0.0f, 0.0f, yaw_deg, pitch_deg);
        publish_ctrl(yaw_deg, pitch_deg, 0);
        return;
    }

    // Active tracking setup
    syncIdleModifier(stackchan, true);

    if (!_was_enabled) {
        _was_enabled          = true;
        _need_pose_sync       = true;
        _returned_neutral     = false;
        _neutral_retry_count  = 0;
        _last_unlock_us       = 0;
        _off_neutral_since_us = 0;
        _last_home_cmd_us     = 0;
        _last_sent_yaw        = -99999;
        _last_sent_pitch      = -99999;
        _vel_yaw              = 0.0f;
        _vel_pitch            = 0.0f;
        _neck_anchored        = false;
        _settle_streak        = 0;
    }

    const float time_since_seen_s =
        (snap.last_seen_us > 0) ? static_cast<float>(now_us - snap.last_seen_us) * 1e-6f : 999.0f;
    const float time_since_enable_s =
        (snap.enabled_at_us > 0) ? static_cast<float>(now_us - snap.enabled_at_us) * 1e-6f : 999.0f;

    const bool is_synth         = _synthetic_active.load();
    const float fresh_timeout_s = is_synth ? kFreshFaceTimeoutS : kRealFreshFaceTimeoutS;
    const float coast_end_s     = is_synth ? kCoastEndS : kRealCoastEndS;
    const float calm_hold_end_s = is_synth ? kCalmHoldEndS : kRealCalmHoldEndS;
    const bool face_fresh       = (snap.last_seen_us > 0) && (time_since_seen_s <= fresh_timeout_s);
    const bool face_coast       = (snap.last_seen_us > 0) && (time_since_seen_s > fresh_timeout_s) &&
                                  (time_since_seen_s < coast_end_s);
    const bool face_hold        = (snap.last_seen_us > 0) && (time_since_seen_s >= coast_end_s) &&
                                  (time_since_seen_s <= calm_hold_end_s);
    const bool return_home = (snap.last_seen_us > 0 && time_since_seen_s > calm_hold_end_s) ||
                             (snap.last_seen_us == 0 && time_since_enable_s > kIdleWaitBeforeHomeS);

    // Axis signs: upright unmirrored GC0308 -> err_x < 0 (robot's left) needs -yaw (inv_x=false)
    // and screen +gazeX (viewer's right); err_y < 0 (above lens) needs +pitch (inv_y=true) and screen -gazeY.
    const float track_yaw_err   = inv_x ? -snap.filt_x : snap.filt_x;
    const float track_pitch_err = inv_y ? -snap.filt_y : snap.filt_y;

    if (face_fresh && !_had_active_face) {
        _had_active_face = true;
        mclog::tagInfo(kTag,
                       "FACE_ACQUIRED err=({:.2f},{:.2f}) infer_ms={:.1f} msr=({},{:.2f}) mnp=({},{:.2f})",
                       snap.filt_x, snap.filt_y, snap.infer_ms,
                       static_cast<unsigned>(snap.last_msr_cnt), snap.last_msr_max,
                       static_cast<unsigned>(snap.last_mnp_cnt), snap.last_mnp_max);
    } else if (!face_fresh && _had_active_face) {
        _had_active_face = false;
        mclog::tagInfo(kTag, "FACE_LOST since_ms={:.0f} msr=({},{:.2f}) mnp=({},{:.2f})",
                       time_since_seen_s * 1000.0f,
                       static_cast<unsigned>(snap.last_msr_cnt), snap.last_msr_max,
                       static_cast<unsigned>(snap.last_mnp_cnt), snap.last_mnp_max);
    }

    // 1. Neck servo pursuit (50 Hz continuous critically damped trajectory + physical pose observer)
    float cur_yaw_deg        = 0.0f;
    float cur_pitch_deg      = 0.0f;
    const bool pause_expired = static_cast<int32_t>(GetHAL().millis() - _pause_until_ms.load()) >= 0;
    bool motion_locked       = false;

    if (stackchan.hasMotion()) {
        auto& motion     = stackchan.motion();
        auto motion_lock = motion.scopedLock();
        motion.setAutoAngleSyncEnabled(false);
        motion.setAutoTorqueReleaseEnabled(false);

        motion_locked           = motion.isModifyLocked();
        const bool servo_locked = !allowServoWrite || motion_locked || !pause_expired;

        int cur_yaw_tenths   = motion.yawServo().getAnimatedAngle();
        int cur_pitch_tenths = motion.pitchServo().getAnimatedAngle();

        if (servo_locked) {
            cur_yaw_deg           = static_cast<float>(cur_yaw_tenths) * 0.1f;
            cur_pitch_deg         = static_cast<float>(cur_pitch_tenths) * 0.1f;
            _had_servo_lock       = true;
            _need_pose_sync       = true;
            _has_target           = false;
            _target_vel_yaw       = 0.0f;
            _target_vel_pitch     = 0.0f;
            _last_target_cap_us   = 0;
            _last_target_rx_us    = 0;
            _reset_world_filter   = true;
            _neck_anchored        = false;
            _settle_streak        = 0;
            _returned_neutral     = false;
            _neutral_retry_count  = 0;
            _off_neutral_since_us = 0;
            _vel_yaw              = 0.0f;
            _vel_pitch            = 0.0f;
            _cmd_yaw              = static_cast<float>(cur_yaw_tenths);
            _cmd_pitch            = static_cast<float>(cur_pitch_tenths);
            _est_phys_yaw         = _cmd_yaw;
            _est_phys_pitch       = _cmd_pitch;
            _prev_cap_yaw         = _cmd_yaw;
            _prev_cap_pitch       = _cmd_pitch;
            _last_sent_yaw        = cur_yaw_tenths;
            _last_sent_pitch      = cur_pitch_tenths;
        } else {
            const uint32_t yaw_rec = motion.yawServo().getLinkRecoveryCount();
            const uint32_t pit_rec = motion.pitchServo().getLinkRecoveryCount();
            const bool yaw_link_ok = motion.yawServo().isLinkHealthy();
            const bool pit_link_ok = motion.pitchServo().isLinkHealthy();
            if (yaw_rec != _last_yaw_recovery_cnt || pit_rec != _last_pitch_recovery_cnt) {
                _last_yaw_recovery_cnt   = yaw_rec;
                _last_pitch_recovery_cnt = pit_rec;
                _need_pose_sync          = true;
            }

            if (_need_pose_sync || _had_servo_lock) {
                cur_yaw_tenths   = motion.yawServo().getCurrentAngle();
                cur_pitch_tenths = motion.pitchServo().getCurrentAngle();
                motion.yawServo().syncAnimatedAngle(cur_yaw_tenths);
                motion.pitchServo().syncAnimatedAngle(cur_pitch_tenths);
                if (_had_servo_lock) {
                    _last_unlock_us      = now_us;
                    _returned_neutral    = false;
                    _neutral_retry_count = 0;
                }
                _cmd_yaw              = static_cast<float>(cur_yaw_tenths);
                _cmd_pitch            = static_cast<float>(cur_pitch_tenths);
                _est_phys_yaw         = _cmd_yaw;
                _est_phys_pitch       = _cmd_pitch;
                _prev_cap_yaw         = _cmd_yaw;
                _prev_cap_pitch       = _cmd_pitch;
                _target_yaw           = _cmd_yaw;
                _target_pitch         = _cmd_pitch;
                _target_vel_yaw       = 0.0f;
                _target_vel_pitch     = 0.0f;
                _last_target_cap_us   = 0;
                _last_target_rx_us    = 0;
                _reset_world_filter   = true;
                _neck_anchored        = false;
                _settle_streak        = 0;
                _has_target           = false;
                _last_sent_yaw        = cur_yaw_tenths;
                _last_sent_pitch      = cur_pitch_tenths;
                _last_yaw_recovery_cnt   = yaw_rec;
                _last_pitch_recovery_cnt = pit_rec;
                _need_pose_sync       = false;
                _had_servo_lock       = false;
                _off_neutral_since_us = 0;
                {
                    std::lock_guard<std::mutex> lock(_state_mutex);
                    _pose_head  = 0;
                    _pose_count = 0;
                }
            } else {
                const float cmd_for_obs_yaw =
                    _returned_neutral ? static_cast<float>(cur_yaw_tenths) : _cmd_yaw;
                const float cmd_for_obs_pit =
                    _returned_neutral ? static_cast<float>(cur_pitch_tenths) : _cmd_pitch;
                _est_phys_yaw   = stepPhysicalServoModel(cmd_for_obs_yaw, _est_phys_yaw, dt, kServoPhysTauYawS,
                                                         kServoPhysMaxRateTenths);
                _est_phys_pitch = stepPhysicalServoModel(cmd_for_obs_pit, _est_phys_pitch, dt, kServoPhysTauPitchS,
                                                         kServoPhysMaxRateTenths);
            }
            recordPoseSample(now_us, _est_phys_yaw, _est_phys_pitch);
            cur_yaw_deg   = static_cast<float>(cur_yaw_tenths) * 0.1f;
            cur_pitch_deg = static_cast<float>(cur_pitch_tenths) * 0.1f;

            const bool off_neutral =
                (std::fabsf(cur_yaw_deg - kNeutralYaw * 0.1f) > kOffNeutralThresholdDeg) ||
                (std::fabsf(cur_pitch_deg - kNeutralPitch * 0.1f) > kOffNeutralThresholdDeg);
            const bool home_settled =
                (_last_home_cmd_us == 0) || ((now_us - _last_home_cmd_us) > 1500000LL);
            const bool unlock_settled =
                (_last_unlock_us == 0) ||
                ((now_us - _last_unlock_us) >= static_cast<int64_t>(kIdleWaitBeforeHomeS * 1e6f));

            if (face_fresh || face_coast) {
                _off_neutral_since_us = 0;
                _neutral_retry_count  = 0;
            } else if (face_hold) {
                _off_neutral_since_us = 0;
            } else if (!off_neutral) {
                _off_neutral_since_us = 0;
                _neutral_retry_count  = 0;
            } else if (_returned_neutral && off_neutral && home_settled &&
                       _neutral_retry_count < kMaxNeutralRetries) {
                if (_off_neutral_since_us == 0) {
                    _off_neutral_since_us = now_us;
                } else if ((now_us - _off_neutral_since_us) >=
                           static_cast<int64_t>(kIdleWaitBeforeHomeS * 1e6f)) {
                    _neutral_retry_count++;
                    _returned_neutral     = false;
                    _cmd_yaw              = static_cast<float>(cur_yaw_tenths);
                    _cmd_pitch            = static_cast<float>(cur_pitch_tenths);
                    _est_phys_yaw         = _cmd_yaw;
                    _est_phys_pitch       = _cmd_pitch;
                    _vel_yaw              = 0.0f;
                    _vel_pitch            = 0.0f;
                    _off_neutral_since_us = 0;
                }
            }

            if (face_fresh) {
                if (_returned_neutral) {
                    _cmd_yaw            = static_cast<float>(cur_yaw_tenths);
                    _cmd_pitch          = static_cast<float>(cur_pitch_tenths);
                    _est_phys_yaw       = _cmd_yaw;
                    _est_phys_pitch     = _cmd_pitch;
                    _last_sent_yaw      = cur_yaw_tenths;
                    _last_sent_pitch    = cur_pitch_tenths;
                    _has_target         = false;
                    _target_vel_yaw     = 0.0f;
                    _target_vel_pitch   = 0.0f;
                    _last_target_cap_us = 0;
                    _last_target_rx_us  = 0;
                    _reset_world_filter = true;
                    _neck_anchored      = false;
                    _settle_streak      = 0;
                    _returned_neutral   = false;
                }

                if (is_synth) {
                    _neck_anchored             = false;
                    _settle_streak             = 0;
                    const float err_yaw_tenths = softDeadzone(track_yaw_err, kServoDeadzoneNorm) * (kCamFovXDeg * 10.0f);
                    const float err_pit_tenths = softDeadzone(track_pitch_err, kServoDeadzoneNorm) * (kCamFovYDeg * 10.0f);
                    _target_yaw                = clampf(_cmd_yaw + err_yaw_tenths, kYawMin, kYawMax);
                    _target_pitch              = clampf(_cmd_pitch + err_pit_tenths, kPitchMin, kPitchMax);
                    _target_vel_yaw            = 0.0f;
                    _target_vel_pitch          = 0.0f;
                    _has_target                = true;
                    _last_vision_seq           = snap.vision_seq;
                } else {
                    const float raw_yaw_err = inv_x ? -snap.raw_x : snap.raw_x;
                    const float raw_pit_err = inv_y ? -snap.raw_y : snap.raw_y;
                    const float box_scale   = snap.has_kps ? 1.0f : 1.35f;
                    const bool outside_comfort_box =
                        (std::fabsf(track_yaw_err) > kBreakoutNormX * box_scale) ||
                        (std::fabsf(track_pitch_err) > kBreakoutNormY * box_scale) ||
                        (snap.has_face && snap.has_kps &&
                         ((std::fabsf(raw_yaw_err) > kFastBreakoutRawNorm) ||
                          (std::fabsf(raw_pit_err) > kFastBreakoutRawNorm)));

                    const bool inside_settle_box =
                        (std::fabsf(track_yaw_err) <= kSettleNormX) && (std::fabsf(track_pitch_err) <= kSettleNormY);

                    if (_neck_anchored) {
                        if (outside_comfort_box) {
                            _neck_anchored      = false;
                            _settle_streak      = 0;
                            _has_target         = false;
                            _reset_world_filter = true;
                            _target_vel_yaw     = 0.0f;
                            _target_vel_pitch   = 0.0f;
                        } else {
                            _target_yaw       = _cmd_yaw;
                            _target_pitch     = _cmd_pitch;
                            _target_vel_yaw   = 0.0f;
                            _target_vel_pitch = 0.0f;
                            _vel_yaw          = 0.0f;
                            _vel_pitch        = 0.0f;
                            _has_target       = true;
                            _last_vision_seq  = snap.vision_seq;
                        }
                    } else if (!_has_target && inside_settle_box &&
                               std::fabsf(_vel_yaw) < 35.0f && std::fabsf(_vel_pitch) < 30.0f) {
                        // Face acquired/re-acquired already inside settle box -> anchor quietly (eyes track, neck stays still)
                        _neck_anchored    = true;
                        _settle_streak    = kSettleHoldTicks;
                        _target_yaw       = _cmd_yaw;
                        _target_pitch     = _cmd_pitch;
                        _target_vel_yaw   = 0.0f;
                        _target_vel_pitch = 0.0f;
                        _vel_yaw          = 0.0f;
                        _vel_pitch        = 0.0f;
                        _has_target       = true;
                        _last_vision_seq  = snap.vision_seq;
                    }

                    if (!_neck_anchored && (!_has_target || (snap.vision_seq != _last_vision_seq))) {
                        float cap_yaw = _est_phys_yaw;
                        float cap_pit = _est_phys_pitch;
                        if (snap.capture_us > 0) {
                            lookupPoseAt(snap.capture_us, cap_yaw, cap_pit, cap_yaw, cap_pit);
                        }
                        const float meas_yaw_err = snap.has_kps ? raw_yaw_err : track_yaw_err;
                        const float meas_pit_err = snap.has_kps ? raw_pit_err : track_pitch_err;
                        const float vis_dt =
                            (_last_target_cap_us > 0 && snap.capture_us > _last_target_cap_us)
                                ? clampf(static_cast<float>(snap.capture_us - _last_target_cap_us) * 1e-6f, 0.02f, 0.35f)
                                : 0.08f;

                        const bool do_reset    = (_reset_world_filter || !_has_target);
                        const float prev_c_yaw = do_reset ? cap_yaw : _prev_cap_yaw;
                        const float prev_c_pit = do_reset ? cap_pit : _prev_cap_pitch;

                        stepWorldTargetAxis(cap_yaw, prev_c_yaw, meas_yaw_err, kCamFovXDeg * 10.0f, kYawMin, kYawMax,
                                            vis_dt, snap.has_kps, _vel_yaw, kServoDeadzoneNorm, do_reset, 950.0f,
                                            35.0f, world_yaw_filter, _target_yaw, _target_vel_yaw);
                        stepWorldTargetAxis(cap_pit, prev_c_pit, meas_pit_err, kCamFovYDeg * 10.0f, kPitchMin,
                                            kPitchMax, vis_dt, snap.has_kps, _vel_pitch, kServoDeadzoneNorm, do_reset,
                                            700.0f, 30.0f, world_pitch_filter, _target_pitch, _target_vel_pitch);
                        if (snap.has_face && std::fabsf(meas_yaw_err) > 0.08f && (meas_yaw_err * _vel_yaw) < 0.0f &&
                            std::fabsf(_vel_yaw) > 150.0f) {
                            _vel_yaw *= 0.25f;
                        }
                        if (snap.has_face && std::fabsf(meas_pit_err) > 0.08f && (meas_pit_err * _vel_pitch) < 0.0f &&
                            std::fabsf(_vel_pitch) > 150.0f) {
                            _vel_pitch *= 0.25f;
                        }

                        _prev_cap_yaw       = cap_yaw;
                        _prev_cap_pitch     = cap_pit;
                        _reset_world_filter = false;
                        _has_target         = true;
                        _last_target_cap_us = snap.capture_us;
                        _last_target_rx_us  = now_us;
                        _last_vision_seq    = snap.vision_seq;
                    }
                }

                if (!_neck_anchored) {
                    float eff_yaw = _target_yaw;
                    float eff_pit = _target_pitch;
                    if (!is_synth) {
                        if (snap.has_face && _last_target_rx_us > 0) {
                            const float age_s =
                                clampf(static_cast<float>(now_us - _last_target_rx_us) * 1e-6f, 0.0f, 0.10f);
                            eff_yaw = clampf(_target_yaw + _target_vel_yaw * age_s * 0.70f, kYawMin, kYawMax);
                            eff_pit = clampf(_target_pitch + _target_vel_pitch * age_s * 0.70f, kPitchMin, kPitchMax);
                        } else if (!snap.has_face) {
                            const float vel_decay = std::expf(-dt / 0.06f);
                            _target_vel_yaw *= vel_decay;
                            _target_vel_pitch *= vel_decay;
                        }
                    }

                    stepPursuitAxis(eff_yaw, _cmd_yaw, _vel_yaw, kOmegaYaw, kPursuitDamping, kMaxYawAccel, kMaxYawRate,
                                    kYawMin, kYawMax, static_cast<float>(cur_yaw_tenths), dt);
                    stepPursuitAxis(eff_pit, _cmd_pitch, _vel_pitch, kOmegaPitch, kPursuitDamping, kMaxPitchAccel,
                                    kMaxPitchRate, kPitchMin, kPitchMax, static_cast<float>(cur_pitch_tenths), dt);

                    if (!is_synth) {
                        const float raw_yaw_err = inv_x ? -snap.raw_x : snap.raw_x;
                        const float raw_pit_err = inv_y ? -snap.raw_y : snap.raw_y;
                        const bool in_settle_box =
                            snap.has_face &&
                            (std::fabsf(track_yaw_err) <= kSettleNormX) &&
                            (std::fabsf(track_pitch_err) <= kSettleNormY) &&
                            (std::fabsf(raw_yaw_err) <= kSettleNormX * 1.35f) &&
                            (std::fabsf(raw_pit_err) <= kSettleNormY * 1.35f);
                        const bool servo_settled =
                            (std::fabsf(_vel_yaw) < 45.0f) && (std::fabsf(_vel_pitch) < 40.0f) &&
                            (std::fabsf(_target_yaw - _cmd_yaw) < 12.0f) &&
                            (std::fabsf(_target_pitch - _cmd_pitch) < 12.0f);
                        if (in_settle_box && servo_settled) {
                            if (_settle_streak < 255) {
                                _settle_streak++;
                            }
                            if (_settle_streak >= kSettleHoldTicks) {
                                _neck_anchored    = true;
                                _target_yaw       = _cmd_yaw;
                                _target_pitch     = _cmd_pitch;
                                _target_vel_yaw   = 0.0f;
                                _target_vel_pitch = 0.0f;
                                _vel_yaw          = 0.0f;
                                _vel_pitch        = 0.0f;
                            }
                        } else {
                            _settle_streak = 0;
                        }
                    }
                }

                if (!is_synth && (!yaw_link_ok || !pit_link_ok)) {
                    if (!yaw_link_ok) {
                        _vel_yaw        = 0.0f;
                        _target_yaw     = _cmd_yaw;
                        _target_vel_yaw = 0.0f;
                    }
                    if (!pit_link_ok) {
                        _vel_pitch        = 0.0f;
                        _target_pitch     = _cmd_pitch;
                        _target_vel_pitch = 0.0f;
                    }
                }

                const int out_yaw   = quantizeTenthsWithHysteresis(_cmd_yaw, _vel_yaw, _last_sent_yaw);
                const int out_pitch = quantizeTenthsWithHysteresis(_cmd_pitch, _vel_pitch, _last_sent_pitch);
                if (out_yaw != _last_sent_yaw || out_pitch != _last_sent_pitch) {
                    motion.streamAnglesTenths(out_yaw, out_pitch);
                    _last_sent_yaw   = out_yaw;
                    _last_sent_pitch = out_pitch;
                }
            } else if (face_coast) {
                // Coast residual velocity cleanly to rest without snapping
                _has_target             = false;
                _target_vel_yaw         = 0.0f;
                _target_vel_pitch       = 0.0f;
                _last_target_cap_us     = 0;
                _last_target_rx_us      = 0;
                _reset_world_filter     = true;
                const float coast_tau   = is_synth ? 0.24f : 0.09f;
                const float coast_decay = std::expf(-dt / coast_tau);
                _vel_yaw *= coast_decay;
                _vel_pitch *= coast_decay;
                _cmd_yaw   = clampf(_cmd_yaw + _vel_yaw * dt, kYawMin, kYawMax);
                _cmd_pitch = clampf(_cmd_pitch + _vel_pitch * dt, kPitchMin, kPitchMax);

                const int out_yaw   = quantizeTenthsWithHysteresis(_cmd_yaw, _vel_yaw, _last_sent_yaw);
                const int out_pitch = quantizeTenthsWithHysteresis(_cmd_pitch, _vel_pitch, _last_sent_pitch);
                if (out_yaw != _last_sent_yaw || out_pitch != _last_sent_pitch) {
                    motion.streamAnglesTenths(out_yaw, out_pitch);
                    _last_sent_yaw   = out_yaw;
                    _last_sent_pitch = out_pitch;
                }
            } else if (face_hold) {
                _has_target         = false;
                _target_vel_yaw     = 0.0f;
                _target_vel_pitch   = 0.0f;
                _last_target_cap_us = 0;
                _last_target_rx_us  = 0;
                _reset_world_filter = true;
                _vel_yaw            = 0.0f;
                _vel_pitch          = 0.0f;
            } else if (return_home && unlock_settled && !_returned_neutral) {
                _has_target         = false;
                _target_vel_yaw     = 0.0f;
                _target_vel_pitch   = 0.0f;
                _last_target_cap_us = 0;
                _last_target_rx_us  = 0;
                _reset_world_filter = true;
                _neck_anchored      = false;
                _settle_streak      = 0;
                if (is_synth) {
                    _vel_yaw            = 0.0f;
                    _vel_pitch          = 0.0f;
                    _cmd_yaw            = kNeutralYaw;
                    _cmd_pitch          = kNeutralPitch;
                    _last_sent_yaw      = static_cast<int>(kNeutralYaw);
                    _last_sent_pitch    = static_cast<int>(kNeutralPitch);
                    _returned_neutral   = true;
                    _last_home_cmd_us   = now_us;
                    mclog::tagInfo(kTag, "RETURN_NEUTRAL yaw={:.1f} pitch={:.1f}", cur_yaw_deg, cur_pitch_deg);
                    motion.yawServo().moveWithSpringParams(_last_sent_yaw, kNeutralStiffness, kNeutralDamping);
                    motion.pitchServo().moveWithSpringParams(_last_sent_pitch, kNeutralStiffness, kNeutralDamping);
                } else {
                    const bool yaw_done = stepSearchReturnAxis(kNeutralYaw, _cmd_yaw, _vel_yaw, kSearchReturnMaxRateYaw,
                                                               kSearchReturnMaxAccel, kYawMin, kYawMax, dt);
                    const bool pitch_done =
                        stepSearchReturnAxis(kNeutralPitch, _cmd_pitch, _vel_pitch, kSearchReturnMaxRatePitch,
                                             kSearchReturnMaxAccel, kPitchMin, kPitchMax, dt);
                    if (yaw_done && pitch_done) {
                        _cmd_yaw                = kNeutralYaw;
                        _cmd_pitch              = kNeutralPitch;
                        _vel_yaw                = 0.0f;
                        _vel_pitch              = 0.0f;
                        const int neutral_yaw   = static_cast<int>(std::lround(kNeutralYaw));
                        const int neutral_pitch = static_cast<int>(std::lround(kNeutralPitch));
                        motion.streamAnglesTenths(neutral_yaw, neutral_pitch);
                        _last_sent_yaw    = neutral_yaw;
                        _last_sent_pitch  = neutral_pitch;
                        _returned_neutral = true;
                        _last_home_cmd_us = now_us;
                        mclog::tagInfo(kTag, "RETURN_NEUTRAL yaw={:.1f} pitch={:.1f}", cur_yaw_deg, cur_pitch_deg);
                    } else {
                        const int out_yaw   = quantizeTenthsWithHysteresis(_cmd_yaw, _vel_yaw, _last_sent_yaw);
                        const int out_pitch = quantizeTenthsWithHysteresis(_cmd_pitch, _vel_pitch, _last_sent_pitch);
                        if (out_yaw != _last_sent_yaw || out_pitch != _last_sent_pitch) {
                            motion.streamAnglesTenths(out_yaw, out_pitch);
                            _last_sent_yaw   = out_yaw;
                            _last_sent_pitch = out_pitch;
                        }
                    }
                }
            }
        }
    }

    // 2. Sub-20 ms ocular lead + 50 Hz VOR eye-neck compensation
    {
        bool eye_active = false;
        if (face_fresh) {
            float src_err_x = track_yaw_err;
            float src_err_y = track_pitch_err;
            if (!is_synth && _has_target && !_neck_anchored) {
                const float vor_err_x = clampf((_target_yaw - _est_phys_yaw) / (kCamFovXDeg * 10.0f), -0.5f, 0.5f);
                const float vor_err_y = clampf((_target_pitch - _est_phys_pitch) / (kCamFovYDeg * 10.0f), -0.5f, 0.5f);
                src_err_x             = 0.70f * vor_err_x + 0.30f * track_yaw_err;
                src_err_y             = 0.70f * vor_err_y + 0.30f * track_pitch_err;
            }
            const float eye_err_x   = is_synth ? src_err_x : softDeadzone(src_err_x, 0.012f);
            const float eye_err_y   = is_synth ? src_err_y : softDeadzone(src_err_y, 0.012f);
            const float ocular_gain = is_synth ? 3.6f : 4.6f;
            const float target_gx   = clampf(-eye_err_x * ocular_gain, -1.0f, 1.0f);
            const float target_gy   = clampf(-eye_err_y * ocular_gain, -1.0f, 1.0f);
            const float eye_alpha   = 1.0f - std::expf(-dt / 0.03f);
            _cur_gx += (target_gx - _cur_gx) * eye_alpha;
            _cur_gy += (target_gy - _cur_gy) * eye_alpha;
            eye_active = true;
        } else {
            const float relax_alpha = 1.0f - std::expf(-dt / 0.22f);
            _cur_gx += (0.0f - _cur_gx) * relax_alpha;
            _cur_gy += (0.0f - _cur_gy) * relax_alpha;
            eye_active = (std::fabsf(_cur_gx) > 0.02f || std::fabsf(_cur_gy) > 0.02f);
        }
        stackchan.setStudioGazeTarget(_cur_gx, _cur_gy, eye_active);
    }

    const float yaw_deg_out   = stackchan.hasMotion() ? cur_yaw_deg : 0.0f;
    const float pitch_deg_out = stackchan.hasMotion() ? cur_pitch_deg : 0.0f;
    uint8_t phase             = 1;  // SEARCHING
    if (!allowServoWrite || !pause_expired || motion_locked) {
        phase = 5;                  // PAUSED
    } else if (face_fresh) {
        phase = 2;                  // LOCKED
    } else if (face_coast) {
        phase = 3;                  // COAST
    } else if (face_hold) {
        phase = 4;                  // HOLD
    }
    emit_telemetry(face_fresh, face_fresh ? snap.filt_x : 0.0f, face_fresh ? snap.filt_y : 0.0f, yaw_deg_out,
                   pitch_deg_out);
    publish_ctrl(yaw_deg_out, pitch_deg_out, phase);
}

}  // namespace stackchan::tracking
