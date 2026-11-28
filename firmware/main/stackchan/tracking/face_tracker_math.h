/*
 * Copyright (c) 2026 Lawrence
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace stackchan::tracking {

inline float clampf(float v, float lo, float hi)
{
    return std::max(lo, std::min(hi, v));
}

inline uint8_t clipU8(int v)
{
    if (v <= 0) return 0;
    if (v >= 255) return 255;
    return static_cast<uint8_t>(v);
}

inline int16_t clampCoord(int v, int maxVal)
{
    return static_cast<int16_t>(std::max(0, std::min(maxVal, v)));
}

inline float softDeadzone(float err, float deadzone)
{
    if (std::fabs(err) <= deadzone) {
        return 0.0f;
    }
    return (err > 0.0f) ? (err - deadzone) : (err + deadzone);
}

class LowPassFilter {
public:
    void reset()
    {
        _initialized = false;
        _y           = 0.0f;
    }

    float filter(float x, float alpha)
    {
        if (!_initialized) {
            _initialized = true;
            _y           = x;
            return x;
        }
        _y = alpha * x + (1.0f - alpha) * _y;
        return _y;
    }

    float last() const
    {
        return _y;
    }

private:
    bool _initialized = false;
    float _y          = 0.0f;
};

class OneEuroFilter {
public:
    OneEuroFilter(float minCutoff, float beta, float dCutoff = 1.0f)
        : _min_cutoff(minCutoff), _beta(beta), _d_cutoff(dCutoff)
    {
    }

    void reset()
    {
        _first = true;
        _x_lpf.reset();
        _dx_lpf.reset();
    }

    float filter(float x, float dt)
    {
        if (!std::isfinite(x) || !std::isfinite(dt)) {
            return _first ? 0.0f : _x_lpf.last();
        }
        if (_first || dt <= 1e-4f) {
            _first = false;
            _dx_lpf.filter(0.0f, 1.0f);
            return _x_lpf.filter(x, 1.0f);
        }
        const float dx     = (x - _x_lpf.last()) / dt;
        const float edx    = _dx_lpf.filter(dx, alphaForCutoff(_d_cutoff, dt));
        const float cutoff = _min_cutoff + _beta * std::fabs(edx);
        return _x_lpf.filter(x, alphaForCutoff(cutoff, dt));
    }

private:
    static float alphaForCutoff(float cutoff, float dt)
    {
        const float tau = 1.0f / (2.0f * 3.14159265f * std::max(cutoff, 0.01f));
        return 1.0f / (1.0f + tau / dt);
    }

    float _min_cutoff;
    float _beta;
    float _d_cutoff;
    bool _first = true;
    LowPassFilter _x_lpf;
    LowPassFilter _dx_lpf;
};

enum class LumaLiftLevel : uint8_t {
    Identity = 0,
    Mild     = 1,
    Strong   = 2,
};

namespace detail {

constexpr double ceLn(double x)
{
    constexpr double kLn2 = 0.69314718055994530942;
    int k                 = 0;
    while (x < 0.5) {
        x *= 2.0;
        --k;
    }
    while (x > 1.0) {
        x *= 0.5;
        ++k;
    }
    const double t  = (x - 1.0) / (x + 1.0);
    const double t2 = t * t;
    double term     = t;
    double sum      = 0.0;
    for (int n = 1; n <= 19; n += 2) {
        sum += term / static_cast<double>(n);
        term *= t2;
    }
    return 2.0 * sum + static_cast<double>(k) * kLn2;
}

constexpr double ceExp(double x)
{
    constexpr double kLn2 = 0.69314718055994530942;
    int k                 = 0;
    while (x < -0.35) {
        x += kLn2;
        --k;
    }
    while (x > 0.35) {
        x -= kLn2;
        ++k;
    }
    double term = 1.0;
    double sum  = 1.0;
    for (int n = 1; n <= 14; ++n) {
        term *= x / static_cast<double>(n);
        sum += term;
    }
    while (k < 0) {
        sum *= 0.5;
        ++k;
    }
    while (k > 0) {
        sum *= 2.0;
        --k;
    }
    return sum;
}

constexpr std::array<uint8_t, 256> makeLumaLut(double gamma, double gainCap, double bias)
{
    std::array<uint8_t, 256> lut{};
    for (int i = 0; i < 256; ++i) {
        if (i == 0) {
            lut[0] = 0;
            continue;
        }
        if (gamma == 1.0) {
            lut[i] = static_cast<uint8_t>(i);
            continue;
        }
        const double norm   = static_cast<double>(i) / 255.0;
        const double lifted = 255.0 * ceExp(gamma * ceLn(norm));
        const double limit  = static_cast<double>(i) * gainCap + bias;
        double capped       = (lifted < limit) ? lifted : limit;
        if (capped < 0.0) capped = 0.0;
        if (capped > 255.0) capped = 255.0;
        lut[i] = static_cast<uint8_t>(capped + 0.5);
    }
    return lut;
}

inline constexpr std::array<uint8_t, 256> kIdentityLumaLut = makeLumaLut(1.0, 1.0, 0.0);
inline constexpr std::array<uint8_t, 256> kMildLumaLut     = makeLumaLut(0.82, 1.7, 4.0);
inline constexpr std::array<uint8_t, 256> kStrongLumaLut   = makeLumaLut(0.68, 2.4, 8.0);

}  // namespace detail

/**
 * @brief Select a precomputed Flash-resident luma lift LUT using Schmitt-trigger hysteresis
 *        to eliminate per-frame powf() overhead and threshold-boundary flicker.
 */
inline const uint8_t* selectAdaptiveLumaLut(float lumaMean, float lumaStd, LumaLiftLevel& state)
{
    if (!std::isfinite(lumaMean) || lumaMean <= 1.0f) {
        state = LumaLiftLevel::Identity;
        return detail::kIdentityLumaLut.data();
    }

    const bool enter_strong = (lumaMean < 98.0f) || (lumaStd >= 62.0f && lumaMean < 128.0f);
    const bool exit_strong  = (lumaMean > 108.0f) && (lumaStd < 54.0f || lumaMean > 138.0f);
    const bool enter_mild   = (lumaMean < 116.0f) || (lumaStd >= 56.0f && lumaMean < 142.0f);
    const bool exit_mild    = (lumaMean > 126.0f) && (lumaStd < 50.0f || lumaMean > 150.0f);

    switch (state) {
        case LumaLiftLevel::Strong:
            if (exit_strong) {
                state = exit_mild ? LumaLiftLevel::Identity : LumaLiftLevel::Mild;
            }
            break;
        case LumaLiftLevel::Mild:
            if (enter_strong) {
                state = LumaLiftLevel::Strong;
            } else if (exit_mild) {
                state = LumaLiftLevel::Identity;
            }
            break;
        case LumaLiftLevel::Identity:
        default:
            if (enter_strong) {
                state = LumaLiftLevel::Strong;
            } else if (enter_mild) {
                state = LumaLiftLevel::Mild;
            }
            break;
    }

    switch (state) {
        case LumaLiftLevel::Strong:
            return detail::kStrongLumaLut.data();
        case LumaLiftLevel::Mild:
            return detail::kMildLumaLut.data();
        case LumaLiftLevel::Identity:
        default:
            return detail::kIdentityLumaLut.data();
    }
}

/**
 * @brief Compute normalized gaze anchor [-0.5, 0.5] fusing MNP 5-landmark eye-bridge/nose
 *        geometry with the bounding box center, or vertically aligned box fallback for MSR.
 */
inline void computeFaceAnchorNorm(int boxX1, int boxY1, int boxX2, int boxY2, int fullW, int fullH,
                                  const int* keypoints, bool hasKeypoints, float& outNormX, float& outNormY)
{
    const float box_cx = 0.5f * static_cast<float>(boxX1 + boxX2);
    const float box_cy = 0.5f * static_cast<float>(boxY1 + boxY2);
    float anchor_x     = box_cx;
    float anchor_y     = box_cy;

    if (hasKeypoints && keypoints != nullptr) {
        // Espressif MNP keypoint order: [L_eye(0,1), L_mouth(2,3), nose(4,5), R_eye(6,7), R_mouth(8,9)]
        const float eye_cx = 0.5f * static_cast<float>(keypoints[0] + keypoints[6]);
        const float eye_cy = 0.5f * static_cast<float>(keypoints[1] + keypoints[7]);
        const float nose_x = static_cast<float>(keypoints[4]);
        const float nose_y = static_cast<float>(keypoints[5]);
        const float kp_cx  = 0.65f * eye_cx + 0.35f * nose_x;
        const float kp_cy  = 0.60f * eye_cy + 0.40f * nose_y;
        anchor_x           = 0.65f * kp_cx + 0.35f * box_cx;
        anchor_y           = 0.65f * kp_cy + 0.35f * box_cy;
    } else {
        const float box_h = static_cast<float>(std::max(0, boxY2 - boxY1));
        anchor_y          = box_cy - 0.034f * box_h;
    }

    outNormX = clampf(anchor_x / static_cast<float>(fullW) - 0.5f, -0.5f, 0.5f);
    outNormY = clampf(anchor_y / static_cast<float>(fullH) - 0.5f, -0.5f, 0.5f);
}

/**
 * @brief Score candidate faces using area, confidence, ego-motion-compensated proximity,
 *        and bounding-box area continuity.
 */
inline float computeFaceSelectionWeight(float area, float score, bool hasPrev, float normX, float normY,
                                        float predNormX, float predNormY, float prevArea)
{
    float weight = area * std::max(score, 0.1f);
    if (hasPrev) {
        const float dx        = normX - predNormX;
        const float dy        = normY - predNormY;
        const float dist2     = dx * dx + dy * dy;
        const float proximity = 1.0f + 2.0f * std::exp(-dist2 / 0.028f);
        weight *= proximity;
        if (prevArea > 1.0f && area > 1.0f) {
            const float log_ratio = std::log(area / prevArea);
            const float scale_sim = 1.0f + 0.30f * std::exp(-(log_ratio * log_ratio) / 0.25f);
            weight *= scale_sim;
        }
    }
    return weight;
}

/**
 * @brief First-order physical servo response observer accounting for bus interpolation
 *        and rotor inertia lag.
 */
inline float stepPhysicalServoModel(float cmdTenths, float estPhysTenths, float dt, float tauS,
                                    float maxPhysRateTenths = 2200.0f)
{
    if (!std::isfinite(cmdTenths)) {
        return estPhysTenths;
    }
    if (!std::isfinite(estPhysTenths) || dt <= 0.0f) {
        return cmdTenths;
    }
    const float safe_tau  = std::max(tauS, 1e-3f);
    const float alpha     = 1.0f - std::exp(-dt / safe_tau);
    const float raw_next  = estPhysTenths + (cmdTenths - estPhysTenths) * alpha;
    const float max_delta = std::max(0.0f, maxPhysRateTenths * dt);
    const float delta     = clampf(raw_next - estPhysTenths, -max_delta, max_delta);
    return estPhysTenths + delta;
}

/**
 * @brief Reconstruct world target angle without pre-subtracting deadzone and suppress
 *        ego-motion-induced spurious target velocity feedforward during brisk pans.
 */
inline void stepWorldTargetAxis(float capPose, float prevCapPose, float measErrNorm, float fovTenths, float minPos,
                                float maxPos, float visDt, bool hasKps, float curVelTenths, float deadzoneNorm,
                                bool resetFilter, float maxTargetVel, float minTargetVel,
                                OneEuroFilter& worldFilter, float& targetPos, float& targetVel)
{
    const float raw_world     = clampf(capPose + measErrNorm * fovTenths, minPos, maxPos);
    const float prev_target   = targetPos;
    const float guarded_world = resetFilter
                                    ? raw_world
                                    : clampf(clampf(raw_world, prev_target - 260.0f, prev_target + 260.0f), minPos, maxPos);
    const bool reversal = !resetFilter && (std::fabs(measErrNorm) > 0.12f) &&
                          ((measErrNorm * curVelTenths) < 0.0f) && (std::fabs(curVelTenths) > 150.0f);
    if (resetFilter) {
        worldFilter.reset();
        targetPos = worldFilter.filter(raw_world, visDt);
        targetVel = 0.0f;
        return;
    }
    if (reversal) {
        const float new_target = worldFilter.filter(guarded_world, visDt);
        targetPos = 0.55f * new_target + 0.45f * guarded_world;
        targetVel = 0.0f;
        return;
    }

    const float new_target  = worldFilter.filter(guarded_world, visDt);
    targetPos =
        (std::fabs(measErrNorm) <= deadzoneNorm && std::fabs(curVelTenths) < 80.0f) ? prev_target : new_target;

    if (!hasKps) {
        targetVel = 0.0f;
        return;
    }

    const float safe_dt   = std::max(visDt, 0.02f);
    const float inst_vel  = clampf((targetPos - prev_target) / safe_dt, -maxTargetVel, maxTargetVel);
    const float ego_rate  = std::fabs(capPose - prevCapPose) / safe_dt;
    const float ego_ratio = ego_rate / 260.0f;
    const float ego_trust = 1.0f / (1.0f + ego_ratio * ego_ratio);

    if (std::fabs(measErrNorm) <= deadzoneNorm) {
        targetVel *= 0.3f;
    } else {
        targetVel = (0.45f * targetVel + 0.55f * inst_vel) * ego_trust;
        if (std::fabs(measErrNorm) > 0.28f) {
            const float edge_excess = clampf((std::fabs(measErrNorm) - 0.28f) / 0.18f, 0.0f, 1.0f);
            const float edge_trust  = 1.0f - 0.85f * edge_excess;
            targetVel *= edge_trust;
        }
    }
    if (std::fabs(targetVel) < minTargetVel) {
        targetVel = 0.0f;
    }
}

/**
 * @brief Smooth acceleration- and rate-limited 50 Hz scan-back toward neutral pose
 *        to avoid motion blur and enable seamless re-acquisition mid-return.
 */
inline bool stepSearchReturnAxis(float targetTenths, float& cmdTenths, float& velTenths, float maxRateTenths,
                                 float maxAccelTenths, float minPos, float maxPos, float dt)
{
    const float err     = targetTenths - cmdTenths;
    const float des_vel = clampf(err * 2.4f, -maxRateTenths, maxRateTenths);
    const float max_dv  = std::max(0.0f, maxAccelTenths * dt);
    velTenths += clampf(des_vel - velTenths, -max_dv, max_dv);
    cmdTenths = clampf(cmdTenths + velTenths * dt, minPos, maxPos);
    return (std::fabs(targetTenths - cmdTenths) <= 15.0f) && (std::fabs(velTenths) <= 20.0f);
}

/**
 * @brief Quantize 0.1-deg command with step-size hysteresis at low speed to prevent
 *        +/-1 SCSCL raw step (0.3125 deg) boundary chatter.
 */
inline int quantizeTenthsWithHysteresis(float cmdTenths, float velTenthsPerS, int lastSentTenths)
{
    const int rounded = static_cast<int>(std::lround(cmdTenths));
    if (lastSentTenths < -50000) {
        return rounded;
    }
    if (std::fabs(velTenthsPerS) < 55.0f && std::fabs(cmdTenths - static_cast<float>(lastSentTenths)) < 1.8f) {
        return lastSentTenths;
    }
    return rounded;
}

}  // namespace stackchan::tracking
