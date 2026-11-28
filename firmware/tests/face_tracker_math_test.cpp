#include "stackchan/tracking/face_tracker_math.h"

#include <cassert>
#include <cmath>
#include <cstdio>

namespace {

using namespace stackchan::tracking;

bool nearf(float a, float b, float eps = 1e-3f)
{
    return std::fabs(a - b) <= eps;
}

void test_luma_lut_and_hysteresis()
{
    LumaLiftLevel state = LumaLiftLevel::Identity;

    // Bright scene -> identity LUT
    const uint8_t* lutBright = selectAdaptiveLumaLut(155.0f, 32.0f, state);
    assert(state == LumaLiftLevel::Identity);
    assert(lutBright == detail::kIdentityLumaLut.data());
    for (int i = 0; i < 256; ++i) {
        assert(lutBright[i] == static_cast<uint8_t>(i));
    }

    // Dark scene -> strong LUT, monotonic, matches powf curve within 1 LSB
    const uint8_t* lutStrong = selectAdaptiveLumaLut(78.0f, 36.0f, state);
    assert(state == LumaLiftLevel::Strong);
    assert(lutStrong == detail::kStrongLumaLut.data());
    assert(lutStrong[0] == 0);
    assert(lutStrong[255] == 255);
    assert(lutStrong[32] > 60);
    for (int i = 0; i < 255; ++i) {
        assert(lutStrong[i] <= lutStrong[i + 1]);
    }
    for (int i = 0; i < 256; ++i) {
        const float norm = static_cast<float>(i) / 255.0f;
        const float expected = std::min(norm * 255.0f * 2.4f + 8.0f, std::powf(norm, 0.68f) * 255.0f);
        const int clamped = static_cast<int>(std::lround(std::min(255.0f, std::max(0.0f, expected))));
        assert(std::abs(static_cast<int>(lutStrong[i]) - clamped) <= 1);
    }

    // Schmitt hysteresis: oscillating near enter/exit thresholds must not flicker
    const uint8_t* prev = lutStrong;
    for (int i = 0; i < 10; ++i) {
        const float mean = (i % 2 == 0) ? 97.5f : 107.5f;
        const uint8_t* cur = selectAdaptiveLumaLut(mean, 42.0f, state);
        assert(state == LumaLiftLevel::Strong);
        assert(cur == prev);
    }

    // Exit Strong to Mild when well above exit threshold, then oscillate around 107.5 <-> 108.5
    const uint8_t* lutMild = selectAdaptiveLumaLut(109.0f, 42.0f, state);
    assert(state == LumaLiftLevel::Mild);
    assert(lutMild == detail::kMildLumaLut.data());
    assert(lutMild[32] > 32 && lutMild[32] < lutStrong[32]);
    for (int i = 0; i < 10; ++i) {
        const float mean = (i % 2 == 0) ? 107.5f : 108.5f;
        const uint8_t* cur = selectAdaptiveLumaLut(mean, 42.0f, state);
        assert(state == LumaLiftLevel::Mild);
        assert(cur == lutMild);
    }

    // Return to Identity once clearly bright
    const uint8_t* lutBack = selectAdaptiveLumaLut(130.0f, 35.0f, state);
    assert(state == LumaLiftLevel::Identity);
    assert(lutBack == detail::kIdentityLumaLut.data());
}

void test_face_anchor_and_jitter()
{
    constexpr int kW = 640;
    constexpr int kH = 480;
    // Upright centered 200x200 box: [220, 140, 420, 340]
    const int kps[10] = {
        280, 212, // left eye
        290, 294, // left mouth
        320, 244, // nose
        360, 212, // right eye
        350, 294, // right mouth
    };

    float kpX = 0.0f, kpY = 0.0f;
    float msrX = 0.0f, msrY = 0.0f;
    computeFaceAnchorNorm(220, 140, 420, 340, kW, kH, kps, true, kpX, kpY);
    computeFaceAnchorNorm(220, 140, 420, 340, kW, kH, nullptr, false, msrX, msrY);

    assert(nearf(kpX, 0.0f, 1e-4f));
    assert(nearf(msrX, 0.0f, 1e-4f));
    assert(std::fabs(kpY - msrY) < 0.01f);

    // Inject +/- 4px box jitter while keeping keypoints stable
    float jPosX = 0.0f, jPosY = 0.0f;
    float jNegX = 0.0f, jNegY = 0.0f;
    float msrPosX = 0.0f, msrPosY = 0.0f;
    float msrNegX = 0.0f, msrNegY = 0.0f;
    computeFaceAnchorNorm(224, 144, 424, 344, kW, kH, kps, true, jPosX, jPosY);
    computeFaceAnchorNorm(216, 136, 416, 336, kW, kH, kps, true, jNegX, jNegY);
    computeFaceAnchorNorm(224, 144, 424, 344, kW, kH, nullptr, false, msrPosX, msrPosY);
    computeFaceAnchorNorm(216, 136, 416, 336, kW, kH, nullptr, false, msrNegX, msrNegY);

    const float fusedSpanX = std::fabs(jPosX - jNegX);
    const float fusedSpanY = std::fabs(jPosY - jNegY);
    const float boxSpanX = std::fabs(msrPosX - msrNegX);
    const float boxSpanY = std::fabs(msrPosY - msrNegY);
    assert(fusedSpanX < boxSpanX * 0.5f);
    assert(fusedSpanY < boxSpanY * 0.5f);
}

void test_ego_compensation_and_servo_lag()
{
    // Verify ego-predicted continuity selection weight
    const float wTracked = computeFaceSelectionWeight(
        10000.0f, 0.80f, true, 0.04f, 0.01f, 0.05f, 0.00f, 9800.0f);
    const float wDistractor = computeFaceSelectionWeight(
        10000.0f, 0.85f, true, -0.35f, 0.20f, 0.05f, 0.00f, 9800.0f);
    assert(wTracked > wDistractor);

    // Simulate stationary target at +250 tenths (+25 deg) while head pans from 0 -> +25 deg
    constexpr float kTrueWorldTarget = 250.0f;
    constexpr float kFovTenths = 480.0f;
    constexpr float kServoDt = 0.02f; // 50 Hz
    constexpr float kVisDt = 0.04f;   // 25 Hz vision
    constexpr float kTauYaw = 0.052f;

    float cmdYaw = 0.0f;
    float estPhysYaw = 0.0f;
    float capPrevYaw = 0.0f;
    float targetYaw = 0.0f;
    float targetVel = 0.0f;
    OneEuroFilter worldFilter(1.2f, 0.015f, 1.0f);

    // Seed initial frame at 0 deg
    float peakTarget = 0.0f;
    for (int step = 0; step < 50; ++step) {
        // Every 2 servo steps (40ms = 25 Hz), run a vision update
        if (step % 2 == 0) {
            const float measErrNorm = (kTrueWorldTarget - estPhysYaw) / kFovTenths;
            stepWorldTargetAxis(
                estPhysYaw,
                capPrevYaw,
                measErrNorm,
                kFovTenths,
                -450.0f,
                450.0f,
                kVisDt,
                true,
                0.0f,
                0.02f,
                step == 0,
                900.0f,
                15.0f,
                worldFilter,
                targetYaw,
                targetVel);
            capPrevYaw = estPhysYaw;
            if (targetYaw > peakTarget) {
                peakTarget = targetYaw;
            }
        }
        // Simple fast pursuit controller driving cmdYaw toward targetYaw
        cmdYaw += (targetYaw - cmdYaw) * 0.45f;
        estPhysYaw = stepPhysicalServoModel(cmdYaw, estPhysYaw, kServoDt, kTauYaw, 2200.0f);
    }

    assert(peakTarget < kTrueWorldTarget + 10.0f);
    assert(std::fabs(targetYaw - kTrueWorldTarget) < 10.0f);
}

void test_quantize_hysteresis()
{
    // First command bypasses hysteresis
    assert(quantizeTenthsWithHysteresis(1.6f, 0.0f, -100000) == 2);

    // Near SCSCL half-step (~1.56 tenths), small low-speed oscillation stays latched
    int last = 2;
    assert(quantizeTenthsWithHysteresis(1.49f, 20.0f, last) == 2);
    assert(quantizeTenthsWithHysteresis(1.60f, 20.0f, last) == 2);
    assert(quantizeTenthsWithHysteresis(0.50f, 20.0f, last) == 2);

    // Large step at low speed updates immediately
    assert(quantizeTenthsWithHysteresis(15.0f, 20.0f, last) == 15);

    // High speed allows fine sub-step updates immediately
    assert(quantizeTenthsWithHysteresis(0.9f, 200.0f, last) == 1);
}

void test_edge_clipping_velocity_damping()
{
    auto runStep = [](float measErrNorm) {
        OneEuroFilter filter(1.2f, 0.015f, 1.0f);
        float targetPos = 0.0f;
        float targetVel = 0.0f;
        stepWorldTargetAxis(0.0f, 0.0f, 0.0f, 480.0f, -1200.0f, 1200.0f, 0.04f, true, 0.0f, 0.014f, true, 950.0f,
                            15.0f, filter, targetPos, targetVel);
        stepWorldTargetAxis(0.0f, 0.0f, measErrNorm, 480.0f, -1200.0f, 1200.0f, 0.04f, true, 0.0f, 0.014f, false,
                            950.0f, 15.0f, filter, targetPos, targetVel);
        return targetVel;
    };

    const float velMid  = runStep(0.20f);
    const float velEdge = runStep(0.44f);
    assert(velMid > 100.0f);
    assert(velEdge < velMid * 0.65f);
}

void test_reversal_snap()
{
    OneEuroFilter filter(1.2f, 0.015f, 1.0f);
    float targetPos = 0.0f;
    float targetVel = 0.0f;
    stepWorldTargetAxis(0.0f, 0.0f, 0.25f, 480.0f, -1200.0f, 1200.0f, 0.04f, true, 0.0f, 0.014f, true, 950.0f, 15.0f,
                        filter, targetPos, targetVel);
    stepWorldTargetAxis(100.0f, 0.0f, 0.25f, 480.0f, -1200.0f, 1200.0f, 0.04f, true, 400.0f, 0.014f, false, 950.0f,
                        15.0f, filter, targetPos, targetVel);
    // Sudden reversal: curVelTenths = +400.0f, measErrNorm = -0.25f (|measErrNorm| > 0.12f)
    const float prevTarget   = targetPos;
    constexpr float kCapPose = 200.0f;
    constexpr float kMeasErr = -0.25f;
    constexpr float kFov     = 480.0f;
    const float guardedWorld = kCapPose + kMeasErr * kFov;
    stepWorldTargetAxis(kCapPose, 100.0f, kMeasErr, kFov, -1200.0f, 1200.0f, 0.04f, true, 400.0f, 0.014f, false,
                        950.0f, 15.0f, filter, targetPos, targetVel);
    assert(targetPos < prevTarget - 40.0f);
    assert(targetPos >= guardedWorld - 1e-3f);
    assert(targetVel == 0.0f);
}

void test_outlier_jump_guard()
{
    OneEuroFilter filter(1.2f, 0.015f, 1.0f);
    float targetPos = 0.0f;
    float targetVel = 0.0f;
    stepWorldTargetAxis(0.0f, 0.0f, 0.0f, 480.0f, -1200.0f, 1200.0f, 0.04f, true, 0.0f, 0.014f, true, 950.0f, 15.0f,
                        filter, targetPos, targetVel);
    assert(nearf(targetPos, 0.0f, 1e-3f));

    // Inject +450 tenths 1-frame outlier spike (0.9375 * 480 = 450)
    stepWorldTargetAxis(0.0f, 0.0f, 0.9375f, 480.0f, -1200.0f, 1200.0f, 0.04f, true, 0.0f, 0.014f, false, 950.0f,
                        15.0f, filter, targetPos, targetVel);
    assert(targetPos <= 260.0f + 1e-3f);
}

void test_search_return_axis()
{
    float cmd = 650.0f;
    float vel = 0.0f;
    float peakAbsVel = 0.0f;
    float minCmd = cmd;
    bool reached = false;
    int reachedTick = -1;

    for (int tick = 1; tick <= 135; ++tick) {
        const bool done = stepSearchReturnAxis(0.0f, cmd, vel, 480.0f, 1200.0f, -1200.0f, 1200.0f, 0.02f);
        peakAbsVel = std::max(peakAbsVel, std::fabs(vel));
        minCmd = std::min(minCmd, cmd);
        if (done) {
            reached = true;
            reachedTick = tick;
            break;
        }
    }

    assert(peakAbsVel <= 480.1f);
    assert(reached);
    assert(reachedTick <= 135);
    assert(minCmd >= -5.0f);
}

} // namespace

int main()
{
    test_luma_lut_and_hysteresis();
    test_face_anchor_and_jitter();
    test_ego_compensation_and_servo_lag();
    test_quantize_hysteresis();
    test_edge_clipping_velocity_damping();
    test_reversal_snap();
    test_outlier_jump_guard();
    test_search_return_axis();
    std::printf("face_tracker_math_test PASSED\n");
    return 0;
}
