/*
 * Copyright (c) 2026 Lawrence
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once
#include "../../avatar/avatar.h"
#include "../../avatar/elements/feature.h"
#include "../../avatar/elements/speech_bubble.h"
#include <lvgl.h>
#include <smooth_lvgl.hpp>
#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

namespace stackchan::avatar {

struct StudioWorkMem;

struct StudioRenderTarget {
    uint16_t* buf       = nullptr;
    int y0              = 0;
    int y1              = 0;
    StudioWorkMem* work = nullptr;
};

struct StudioRenderProfile {
    uint32_t bg_us      = 0;
    uint32_t cheek_us   = 0;
    uint32_t eye_us     = 0;
    uint32_t mouth_us   = 0;
    uint32_t overlay_us = 0;
    uint32_t memcpy_us  = 0;
    uint32_t wait_us    = 0;
    int32_t mcp_err     = 0;
    uint8_t dma_used    = 0;
};

enum class StudioStyle : uint8_t {
    Classic = 0,
    Cyber   = 1,
    Mochi   = 2,
};

struct StudioRgb {
    uint8_t r = 0;
    uint8_t g = 0;
    uint8_t b = 0;
};

struct StudioConfig {
    StudioStyle style          = StudioStyle::Mochi;
    Emotion emotion            = Emotion::Neutral;
    float eyeScale             = 1.0f;
    float eyeSpacing           = 56.0f;
    float cornerRadius         = 20.0f;
    StudioRgb accentColor      = {255, 248, 236};
    bool hasCustomAccent       = false;
    StudioRgb bgColor          = {0, 0, 0};
    bool hasCustomBg           = false;
    float glowIntensity        = 0.0f;
    bool hasCustomCornerRadius = false;
    bool hasCustomGlow         = false;
    bool autoBlink             = true;
    bool microSaccade        = true;
    bool breathing           = true;
    bool autoHeadFollow      = true;
    bool showOverlayMarks    = true;
    int8_t eyeStyleOverride  = -1;  // -1: auto, 0..7 explicit override
    int8_t mouthStyleOverride = -1; // -1: auto, 0..5 explicit override
    int8_t blushStyleOverride = -1; // -1: auto, 0: none, 1: oval, 2: slashes
    int8_t badgeOverride     = -1;  // -1: auto, 0..7 explicit override
    float eyeYOffset         = 0.0f;
    float mouthYOffset       = 0.0f;
    float mouthScale         = 1.0f;
};

class StudioAvatar : public Avatar {
public:
    static constexpr int kWidth  = 320;
    static constexpr int kHeight = 240;

    StudioAvatar() = default;
    ~StudioAvatar() override;

    bool isStudioAvatar() const override
    {
        return true;
    }

    void init(lv_obj_t* parent, const lv_font_t* font = &lv_font_montserrat_16);
    uitk::lvgl_cpp::Container* getPanel() const;

    void update() override;
    void stepAndRenderForDiag(float totalSec, float stepDt = 0.02f, bool resetExternalMouth = false);
    void setEmotion(const Emotion& emotion) override;
    void setEmotion(const Emotion& emotion, bool showHudBanner);

    void setStyle(StudioStyle style, bool persist = true, bool showHudBanner = true);
    StudioStyle getStyle() const
    {
        return _config.style;
    }
    void nextStyle(bool persist = true);
    void prevStyle(bool persist = true);
    void nextEmotion(bool showHudBanner = true);

    void setGazeTarget(float gx, float gy, bool trackingActive);
    bool isTrackingEnabled() const
    {
        std::lock_guard<std::mutex> lock(_gaze_mutex);
        return _tracking_enabled;
    }
    void setTrackingEnabled(bool enabled, bool persist = true, bool showHudBanner = true, bool notifyTracker = true);
    bool toggleTracking(bool persist = true);

    void setMouthOpen(float level);
    void setSpeechWeight(int weight);
    void setHeadAngles(float yaw, float pitch, float roll = 0.0f, bool immediate = false);
    void clearHeadAngles();
    void triggerBlink(bool doubleChance = false);

    void showHud(const char* text, uint32_t durationMs = 1200);
    bool applyPresetJson(const char* jsonStr);

    uint32_t getLastRenderUs() const
    {
        return _last_render_us;
    }

    const StudioRenderProfile& getLastRenderProfile() const
    {
        return _last_profile;
    }

    Emotion getEmotion() const
    {
        return _config.emotion;
    }
    void getGazeState(float& gx, float& gy, float& targetGx, float& targetGy) const;
    void computeFrameStats(uint32_t& fnv1aHash, uint32_t& nonBgPixels, uint16_t& minRgb565, uint16_t& maxRgb565) const;
    float getMouthOpenValue() const
    {
        return _mouthOpen.value;
    }
    float getExternalMouth() const
    {
        return _external_mouth;
    }
    void setDiagRenderPause(bool pause)
    {
        _diag_render_pause = pause;
    }

    uitk::Signal<void> onSingleTap;
    uitk::Signal<void> onLongPress;

    static bool parseStyleString(const char* str, StudioStyle& out);
    static bool parseEmotionString(const char* str, Emotion& out);
    static const char* styleName(StudioStyle style);
    static const char* emotionHudLabel(Emotion emotion);

    // Internal proxy callbacks used by Feature elements
    void onProxyFeatureVisibilityChanged();
    void onProxyEyeOffsetChanged(int ox, int oy);
    void onProxyEyeWeightChanged(int weight);
    void onProxyEyeRotationChanged(int rotTenthsDeg);

private:
    bool _diag_render_pause = false;

    struct Spring {
        float value     = 0.0f;
        float velocity  = 0.0f;
        float target    = 0.0f;
        float stiffness = 200.0f;
        float damping   = 20.0f;

        void init(float initial, float k, float d)
        {
            value     = initial;
            velocity  = 0.0f;
            target    = initial;
            stiffness = k;
            damping   = d;
        }
        void set(float t)
        {
            target = t;
        }
        void snap(float v)
        {
            value    = v;
            target   = v;
            velocity = 0.0f;
        }
        void step(float dt);
    };

    struct EyeState {
        int side         = -1;
        float cx         = 0.0f;
        float cy         = 0.0f;
        float w          = 58.0f;
        float h          = 64.0f;
        float r          = 16.0f;
        float eyeScale   = 1.0f;
        float topLid     = 0.0f;
        float topTilt    = 0.0f;
        float botLid     = 0.0f;
        float botArch    = 0.0f;
        float blink      = 0.0f;
        float gazeX      = 0.0f;
        float gazeY      = 0.0f;
        float pupilScale = 1.0f;
        bool visible     = true;
    };

    void loadNvsState();
    void saveStyleNvs(StudioStyle style);
    void saveTrackNvs(bool enabled);

    void initSprings();
    void applyEmotionTargets(Emotion emotion, Emotion prev, bool isEmotionChange);
    void updatePhysics(float dt);
    void renderFrame();
    void rebuildBgCaches(StudioRgb bgRgb, StudioRgb accentRgb, float ambAlpha);
    float computeBlinkFactor(float asymShift) const;

    void renderBackground(const StudioRenderTarget& rt, float faceCx, float faceCy, StudioRgb bgRgb, StudioRgb accentRgb,
                          float ambAlpha);
    void renderCheekBlushes(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR, float sinR,
                            StudioRgb accentRgb, float glow, float halfSpacing, float eyeOffsetX, float eyeOffsetY,
                            float blushVal);
    void renderEye(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR, float sinR, const EyeState& eye,
                   StudioRgb accentRgb, float glow);
    void renderClassicOrOverrideEye(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR, float sinR,
                                    const EyeState& eye, int eyeType, StudioRgb accentRgb, float glow);
    void renderCyberNormalEye(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR, float sinR,
                              const EyeState& eye, StudioRgb accentRgb, float glow, float weight);
    void renderMochiNormalEye(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR, float sinR,
                              const EyeState& eye, StudioRgb accentRgb, float glow, float weight);
    void renderStarEye(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR, float sinR,
                       const EyeState& eye, StudioRgb accentRgb, float glow, float weight);
    void renderHeartEye(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR, float sinR,
                        const EyeState& eye, StudioRgb accentRgb, float glow, float weight);
    void renderDizzyEye(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR, float sinR,
                        const EyeState& eye, StudioRgb accentRgb, float glow, float weight);
    void renderMouth(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR, float sinR, StudioRgb accentRgb,
                     float glow, float mx, float my);
    void renderExplicitMouth(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR, float sinR, int mouthType,
                             StudioRgb accentRgb, float glow, float mx, float my, float open, float curve, float mScale);
    void renderOverlays(const StudioRenderTarget& rt, float faceCx, float faceCy, float cosR, float sinR,
                        StudioRgb accentRgb, float glow, const EyeState& leftEye, const EyeState& rightEye);
    void renderCornerBadge(const StudioRenderTarget& rt, StudioRgb accentRgb, float glow);
    void renderHudPill(const StudioRenderTarget& rt);

    static void lvglPanelEventCb(lv_event_t* e);
    void handlePanelEvent(lv_event_t* e);

    StudioConfig _config{};
    mutable std::mutex _gaze_mutex;
    bool _tracking_enabled = true;
    bool _tracking_live    = false;

    float _time              = 0.0f;
    float _emotion_elapsed   = 0.0f;
    uint64_t _last_update_us      = 0;
    uint64_t _last_live_render_us = 0;
    uint32_t _last_render_us      = 0;
    static constexpr uint64_t kLiveRenderIntervalUs = 40000ULL;
    static constexpr int kStripH                    = 16;

    float _input_gaze_x     = 0.0f;
    float _input_gaze_y     = 0.0f;
    float _proxy_gaze_x     = 0.0f;
    float _proxy_gaze_y     = 0.0f;
    bool _external_head     = false;
    float _target_yaw       = 0.0f;
    float _target_pitch     = 0.0f;
    float _target_roll      = 0.0f;
    float _external_mouth   = -1.0f;
    uint32_t _last_speech_ms = 0;

    float _blink_timer        = 3.2f;
    float _blink_progress     = 0.0f;
    bool _blink_active        = false;
    float _blink_asym_offset  = 0.015f;
    bool _double_blink_queued = false;

    float _saccade_timer = 1.4f;
    float _saccade_x     = 0.0f;
    float _saccade_y     = 0.0f;

    float _shy_glance_timer = 1.8f;
    float _shy_glance_x     = -0.5f;

    // Springs
    Spring _gazeX, _gazeY;
    Spring _headYaw, _headPitch, _headRoll;
    Spring _eyeWL, _eyeWR, _eyeHL, _eyeHR, _radiusMul;
    Spring _topLidL, _topLidR, _topTiltL, _topTiltR;
    Spring _botLidL, _botLidR, _botArchL, _botArchR;
    Spring _pupilScale, _mouthCurve, _mouthWidth, _mouthOpen;
    Spring _blush, _tear, _anger, _thinking, _sleepy, _bounce;
    Spring _starWeight, _heartWeight, _dizzyWeight, _styleBlend;

    // HUD pill state (pure ASCII, zero emojis)
    char _hud_text[40]       = {};
    uint32_t _hud_until_ms   = 0;
    uint32_t _hud_total_ms   = 1200;

    // Head-pet & touch gesture state
    int _head_pet_conn = -1;
    std::atomic<int8_t> _pending_head_swipe{0};
    bool _touch_active     = false;
    bool _touch_moved      = false;
    bool _long_press_fired = false;
    uint32_t _touch_down_ms = 0;
    int32_t _touch_down_x   = 0;
    int32_t _touch_down_y   = 0;

    // Internal-SRAM work/cache memory, PSRAM framebuffer, and LVGL objects
    StudioWorkMem* _work = nullptr;
    StudioRenderProfile _last_profile{};
    uint16_t* _fb          = nullptr;
    uint16_t* _strip_fb[2] = {nullptr, nullptr};
    uint16_t _last_bg0     = 0;
    bool _pool_acquired    = false;
    lv_image_dsc_t _img_dsc{};
    lv_obj_t* _lv_img = nullptr;
    std::unique_ptr<uitk::lvgl_cpp::Container> _pannel;
};

}  // namespace stackchan::avatar
