/*
 * Copyright (c) 2026 Lawrence
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once

#include <atomic>
#include <cstdint>
#include <mutex>

namespace stackchan {
class StackChan;
}

namespace stackchan::tracking {

/**
 * @brief PSRAM-backed on-device face tracker combining GC0308 + esp-dl MSRMNP,
 *        One-Euro smoothing, and decoupled 50 Hz ocular-neck servo control.
 */
class FaceTracker {
public:
    static FaceTracker& getInstance();

    /**
     * @brief Load NVS settings and start the Core 0 vision task in PSRAM. Idempotent.
     */
    void start();

    /**
     * @brief Enable or disable face tracking, optionally persisting to NVS ("studio/track").
     */
    void setEnabled(bool enabled, bool persist = true);
    bool isEnabled() const;

    /**
     * @brief Configure camera-to-servo axis inversion and optionally persist to NVS.
     */
    void setInvert(bool invertX, bool invertY, bool persist = true);
    bool getInvertX() const;
    bool getInvertY() const;

    /**
     * @brief Register active IdleMotionModifier ID so FaceTracker pauses it while enabled.
     */
    void setIdleMotionModifierId(int modifierId);

    /**
     * @brief Briefly yield servo updates while keeping eye gaze alive (e.g., manual MCP/WS move).
     */
    void pauseServoControlForMs(uint32_t durationMs);

    /**
     * @brief Telemetry snapshot for USB diagnostics and live observability.
     */
    struct Telemetry {
        bool started             = false;
        bool enabled             = false;
        bool invert_x            = false;
        bool invert_y            = true;
        bool has_face            = false;
        bool synthetic_active    = false;
        bool returned_neutral    = false;
        uint32_t frames_captured = 0;
        uint32_t update_count    = 0;
        int cam_w                = 0;
        int cam_h                = 0;
        uint32_t cam_fmt         = 0;
        uint8_t luma_min         = 0;
        uint8_t luma_max         = 0;
        float luma_mean          = 0.0f;
        float luma_std           = 0.0f;
        float fps                = 0.0f;
        float infer_ms           = 0.0f;
        float raw_x              = 0.0f;
        float raw_y              = 0.0f;
        float filt_x             = 0.0f;
        float filt_y             = 0.0f;
        float gaze_x             = 0.0f;
        float gaze_y             = 0.0f;
        float cmd_yaw            = 0.0f;
        float cmd_pitch          = 360.0f;
        float cur_yaw_deg        = 0.0f;
        float cur_pitch_deg      = 0.0f;
        float loop_50hz_hz       = 0.0f;
        uint16_t msr_cnt         = 0;
        float msr_max            = 0.0f;
        uint16_t mnp_cnt         = 0;
        float mnp_max            = 0.0f;
        bool has_msr_box         = false;
        int16_t msr_box[4]       = {0, 0, 0, 0};
        bool has_face_box        = false;
        int16_t face_box[4]      = {0, 0, 0, 0};
        bool has_kps             = false;
        int16_t face_kps[10]     = {0};
        uint8_t track_phase      = 0;  // 0=DISABLED, 1=SEARCHING, 2=LOCKED, 3=COAST, 4=HOLD, 5=PAUSED
    };

    /**
     * @brief Step 50 Hz biological eye-lead + critically damped neck pursuit.
     *        Must be called under LVGL lock alongside StackChan::update().
     */
    void update50Hz(StackChan& stackchan, bool allowServoWrite = true);

    Telemetry getTelemetry() const;
    bool probeCamera(Telemetry& out);
    void setSyntheticFace(bool active, bool hasFace, float errX, float errY);

private:
    FaceTracker() = default;
    ~FaceTracker() = default;

    FaceTracker(const FaceTracker&)            = delete;
    FaceTracker& operator=(const FaceTracker&) = delete;

    struct SharedVisionState {
        bool has_face            = false;
        float filt_x             = 0.0f;
        float filt_y             = 0.0f;
        float raw_x              = 0.0f;
        float raw_y              = 0.0f;
        float fps                = 0.0f;
        float infer_ms           = 0.0f;
        int64_t capture_us       = 0;
        int64_t last_seen_us     = 0;
        int64_t enabled_at_us    = 0;
        uint32_t frames_captured = 0;
        uint32_t vision_seq      = 0;
        int cam_w                = 0;
        int cam_h                = 0;
        uint32_t cam_fmt         = 0;
        uint8_t luma_min         = 0;
        uint8_t luma_max         = 0;
        float luma_mean          = 0.0f;
        float luma_std           = 0.0f;
        uint16_t last_msr_cnt    = 0;
        float last_msr_max       = 0.0f;
        uint16_t last_mnp_cnt    = 0;
        float last_mnp_max       = 0.0f;
        bool has_msr_box         = false;
        int16_t msr_box[4]       = {0, 0, 0, 0};
        bool has_face_box        = false;
        int16_t face_box[4]      = {0, 0, 0, 0};
        bool has_kps             = false;
        int16_t face_kps[10]     = {0};

        void clearOverlays()
        {
            has_msr_box  = false;
            has_face_box = false;
            has_kps      = false;
            for (int i = 0; i < 4; ++i) {
                msr_box[i]  = 0;
                face_box[i] = 0;
            }
            for (int i = 0; i < 10; ++i) {
                face_kps[i] = 0;
            }
        }
    };

    struct ControlTelemetryState {
        bool returned_neutral    = false;
        uint8_t track_phase      = 0;
        uint32_t update_count    = 0;
        float gaze_x             = 0.0f;
        float gaze_y             = 0.0f;
        float cmd_yaw            = 0.0f;
        float cmd_pitch          = 360.0f;
        float cur_yaw_deg        = 0.0f;
        float cur_pitch_deg      = 0.0f;
        float loop_50hz_hz       = 0.0f;
    };

    static void visionTaskTrampoline(void* param);
    void visionTaskLoop();

    struct PoseSample {
        int64_t ts_us = 0;
        float yaw     = 0.0f;
        float pitch   = 360.0f;
    };
    static constexpr size_t kPoseHistorySize = 32;

    void recordPoseSample(int64_t ts_us, float yaw, float pitch);
    void lookupPoseAt(int64_t ts_us, float fallbackYaw, float fallbackPitch, float& outYaw, float& outPitch) const;
    void loadNvsSettings();
    void saveBoolNvs(const char* key, bool value);
    void syncIdleModifier(StackChan& stackchan, bool pause);

    mutable std::mutex _state_mutex;
    SharedVisionState _vision;
    ControlTelemetryState _ctrl;
    PoseSample _pose_ring[kPoseHistorySize] = {};
    size_t _pose_head                       = 0;
    size_t _pose_count                      = 0;

    std::atomic<bool> _started{false};
    std::atomic<bool> _enabled{true};
    std::atomic<bool> _invert_x{false};
    std::atomic<bool> _invert_y{true};  // Upright camera: err_y < 0 (face higher) requires +pitch
    std::atomic<bool> _synthetic_active{false};
    std::atomic<int> _idle_modifier_id{-1};
    std::atomic<uint32_t> _pause_until_ms{0};

    void* _task_handle = nullptr;

    // 50 Hz control state (accessed on StackChan 50 Hz update thread)
    bool _was_enabled           = false;
    bool _had_active_face       = false;
    bool _need_pose_sync        = true;
    bool _returned_neutral      = false;
    bool _had_servo_lock        = false;
    float _cmd_yaw              = 0.0f;
    float _cmd_pitch            = 360.0f;
    float _est_phys_yaw         = 0.0f;
    float _est_phys_pitch       = 360.0f;
    float _vel_yaw              = 0.0f;
    float _vel_pitch            = 0.0f;
    float _target_yaw           = 0.0f;
    float _target_pitch         = 360.0f;
    float _target_vel_yaw       = 0.0f;
    float _target_vel_pitch     = 0.0f;
    float _prev_cap_yaw         = 0.0f;
    float _prev_cap_pitch       = 360.0f;
    int64_t _last_target_cap_us = 0;
    int64_t _last_target_rx_us  = 0;
    bool _has_target            = false;
    bool _reset_world_filter    = true;
    bool _neck_anchored         = false;
    uint8_t _settle_streak      = 0;
    uint32_t _last_vision_seq   = 0;
    float _cur_gx               = 0.0f;
    float _cur_gy               = 0.0f;
    int _last_sent_yaw          = -99999;
    int _last_sent_pitch        = -99999;
    uint32_t _last_yaw_recovery_cnt   = 0;
    uint32_t _last_pitch_recovery_cnt = 0;
    int _neutral_retry_count    = 0;
    int64_t _last_update_us       = 0;
    int64_t _last_log_us          = 0;
    int64_t _last_idle_pose_sync_us = 0;
    int64_t _last_unlock_us       = 0;
    int64_t _off_neutral_since_us = 0;
    int64_t _last_home_cmd_us     = 0;
    int64_t _hz_window_start_us = 0;
    uint32_t _hz_window_count   = 0;
    uint32_t _total_update_cnt  = 0;
    float _loop_50hz_hz         = 0.0f;
};

}  // namespace stackchan::tracking
