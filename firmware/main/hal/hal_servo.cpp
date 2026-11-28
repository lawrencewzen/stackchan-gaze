/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 * Modified by Lawrence, 2026
 *
 * SPDX-License-Identifier: MIT
 */
#include "hal.h"
#include "drivers/FTServo_Arduino/src/SCSCL.h"
#include <stackchan/stackchan.h>
#include <smooth_ui_toolkit.hpp>
#include <mooncake_log.h>
#include <settings.h>
#include <esp_rom_sys.h>

using namespace smooth_ui_toolkit;
using namespace stackchan::motion;

#include <mutex>

static std::recursive_mutex s_scs_bus_mutex;
static SCSCL _scs_bus;

struct ServoConfig_t {
    int id             = -1;
    int defaultZeroPos = 0;
    Vector2i angleLimit;
    Vector2i rawPosLimit;
    std::string settingNs;
    std::string settingZeroPositionKey;
    bool enablePwmMode = false;
    bool enableStallProtection = false;
};

class ScsServo : public Servo {
public:
    static inline const std::string _tag = "ScsServo";

    ScsServo(const ServoConfig_t& config) : _config(config), _runtime_raw_pos_limit(config.rawPosLimit)
    {
    }

    void init() override
    {
        reset_runtime_limits();
        set_angle_limit(_config.angleLimit);
        get_zero_pos_from_nvs();
        {
            std::lock_guard<std::recursive_mutex> bus_lock(s_scs_bus_mutex);
            invalidate_stream_cache();
        }
        Servo::init();
    }

    void get_zero_pos_from_nvs()
    {
        _zero_pos     = _config.defaultZeroPos;
        bool is_valid = false;

        {
            Settings settings(_config.settingNs, false);
            int nvs_zero_pos = settings.GetInt(_config.settingZeroPositionKey, -1);

            // Limit check
            if (nvs_zero_pos >= _config.rawPosLimit.x && nvs_zero_pos <= _config.rawPosLimit.y) {
                _zero_pos = nvs_zero_pos;
                is_valid  = true;
                mclog::tagInfo(_tag, "id: {} get zero pos: {} from settings", _config.id, _zero_pos);
            } else {
                is_valid = false;
                mclog::tagWarn(_tag, "id: {} get invalid zero pos: {} from settings", _config.id, nvs_zero_pos);
            }
        }

        if (!is_valid) {
            _zero_pos = _config.defaultZeroPos;
            mclog::tagInfo(_tag, "id: {} override zero pos to default: {}", _config.id, _zero_pos);

            Settings settings(_config.settingNs, true);
            settings.SetInt(_config.settingZeroPositionKey, _zero_pos);
        }
    }

    void set_angle_impl(int angle) override
    {
        if (is_in_offline_backoff()) {
            reset_stall_detection();
            return;
        }

        const int mapped_angle = angle_to_raw_pos(angle);

        // mclog::tagInfo(_tag, "id: {} mapped angle: {}", _id, mapped_angle);

        if (update_stall_protection(mapped_angle)) {
            return;
        }

        std::lock_guard<std::recursive_mutex> bus_lock(s_scs_bus_mutex);
        invalidate_stream_cache();
        check_mode(Mode::Position);
        if (_scs_bus.WritePos(_config.id, mapped_angle, 20, 0) > 0) {
            note_comm_success();
        } else {
            note_comm_failure();
        }
    }

    void stream_angle_impl(int angle) override
    {
        if (is_in_offline_backoff()) {
            reset_stall_detection();
            return;
        }

        const int mapped_angle = angle_to_raw_pos(angle);

        if (update_stall_protection(mapped_angle)) {
            return;
        }

        std::lock_guard<std::recursive_mutex> bus_lock(s_scs_bus_mutex);
        if (mapped_angle == _last_streamed_raw_pos) {
            return;
        }
        write_stream_single_locked(mapped_angle);
    }

    bool isScsBusServo() const override
    {
        return true;
    }

    bool isLinkHealthy() const override
    {
        std::lock_guard<std::recursive_mutex> bus_lock(s_scs_bus_mutex);
        return !is_in_offline_backoff() && !_was_offline;
    }

    uint32_t getLinkRecoveryCount() const override
    {
        std::lock_guard<std::recursive_mutex> bus_lock(s_scs_bus_mutex);
        return _link_recovery_count;
    }

    bool trySyncStreamWith(Servo& other, int selfAngleTenths, int otherAngleTenths) override
    {
        if (!other.isScsBusServo()) {
            return false;
        }
        auto& other_scs = static_cast<ScsServo&>(other);

        const int clamped_self  = prepare_stream_state(selfAngleTenths);
        const int clamped_other = other_scs.prepare_stream_state(otherAngleTenths);

        const bool self_offline  = is_in_offline_backoff();
        const bool other_offline = other_scs.is_in_offline_backoff();
        if (self_offline) {
            reset_stall_detection();
        }
        if (other_offline) {
            other_scs.reset_stall_detection();
        }
        if (self_offline && other_offline) {
            return true;
        }

        const int mapped_self  = angle_to_raw_pos(clamped_self);
        const int mapped_other = other_scs.angle_to_raw_pos(clamped_other);

        const bool self_stalled  = self_offline ? false : update_stall_protection(mapped_self);
        const bool other_stalled = other_offline ? false : other_scs.update_stall_protection(mapped_other);

        const bool self_offline_post  = is_in_offline_backoff();
        const bool other_offline_post = other_scs.is_in_offline_backoff();
        if (self_offline_post) {
            reset_stall_detection();
        }
        if (other_offline_post) {
            other_scs.reset_stall_detection();
        }

        const bool can_write_self  = !self_offline_post && !self_stalled;
        const bool can_write_other = !other_offline_post && !other_stalled;

        std::lock_guard<std::recursive_mutex> bus_lock(s_scs_bus_mutex);
        const bool self_changed  = can_write_self && (mapped_self != _last_streamed_raw_pos);
        const bool other_changed = can_write_other && (mapped_other != other_scs._last_streamed_raw_pos);

        if (!self_changed && !other_changed) {
            return true;
        }

        if (self_changed && other_changed) {
            const uint32_t now_ms      = GetHAL().millis();
            const bool need_health_ack = (_last_sync_health_ms == 0) ||
                                         (static_cast<int32_t>(now_ms - _last_sync_health_ms) >=
                                          static_cast<int32_t>(kSyncHealthAckIntervalMs));
            if (need_health_ack) {
                _last_sync_health_ms = now_ms;
                write_stream_single_locked(mapped_self);
                esp_rom_delay_us(kBusTurnaroundUs);
                other_scs.write_stream_single_locked(mapped_other);
                return true;
            }

            check_mode(Mode::Position);
            other_scs.check_mode(Mode::Position);
            u8 ids[2]        = {static_cast<u8>(_config.id), static_cast<u8>(other_scs._config.id)};
            u16 positions[2] = {static_cast<u16>(mapped_self), static_cast<u16>(mapped_other)};
            u16 times[2]     = {compute_safe_interp_ms(mapped_self), other_scs.compute_safe_interp_ms(mapped_other)};
            _scs_bus.SyncWritePos(ids, 2, positions, times, nullptr);
            esp_rom_delay_us(120);
            _last_streamed_raw_pos           = mapped_self;
            other_scs._last_streamed_raw_pos = mapped_other;
            return true;
        }

        if (self_changed) {
            write_stream_single_locked(mapped_self);
        } else {
            other_scs.write_stream_single_locked(mapped_other);
        }
        return true;
    }

    int getCurrentAngle() override
    {
        if (is_in_offline_backoff()) {
            return uitk::clamp(Servo::getCurrentAngle(), getAngleLimit().x, getAngleLimit().y);
        }

        std::lock_guard<std::recursive_mutex> bus_lock(s_scs_bus_mutex);
        int current_pos = _scs_bus.ReadPos(_config.id);
        if (!is_raw_pos_valid(current_pos)) {
            esp_rom_delay_us(400);
            current_pos = _scs_bus.ReadPos(_config.id);
        }
        if (!is_raw_pos_valid(current_pos)) {
            note_comm_failure();
            int fallback_angle  = uitk::clamp(Servo::getCurrentAngle(), getAngleLimit().x, getAngleLimit().y);
            const uint32_t now  = GetHAL().millis();
            if (_last_invalid_warn_ms == 0 || now - _last_invalid_warn_ms >= kInvalidPosWarnIntervalMs) {
                _last_invalid_warn_ms = now;
                mclog::tagWarn(_tag, "id: {} ignore invalid current pos: {}, fallback angle: {}", _config.id,
                               current_pos, fallback_angle);
            }
            return fallback_angle;
        }

        note_comm_success();
        int angle = raw_pos_to_angle(current_pos);
        angle     = uitk::clamp(angle, getAngleLimit().x, getAngleLimit().y);
        // mclog::tagInfo(_tag, "id: {} current pos: {} angle: {}", _id, current_pos, angle);
        return angle;
    }

    int getRawPosition() override
    {
        std::lock_guard<std::recursive_mutex> bus_lock(s_scs_bus_mutex);
        int pos = -1;
        for (int attempt = 0; attempt < 3; ++attempt) {
            pos = _scs_bus.ReadPos(_config.id);
            if (is_raw_pos_valid(pos)) {
                note_comm_success();
                return pos;
            }
            esp_rom_delay_us(400);
        }
        return pos;
    }

    int getZeroPosition() const override
    {
        return _zero_pos;
    }

    bool is_moving_impl() override
    {
        if (is_in_offline_backoff()) {
            return false;
        }
        std::lock_guard<std::recursive_mutex> bus_lock(s_scs_bus_mutex);
        int moving = _scs_bus.ReadMove(_config.id);
        if (moving < 0) {
            note_comm_failure();
            return false;
        }
        note_comm_success();
        // mclog::tagInfo(_tag, "id: {} moving: {}", _id, moving);
        return moving != 0;
    }

    void setTorqueEnabled(bool enabled) override
    {
        std::lock_guard<std::recursive_mutex> bus_lock(s_scs_bus_mutex);
        invalidate_stream_cache();
        if (enabled) {
            _comm_failures    = 0;
            _offline_until_ms = 0;
        }
        Servo::setTorqueEnabled(enabled);
        _scs_bus.EnableTorque(_config.id, enabled ? 1 : 0);
        // mclog::tagInfo(_tag, "id: {} set torque: {}", _id, enabled);
    }

    bool getTorqueEnabled() override
    {
        if (is_in_offline_backoff()) {
            return false;
        }
        std::lock_guard<std::recursive_mutex> bus_lock(s_scs_bus_mutex);
        int torque_enable = _scs_bus.ReadToqueEnable(_config.id);
        if (torque_enable < 0) {
            note_comm_failure();
            return false;
        }
        note_comm_success();
        // mclog::tagInfo(_tag, "id: {} torque enable: {}", _id, torque_enable);
        return torque_enable > 0;
    }

    void setCurrentAngleAsZero() override
    {
        std::lock_guard<std::recursive_mutex> bus_lock(s_scs_bus_mutex);
        invalidate_stream_cache();
        int current_pos        = _scs_bus.ReadPos(_config.id);
        if (!is_raw_pos_valid(current_pos)) {
            mclog::tagWarn(_tag, "id: {} ignore invalid zero calibration pos: {}, keep zero pos: {}", _config.id,
                           current_pos, _zero_pos);
            return;
        }

        _zero_pos = current_pos;
        reset_runtime_limits();

        Settings settings(_config.settingNs, true);
        settings.SetInt(_config.settingZeroPositionKey, _zero_pos);

        mclog::tagInfo(_tag, "id: {} set zero pos: {} to settings", _config.id, _zero_pos);
    }

    void resetZeroCalibration() override
    {
        {
            std::lock_guard<std::recursive_mutex> bus_lock(s_scs_bus_mutex);
            invalidate_stream_cache();
        }
        _zero_pos = _config.defaultZeroPos;
        reset_runtime_limits();

        Settings settings(_config.settingNs, true);
        settings.SetInt(_config.settingZeroPositionKey, _zero_pos);

        mclog::tagInfo(_tag, "id: {} set zero pos: {} to settings", _config.id, _zero_pos);
    }

    void rotate(int velocity) override
    {
        velocity = uitk::clamp(velocity, -1000, 1000);

        if (!_config.enablePwmMode) {
            return;
        }

        int mapped_velocity = map_range(velocity, 0, 1000, 0, 1023);

        std::lock_guard<std::recursive_mutex> bus_lock(s_scs_bus_mutex);
        invalidate_stream_cache();
        check_mode(Mode::PWM);
        _scs_bus.WritePWM(_config.id, mapped_velocity);
    }

private:
    enum class Mode { Position = 0, PWM = 1 };

    void invalidate_stream_cache()
    {
        _last_streamed_raw_pos = -1;
    }

    uint16_t compute_safe_interp_ms(int target_raw_pos) const
    {
        if (_last_streamed_raw_pos < 0) {
            return kStreamInterpMs;
        }
        const int delta = abs_int(target_raw_pos - _last_streamed_raw_pos);
        if (delta <= 35) {
            return kStreamInterpMs;
        }
        return static_cast<uint16_t>(uitk::clamp(delta * 3, static_cast<int>(kStreamInterpMs), 220));
    }

    void write_stream_single_locked(int raw_pos)
    {
        const uint16_t interp_ms = compute_safe_interp_ms(raw_pos);
        check_mode(Mode::Position);
        int rc = _scs_bus.WritePos(_config.id, raw_pos, interp_ms, 0);
        if (rc <= 0) {
            esp_rom_delay_us(kRetryDelayUs);
            rc = _scs_bus.WritePos(_config.id, raw_pos, interp_ms, 0);
        }
        if (rc > 0) {
            note_comm_success();
            _last_streamed_raw_pos = raw_pos;
        } else {
            note_comm_failure();
        }
    }

    ServoConfig_t _config;
    Vector2i _runtime_raw_pos_limit;
    int _zero_pos                 = 0;
    int _last_streamed_raw_pos    = -1;
    Mode _current_mode            = Mode::Position;

    static constexpr uint16_t kStreamInterpMs          = 26;
    static constexpr uint32_t kSyncHealthAckIntervalMs = 500;
    static constexpr uint32_t kStallFeedbackIntervalMs = 400;
    static constexpr int kStallMinTargetDeltaRaw       = 8;
    static constexpr int kStallMaxPositionDeltaRaw     = 1;
    static constexpr int kStallCurrentRiseThreshold    = 80;
    static constexpr int kStallLoadRiseThreshold       = 150;
    static constexpr int kStallCurrentAbsThreshold     = 350;
    static constexpr int kStallLoadAbsThreshold        = 650;
    static constexpr int kStallConfirmSamples          = 2;

    static constexpr uint32_t kBusTurnaroundUs         = 250;
    static constexpr uint32_t kRetryDelayUs            = 350;
    static constexpr int kCommFailureThreshold         = 6;
    static constexpr uint32_t kOfflineBackoffMs        = 400;
    static constexpr uint32_t kInvalidPosWarnIntervalMs = 5000;

    int _comm_failures             = 0;
    uint32_t _offline_until_ms     = 0;
    uint32_t _last_invalid_warn_ms = 0;
    uint32_t _last_sync_health_ms  = 0;
    uint32_t _link_recovery_count  = 0;
    bool _was_offline              = false;

    uint32_t _last_stall_check_tick = 0;
    int _last_stall_raw_pos         = 0;
    int _last_stall_current_abs     = 0;
    int _last_stall_load_abs        = 0;
    int _last_stall_direction       = 0;
    int _stall_confirm_count        = 0;
    bool _last_stall_feedback_valid = false;

    bool is_in_offline_backoff() const
    {
        std::lock_guard<std::recursive_mutex> bus_lock(s_scs_bus_mutex);
        return _offline_until_ms != 0 && static_cast<int32_t>(GetHAL().millis() - _offline_until_ms) < 0;
    }

    void note_comm_success()
    {
        if (_was_offline) {
            mclog::tagInfo(_tag, "id: {} servo link restored", _config.id);
            _was_offline = false;
            _link_recovery_count++;
        }
        _comm_failures    = 0;
        _offline_until_ms = 0;
    }

    void note_comm_failure()
    {
        if (++_comm_failures >= kCommFailureThreshold) {
            _offline_until_ms = GetHAL().millis() + kOfflineBackoffMs;
            _was_offline      = true;
        }
    }

    static int abs_int(int value)
    {
        return value < 0 ? -value : value;
    }

    bool is_raw_pos_valid(int raw_pos) const
    {
        return raw_pos >= _config.rawPosLimit.x && raw_pos <= _config.rawPosLimit.y;
    }

    int angle_to_raw_pos(int angle) const
    {
        const int delta_raw = (angle >= 0) ? ((angle * 16 + 25) / 50) : ((angle * 16 - 25) / 50);
        return uitk::clamp(_zero_pos + delta_raw, _runtime_raw_pos_limit.x, _runtime_raw_pos_limit.y);
    }

    int raw_pos_to_angle(int raw_pos) const
    {
        return (raw_pos - _zero_pos) * 5 * 10 / 16;
    }

    void reset_runtime_limits()
    {
        _runtime_raw_pos_limit = _config.rawPosLimit;
        set_angle_limit(_config.angleLimit);
        reset_stall_detection();
    }

    void reset_stall_detection()
    {
        _last_stall_feedback_valid = false;
        _last_stall_direction      = 0;
        _stall_confirm_count       = 0;
    }

    bool update_stall_protection(int target_raw_pos)
    {
        if (!_config.enableStallProtection) {
            return false;
        }

        if (is_in_offline_backoff()) {
            reset_stall_detection();
            return false;
        }

        const uint32_t now = GetHAL().millis();
        if (now - _last_stall_check_tick < kStallFeedbackIntervalMs) {
            return false;
        }
        _last_stall_check_tick = now;

        std::lock_guard<std::recursive_mutex> bus_lock(s_scs_bus_mutex);
        esp_rom_delay_us(kBusTurnaroundUs);
        if (_scs_bus.FeedBack(_config.id) < 0) {
            esp_rom_delay_us(kRetryDelayUs);
            if (_scs_bus.FeedBack(_config.id) < 0) {
                note_comm_failure();
                reset_stall_detection();
                return false;
            }
        }
        note_comm_success();

        const int current_raw_pos = _scs_bus.ReadPos(-1);
        const int current_abs     = abs_int(_scs_bus.ReadCurrent(-1));
        const int load_abs        = abs_int(_scs_bus.ReadLoad(-1));

        if (!is_raw_pos_valid(current_raw_pos)) {
            reset_stall_detection();
            return false;
        }

        const int target_delta = target_raw_pos - current_raw_pos;
        if (abs_int(target_delta) < kStallMinTargetDeltaRaw) {
            reset_stall_detection();
            return false;
        }

        const int direction = target_delta > 0 ? 1 : -1;
        if (_last_stall_feedback_valid && direction == _last_stall_direction) {
            const int pos_delta = abs_int(current_raw_pos - _last_stall_raw_pos);
            const bool position_stuck = pos_delta <= kStallMaxPositionDeltaRaw;
            const bool current_spike  = current_abs >= kStallCurrentAbsThreshold ||
                                       current_abs - _last_stall_current_abs >= kStallCurrentRiseThreshold;
            const bool load_spike = load_abs >= kStallLoadAbsThreshold ||
                                    load_abs - _last_stall_load_abs >= kStallLoadRiseThreshold;

            if (position_stuck && (current_spike || load_spike)) {
                _stall_confirm_count++;
            } else if (pos_delta > kStallMaxPositionDeltaRaw) {
                _stall_confirm_count = 0; 
            }
        } else {
            _stall_confirm_count = 0;
        }

        _last_stall_raw_pos         = current_raw_pos;
        _last_stall_current_abs     = current_abs;
        _last_stall_load_abs        = load_abs;
        _last_stall_direction       = direction;
        _last_stall_feedback_valid = true;

        if (_stall_confirm_count < kStallConfirmSamples) {
            return false;
        }

        handle_stall(current_raw_pos, direction, current_abs, load_abs);
        return true;
    }

    void handle_stall(int raw_pos, int direction, int current_abs, int load_abs)
    {
        int angle = raw_pos_to_angle(raw_pos);
        angle     = uitk::clamp(angle, _config.angleLimit.x, _config.angleLimit.y);

        auto angle_limit = getAngleLimit();
        if (direction > 0) {
            if (raw_pos < _runtime_raw_pos_limit.y) {
                _runtime_raw_pos_limit.y = raw_pos;
            }
            if (angle < angle_limit.y) {
                angle_limit.y = angle;
            }
        } else {
            if (raw_pos > _runtime_raw_pos_limit.x) {
                _runtime_raw_pos_limit.x = raw_pos;
            }
            if (angle > angle_limit.x) {
                angle_limit.x = angle;
            }
        }
        set_angle_limit(angle_limit);
        stop_motion_at_angle(angle);
        reset_stall_detection();

        std::lock_guard<std::recursive_mutex> bus_lock(s_scs_bus_mutex);
        invalidate_stream_cache();
        check_mode(Mode::Position);
        _scs_bus.WritePos(_config.id, raw_pos, 20, 0);

        mclog::tagWarn(_tag,
                       "id: {} stall detected, raw: {}, angle: {}, dir: {}, current: {}, load: {}, limit: [{}, {}]",
                       _config.id, raw_pos, angle, direction, current_abs, load_abs, angle_limit.x, angle_limit.y);
    }

    void check_mode(Mode targetMode)
    {
        if (targetMode == _current_mode) {
            return;
        }

        std::lock_guard<std::recursive_mutex> bus_lock(s_scs_bus_mutex);
        _scs_bus.SwitchMode(_config.id, static_cast<uint8_t>(targetMode));
        _current_mode = targetMode;
    }
};

void Hal::servo_init()
{
    mclog::tagInfo("HAL-Servo", "init");

    {
        std::lock_guard<std::recursive_mutex> bus_lock(s_scs_bus_mutex);
        _scs_bus.begin(UART_NUM_1, 1000000, 6, 7);
    }

    ServoConfig_t yaw_servo_config;
    yaw_servo_config.id                     = 1;
    yaw_servo_config.defaultZeroPos         = 460;
    yaw_servo_config.angleLimit             = Vector2i(-1280, 1280);
    yaw_servo_config.rawPosLimit            = Vector2i(0, 1000);
    yaw_servo_config.settingNs              = "servo";
    yaw_servo_config.settingZeroPositionKey = "zero_pos_1";
    yaw_servo_config.enablePwmMode          = true;

    ServoConfig_t pitch_servo_config;
    pitch_servo_config.id                     = 2;
    pitch_servo_config.defaultZeroPos         = 620;
    pitch_servo_config.angleLimit             = Vector2i(30, 870);
    pitch_servo_config.rawPosLimit            = Vector2i(0, 1000);
    pitch_servo_config.settingNs              = "servo";
    pitch_servo_config.settingZeroPositionKey = "zero_pos_2";
    pitch_servo_config.enableStallProtection  = true;

    auto yaw_servo   = std::make_unique<ScsServo>(yaw_servo_config);
    auto pitch_servo = std::make_unique<ScsServo>(pitch_servo_config);
    auto motion      = std::make_unique<Motion>(std::move(yaw_servo), std::move(pitch_servo));
    motion->init();

    GetStackChan().attachMotion(std::move(motion));
}
