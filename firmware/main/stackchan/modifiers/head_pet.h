/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once
#include "../modifiable.h"
#include "../avatar/decorators/decorators.h"
#include "../tracking/face_tracker.h"
#include "../utils/random.h"
#include <smooth_ui_toolkit.hpp>
#include <hal/hal.h>
#include <atomic>
#include <cstdint>
#include <memory>

namespace stackchan {

/**
 * @brief
 *
 */
class HeadPetModifier : public Modifier {
public:
    HeadPetModifier(uint32_t restoreDelayMs = 3000) : _restore_delay_ms(restoreDelayMs)
    {
        // 绑定信号
        _signal_connection = GetHAL().onHeadPetGesture.connect([this](HeadPetGesture gesture) {
            if (gesture == HeadPetGesture::Press) {
                _event_press.store(true, std::memory_order_release);
            } else if (gesture == HeadPetGesture::SwipeForward || gesture == HeadPetGesture::SwipeBackward) {
                _event_swipe.store(true, std::memory_order_release);
            } else if (gesture == HeadPetGesture::Release) {
                _event_release.store(true, std::memory_order_release);
            }
        });
    }

    ~HeadPetModifier()
    {
        GetHAL().onHeadPetGesture.disconnect(_signal_connection);
    }

    void _update(Modifiable& stackchan) override
    {
        constexpr uint32_t kSwipeDebounceMs = 180;
        uint32_t now                        = GetHAL().millis();

        if (_event_press.exchange(false, std::memory_order_acq_rel)) {
            _touch_down         = true;
            _press_pending      = true;
            _saw_swipe_in_touch = false;
            _is_waiting_restore = false;
            _press_at           = now;
        }

        // Swipe on Si12T is handled by StudioAvatar for style switching; cancel pet feedback cleanly.
        if (_event_swipe.exchange(false, std::memory_order_acq_rel)) {
            _press_pending      = false;
            _saw_swipe_in_touch = true;
            if (_in_happy_state) {
                auto& avatar = stackchan.avatar();
                avatar.removeDecorator(_heart_decorator_id);
                avatar.removeDecorator(_shy_decorator_id);
                _heart_decorator_id = -1;
                _shy_decorator_id   = -1;
                _is_waiting_restore = false;
                restore_original_state(stackchan);
            }
        }

        if (_press_pending && !_saw_swipe_in_touch && (now - _press_at) >= kSwipeDebounceMs) {
            _press_pending = false;
            handle_pet(stackchan);
        }

        constexpr uint32_t kMaxTouchHoldMs = 5000;
        if (_touch_down && (now - _press_at) >= kMaxTouchHoldMs) {
            _touch_down         = false;
            _press_pending      = false;
            _saw_swipe_in_touch = false;
            if (_in_happy_state && !_is_waiting_restore) {
                _is_waiting_restore = true;
                _restore_tick       = now + 500;
            }
        }

        // Keep FaceTracker paused while user continuously holds touch during pet feedback
        if (_touch_down && _in_happy_state) {
            stackchan::tracking::FaceTracker::getInstance().pauseServoControlForMs(_restore_delay_ms + 600);
        }

        // Handle release after gentle head touch/pet
        if (_event_release.exchange(false, std::memory_order_acq_rel)) {
            _touch_down    = false;
            if (_press_pending && !_saw_swipe_in_touch) {
                _press_pending = false;
                handle_pet(stackchan);
            }
            if (_in_happy_state) {
                _is_waiting_restore = true;
                _restore_tick       = now + _restore_delay_ms;
            }
            _saw_swipe_in_touch = false;
        }

        // Restore prior emotion and pose after restore delay
        if (_is_waiting_restore && now >= _restore_tick) {
            _is_waiting_restore = false;
            restore_original_state(stackchan);
        }
    }

private:
    void handle_pet(Modifiable& stackchan)
    {
        auto& avatar = stackchan.avatar();

        // Snapshot prior emotion and head pose once per pet episode
        if (!_in_happy_state) {
            _in_happy_state = true;
            _prev_emotion   = avatar.getEmotion();
            auto angles     = stackchan.motion().getCurrentAngles();
            _prev_yaw       = angles.x;
            _prev_pitch     = angles.y;
        }

        // Affectionate visual feedback
        avatar.setEmotion(avatar::Emotion::Love);

        // Add heart and blush decorators for non-Studio avatars (StudioAvatar renders native style expressions)
        avatar.removeDecorator(_heart_decorator_id);
        avatar.removeDecorator(_shy_decorator_id);
        _heart_decorator_id = -1;
        _shy_decorator_id   = -1;
        if (!avatar.isStudioAvatar()) {
            int duration = Random::getInstance().getInt(1500, 2500);
            _heart_decorator_id =
                avatar.addDecorator(std::make_unique<avatar::HeartDecorator>(lv_screen_active(), duration, 500));
            _shy_decorator_id = avatar.addDecorator(std::make_unique<avatar::ShyDecorator>(lv_screen_active(), duration));
        }

        // Hold FaceTracker servo control off until pet feedback and restore delay complete
        stackchan::tracking::FaceTracker::getInstance().pauseServoControlForMs(_restore_delay_ms + 600);

        // Gentle servo response
        perform_pet_motion(stackchan);
    }

    void restore_original_state(Modifiable& stackchan)
    {
        if (!_in_happy_state) {
            return;
        }

        stackchan::tracking::FaceTracker::getInstance().pauseServoControlForMs(700);
        stackchan.avatar().setEmotion(_prev_emotion);
        stackchan.motion().moveWithSpeed(_prev_yaw, _prev_pitch, 200);

        _in_happy_state = false;
    }

    void perform_pet_motion(Modifiable& stackchan)
    {
        auto& motion = stackchan.motion();
        if (motion.isModifyLocked() || motion.isMoving()) {
            return;
        }

        int action = Random::getInstance().getInt(0, 2);
        int speed  = Random::getInstance().getInt(300, 500);

        int32_t target_yaw   = _prev_yaw;
        int32_t target_pitch = _prev_pitch;

        switch (action) {
            case 0:  // 抬头
                target_pitch += Random::getInstance().getInt(150, 250);
                target_yaw += Random::getInstance().getInt(-50, 50);
                break;
            case 1:  // 歪头
                target_pitch -= Random::getInstance().getInt(0, 50);
                target_yaw += (Random::getInstance().getInt(0, 1) == 0 ? 150 : -150);
                break;
            case 2:  // 大幅度开心
                target_pitch += Random::getInstance().getInt(250, 400);
                break;
        }

        // 自然范围限制
        target_pitch = uitk::clamp(target_pitch, 0, 540);
        target_yaw   = uitk::clamp(target_yaw, -512, 512);

        motion.moveWithSpeed(target_yaw, target_pitch, speed);
    }

    // 信号相关
    int _signal_connection;
    std::atomic<bool> _event_press{false};
    std::atomic<bool> _event_swipe{false};
    std::atomic<bool> _event_release{false};

    // 状态机相关
    bool _touch_down         = false;
    bool _press_pending      = false;
    bool _saw_swipe_in_touch = false;
    uint32_t _press_at       = 0;
    bool _in_happy_state     = false;
    bool _is_waiting_restore = false;
    uint32_t _restore_tick   = 0;
    uint32_t _restore_delay_ms;
    int _heart_decorator_id = -1;
    int _shy_decorator_id   = -1;

    // 记忆相关
    avatar::Emotion _prev_emotion = avatar::Emotion::Neutral;
    int32_t _prev_yaw             = 0;
    int32_t _prev_pitch           = 0;
};

}  // namespace stackchan
