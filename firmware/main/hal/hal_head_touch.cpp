/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 * Modified by Lawrence, 2026
 *
 * SPDX-License-Identifier: MIT
 */
#include "hal.h"
#include "drivers/Si12T/Si12T.h"
#include "board/hal_bridge.h"
#include <stackchan/stackchan.h>
#include <mooncake_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_timer.h>
#include <cstdlib>

static const std::string_view _tag = "HAL-HeadTouch";

// 触摸状态
enum class TouchState { IDLE, TOUCHED, SWIPING };

// 配置参数
struct TouchConfig {
    uint8_t touch_threshold = 1;
    int16_t swipe_threshold = 40;  // 使用百分比，范围-100到100
};

// 触摸数据
struct TouchData {
    uint8_t intensity[3];
    uint32_t timestamp;

    // 计算位置（返回-100到100的整数）
    int16_t get_position() const
    {
        uint16_t total = intensity[0] + intensity[1] + intensity[2];
        if (total == 0) return 0;

        int32_t weighted = intensity[0] * (-100) + intensity[1] * 0 + intensity[2] * 100;
        return static_cast<int16_t>(weighted / total);
    }

    uint8_t get_max_intensity() const
    {
        uint8_t max_val = intensity[0];
        if (intensity[1] > max_val) max_val = intensity[1];
        if (intensity[2] > max_val) max_val = intensity[2];
        return max_val;
    }

    bool is_touched() const
    {
        return get_max_intensity() >= 1;
    }
};

// 手势识别器类
class GestureRecognizer {
public:
    GestureRecognizer() : current_state(TouchState::IDLE), initial_position(0), touch_streak(0)
    {
    }

    // 更新状态机，返回识别到的手势
    HeadPetGesture update(const TouchData& data)
    {
        HeadPetGesture gesture = HeadPetGesture::None;

        switch (current_state) {
            case TouchState::IDLE:
                if (data.is_touched()) {
                    if (touch_streak < 255) {
                        touch_streak++;
                    }
                    if ((data.get_max_intensity() >= 2 && touch_streak >= 2) || touch_streak >= 4) {
                        current_state    = TouchState::TOUCHED;
                        initial_position = data.get_position();
                        touch_streak     = 0;
                        gesture          = HeadPetGesture::Press;
                        // mclog::tagInfo(_tag, "Touch detected at position: {}", initial_position);
                    }
                } else {
                    touch_streak = 0;
                }
                break;

            case TouchState::TOUCHED:
                if (!data.is_touched()) {
                    current_state = TouchState::IDLE;
                    touch_streak  = 0;
                    gesture       = HeadPetGesture::Release;
                } else {
                    // Check for swipe
                    int16_t current_pos = data.get_position();
                    int16_t delta       = current_pos - initial_position;

                    if (delta > config.swipe_threshold) {
                        current_state = TouchState::SWIPING;
                        gesture       = HeadPetGesture::SwipeForward;
                        // mclog::tagInfo(_tag, "Swipe forward detected, delta: {}", delta);
                    } else if (delta < -config.swipe_threshold) {
                        current_state = TouchState::SWIPING;
                        gesture       = HeadPetGesture::SwipeBackward;
                        // mclog::tagInfo(_tag, "Swipe backward detected, delta: {}", delta);
                    }
                }
                break;

            case TouchState::SWIPING:
                if (!data.is_touched()) {
                    current_state = TouchState::IDLE;
                    touch_streak  = 0;
                    gesture       = HeadPetGesture::Release;
                }
                break;
        }

        return gesture;
    }

    void set_config(const TouchConfig& cfg)
    {
        config = cfg;
    }

    bool is_idle() const
    {
        return current_state == TouchState::IDLE;
    }

private:
    TouchConfig config;
    TouchState current_state;
    int16_t initial_position;
    uint8_t touch_streak;
};

static void _head_touch_update_task(void* param)
{
    mclog::tagInfo(_tag, "start update task");

    si12t_handle_t si12t = (si12t_handle_t)param;
    uint8_t touch_result = 0;
    TouchData data;
    constexpr int64_t kMaxStuckTouchMs = 3500;
    int64_t touched_since_ms           = 0;

    GestureRecognizer recognizer;
    HeadPetGesture gesture;

    vTaskDelay(pdMS_TO_TICKS(800));
    si12t_setup(si12t, SI12T_TYPE_LOW, SI12T_SENSITIVITY_LEVEL_7);

    int prev_yaw_t       = 0;
    int prev_pitch_t     = 360;
    bool pose_init       = false;
    int64_t last_slew_ms = 0;
    bool need_slew_recal = false;

    while (1) {
        // Read data
        esp_err_t err = si12t_read_touch_result(si12t, &touch_result);
        if (err != ESP_OK) {
            touch_result = 0;
        }
        si12t_parse_touch_result_to(touch_result, data.intensity);
        int64_t now_ms = esp_timer_get_time() / 1000;
        data.timestamp = xTaskGetTickCount();

        if (GetStackChan().hasMotion()) {
            auto& motion     = GetStackChan().motion();
            auto motion_lock = motion.scopedLock();
            const int yaw_t  = motion.yawServo().getAnimatedAngle();
            const int pit_t  = motion.pitchServo().getAnimatedAngle();
            if (!pose_init) {
                prev_yaw_t   = yaw_t;
                prev_pitch_t = pit_t;
                pose_init    = true;
            } else {
                const int step_t = std::abs(yaw_t - prev_yaw_t) + std::abs(pit_t - prev_pitch_t);
                prev_yaw_t       = yaw_t;
                prev_pitch_t     = pit_t;
                if (step_t >= 10) {
                    last_slew_ms = now_ms > 0 ? now_ms : 1;
                }
            }
        }

        const bool raw_touched   = data.is_touched();
        const bool in_slew_blank = (last_slew_ms > 0) && ((now_ms - last_slew_ms) < 280);
        const bool recent_slew   = (last_slew_ms > 0) && ((now_ms - last_slew_ms) < 650);

        if (recognizer.is_idle()) {
            if (in_slew_blank) {
                if (raw_touched) {
                    need_slew_recal = true;
                }
                for (int i = 0; i < 3; ++i) {
                    data.intensity[i] = 0;
                }
            } else if (need_slew_recal || (recent_slew && raw_touched)) {
                si12t_setup(si12t, SI12T_TYPE_LOW, SI12T_SENSITIVITY_LEVEL_7);
                for (int i = 0; i < 3; ++i) {
                    data.intensity[i] = 0;
                }
                need_slew_recal  = false;
                touched_since_ms = 0;
            }
        }

        if (data.is_touched()) {
            if (touched_since_ms == 0) {
                touched_since_ms = now_ms > 0 ? now_ms : 1;
            } else if ((now_ms - touched_since_ms) >= kMaxStuckTouchMs) {
                si12t_setup(si12t, SI12T_TYPE_LOW, SI12T_SENSITIVITY_LEVEL_7);
                touch_result = 0;
                for (int i = 0; i < 3; ++i) {
                    data.intensity[i] = 0;
                }
                touched_since_ms = 0;
                mclog::tagWarn("HeadTouch", "stuck touch >=3500ms -> recalibrated Si12T baseline");
            }
        } else {
            touched_since_ms = 0;
        }

        // Update and fire event
        gesture = recognizer.update(data);
        if (gesture != HeadPetGesture::None) {
            const char* gname = "Unknown";
            switch (gesture) {
                case HeadPetGesture::Press:
                    gname = "Press";
                    break;
                case HeadPetGesture::Release:
                    gname = "Release";
                    break;
                case HeadPetGesture::SwipeForward:
                    gname = "SwipeForward";
                    break;
                case HeadPetGesture::SwipeBackward:
                    gname = "SwipeBackward";
                    break;
                default:
                    break;
            }
            mclog::tagInfo("HeadTouch", "gesture={}", gname);
            GetHAL().onHeadPetGesture.emit(gesture);
        }

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

void Hal::head_touch_init()
{
    mclog::tagInfo(_tag, "init");

    auto i2c_bus = hal_bridge::board_get_i2c_bus();

    si12t_config_t si12t_cfg = {
        .i2c_bus  = i2c_bus,
        .dev_addr = SI12T_GND_ADDRESS,
    };
    static si12t_handle_t si12t;
    si12t_init(&si12t_cfg, &si12t);
    si12t_setup(si12t, SI12T_TYPE_LOW, SI12T_SENSITIVITY_LEVEL_7);

    // xTaskCreateWithCaps(_head_touch_update_task, "headtouch", 1024 * 6, si12t, 2, NULL, MALLOC_CAP_SPIRAM);
    xTaskCreatePinnedToCoreWithCaps(_head_touch_update_task, "headtouch", 1024 * 6, si12t, 2, NULL, 1,
                                    MALLOC_CAP_SPIRAM);
}
