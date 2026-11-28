/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 * Modified by Lawrence, 2026
 *
 * SPDX-License-Identifier: MIT
 */
#include "hal.h"
#include <atomic>
#include <esp_heap_caps.h>
#include <freertos/idf_additions.h>
#include <memory>
#include <mooncake_log.h>
#include <nvs_flash.h>
#include <stackchan/diag/usb_diag.h>
#include <stackchan/tracking/face_tracker.h>

static std::unique_ptr<Hal> _hal_instance;
static const std::string_view _tag = "HAL";

Hal& GetHAL()
{
    if (!_hal_instance) {
        mclog::tagInfo(_tag, "creating hal instance");
        _hal_instance = std::make_unique<Hal>();
    }
    return *_hal_instance.get();
}

void Hal::init()
{
    mclog::tagInfo(_tag, "init");

    // Initialize NVS
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    xiaozhi_board_init();
    xiaozhi_mcp_init();
    head_touch_init();
    io_expander_init();
    rtc_init();
    imu_init();
    servo_init();
    lvgl_init();
    stackchan::diag::UsbDiag::getInstance().start();
}

/* -------------------------------------------------------------------------- */
/*                                   System                                   */
/* -------------------------------------------------------------------------- */
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <system_info.h>
#include <esp_ota_ops.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <esp_mac.h>

void Hal::delay(std::uint32_t ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms));
}

std::uint32_t Hal::millis()
{
    return esp_timer_get_time() / 1000;
}

void Hal::feedTheDog()
{
    vTaskDelay(1);
}

std::array<uint8_t, 6> Hal::getFactoryMac()
{
    std::array<uint8_t, 6> mac;
    esp_efuse_mac_get_default(mac.data());
    return mac;
}

std::string Hal::getFactoryMacString(std::string divider)
{
    auto mac = getFactoryMac();
    return fmt::format("{:02X}{}{:02X}{}{:02X}{}{:02X}{}{:02X}{}{:02X}", mac[0], divider, mac[1], divider, mac[2],
                       divider, mac[3], divider, mac[4], divider, mac[5]);
}

void Hal::reboot()
{
    esp_restart();
}

static void _confirm_ota_image_if_stable()
{
    constexpr uint32_t ota_confirm_delay_ms = 20000;
    static std::atomic<bool> ota_confirm_checked{false};
    if (ota_confirm_checked.load(std::memory_order_acquire) || GetHAL().millis() < ota_confirm_delay_ms) {
        return;
    }
    bool expected = false;
    if (!ota_confirm_checked.compare_exchange_strong(expected, true)) {
        return;
    }

    const esp_partition_t* running = esp_ota_get_running_partition();
    if (running == nullptr) {
        mclog::tagError(_tag, "failed to get running partition for ota confirmation");
        return;
    }

    esp_ota_img_states_t ota_state;
    if (esp_ota_get_state_partition(running, &ota_state) != ESP_OK) {
        mclog::tagError(_tag, "failed to get ota state for partition: {}", running->label);
        return;
    }

    mclog::tagInfo(_tag, "ota confirm check: partition={}, state={}", running->label, static_cast<int>(ota_state));
    if (ota_state == ESP_OTA_IMG_PENDING_VERIFY) {
        mclog::tagInfo(_tag, "ota image is stable, marking current app valid");
        esp_ota_mark_app_valid_cancel_rollback();
    }
}

void Hal::updateHeapStatusLog()
{
    _confirm_ota_image_if_stable();

    static uint32_t last_log_tick = 0;
    if (millis() - last_log_tick < 10000) {
        return;
    }
    last_log_tick = millis();
    SystemInfo::PrintHeapStats();
}

/* -------------------------------------------------------------------------- */
/*                                   Xiaozhi                                  */
/* -------------------------------------------------------------------------- */
#include "board/hal_bridge.h"
#include <stackchan/stackchan.h>
#include <apps/common/common.h>
#include <assets/assets.h>

void Hal::xiaozhi_board_init()
{
    mclog::tagInfo(_tag, "xiaozhi board init");

    hal_bridge::xiaozhi_board_init();
}

// Enable full Xiaozhi voice/agent/Wi-Fi runtime alongside 50 Hz FaceTracker and StudioAvatar.
constexpr bool kEnableDeferredXiaozhiRuntime = true;

static void _face_ctrl_50hz_task(void* param)
{
    (void)param;
    constexpr TickType_t kPeriodTicks = pdMS_TO_TICKS(20);
    TickType_t last_wake              = xTaskGetTickCount();

    while (1) {
        vTaskDelayUntil(&last_wake, kPeriodTicks);

        stackchan::tracking::FaceTracker::getInstance().update50Hz(GetStackChan());
        GetStackChan().updateMotion();

        const TickType_t now_tick = xTaskGetTickCount();
        if ((now_tick - last_wake) >= (kPeriodTicks * 2)) {
            last_wake = now_tick;
        }
    }
}

static void _stackchan_update_task(void* param)
{
    (void)param;
    constexpr TickType_t kPeriodTicks = pdMS_TO_TICKS(20);
    bool is_setup_done                = false;
    TickType_t last_wake              = xTaskGetTickCount();

    while (1) {
        vTaskDelayUntil(&last_wake, kPeriodTicks);

        _confirm_ota_image_if_stable();
        if (kEnableDeferredXiaozhiRuntime) {
            tools::update_reminders();
        }

        {
            LvglLockGuard lock;

            GetStackChan().updateVisuals();

            if (kEnableDeferredXiaozhiRuntime && hal_bridge::is_xiaozhi_ready()) {
                if (!is_setup_done) {
                    // Setup when xiaozhi ready
                    GetHAL().startSntp();
                    view::create_home_indicator([]() { GetHAL().requestWarmReboot(0); }, 0x81DBBD, 0x134233);
                    view::create_status_bar(0x81DBBD, 0x134233);
                    is_setup_done = true;
                }

                view::update_home_indicator();
                view::update_status_bar();
            }
        }

        // Reset catch-up schedule on overrun so Core 1 IDLE and lower-priority tasks always get CPU time
        const TickType_t now_tick = xTaskGetTickCount();
        if ((now_tick - last_wake) >= kPeriodTicks) {
            last_wake = now_tick;
        }
    }
}

void Hal::startXiaozhi()
{
    mclog::tagInfo(_tag, "start xiaozhi (deferred_ai_runtime={})", kEnableDeferredXiaozhiRuntime ? 1 : 0);

    auto& motion = GetStackChan().motion();
    motion.setAutoAngleSyncEnabled(true);
    motion.setAutoTorqueReleaseEnabled(true);

    if (!kEnableDeferredXiaozhiRuntime) {
        hal_bridge::setup_standalone_avatar_ui();
        stackchan::tracking::FaceTracker::getInstance().start();
        xTaskCreatePinnedToCoreWithCaps(_face_ctrl_50hz_task, "face_ctrl_50hz", 16384, NULL, 4, NULL, 1,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        xTaskCreatePinnedToCore(_stackchan_update_task, "stackchan", 4096, NULL, 2, NULL, 1);

        for (;;) {
            _confirm_ota_image_if_stable();
            updateHeapStatusLog();
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }

    // Setup reminder handler
    tools::on_reminder_triggered().clear();
    tools::on_reminder_triggered().connect([](int id, std::string_view msg) {
        mclog::tagInfo(_tag, "reminder triggered: id: {}, msg: {}", id, msg);
        {
            LvglLockGuard lock;
            auto& avatar = GetStackChan().avatar();
            avatar.addDecorator(std::make_unique<view::ReminderView>(lv_screen_active(), msg));
        }
        hal_bridge::app_play_sound(OGG_NEW_NOTIFICATION);
    });

    // Ensure StudioAvatar UI is attached before starting 50 Hz face/visual tasks.
    hal_bridge::setup_display_ui();

    // Start Core 0 PSRAM face tracker, Core 1 50 Hz servo controller (prio 4),
    // and Core 1 visual/LVGL task (prio 2, below LVGL prio 3).
    stackchan::tracking::FaceTracker::getInstance().start();
    xTaskCreatePinnedToCoreWithCaps(_face_ctrl_50hz_task, "face_ctrl_50hz", 16384, NULL, 4, NULL, 1,
                                    MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    xTaskCreatePinnedToCore(_stackchan_update_task, "stackchan", 4096, NULL, 2, NULL, 1);

    // Ensure Application::Initialize() is not starved behind prio-2 vision/update loops at boot
    vTaskPrioritySet(nullptr, 3);
    hal_bridge::start_xiaozhi_app();
}

XiaozhiConfig_t Hal::getXiaozhiConfig()
{
    auto bridge_config = hal_bridge::get_xiaozhi_config();
    return XiaozhiConfig_t{
        .idleShutdownTimeSeconds   = bridge_config.idleShutdownTimeSeconds,
        .allowShutdownWhenCharging = bridge_config.allowShutdownWhenCharging,
        .idleRandomMovementLevel   = bridge_config.idleRandomMovementLevel,
        .startAiAgentOnBoot        = bridge_config.startAiAgentOnBoot,
    };
}

void Hal::setXiaozhiConfig(XiaozhiConfig_t config)
{
    hal_bridge::set_xiaozhi_config({
        .idleShutdownTimeSeconds   = config.idleShutdownTimeSeconds,
        .allowShutdownWhenCharging = config.allowShutdownWhenCharging,
        .idleRandomMovementLevel   = config.idleRandomMovementLevel,
        .startAiAgentOnBoot        = config.startAiAgentOnBoot,
    });
}

uint8_t Hal::getBatteryLevel()
{
    return hal_bridge::board_get_battery_level();
}

bool Hal::isBatteryCharging()
{
    return hal_bridge::board_is_battery_charging();
}

void Hal::factoryReset()
{
    mclog::tagInfo(_tag, "start factory reset");
    ESP_ERROR_CHECK(nvs_flash_erase());
    reboot();
}

/* -------------------------------------------------------------------------- */
/*                                   Display                                  */
/* -------------------------------------------------------------------------- */
#include "board/hal_bridge.h"

bool Hal::lvglLock(int timeout_ms)
{
    return hal_bridge::disply_lvgl_lock(timeout_ms);
}

void Hal::lvglUnlock()
{
    hal_bridge::disply_lvgl_unlock();
}

void Hal::setBackLightBrightness(uint8_t brightness, bool permanent)
{
    hal_bridge::board_set_backlight_brightness(brightness, permanent);
}

uint8_t Hal::getBackLightBrightness()
{
    return hal_bridge::board_get_backlight_brightness();
}

void Hal::setSpeakerVolume(uint8_t volume, bool permanent)
{
    hal_bridge::board_set_speaker_volume(volume, permanent);
}

uint8_t Hal::getSpeakerVolume()
{
    return hal_bridge::board_get_speaker_volume();
}

/* -------------------------------------------------------------------------- */
/*                                    Lvgl                                    */
/* -------------------------------------------------------------------------- */
#include "board/hal_bridge.h"
#include <stackchan/stackchan.h>

static void lvgl_read_cb(lv_indev_t* indev, lv_indev_data_t* data)
{
    hal_bridge::lock();
    auto& bridge_data = hal_bridge::get_data();

    // mclog::tagInfo(_tag, "touchpoint: {}, x: {}, y: {}", bridge_data.touchPoint.num, bridge_data.touchPoint.x,
    //                bridge_data.touchPoint.y);

    if (bridge_data.touchPoint.num == 0) {
        data->state = LV_INDEV_STATE_RELEASED;
    } else {
        data->state   = LV_INDEV_STATE_PRESSED;
        data->point.x = bridge_data.touchPoint.x;
        data->point.y = bridge_data.touchPoint.y;
    }

    hal_bridge::unlock();
}

void Hal::lvgl_init()
{
    mclog::tagInfo(_tag, "lvgl init");

    hal_bridge::disply_lvgl_lock();

    mclog::tagInfo(_tag, "create lvgl touchpad indev");
    lvTouchpad = lv_indev_create();
    lv_indev_set_type(lvTouchpad, LV_INDEV_TYPE_POINTER);
    lv_indev_set_read_cb(lvTouchpad, lvgl_read_cb);
    lv_indev_set_group(lvTouchpad, lv_group_get_default());
    lv_indev_set_display(lvTouchpad, hal_bridge::display_get_lvgl_display());

    hal_bridge::disply_lvgl_unlock();
}

/* -------------------------------------------------------------------------- */
/*                                 Warm Reboot                                */
/* -------------------------------------------------------------------------- */
#include <settings.h>
#include <string_view>

static std::string_view _warm_boot_nvs_ns  = "warm_boot";
static std::string_view _warm_boot_nvs_key = "app_index";

void Hal::requestWarmReboot(int appIndex)
{
    mclog::tagInfo(_tag, "warm reboot request to app index: {}", appIndex);

    {
        Settings settings(_warm_boot_nvs_ns.data(), true);
        settings.SetInt(_warm_boot_nvs_key.data(), appIndex);
    }

    delay(100);
    esp_restart();
}

int Hal::getWarmRebootTarget()
{
    Settings settings(_warm_boot_nvs_ns.data(), false);
    return settings.GetInt(_warm_boot_nvs_key.data(), -1);
}

void Hal::clearWarmRebootRequest()
{
    mclog::tagInfo(_tag, "clear warm reboot request");

    Settings settings(_warm_boot_nvs_ns.data(), true);
    settings.SetInt(_warm_boot_nvs_key.data(), -1);
}
