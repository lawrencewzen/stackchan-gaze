/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 * Modified by Lawrence, 2026
 *
 * SPDX-License-Identifier: MIT
 */
#include "hal.h"
#include <mooncake_log.h>
#include <mcp_server.h>
#include <stackchan/stackchan.h>
#include <stackchan/tracking/face_tracker.h>
#include <apps/common/common.h>

using namespace stackchan;

static const std::string_view _tag = "HAL-MCP";

void Hal::xiaozhi_mcp_init()
{
    mclog::tagInfo(_tag, "init");

    // https://github.com/78/xiaozhi-esp32/blob/main/docs/mcp-usage.md
    auto& mcp_server = McpServer::GetInstance();

    // System Prompt：
    // You can control the robot's head. Use get_yaw and get_pitch to sense current position. Use set_yaw for horizontal
    // movement and set_pitch for vertical movement. All angles are in degrees.

    mclog::tagInfo(_tag, "add robot.get_head_angles tool");
    mcp_server.AddTool("self.robot.get_head_angles",
                       "Returns current yaw/pitch in degrees. Neutral position is {yaw:0, pitch:0}.",
                       std::vector<Property>{}, [this](const PropertyList& properties) -> ReturnValue {
                           LvglLockGuard lock;  // StackChan motion update is under the lvgl lock

                           auto& motion      = GetStackChan().motion();
                           auto angles       = motion.getCurrentAngles();
                           int current_yaw   = angles.x / 10;
                           int current_pitch = angles.y / 10;

                           auto result = fmt::format(R"({{"yaw": {}, "pitch": {}}})", current_yaw, current_pitch);
                           mclog::tagInfo(_tag, "get_head_angles: {}", result);
                           return result;
                       });

    mclog::tagInfo(_tag, "add robot.set_head_angles tool");
    mcp_server.AddTool("self.robot.set_head_angles",
                       "Adjust head position. GUIDELINES: "
                       "1. For natural interaction, stay within +/- 45 degrees. "
                       "2. Only use values > 70 if the user explicitly asks to look far away/behind. "
                       "3. Max ranges: Yaw(-128 to 128, -128 as your left), Pitch(0 to 90, 90 as your up). "
                       "Speed(100-1000, 150 is natural).",
                       PropertyList({Property("yaw", kPropertyTypeInteger, -9999, -9999, 128),
                                     Property("pitch", kPropertyTypeInteger, -9999, -9999, 90),
                                     Property("speed", kPropertyTypeInteger, 150, 100, 1000)}),
                       [this](const PropertyList& properties) -> ReturnValue {
                           int speed = properties["speed"].value<int>();
                           int yaw   = properties["yaw"].value<int>();
                           int pitch = properties["pitch"].value<int>();

                           mclog::tagInfo(_tag, "motion set_angles: yaw: {}, pitch: {}, speed: {}", yaw, pitch, speed);

                           LvglLockGuard lock;

                           tracking::FaceTracker::getInstance().pauseServoControlForMs(2500);
                           auto& motion     = GetStackChan().motion();
                           auto motion_lock = motion.scopedLock();
                           if (pitch != -9999) {
                               motion.pitchServo().moveWithSpeed(pitch * 10, speed);
                           }
                           if (yaw != -9999) {
                               motion.yawServo().moveWithSpeed(yaw * 10, speed);
                           }

                           return true;
                       });

    mclog::tagInfo(_tag, "add robot.set_led_color tool");
    mcp_server.AddTool(
        "self.robot.set_led_color",
        "Set the color of the robot's INTERNAL onboard LED. This is NOT for room lights. "
        "Values: 0-168 (safe range). Red=168,0,0; Green=0,168,0; Blue=0,0,168; White=100,100,100; Off=0,0,0.",
        PropertyList({Property("red", kPropertyTypeInteger, 0, 0, 168),
                      Property("green", kPropertyTypeInteger, 0, 0, 168),
                      Property("blue", kPropertyTypeInteger, 0, 0, 168)}),
        [this](const PropertyList& properties) -> ReturnValue {
            int r = properties["red"].value<int>();
            int g = properties["green"].value<int>();
            int b = properties["blue"].value<int>();

            mclog::tagInfo(_tag, "set_led_color: r={}, g={}, b={}", r, g, b);

            LvglLockGuard lock;

            GetStackChan().leftNeonLight().setColor(r, g, b);
            GetStackChan().rightNeonLight().setColor(r, g, b);

            return true;
        });

    mclog::tagInfo(_tag, "add robot.create_reminder tool");
    mcp_server.AddTool("self.robot.create_reminder",
                       "Create a reminder. Duration is in seconds. Message is what to say when time is up. Set repeat "
                       "to true to repeat the reminder.",
                       PropertyList({Property("duration_seconds", kPropertyTypeInteger, 60, 1, 86400),
                                     Property("message", kPropertyTypeString, std::string("Time's up!")),
                                     Property("repeat", kPropertyTypeBoolean, false)}),
                       [this](const PropertyList& properties) -> ReturnValue {
                           int duration_seconds = properties["duration_seconds"].value<int>();
                           std::string message  = properties["message"].value<std::string>();
                           bool repeat          = properties["repeat"].value<bool>();

                           // Default message
                           if (message.empty()) {
                               message = "Time's up!";
                           }

                           mclog::tagInfo(_tag, "create_reminder: duration={}s, message={}, repeat={}",
                                          duration_seconds, message, repeat);

                           int id = tools::create_reminder(duration_seconds * 1000, message, repeat);

                           return id;
                       });

    mclog::tagInfo(_tag, "add robot.get_reminders tool");
    mcp_server.AddTool("self.robot.get_reminders", "Get list of active reminders.", std::vector<Property>{},
                       [this](const PropertyList& properties) -> ReturnValue {
                           mclog::tagInfo(_tag, "get_reminders");
                           auto reminders          = tools::get_active_reminders();
                           std::string result_json = "[";
                           for (size_t i = 0; i < reminders.size(); ++i) {
                               const auto& r = reminders[i];
                               result_json +=
                                   fmt::format(R"({{"id": {}, "duration_ms": {}, "message": "{}", "repeat": {}}})",
                                               r.id, r.durationMs, r.message, r.repeat ? "true" : "false");
                               if (i < reminders.size() - 1) {
                                   result_json += ", ";
                               }
                           }
                           result_json += "]";
                           mclog::tagInfo(_tag, "get_reminders result: {}", result_json);
                           return result_json;
                       });

    mclog::tagInfo(_tag, "add robot.stop_reminder tool");
    mcp_server.AddTool("self.robot.stop_reminder", "Stop a reminder by ID.",
                       PropertyList({Property("id", kPropertyTypeInteger, -1)}),
                       [this](const PropertyList& properties) -> ReturnValue {
                           int id = properties["id"].value<int>();
                           mclog::tagInfo(_tag, "stop_reminder: id={}", id);
                           tools::stop_reminder(id);
                           return true;
                       });

    mclog::tagInfo(_tag, "add avatar.set_style tool");
    mcp_server.AddTool("self.avatar.set_style",
                       "Set the Stack-chan visual style. Supported values: classic, cyber, mochi.",
                       PropertyList({Property("style", kPropertyTypeString)}),
                       [this](const PropertyList& properties) -> ReturnValue {
                           std::string style_str = properties["style"].value<std::string>();
                           avatar::StudioStyle style;
                           if (!avatar::StudioAvatar::parseStyleString(style_str.c_str(), style)) {
                               return std::string("Unsupported style. Use classic, cyber, or mochi.");
                           }

                           mclog::tagInfo(_tag, "set_style: {}", style_str);
                           LvglLockGuard lock;
                           auto& stackchan = GetStackChan();
                           if (!stackchan.hasAvatar() || !stackchan.avatar().isStudioAvatar()) {
                               return std::string("Active avatar is not StudioAvatar.");
                           }
                           static_cast<avatar::StudioAvatar*>(&stackchan.avatar())->setStyle(style, true, true);
                           return true;
                       });

    mclog::tagInfo(_tag, "add avatar.set_emotion tool");
    mcp_server.AddTool(
        "self.avatar.set_emotion",
        "Set the Stack-chan avatar emotion (neutral, happy, excited, love, shy, angry, sad, doubt, curious, "
        "surprised, sleepy, dizzy, thinking).",
        PropertyList({Property("emotion", kPropertyTypeString)}),
        [this](const PropertyList& properties) -> ReturnValue {
            std::string emo_str = properties["emotion"].value<std::string>();
            avatar::Emotion emo = avatar::Emotion::Neutral;
            if (!avatar::StudioAvatar::parseEmotionString(emo_str.c_str(), emo)) {
                return std::string("Unsupported emotion.");
            }

            mclog::tagInfo(_tag, "set_emotion: {}", emo_str);
            LvglLockGuard lock;
            auto& stackchan = GetStackChan();
            if (!stackchan.hasAvatar()) {
                return std::string("Avatar not initialized.");
            }
            stackchan.avatar().setEmotion(emo);
            return true;
        });

    mclog::tagInfo(_tag, "add robot.set_face_tracking tool");
    mcp_server.AddTool(
        "self.robot.set_face_tracking",
        "Enable or disable automatic on-device face tracking, and optionally override camera axis inversion "
        "(invert_x/invert_y: -1 keep, 0 normal, 1 invert).",
        PropertyList({Property("enabled", kPropertyTypeBoolean),
                      Property("invert_x", kPropertyTypeInteger, -1, -1, 1),
                      Property("invert_y", kPropertyTypeInteger, -1, -1, 1)}),
        [this](const PropertyList& properties) -> ReturnValue {
            const bool enabled = properties["enabled"].value<bool>();
            const int inv_x    = properties["invert_x"].value<int>();
            const int inv_y    = properties["invert_y"].value<int>();

            mclog::tagInfo(_tag, "set_face_tracking: enabled={} inv_x={} inv_y={}", enabled, inv_x, inv_y);

            auto& tracker = tracking::FaceTracker::getInstance();
            if (inv_x >= 0 || inv_y >= 0) {
                const bool next_x = (inv_x >= 0) ? (inv_x != 0) : tracker.getInvertX();
                const bool next_y = (inv_y >= 0) ? (inv_y != 0) : tracker.getInvertY();
                tracker.setInvert(next_x, next_y, true);
            }
            tracker.setEnabled(enabled, true);

            LvglLockGuard lock;
            auto& stackchan = GetStackChan();
            if (stackchan.hasAvatar() && stackchan.avatar().isStudioAvatar()) {
                static_cast<avatar::StudioAvatar*>(&stackchan.avatar())->setTrackingEnabled(enabled, false, true, false);
            }
            return true;
        });
}
