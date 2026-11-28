/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once
#include "modifiable.h"
#include "modifiers/modifiers.h"
#include "json/json_helper.h"
#include <memory>
#include <mutex>

namespace stackchan {

/**
 * @brief
 *
 */
class StackChan : public Modifiable {
public:
    /**
     * @brief Attach motion instance
     *
     * @param yawServo
     * @param pitchServo
     */
    void attachMotion(std::unique_ptr<motion::Motion> motion)
    {
        _motion = std::move(motion);
    }

    /**
     * @brief Reset and destroy attached motion instance
     *
     */
    void resetMotion()
    {
        _motion.reset();
    }

    /**
     * @brief Attach avatar instance
     *
     * @param avatar
     */
    void attachAvatar(std::unique_ptr<avatar::Avatar> avatar)
    {
        std::lock_guard<std::mutex> lock(_avatar_mutex);
        _avatar = std::move(avatar);
    }

    /**
     * @brief Reset and destroy attached avatar instance
     *
     */
    void resetAvatar()
    {
        std::lock_guard<std::mutex> lock(_avatar_mutex);
        _avatar.reset();
    }

    /**
     * @brief Get motion instance
     *
     * @return motion::Motion&
     */
    motion::Motion& motion() override
    {
        return *_motion;
    }

    /**
     * @brief Check if motion controller is attached
     */
    bool hasMotion() const
    {
        return static_cast<bool>(_motion);
    }

    /**
     * @brief Get avatar instance
     *
     * @return avatar::Avatar&
     */
    avatar::Avatar& avatar() override
    {
        return *_avatar;
    }

    /**
     * @brief Check if avatar is attached
     *
     * @return true
     * @return false
     */
    bool hasAvatar() override
    {
        if (_avatar) {
            return true;
        }
        return false;
    }

    addon::NeonLight& leftNeonLight() override
    {
        return _left_neon_light;
    }

    addon::NeonLight& rightNeonLight() override
    {
        return _right_neon_light;
    }

    /**
     * @brief Add modifier
     *
     * @param modifier
     * @return int
     */
    int addModifier(std::unique_ptr<Modifier> modifier)
    {
        std::lock_guard<std::recursive_mutex> lock(_modifier_mutex);
        return _modifier_pool.create(std::move(modifier));
    }
    Modifier* getModifier(int id)
    {
        std::lock_guard<std::recursive_mutex> lock(_modifier_mutex);
        return _modifier_pool.get(id);
    }
    bool removeModifier(int id)
    {
        std::lock_guard<std::recursive_mutex> lock(_modifier_mutex);
        return _modifier_pool.destroy(id);
    }
    void clearModifiers()
    {
        std::lock_guard<std::recursive_mutex> lock(_modifier_mutex);
        _modifier_pool.clear();
    }
    std::unique_lock<std::recursive_mutex> lockModifiers() const
    {
        return std::unique_lock<std::recursive_mutex>(_modifier_mutex);
    }

    /**
     * @brief Update visual modifiers, avatar animation/rendering, and LEDs (call under LVGL lock)
     */
    void updateVisuals()
    {
        {
            std::lock_guard<std::recursive_mutex> lock(_modifier_mutex);
            _modifier_pool.forEach([this](Modifier* modifier, int id) { modifier->_update(*this); });
            _modifier_pool.cleanup();
        }

        if (_avatar) {
            _avatar->update();
        }

        _left_neon_light.update();
        _right_neon_light.update();
    }

    /**
     * @brief Update servo springs/motion independently of LVGL rendering
     */
    void updateMotion()
    {
        if (_motion) {
            auto lock = _motion->scopedLock();
            _motion->update();
        }
    }

    /**
     * @brief Combined update helper for unified single-loop callers
     *
     */
    void update()
    {
        updateVisuals();
        updateMotion();
    }

    /**
     * @brief Thread-safe gaze forwarding from the 50 Hz tracker task without LVGL lock
     */
    void setStudioGazeTarget(float gx, float gy, bool active);

    /**
     * @brief
     *
     * @param jsonContent
     */
    void updateAvatarFromJson(const char* jsonContent)
    {
        if (_avatar) {
            avatar::update_from_json(_avatar.get(), jsonContent);
        }
    }

    /**
     * @brief
     *
     * @param jsonContent
     */
    void updateMotionFromJson(const char* jsonContent)
    {
        if (_motion) {
            motion::update_from_json(_motion.get(), jsonContent);
        }
    }

    /**
     * @brief
     *
     * @param jsonContent
     */
    void updateNeonLightFromJson(const char* jsonContent)
    {
        addon::update_neon_light_from_json(&_left_neon_light, &_right_neon_light, jsonContent);
    }

private:
    std::unique_ptr<avatar::Avatar> _avatar;
    std::unique_ptr<motion::Motion> _motion;
    addon::LeftNeonLight _left_neon_light;
    addon::RightNeonLight _right_neon_light;
    ObjectPool<Modifier> _modifier_pool;
    mutable std::recursive_mutex _modifier_mutex;
    mutable std::mutex _avatar_mutex;
};

}  // namespace stackchan

stackchan::StackChan& GetStackChan();
