/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#include "stackchan.h"
#include "avatar/skins/studio/studio_avatar.h"

void stackchan::StackChan::setStudioGazeTarget(float gx, float gy, bool active)
{
    std::lock_guard<std::mutex> lock(_avatar_mutex);
    if (_avatar && _avatar->isStudioAvatar()) {
        static_cast<avatar::StudioAvatar*>(_avatar.get())->setGazeTarget(gx, gy, active);
    }
}

stackchan::StackChan& GetStackChan()
{
    static stackchan::StackChan stackchan;
    return stackchan;
}
