/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#include "motion.h"
#include "motion_math.h"

using namespace uitk;
using namespace stackchan::motion;

void Motion::init()
{
    std::lock_guard<std::recursive_mutex> lock(_mutex);
    _yaw_servo->init();
    _pitch_servo->init();
}

void Motion::update()
{
    std::lock_guard<std::recursive_mutex> lock(_mutex);
    _yaw_servo->update();
    _pitch_servo->update();
}

Servo& Motion::yawServo()
{
    return *_yaw_servo;
}

Servo& Motion::pitchServo()
{
    return *_pitch_servo;
}

void Motion::moveYaw(int angle)
{
    std::lock_guard<std::recursive_mutex> lock(_mutex);
    _yaw_servo->move(angle);
}

void Motion::moveYawWithSpeed(int angle, int speed)
{
    std::lock_guard<std::recursive_mutex> lock(_mutex);
    _yaw_servo->moveWithSpeed(angle, speed);
}

void Motion::movePitch(int angle)
{
    std::lock_guard<std::recursive_mutex> lock(_mutex);
    _pitch_servo->move(angle);
}

void Motion::movePitchWithSpeed(int angle, int speed)
{
    std::lock_guard<std::recursive_mutex> lock(_mutex);
    _pitch_servo->moveWithSpeed(angle, speed);
}

void Motion::move(int yawAngle, int pitchAngle)
{
    std::lock_guard<std::recursive_mutex> lock(_mutex);
    _yaw_servo->move(yawAngle);
    _pitch_servo->move(pitchAngle);
}

void Motion::moveWithSpeed(int yawAngle, int pitchAngle, int speed)
{
    std::lock_guard<std::recursive_mutex> lock(_mutex);
    _yaw_servo->moveWithSpeed(yawAngle, speed);
    _pitch_servo->moveWithSpeed(pitchAngle, speed);
}

void Motion::streamAnglesTenths(int yawAngleTenths, int pitchAngleTenths)
{
    std::lock_guard<std::recursive_mutex> lock(_mutex);
    if (_yaw_servo->trySyncStreamWith(*_pitch_servo, yawAngleTenths, pitchAngleTenths)) {
        return;
    }
    _yaw_servo->streamAngleTenths(yawAngleTenths);
    _pitch_servo->streamAngleTenths(pitchAngleTenths);
}

void Motion::goHome(int speed)
{
    std::lock_guard<std::recursive_mutex> lock(_mutex);
    _yaw_servo->moveWithSpeed(0, speed);
    _pitch_servo->moveWithSpeed(0, speed);
}

void Motion::stop()
{
    std::lock_guard<std::recursive_mutex> lock(_mutex);
    _yaw_servo->move(_yaw_servo->getCurrentAngle());
    _pitch_servo->move(_pitch_servo->getCurrentAngle());
}

void Motion::lookAtNormalized(float x, float y, int speed)
{
    std::lock_guard<std::recursive_mutex> lock(_mutex);
    auto angles = calculateNormalizedLookAngles(
        x, y, _yaw_servo->getAngleLimit().x, _yaw_servo->getAngleLimit().y, _pitch_servo->getAngleLimit().x, _pitch_servo->getAngleLimit().y);
    moveWithSpeed(angles.yaw, angles.pitch, speed);
}

void Motion::lookAtPoint(float x, float y, float z, int speed)
{
    std::lock_guard<std::recursive_mutex> lock(_mutex);
    auto angles = calculatePointLookAngles(x, y, z);
    moveWithSpeed(angles.yaw, angles.pitch, speed);
}

bool Motion::isMoving()
{
    std::lock_guard<std::recursive_mutex> lock(_mutex);
    return _yaw_servo->isMoving() || _pitch_servo->isMoving();
}

int Motion::getCurrentYawAngle()
{
    std::lock_guard<std::recursive_mutex> lock(_mutex);
    return _yaw_servo->getCurrentAngle();
}

int Motion::getCurrentPitchAngle()
{
    std::lock_guard<std::recursive_mutex> lock(_mutex);
    return _pitch_servo->getCurrentAngle();
}

uitk::Vector2i Motion::getCurrentAngles()
{
    std::lock_guard<std::recursive_mutex> lock(_mutex);
    return uitk::Vector2i(_yaw_servo->getCurrentAngle(), _pitch_servo->getCurrentAngle());
}

void Motion::setTorqueEnabled(bool enabled)
{
    std::lock_guard<std::recursive_mutex> lock(_mutex);
    _yaw_servo->setTorqueEnabled(enabled);
    _pitch_servo->setTorqueEnabled(enabled);
}

void Motion::setAutoTorqueReleaseEnabled(bool enabled)
{
    std::lock_guard<std::recursive_mutex> lock(_mutex);
    _yaw_servo->setAutoTorqueReleaseEnabled(enabled);
    _pitch_servo->setAutoTorqueReleaseEnabled(enabled);
}

void Motion::setAutoAngleSyncEnabled(bool enabled)
{
    std::lock_guard<std::recursive_mutex> lock(_mutex);
    _yaw_servo->setAutoAngleSyncEnabled(enabled);
    _pitch_servo->setAutoAngleSyncEnabled(enabled);
}

void Motion::setModifyLock(bool locked)
{
    std::lock_guard<std::recursive_mutex> lock(_mutex);
    _is_modify_locked = locked;
}

bool Motion::isModifyLocked()
{
    std::lock_guard<std::recursive_mutex> lock(_mutex);
    return _is_modify_locked;
}

bool Motion::isAutoTorqueReleaseEnabled() const
{
    std::lock_guard<std::recursive_mutex> lock(_mutex);
    return (_yaw_servo ? _yaw_servo->isAutoTorqueReleaseEnabled() : false) &&
           (_pitch_servo ? _pitch_servo->isAutoTorqueReleaseEnabled() : false);
}

bool Motion::isAutoAngleSyncEnabled() const
{
    std::lock_guard<std::recursive_mutex> lock(_mutex);
    return (_yaw_servo ? _yaw_servo->isAutoAngleSyncEnabled() : false) &&
           (_pitch_servo ? _pitch_servo->isAutoAngleSyncEnabled() : false);
}
