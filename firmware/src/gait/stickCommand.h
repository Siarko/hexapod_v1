#ifndef GAIT_STICK_COMMAND_H2S_H
#define GAIT_STICK_COMMAND_H2S_H

#include "gaitMath.h"

namespace Gait {

    /**
     * Remote sticks -> what the planner gets: the body velocity and, in stick mode TILT, the body tilt. The robot's
     * mapping (user, 2026-10-19): left y = forward / back, left x = turn (right = clockwise); right x = sideways (crab,
     * right = +X), right y = body height; the walking speed (left y, right x) is limited as a whole, the height rate on
     * its own. Stick mode TILT: the right stick's deflection is the body's roll (right = the right side down) and
     * pitch (forward = the front down) - no crab, no height. Dancing: no walking, no turning, the right stick tilts.
     *
     * Shared by GaitDriver and the simulator's FreeGait - port of pl.siarko.robot.gait.StickCommand (keep both in
     * sync; test_gait_driver and StickCommandTest pin the same cases).
     */
    struct StickCommand{
        /** A stick axis goes -AXIS_MAX..AXIS_MAX */
        static const int AXIS_MAX = 100;
        /** Stick values within +-DEADZONE count as 0 - a released web joystick may not return exactly 0 */
        static const int DEADZONE = 5;
        /** Walking speed with the stick fully out (any direction) when the remote sets no limit, mm/s */
        static constexpr float MAX_SPEED = 160.0f;
        /** Lowest speed limit the remote can set, mm/s */
        static constexpr float MIN_SPEED_LIMIT = 20.0f;
        /** rad/s at full left x */
        static constexpr float MAX_YAW_RATE = 0.6f;
        /** Body height rate at full right y, mm/s */
        static constexpr float MAX_HEIGHT_RATE = 20.0f;
        /** Body tilt at full stick in stick mode TILT, rad (the planner's maxTilt) */
        static constexpr float MAX_TILT = (float)(20 * M_PI / 180);

        /** Body velocity: mm/s along body X (right) / Y (forward), height mm/s, rad/s (counter-clockwise) */
        float vx = 0, vy = 0, vz = 0, yawRate = 0;
        /** Stick mode TILT (or dancing): the body tilt wanted, rad; 0 otherwise */
        float roll = 0, pitch = 0;

        /** One axis -AXIS_MAX..AXIS_MAX -> -1..1, the dead zone 0 */
        static float axis(int value){
            if(value > -DEADZONE && value < DEADZONE){
                return 0;
            }
            return (float)value / AXIS_MAX;
        }

        /** Walking speed at full stick: the remote's limit within MIN_SPEED_LIMIT..MAX_SPEED, MAX_SPEED if not set (<= 0) */
        static float speedLimit(int maxSpeed){
            if(maxSpeed <= 0){
                return MAX_SPEED;
            }
            float limit = (float)maxSpeed;
            return limit < MIN_SPEED_LIMIT ? MIN_SPEED_LIMIT : limit > MAX_SPEED ? MAX_SPEED : limit;
        }

        /**
         * @param maxSpeed the remote's speed limit, mm/s (<= 0: not set)
         * @param tilt     stick mode TILT
         * @param dance    dancing (on four legs, the planner can dance): on the spot, the right stick tilts
         */
        StickCommand& set(int leftX, int leftY, int rightX, int rightY, int maxSpeed, bool tilt, bool dance){
            float limit = speedLimit(maxSpeed);
            if(tilt || dance){
                roll = axis(rightX) * MAX_TILT;
                pitch = -axis(rightY) * MAX_TILT;
                vx = 0;
                vz = 0;
                vy = dance ? 0 : axis(leftY) * limit;
                yawRate = dance ? 0 : -axis(leftX) * MAX_YAW_RATE;
                return *this;
            }
            roll = pitch = 0;
            vx = axis(rightX) * limit;   // crab
            vy = axis(leftY) * limit;
            // forward and sideways together (two sticks, or a square web joystick): limit the speed, not each axis
            float speed = (float)GaitMath::sqrt(vx * vx + vy * vy);
            if(speed > limit){
                vx *= limit / speed;
                vy *= limit / speed;
            }
            vz = axis(rightY) * MAX_HEIGHT_RATE;
            yawRate = -axis(leftX) * MAX_YAW_RATE;
            return *this;
        }
    };
}

#endif
