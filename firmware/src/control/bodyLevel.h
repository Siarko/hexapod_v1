#ifndef CONTROL_BODY_LEVEL_H2S_H
#define CONTROL_BODY_LEVEL_H2S_H

#include <math.h>

/*
 * Body levelling with the IMU (docs/levelling-plan.md): the tilt to give the planner (relative to the floor - its
 * setBodyTilt) so that the body has the wanted tilt relative to gravity - on a slope of a the body relative to the
 * floor is -a; the legs' sag under load comes out the same way. An integrator on the error between the wanted and the
 * measured tilt, slow on purpose (the servos and the DMP lag; the body rocks while walking). No Arduino - host tested
 * (test_body_level).
 *
 * Roll / pitch as Gait::BodyPose (roll > 0 = the right side down, pitch > 0 = the front up), rad; each axis on its own
 * (the tilts are small: <= 20 deg).
 */
namespace Control {

    class BodyLevel{
    public:
        /** The integrator's rate, 1/s: an error of e corrects by RATE * e a second (settles in ~1-2 s) */
        static constexpr float RATE = 1.5f;
        /** Errors below this are not corrected - the IMU's noise, the body's rocking, rad (0.5 deg) */
        static constexpr float DEAD_BAND = 0.008726646f;
        /** The planner is behind the command by more than this: it can't follow - no further that way, rad (1 deg) */
        static constexpr float FOLLOW_TOLERANCE = 0.017453293f;

        struct Input{
            /** LEVEL on (the remote's toggle) */
            bool on = false;
            /** The planner levels now: STANDING (walking too), not dancing; lying / resting = reset */
            bool standing = false;
            bool lying = false;
            /** The wanted tilt: with LEVEL on relative to gravity (the stick), off relative to the floor */
            float wantRoll = 0, wantPitch = 0;
            /** The IMU's tilt relative to gravity; usable = a reading, upright enough for roll / pitch */
            bool imuUsable = false;
            float measuredRoll = 0, measuredPitch = 0;
            /** The planner's own tilt now (it follows the command at its rate, within its reach) */
            float poseRoll = 0, posePitch = 0;
            /** The planner's limit: roll and pitch together at most this (GaitConfig::maxTilt) */
            float maxTilt = 0.34906585f;
            float dt = 0.02f;
        };

        /** The correction added to the wanted tilt (the slope's and the sag's opposite), rad */
        float correctionRoll = 0, correctionPitch = 0;
        /** A slope beyond range: the command at the limit, or the planner can't follow it (its legs' reach) */
        bool limited = false;
        /** The correction is held (no usable IMU reading) */
        bool frozen = false;

        void reset(){
            correctionRoll = correctionPitch = 0;
            limited = false;
            frozen = false;
            commandRoll = commandPitch = 0;
        }

        /** One control tick: the tilt to give the planner (setBodyTilt), into roll / pitch */
        void update(const Input& in, float& roll, float& pitch){
            if(!in.on || in.lying){
                reset();   // off: the stick straight through (relative to the floor); lying: the next floor may differ
                roll = in.wantRoll;
                pitch = in.wantPitch;
                return;
            }
            frozen = !in.imuUsable;
            bool blocked = false;
            if(in.standing && in.imuUsable){
                correctionRoll += step(in.wantRoll - in.measuredRoll, commandRoll - in.poseRoll, in.dt, blocked);
                correctionPitch += step(in.wantPitch - in.measuredPitch, commandPitch - in.posePitch, in.dt, blocked);
            }
            roll = in.wantRoll + correctionRoll;
            pitch = in.wantPitch + correctionPitch;
            // the planner's limit: the command's length; the correction kept within it (no winding up past it)
            float length = sqrtf(roll * roll + pitch * pitch);
            limited = blocked || length > in.maxTilt;
            if(length > in.maxTilt){
                roll *= in.maxTilt / length;
                pitch *= in.maxTilt / length;
                correctionRoll = roll - in.wantRoll;
                correctionPitch = pitch - in.wantPitch;
            }
            commandRoll = roll;
            commandPitch = pitch;
        }

    private:
        /** The last command (to see whether the planner follows it) */
        float commandRoll = 0, commandPitch = 0;

        /**
         * One axis: the integrator's step for the error (wanted - measured) beyond the dead band - none where the planner
         * lags the command (`lag` = command - pose) the same way: it can't follow, pushing further only winds up
         */
        static float step(float error, float lag, float dt, bool& blocked){
            float beyond = fabsf(error) - DEAD_BAND;
            if(beyond <= 0){
                return 0;
            }
            float e = error > 0 ? beyond : -beyond;
            if(fabsf(lag) > FOLLOW_TOLERANCE && (lag > 0) == (e > 0)){
                blocked = true;
                return 0;
            }
            return RATE * e * dt;
        }
    };
}

#endif
