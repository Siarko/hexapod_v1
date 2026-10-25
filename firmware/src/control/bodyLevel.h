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
        /**
         * The response check: once the planner's pose has moved RESPONSE_SPAN towards the correction (and at least
         * RESPONSE_TIME passed - the servos and the IMU lag), the measured tilt must have moved at least MIN_RESPONSE of
         * it. Else the body does not answer - the floor turns with it (a board held in hands: 00061, the measured
         * pitch stayed at -0.88 deg while the pose went 0 -> 5 deg) or the IMU does not see the body: that move is
         * taken back and the axis stops until the measurement moves RESUME by itself (the floor tilted)
         */
        static constexpr float RESPONSE_SPAN = 0.05235988f;   // 3 deg
        static constexpr float RESPONSE_TIME = 0.5f;
        static constexpr float MIN_RESPONSE = 0.3f;
        static constexpr float RESUME = 0.017453293f;          // 1 deg
        /**
         * The floor's slope estimate's time constant, s: the measured tilt less the planner's, smoothed (the body rocks
         * while walking; the servos and the IMU lag the pose)
         */
        static constexpr float SLOPE_TIME = 0.5f;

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
        /** An axis stopped by the response check: the body does not answer the correction */
        bool noResponse = false;
        /**
         * The floor's slope relative to gravity (the planner's setFloorSlope - the stability checks take the centre of
         * mass downhill of the body), rad as BodyPose; 0 while LEVEL is off, held while not standing / no IMU
         */
        float slopeRoll = 0, slopePitch = 0;

        void reset(){
            correctionRoll = correctionPitch = 0;
            limited = false;
            frozen = false;
            noResponse = false;
            slopeRoll = slopePitch = 0;
            commandRoll = commandPitch = 0;
            rollAxis = Axis();
            pitchAxis = Axis();
        }

        /** One control tick: the tilt to give the planner (setBodyTilt), into outRoll / outPitch */
        void update(const Input& in, float& outRoll, float& outPitch){
            if(!in.on || in.lying){
                reset();   // off: the stick straight through (relative to the floor); lying: the next floor may differ
                outRoll = in.wantRoll;
                outPitch = in.wantPitch;
                return;
            }
            frozen = !in.imuUsable;
            bool blocked = false;
            if(in.standing && in.imuUsable){
                // the floor relative to gravity = the body relative to gravity less the body relative to the floor
                // (per axis: the tilts are small)
                float k = fminf(1.0f, in.dt / SLOPE_TIME);
                slopeRoll += (in.measuredRoll - in.poseRoll - slopeRoll) * k;
                slopePitch += (in.measuredPitch - in.posePitch - slopePitch) * k;
                bool unanswered = false;
                step(rollAxis, correctionRoll, in.wantRoll, in.measuredRoll, commandRoll, in.poseRoll, in.dt, blocked,
                        unanswered);
                step(pitchAxis, correctionPitch, in.wantPitch, in.measuredPitch, commandPitch, in.posePitch, in.dt, blocked,
                        unanswered);
                noResponse = unanswered;
            }
            outRoll = in.wantRoll + correctionRoll;
            outPitch = in.wantPitch + correctionPitch;
            // the planner's limit: the command's length; the correction kept within it (no winding up past it)
            float length = sqrtf(outRoll * outRoll + outPitch * outPitch);
            limited = blocked || length > in.maxTilt;
            if(length > in.maxTilt){
                outRoll *= in.maxTilt / length;
                outPitch *= in.maxTilt / length;
                correctionRoll = outRoll - in.wantRoll;
                correctionPitch = outPitch - in.wantPitch;
            }
            commandRoll = outRoll;
            commandPitch = outPitch;
        }

    private:
        /** One axis' response check: the window since the pose / measurement / correction at its start */
        struct Axis{
            bool watching = false;
            float sign = 0;
            float elapsed = 0;
            float pose0 = 0, measured0 = 0, correction0 = 0;
            bool stopped = false;
            float stoppedAt = 0;
        };

        Axis rollAxis, pitchAxis;
        /** The last command (to see whether the planner follows it) */
        float commandRoll = 0, commandPitch = 0;

        /**
         * One axis: the integrator's step on the error (wanted - measured) beyond the dead band - none where the planner
         * lags the command (command - pose) the same way: it can't follow, pushing further only winds up (`blocked`);
         * none where the body does not answer (the response check above, `unanswered`)
         */
        static void step(Axis& a, float& correction, float want, float measured, float command, float pose, float dt,
                bool& blocked, bool& unanswered){
            float error = want - measured;
            float beyond = fabsf(error) - DEAD_BAND;
            if(beyond <= 0){
                a.watching = false;
                a.stopped = false;
                return;
            }
            float sign = error > 0 ? 1.0f : -1.0f;
            if(a.stopped){
                if(fabsf(measured - a.stoppedAt) < RESUME){
                    unanswered = true;
                    return;
                }
                a.stopped = false;   // the floor moved: try again
                a.watching = false;
            }
            float lag = command - pose;
            if(fabsf(lag) > FOLLOW_TOLERANCE && (lag > 0) == (sign > 0)){
                blocked = true;
                return;
            }
            if(!a.watching || a.sign != sign){
                a.watching = true;
                a.sign = sign;
                a.elapsed = 0;
                a.pose0 = pose;
                a.measured0 = measured;
                a.correction0 = correction;
            }
            a.elapsed += dt;
            float moved = (pose - a.pose0) * sign;
            if(moved > RESPONSE_SPAN && a.elapsed >= RESPONSE_TIME){
                if((measured - a.measured0) * sign < MIN_RESPONSE * moved){
                    correction = a.correction0;   // it did nothing: take it back
                    a.stopped = true;
                    a.stoppedAt = measured;
                    a.watching = false;
                    unanswered = true;
                    return;
                }
                a.elapsed = 0;   // it answers: the next window
                a.pose0 = pose;
                a.measured0 = measured;
                a.correction0 = correction;
            }
            correction += RATE * sign * beyond * dt;
        }
    };
}

#endif
