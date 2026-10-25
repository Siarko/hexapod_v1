#ifndef CONTROL_TIP_GUARD_H2S_H
#define CONTROL_TIP_GUARD_H2S_H

#include <math.h>
#include <stdint.h>

/*
 * The servos off when the robot tips over (user, 2026-10-25: "so the motors don't try to burn themselves"): the IMU's
 * tilt beyond MAX_TILT, or - walking - more than MAX_DEVIATION from the tilt the gait commands, for HOLD_MS (a bump is
 * shorter). The caller cuts the servos' signal (as after power on: loose) and goes to the menu. No Arduino - host tested
 * (test_tip_guard).
 */
namespace Control {

    class TipGuard{
    public:
        /** Tipped over / upside down, rad (45 deg - the body never tilts beyond ~20 on purpose) */
        static constexpr float MAX_TILT = 0.7853982f;
        /** Walking: this far from the commanded tilt - a tilt the gait does not hold, rad (30 deg) */
        static constexpr float MAX_DEVIATION = 0.5235988f;
        static const uint32_t HOLD_MS = 300;

        enum Reason : uint8_t { NONE = 0, TIPPED = 1, DEVIATION = 2 };

        static const char* reasonName(Reason r){
            return r == TIPPED ? "tipped" : r == DEVIATION ? "tiltNotHeld" : "";
        }

        /** Why it tripped last (NONE: not yet), and the tilt / deviation then, rad */
        Reason reason = NONE;
        float angle = 0;

        /**
         * One control tick. @param driving the servos are driven (walk / manual); walking: the deviation counts too
         * @param up the IMU's up vector in the body frame (nullptr = no reading)
         * @param roll, pitch the commanded body tilt (Gait::BodyPose)
         * @return true when it trips (once - the caller cuts the servos); again only after a tick not driving
         */
        bool update(bool driving, bool walking, const float* up, float roll, float pitch, uint32_t nowMs){
            if(!driving){
                bad = false;
                tripped = false;
                return false;
            }
            if(tripped || up == nullptr){
                bad = false;
                return false;
            }
            float tilt = acosf(clamp(up[2]));
            // the commanded body's up vector (roll, then pitch - imuFrame.h)
            float c[3] = {-sinf(roll) * cosf(pitch), sinf(pitch), cosf(roll) * cosf(pitch)};
            float deviation = acosf(clamp(up[0] * c[0] + up[1] * c[1] + up[2] * c[2]));
            Reason now = tilt > MAX_TILT ? TIPPED : walking && deviation > MAX_DEVIATION ? DEVIATION : NONE;
            if(now == NONE){
                bad = false;
                return false;
            }
            if(!bad){
                bad = true;
                badSince = nowMs;
            }
            if(nowMs - badSince < HOLD_MS){
                return false;
            }
            tripped = true;
            reason = now;
            angle = now == TIPPED ? tilt : deviation;
            return true;
        }

    private:
        bool bad = false;
        bool tripped = false;
        uint32_t badSince = 0;

        static float clamp(float v){
            return v < -1 ? -1 : v > 1 ? 1 : v;
        }
    };
}

#endif
