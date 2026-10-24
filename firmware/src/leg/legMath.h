#ifndef LEG_MATH_H2S_H
#define LEG_MATH_H2S_H

#include <math.h>
#include "../hardware/servoMath.h"

struct ServoAngles{
    float coxa, femur, tibia;
};

/*
 * IK angles -> servo commands. No Arduino dependencies, unit tested on the host (pio test -e native).
 */
namespace LegMath {

    const float RAD_TO_DEG_F = 57.2957795f;
    const float DEG_TO_RAD_F = 0.0174532925f;

    /** Mounting of the three servos of a leg */
    struct Calibration{
        /** Servo command at geometric angle 0, radians */
        float coxaOffset, femurOffset, tibiaOffset;
        /** Servo mounted the other way round: its angle grows when the geometric angle shrinks */
        bool coxaInverted, femurInverted, tibiaInverted;
    };

    /** Joint index used by the calibration tools: 0 coxa, 1 femur, 2 tibia */
    inline float& offset(Calibration& c, int joint){
        return joint == 0 ? c.coxaOffset : joint == 1 ? c.femurOffset : c.tibiaOffset;
    }
    inline float offset(const Calibration& c, int joint){
        return joint == 0 ? c.coxaOffset : joint == 1 ? c.femurOffset : c.tibiaOffset;
    }

    /**
     * +1 or -1: how the servo command changes when the geometric angle grows. The femur servo turns
     * against the geometric femur angle in the standard mounting, the inverted flags flip a joint.
     */
    inline float direction(const Calibration& c, int joint){
        switch(joint){
            case 0: return c.coxaInverted ? -1.0f : 1.0f;
            case 1: return c.femurInverted ? 1.0f : -1.0f;
            default: return c.tibiaInverted ? -1.0f : 1.0f;
        }
    }

    /**
     * Geometric joint angles from IK (radians) to servo commands (degrees, 0..Board::SERVO_RANGE_DEG):
     * servo = offset + direction * angle.
     * @return false if any angle is not a number (target out of reach) or outside the servo travel -
     *         the leg must not move at all then: moving only some joints would put the foot elsewhere
     */
    inline bool toServoAngles(float coxa, float femur, float tibia, const Calibration& c, ServoAngles& out){
        out.coxa = (c.coxaOffset + direction(c, 0) * coxa) * RAD_TO_DEG_F;
        out.femur = (c.femurOffset + direction(c, 1) * femur) * RAD_TO_DEG_F;
        out.tibia = (c.tibiaOffset + direction(c, 2) * tibia) * RAD_TO_DEG_F;
        return ServoMath::isInRange(out.coxa) && ServoMath::isInRange(out.femur) && ServoMath::isInRange(out.tibia);
    }
}

#endif
