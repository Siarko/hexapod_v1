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

    /** Mounting of the three servos of a leg */
    struct Calibration{
        /** Servo command at geometric angle 0, radians */
        float coxaOffset, femurOffset, tibiaOffset;
        /** Servo mounted the other way round: its angle grows when the geometric angle shrinks */
        bool coxaInverted, femurInverted, tibiaInverted;
    };

    /**
     * Geometric joint angles from IK (radians) to servo commands (degrees, 0..SERVO_MOVEMENT_ANGLE):
     * servo = offset + direction * angle. The femur servo turns against the geometric femur angle in the
     * standard mounting, the inverted flags flip a joint relative to that.
     * @return false if any angle is not a number (target out of reach) or outside the servo travel -
     *         the leg must not move at all then: moving only some joints would put the foot elsewhere
     */
    inline bool toServoAngles(float coxa, float femur, float tibia, const Calibration& c, ServoAngles& out){
        float coxaDirection = c.coxaInverted ? -1.0f : 1.0f;
        float femurDirection = c.femurInverted ? 1.0f : -1.0f;
        float tibiaDirection = c.tibiaInverted ? -1.0f : 1.0f;
        out.coxa = (c.coxaOffset + coxaDirection * coxa) * RAD_TO_DEG_F;
        out.femur = (c.femurOffset + femurDirection * femur) * RAD_TO_DEG_F;
        out.tibia = (c.tibiaOffset + tibiaDirection * tibia) * RAD_TO_DEG_F;
        return ServoMath::isInRange(out.coxa) && ServoMath::isInRange(out.femur) && ServoMath::isInRange(out.tibia);
    }
}

#endif
