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

    /**
     * Geometric joint angles from IK plus per-servo calibration offsets (all radians) to servo commands
     * (degrees, 0..SERVO_MOVEMENT_ANGLE).
     * @return false if any angle is not a number (target out of reach) or outside the servo travel -
     *         the leg must not move at all then: moving only some joints would put the foot elsewhere
     */
    inline bool toServoAngles(float coxa, float femur, float tibia,
                              float coxaOffset, float femurOffset, float tibiaOffset,
                              ServoAngles& out){
        out.coxa = (coxa + coxaOffset) * RAD_TO_DEG_F;
        out.femur = (-femur + femurOffset) * RAD_TO_DEG_F;
        out.tibia = (tibia + tibiaOffset) * RAD_TO_DEG_F;
        return ServoMath::isInRange(out.coxa) && ServoMath::isInRange(out.femur) && ServoMath::isInRange(out.tibia);
    }
}

#endif
