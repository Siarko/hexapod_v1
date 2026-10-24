#ifndef GAIT_SERVO_LIMITS_H2S_H
#define GAIT_SERVO_LIMITS_H2S_H

#include "legKinematics.h"
#include "../leg/legMath.h"

namespace Gait {

    /**
     * The robot's real servo travel in the planner's joint angles, from the calibration:
     * servo = offset + direction * angle must stay within 0..Board::SERVO_RANGE_DEG (LegMath).
     * The firmware leg frame has the coxa servo centre at angle 0, the planner's at mount.coxaCenter:
     * planner coxa = firmware coxa + coxaCenter.
     */
    inline JointLimits limitsFromCalibration(const LegMath::Calibration& calibration, const LegMount& mount){
        JointLimits limits;
        const float rangeRad = ServoMath::RANGE_DEG * LegMath::DEG_TO_RAD_F;
        for(int j = 0; j < 3; j++){
            float offset = LegMath::offset(calibration, j);
            float direction = LegMath::direction(calibration, j);
            // angles at servo command 0 and at the end of the travel
            float a = (0.0f - offset) / direction;
            float b = (rangeRad - offset) / direction;
            limits.center[j] = (a + b) / 2;
            limits.half[j] = fabsf(b - a) / 2;
        }
        limits.center[0] += mount.coxaCenter;
        return limits;
    }

    /** Planner joint angles of leg `mount` -> geometric angles the firmware calibration is defined for */
    inline JointAngles toFirmwareAngles(const JointAngles& planner, const LegMount& mount){
        JointAngles firmware;
        firmware.set(planner.coxa - mount.coxaCenter, planner.femur, planner.tibia);
        return firmware;
    }
}

#endif
