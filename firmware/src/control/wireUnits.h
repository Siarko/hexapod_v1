#ifndef CONTROL_WIRE_UNITS_H2S_H
#define CONTROL_WIRE_UNITS_H2S_H

#include <math.h>

/*
 * Angles travel as integers in 0.1 deg (telemetry, servoLimits, manualPose, the black box's joints) - one definition
 * (cleanup X-CONST; the simulator: RobotProtocol). Float constants exactly as the copies computed them.
 */
namespace WireFormat {
    /** radians * TENTHS_PER_RADIAN = 0.1 deg */
    const float TENTHS_PER_RADIAN = (float)(1800 / M_PI);
    /** 0.1 deg * RADIANS_PER_TENTH = radians */
    const float RADIANS_PER_TENTH = (float)(M_PI / 1800);
}

#endif
