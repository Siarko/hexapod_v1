#ifndef LEG_CONFIG_H2S_H
#define LEG_CONFIG_H2S_H

#include <Print.h>
#include "../leg/legMath.h"

/*
 * Servo channels and calibration of the six legs. The calibration lives in RAM, starts from the
 * hardware.h values and is overridden by the offsets saved in NVS (flash) by the calibration mode -
 * the INVERT_* directions always come from hardware.h.
 */
namespace LegConfig {

    const int LEG_COUNT = 6;

    /** [leg][coxa, femur, tibia] servo channels */
    extern const int SERVO_IDS[LEG_COUNT][3];

    /**
     * Firmware leg index (0-5) of each gait planner leg (Gait::RobotGeometry::LEGS order: left front,
     * left middle, left back, right back, right middle, right front), from the LEG_* positions in hardware.h
     */
    extern const int PLANNER_TO_FIRMWARE_LEG[LEG_COUNT];
    /** The LEG_* positions in hardware.h name every leg exactly once */
    bool isLegMapValid();

    /** Current calibration (radians), edited in place by the calibration mode */
    extern LegMath::Calibration calibration[LEG_COUNT];

    /**
     * hardware.h defaults, then the offsets saved in NVS if there are any.
     * @return true if a saved calibration was loaded
     */
    bool loadCalibration();

    /** Save the current offsets to NVS. @return false if the write failed */
    bool saveCalibration();

    /** Current offsets in the hardware.h format - can be pasted there as new defaults */
    void printCalibration(Print& out);
}

#endif
