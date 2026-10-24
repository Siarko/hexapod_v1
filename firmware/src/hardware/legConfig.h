#ifndef LEG_CONFIG_H2S_H
#define LEG_CONFIG_H2S_H

#include <Print.h>
#include "../leg/legMath.h"
#include "boardConfig.h"

/*
 * Servo channels and calibration of the six legs. The calibration lives in RAM, starts from the
 * Board::LEGS values (hardware/boardConfig.h) and is overridden by the offsets saved in NVS (flash) by the
 * calibration mode - the inverted directions always come from Board::LEGS.
 */
namespace LegConfig {

    /** Board::LEGS' size */
    const int LEG_COUNT = sizeof(Board::LEGS) / sizeof(Board::LEGS[0]);

    /** [leg][coxa, femur, tibia] servo channels */
    extern const int SERVO_IDS[LEG_COUNT][3];

    /**
     * Firmware leg index (0-5) of each gait planner leg (Gait::RobotGeometry::LEGS order: left front,
     * left middle, left back, right back, right middle, right front), from Board::LEG_AT
     */
    extern const int PLANNER_TO_FIRMWARE_LEG[LEG_COUNT];
    /** Board::LEG_AT names every leg exactly once */
    bool isLegMapValid();

    /** Current calibration (radians), edited in place by the calibration mode */
    extern LegMath::Calibration calibration[LEG_COUNT];

    /**
     * Board::LEGS defaults, then the offsets saved in NVS if there are any.
     * @return true if a saved calibration was loaded
     */
    bool loadCalibration();

    /** Save the current offsets to NVS. @return false if the write failed */
    bool saveCalibration();

    /** Current offsets as Board::LEGS rows - can be pasted into boardConfig.h as new defaults */
    void printCalibration(Print& out);
}

#endif
