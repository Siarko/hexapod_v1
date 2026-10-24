#ifndef CONTROL_STATE_SNAPSHOT_H2S_H
#define CONTROL_STATE_SNAPSHOT_H2S_H

#include "robotState.h"
#include "gaitDriver.h"
#include "../hardware/batteryMath.h"

namespace Control {

    /**
     * robotState from the gait and the battery (cleanup F-INO - it was Hexapod.ino's postState); the loop timing, the
     * black box and the heap the caller adds. Pure, host tested (test_control).
     */
    inline void fillGaitState(RobotState& state, const GaitDriver::Driver& gait, bool controlFresh, bool manualHolding){
        state.gaitStarted = gait.isStarted();
        const Gait::GaitPlanner& planner = gait.getPlanner();
        state.posture = planner.getPosture();
        state.quadruped = planner.isQuadruped();
        state.dancing = gait.isDancing();
        state.bodyHeight = planner.getPose().z;
        state.speedScale = planner.getSpeedScale();
        state.governorScale = planner.getGovernorScale();
        state.roll = planner.getPose().roll;
        state.pitch = planner.getPose().pitch;
        state.stepHeight = planner.getConfig().stepHeight;
        state.maxStepHeight = gait.getMaxStepHeight();
        state.controlFresh = controlFresh;
        state.manualHolding = manualHolding;
    }

    inline void fillBatteryState(RobotState& state, const Battery::Monitor& battery){
        state.batteryValid = battery.isValid();
        state.batteryLow = battery.isLow();
        state.batteryVolts = battery.getVolts();
        state.batteryMinVolts = battery.getMinVolts();
    }
}

#endif
