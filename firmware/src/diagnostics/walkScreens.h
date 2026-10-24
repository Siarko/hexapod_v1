#ifndef DIAGNOSTICS_WALK_SCREENS_H2S_H
#define DIAGNOSTICS_WALK_SCREENS_H2S_H

#include "U8g2lib.h"
#include "../control/command.h"
#include "../control/controlLoop.h"
#include "../control/gaitDriver.h"
#include "../control/robotController.h"

/** The OLED in walk / manual mode (cleanup F-INO - they were in Hexapod.ino); the menu is BoardUi's */
namespace WalkScreens {
    /** WALK: battery, Wi-Fi, the remote's sticks, posture / height / legs in the air / speed, loop timing */
    void drawWalk(U8G2& display, const Control::Command& command, bool fresh, const GaitDriver::Driver& gaitDriver,
                  const Control::RobotController& robotController, const ControlLoop& controlLoop);
    /** MANUAL (and WALK while the legs step back to the gait) */
    void drawManual(U8G2& display, bool fresh, const Control::RobotController& robotController,
                    const ControlLoop& controlLoop);
}

#endif
