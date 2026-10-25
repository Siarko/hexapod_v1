#ifndef BLACKBOX_REPLAY_H2S_H
#define BLACKBOX_REPLAY_H2S_H

#include "record.h"
#include "../control/command.h"
#include "../leg/legMath.h"
#include "../hardware/imu/imuFrame.h"

/*
 * A recording's walk ticks back into GaitDriver input (the gait bench, tools/blackbox_replay.cpp): the planner is
 * deterministic, so the same commands and calibration replay the robot's session exactly. No Arduino.
 */
namespace Blackbox {

    /** The remote's command of a tick as the control loop gave it to GaitDriver (the tempo is not recorded: 0) */
    inline Control::Command replayCommand(const Tick& t, bool& fresh){
        Control::Command command;
        command.leftX = t.sticks[0];
        command.leftY = t.sticks[1];
        command.rightX = t.sticks[2];
        command.rightY = t.sticks[3];
        command.maxSpeed = t.maxSpeed;
        command.stepHeight = t.stepHeight;
        command.active = (t.flags & FLAG_ACTIVE) != 0;
        command.quadruped = (t.flags & FLAG_QUADRUPED) != 0;
        command.dance = (t.flags & FLAG_DANCE) != 0;
        command.tilt = (t.flags2 & FLAG2_TILT) != 0;
        command.level = (t.flags2 & FLAG2_LEVEL) != 0;
        command.receivedMs = t.ms;
        fresh = (t.flags & FLAG_COMMAND_FRESH) != 0;
        return command;
    }

    /**
     * The IMU's reading of a tick as the control loop gave it to GaitDriver::setImu (the up vector, x 30000: its last
     * digit off, LEVEL's replay is close, not exact)
     */
    inline void replayImu(const Tick& t, bool& usable, float& roll, float& pitch){
        ImuFrame::Body b;
        if((t.flags2 & FLAG2_IMU_UP) == 0){
            usable = false;
            roll = pitch = 0;
            return;
        }
        float x = t.imuUpX / 30000.0f, y = t.imuUpY / 30000.0f;
        float z = sqrtf(fmaxf(0.0f, 1 - x * x - y * y));
        b.up[0] = x;
        b.up[1] = y;
        b.up[2] = (t.flags2 & FLAG2_IMU_DOWN) != 0 ? -z : z;
        ImuFrame::describe(b);
        usable = b.usable;
        roll = b.roll;
        pitch = b.pitch;
    }

    /** The calibration in the header: calibration[] per firmware leg, firmwareLeg[] per planner leg */
    inline void replayCalibration(const Header& h, LegMath::Calibration* calibration, int* firmwareLeg){
        const double toRad = 0.017453292519943295;   // as Arduino's DEG_TO_RAD (the bench's first, exact replay)
        for(int i = 0; i < LEGS; i++){
            int leg = h.firmwareLeg[i];
            firmwareLeg[i] = leg;
            calibration[leg].coxaOffset = (float)(h.offsetDeg[i * 3] * toRad);
            calibration[leg].femurOffset = (float)(h.offsetDeg[i * 3 + 1] * toRad);
            calibration[leg].tibiaOffset = (float)(h.offsetDeg[i * 3 + 2] * toRad);
            calibration[leg].coxaInverted = h.inverted[i * 3];
            calibration[leg].femurInverted = h.inverted[i * 3 + 1];
            calibration[leg].tibiaInverted = h.inverted[i * 3 + 2];
        }
    }
}

#endif
