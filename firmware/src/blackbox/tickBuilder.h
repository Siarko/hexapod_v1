#ifndef BLACKBOX_TICK_BUILDER_H2S_H
#define BLACKBOX_TICK_BUILDER_H2S_H

#include <math.h>
#include "record.h"
#include "../control/command.h"
#include "../control/telemetry.h"
#include "../gait/gaitPlanner.h"
#include "../hardware/imu/imuFrame.h"

namespace Blackbox {

    /** What a tick record is made of besides the planner (Hexapod.ino gathers it) */
    struct TickSource{
        uint8_t mode = 0;               // BoardMode::Mode
        uint32_t ms = 0;
        /** What the servos were told this tick; nullptr = the gait has not started */
        const Control::TelemetrySample* sample = nullptr;
        /** The remote's command in effect and whether it was fresh */
        Control::Command command;
        bool fresh = false;
        bool dancing = false, manualDriver = false, gaitStarted = false;
        bool batteryValid = false, batteryLow = false;
        float batteryVolts = 0;
        /** The tick's work so far, us; records the black box lost since boot */
        uint32_t workUs = 0, dropped = 0;
        /** The IMU's reading (nullptr / not valid = none) */
        const ImuFrame::Body* imu = nullptr;
    };

    inline float clampTo(float value, float low, float high){
        return value < low ? low : value > high ? high : value;
    }

    /** One tick record (cleanup F-INO - it was built in Hexapod.ino); pure, host tested */
    inline void buildTick(const Gait::GaitPlanner& planner, const TickSource& s, Tick& t){
        t.mode = s.mode;
        t.ms = s.ms;
        t.posture = planner.getPosture();
        if(s.sample != nullptr){
            t.swinging = s.sample->swinging;
            t.driven = s.sample->driven;
            for(int j = 0; j < Control::TELEMETRY_LEGS * 3; j++){
                t.joints[j] = tenthsOfDegree(s.sample->joints[j]);
            }
        }
        const Control::Command& command = s.command;
        t.flags = (s.fresh ? FLAG_COMMAND_FRESH : 0) | (command.active ? FLAG_ACTIVE : 0)
            | (command.quadruped ? FLAG_QUADRUPED : 0) | (s.dancing ? FLAG_DANCE : 0)
            | (s.manualDriver ? FLAG_MANUAL_DRIVER : 0)
            | (s.batteryValid ? FLAG_BATTERY_VALID : 0) | (s.batteryLow ? FLAG_BATTERY_LOW : 0)
            | (s.gaitStarted ? FLAG_GAIT_STARTED : 0);
        t.sticks[0] = stick(command.leftX);
        t.sticks[1] = stick(command.leftY);
        t.sticks[2] = stick(command.rightX);
        t.sticks[3] = stick(command.rightY);
        t.maxSpeed = command.maxSpeed > 255 ? 255 : command.maxSpeed;
        t.stepHeight = command.stepHeight > 255 ? 255 : command.stepHeight;
        t.speedScale = (uint16_t)lroundf(planner.getSpeedScale() * 1000);
        t.stabilityMargin = (int16_t)lroundf(clampTo(planner.getStabilityMargin() * 10, -32767, 32767));
        t.pose[0] = planner.getPose().x;
        t.pose[1] = planner.getPose().y;
        t.pose[2] = planner.getPose().z;
        t.pose[3] = planner.getPose().yaw;
        t.roll = halfDegrees(planner.getPose().roll);
        t.pitch = halfDegrees(planner.getPose().pitch);
        if(s.batteryValid){
            t.batteryMv = saturate16(lroundf(s.batteryVolts * 1000));
        }
        t.workUs = saturate16(s.workUs);
        t.dropped = saturate8(s.dropped);
        t.governor = (uint8_t)lroundf(clampTo(planner.getGovernorScale(), 0, 1.27f) * 200);
        t.flags2 = (command.tilt ? FLAG2_TILT : 0) | (command.level ? FLAG2_LEVEL : 0);
        t.crawlNext = (int8_t)planner.getCrawlNext();
        t.velocity[0] = (int16_t)lroundf(clampTo(planner.getCommandVx() * 10, -32767, 32767));
        t.velocity[1] = (int16_t)lroundf(clampTo(planner.getCommandVy() * 10, -32767, 32767));
        t.velocity[2] = (int16_t)lroundf(clampTo(planner.getCommandYawRate() * 1000, -32767, 32767));
        t.heightSpeed = (int16_t)lroundf(clampTo(planner.getHeightSpeed() * 10, -32767, 32767));
        if(s.imu != nullptr && s.imu->valid){
            t.flags2 |= FLAG2_IMU_UP | (s.imu->up[2] < 0 ? FLAG2_IMU_DOWN : 0);
            t.imuUpX = (int16_t)lroundf(clampTo(s.imu->up[0] * 30000, -30000, 30000));
            t.imuUpY = (int16_t)lroundf(clampTo(s.imu->up[1] * 30000, -30000, 30000));
            t.imuYawRate = (int16_t)lroundf(clampTo(s.imu->yawRate * 1000, -32767, 32767));
        }
    }
}

#endif
