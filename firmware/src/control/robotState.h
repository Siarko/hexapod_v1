#ifndef ROBOT_STATE_H2S_H
#define ROBOT_STATE_H2S_H

#include <stdint.h>
#include "../diagnostics/boardMode.h"
#include "../gait/gaitPlanner.h"

/*
 * What the robot is doing, for the remotes (WebSocket robotState, see web/remoteMessages.h).
 * Filled by the control loop every tick (a plain copy, no allocation); the web task sends it. No Arduino
 * dependencies, unit tested on the host.
 */
namespace Control {

    /** Parts of a control tick, timed separately (robotState partsUs) */
    enum LoopPart { PART_BATTERY, PART_UI, PART_GAIT, PART_SERVOS, PART_DRAW, PART_DISPLAY_SEND, PART_IMU, PART_COUNT };

    /** How often the web task sends the state, ms - a remote that hears nothing for a few periods locks itself */
    const uint32_t STATE_PERIOD_MS = 200;

    struct RobotState{
        BoardMode::Mode mode = BoardMode::MENU;
        /** WALK_STARTING / MANUAL_STARTING: time until the legs move, ms */
        uint32_t walkStartsInMs = 0;
        /** WALK: the gait found a start pose and drives the legs */
        bool gaitStarted = false;
        Gait::GaitPlanner::Posture posture = Gait::GaitPlanner::RESTING;
        /** WALK: the front legs are up, walking on four (Gait quadruped mode) */
        bool quadruped = false;
        /** WALK: dancing on four legs */
        bool dancing = false;
        float bodyHeight = 0;
        /** Foot lift of the steps now and the highest one possible at this height, mm */
        float stepHeight = 0;
        float maxStepHeight = 0;
        /** 1 = walking at the commanded speed, 0 = blocked */
        float speedScale = 1;
        /** The speed governor's share of the command: 1 = not limited, 0.6 = the legs keep up with 60 % */
        float governorScale = 1;
        /** Body tilt, rad (see Gait::BodyPose) */
        float roll = 0, pitch = 0;
        /** MANUAL: the legs are posed, the robot holds them and takes the remote's poses */
        bool manualHolding = false;
        /** A fresh command from a remote arrived (within Control::TIMEOUT_MS; in MANUAL: a fresh pose) */
        bool controlFresh = false;
        bool batteryValid = false;
        bool batteryLow = false;
        float batteryVolts = 0;
        /** Lowest reading over the last second */
        float batteryMinVolts = 0;
        /** Longest control tick recently, ms, and ticks that overran the period since boot */
        float loopMaxMs = 0;
        uint32_t overruns = 0;
        /** Longest time of each LoopPart over the last display frame (17 ticks), us */
        uint32_t partsUs[PART_COUNT] = {};
        /** Black box (blackbox/blackbox.h): Blackbox::State, file number, bytes written, records lost, marks, write errors */
        uint8_t blackboxState = 0;
        uint32_t blackboxSession = 0;
        uint32_t blackboxBytes = 0;
        uint32_t blackboxDropped = 0;
        uint32_t blackboxMarks = 0;
        uint32_t blackboxErrors = 0;
        /** ESP.getFreeHeap(), bytes */
        uint32_t freeHeap = 0;
        /** The largest free heap block, bytes; each core's idle share over the last second, 1/1000 (SystemStats) */
        uint32_t heapLargest = 0;
        /** The 8-bit capable heap (what malloc uses): free now, the least since boot (bytes); failed allocations since
         * boot, the biggest one that failed (SystemStats::allocFailures); seconds since boot; serial lines dropped */
        uint32_t heap8 = 0;
        uint32_t heapMin = 0;
        uint32_t heapFails = 0;
        uint32_t heapFailMax = 0;
        uint32_t uptimeS = 0;
        uint32_t serialDropped = 0;
        /** The least free stack of loopTask, WebThread, Blackbox, async_tcp, Imu, bytes (0xFFFF = no such task) */
        uint16_t stackFree[5] = {0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF};
        /** What is wrong now (diagnostics/health.h), a bit per Health::Problem */
        uint32_t problems = 0;
        uint16_t idle[2] = {1000, 1000};
        /** The IMU (hardware/imu/imuFrame.h, imuLevel.h): the up vector, tilt (rad), state, roll / pitch (rad, while
         * imuUsable), yaw rate (rad/s); imuValid false: no IMU / no reading. The level reference, the calibration */
        bool imuValid = false;
        float imuUp[3] = {0, 0, 1};
        float imuTilt = 0;
        uint8_t imuState = 0;
        bool imuUsable = false;
        float imuRoll = 0, imuPitch = 0, imuYawRate = 0;
        bool imuLevel = false;
        bool imuLevelAuto = false;          // the reference is this power on's automatic one (not stored)
        uint8_t imuCalState = 0, imuCalReason = 0;
        bool imuCalAuto = false;            // the calibration in progress / last is the automatic one
        /** The servos were cut (Control::TipGuard::Reason, 0 = no) - until walk / manual is picked again; the angle, rad */
        uint8_t servosOff = 0;
        float servosOffAngle = 0;
        /** The levelling (Control::BodyLevel): on, its correction (rad), at the limit, held (no usable IMU) */
        bool levelOn = false;
        float levelRoll = 0, levelPitch = 0;
        bool levelLimited = false, levelFrozen = false;
        /** The floor's slope it measures (BodyLevel::slopeRoll / Pitch - the planner's setFloorSlope), rad */
        float levelSlopeRoll = 0, levelSlopePitch = 0;
    };

    /** Short names for the JSON protocol */
    inline const char* modeName(BoardMode::Mode mode){
        switch(mode){
            case BoardMode::MENU: return "menu";
            case BoardMode::WALK_STARTING: return "walkStarting";
            case BoardMode::MANUAL_STARTING: return "manualStarting";
            case BoardMode::MANUAL: return "manual";
            case BoardMode::WALK: return "walk";
            case BoardMode::CALIBRATION: return "calibration";
            case BoardMode::SERVO_TEST: return "servoTest";
            case BoardMode::SETTINGS: return "settings";
        }
        return "unknown";
    }

    inline const char* postureName(Gait::GaitPlanner::Posture posture){
        switch(posture){
            case Gait::GaitPlanner::RESTING: return "resting";
            case Gait::GaitPlanner::STANDING_UP: return "standingUp";
            case Gait::GaitPlanner::STANDING: return "standing";
            case Gait::GaitPlanner::LYING_DOWN: return "lyingDown";
            case Gait::GaitPlanner::RAISING_LEGS: return "raisingLegs";
            case Gait::GaitPlanner::LOWERING_LEGS: return "loweringLegs";
        }
        return "unknown";
    }

    /** The remote's sticks and STAND UP / LIE DOWN do something only then */
    inline bool acceptsRemote(const RobotState& state){
        return state.mode == BoardMode::WALK && state.gaitStarted;
    }
}

#endif
