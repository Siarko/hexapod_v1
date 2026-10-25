#ifndef CONTROL_COMMAND_H2S_H
#define CONTROL_COMMAND_H2S_H

#include <stdint.h>

/*
 * Control input from the remote (WebSocket controlUpdate). No Arduino dependencies, unit tested on the host.
 */
namespace Control {

    /** Joystick range of the protocol */
    const int AXIS_MAX = 100;
    /**
     * A command older than this no longer counts: the robot falls back to the neutral command.
     * The remote has to keep sending (>= 5 Hz) while it controls the robot - a lost connection must
     * stop the robot, not keep it walking.
     */
    const uint32_t TIMEOUT_MS = 500;

    struct Command{
        /** -AXIS_MAX..AXIS_MAX */
        int leftX = 0, leftY = 0, rightX = 0, rightY = 0;
        /** Walking speed at full stick, mm/s, as set on the remote; 0 = not given (the robot's maximum) */
        int maxSpeed = 0;
        /** Foot lift of the steps as set on the remote, mm; 0 = not given (the planner keeps its own) */
        int stepHeight = 0;
        /** The remote's ON/OFF: true = stand up and walk, false = lie down and rest */
        bool active = false;
        /** The remote's stick mode: the right stick tilts the body (roll / pitch) instead of sideways / height */
        bool tilt = false;
        /** The remote's 4 LEGS: the front legs up, walking on the other four (Gait quadruped mode) */
        bool quadruped = false;
        /** The remote's DANCE (four legs): claws and body to the beat, the right stick tilts; tempo in bpm (0 = not given) */
        bool dance = false;
        int tempo = 0;
        /** The remote's LEVEL: the IMU keeps the body level (Control::BodyLevel); the TILT stick relative to gravity */
        bool level = false;
        /** millis() when it arrived */
        uint32_t receivedMs = 0;
    };

    inline int clampAxis(int value){
        return value < -AXIS_MAX ? -AXIS_MAX : value > AXIS_MAX ? AXIS_MAX : value;
    }

    /**
     * Command from untrusted packet values: axes clamped to the protocol range. maxSpeed and stepHeight are
     * passed on as is (negative -> 0) - the gait driver clamps them to its own ranges.
     */
    inline Command fromPacket(int leftX, int leftY, int rightX, int rightY, uint32_t nowMs, int maxSpeed = 0,
                              bool active = true, int stepHeight = 0, bool tilt = false, bool quadruped = false,
                              bool dance = false, int tempo = 0){
        Command command;
        command.dance = dance;
        command.tempo = tempo > 0 ? tempo : 0;
        command.tilt = tilt;
        command.quadruped = quadruped;
        command.maxSpeed = maxSpeed > 0 ? maxSpeed : 0;
        command.stepHeight = stepHeight > 0 ? stepHeight : 0;
        command.active = active;
        command.leftX = clampAxis(leftX);
        command.leftY = clampAxis(leftY);
        command.rightX = clampAxis(rightX);
        command.rightY = clampAxis(rightY);
        command.receivedMs = nowMs;
        return command;
    }

    /**
     * Age of something received at receivedMs, ms - negative if it arrived after nowMs was read (the loop
     * reads the time first, the mailbox later; unsigned, such a command was ~49 days old and counted as stale
     * for one tick - the black box showed it about once a second, 2026-10-19). Wraps with millis() like
     * the unsigned difference.
     */
    inline int32_t ageMs(uint32_t receivedMs, uint32_t nowMs){
        return (int32_t)(nowMs - receivedMs);
    }

    inline bool isFresh(const Command& command, uint32_t nowMs){
        return ageMs(command.receivedMs, nowMs) < (int32_t)TIMEOUT_MS;
    }

    /**
     * The command in effect now.
     * @param latest the last command received, nullptr if none yet
     * @return latest if it is fresh, otherwise the neutral command (all axes 0)
     */
    inline Command effective(const Command* latest, uint32_t nowMs){
        if(latest != nullptr && isFresh(*latest, nowMs)){
            return *latest;
        }
        Command neutral;
        neutral.receivedMs = nowMs;
        return neutral;
    }
}

#endif
