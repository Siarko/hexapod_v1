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
        /** millis() when it arrived */
        uint32_t receivedMs = 0;
    };

    inline int clampAxis(int value){
        return value < -AXIS_MAX ? -AXIS_MAX : value > AXIS_MAX ? AXIS_MAX : value;
    }

    /** Command from untrusted packet values: axes clamped to the protocol range */
    inline Command fromPacket(int leftX, int leftY, int rightX, int rightY, uint32_t nowMs){
        Command command;
        command.leftX = clampAxis(leftX);
        command.leftY = clampAxis(leftY);
        command.rightX = clampAxis(rightX);
        command.rightY = clampAxis(rightY);
        command.receivedMs = nowMs;
        return command;
    }

    inline bool isFresh(const Command& command, uint32_t nowMs){
        return nowMs - command.receivedMs < TIMEOUT_MS;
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
