#ifndef WEB_REMOTE_COMMANDS_H2S_H
#define WEB_REMOTE_COMMANDS_H2S_H

#include <math.h>
#include <stdint.h>
#include <string.h>
#include <ArduinoJson.h>
#include "../control/command.h"
#include "../control/wireUnits.h"
#include "../control/manualPose.h"
#include "../diagnostics/boardMode.h"
#include "../diagnostics/buttonEvents.h"

/*
 * The commands a remote sends (cleanup F-PACKETS - they were long-lived packet objects doubling as parse buffers):
 * the `data` object of a message -> the plain values the control loop gets through its mailboxes. Pure, host tested
 * (test_remote_commands); docs/firmware.md Protocol.
 */
namespace Remote {

    /** Message types the control token guards (Websocket: a command takes a free token, another holder's is ignored) */
    const char* const CONTROL_UPDATE = "controlUpdate";
    const char* const SET_MODE = "setMode";
    const char* const MANUAL_POSE = "manualPose";
    /** imuLevel {} (controlling client): calibrate the IMU's level reference - the robot lying on a level floor */
    const char* const IMU_LEVEL = "imuLevel";
    /**
     * button {button: up | down | left | right | press | longPress} (controlling client): as if the on-board joystick
     * was used - to drive the OLED's screens from a computer (robot.py press; with `screen` to see them)
     */
    const char* const BUTTON = "button";

    /**
     * controlUpdate {joyLeft:{x,y}, joyRight:{x,y}, maxSpeed, stepHeight, active, tilt, quadruped, dance, tempo, time,
     * level}:
     * missing = 0 / false (older remotes); axes clamped (Control::fromPacket)
     * @param remoteTimeMs out: the remote's Unix time, ms (0 = not sent) - the black box's clock
     */
    inline Control::Command parseControlUpdate(JsonObjectConst data, uint32_t nowMs, int64_t& remoteTimeMs){
        remoteTimeMs = data["time"].as<long long>();
        Control::Command command = Control::fromPacket(
            data["joyLeft"]["x"], data["joyLeft"]["y"], data["joyRight"]["x"], data["joyRight"]["y"], nowMs,
            data["maxSpeed"] | 0, data["active"] | false, data["stepHeight"] | 0, data["tilt"] | false,
            data["quadruped"] | false, data["dance"] | false, data["tempo"] | 0);
        command.level = data["level"] | false;
        return command;
    }

    /** setMode {mode: walk | manual | menu}. @return false: an unknown mode (ignored) */
    inline bool parseSetMode(JsonObjectConst data, BoardMode::Mode& mode){
        const char* name = data["mode"] | "";
        if(strcmp(name, "walk") == 0){
            mode = BoardMode::WALK;
        }else if(strcmp(name, "manual") == 0){
            mode = BoardMode::MANUAL;
        }else if(strcmp(name, "menu") == 0){
            mode = BoardMode::MENU;
        }else{
            return false;
        }
        return true;
    }

    /** button {button}. @return false: an unknown button (ignored) */
    inline bool parseButton(JsonObjectConst data, Buttons::Button& button){
        static const char* const NAMES[] = {"press", "up", "down", "left", "right", "longPress"};
        const char* name = data["button"] | "";
        for(int i = 0; i < 6; i++){
            if(strcmp(name, NAMES[i]) == 0){
                button = (Buttons::Button)(Buttons::PRESS + i);
                return true;
            }
        }
        return false;
    }

    /**
     * manualPose {joints:[j0..j17]}: geometric joint angles of the planner legs in 0.1 deg (like the telemetry) -> rad.
     * @return false: not all 18 (ignored)
     */
    inline bool parseManualPose(JsonObjectConst data, uint32_t nowMs, Manual::Pose& pose){
        JsonArrayConst list = data["joints"].as<JsonArrayConst>();
        if(list.isNull() || list.size() != Manual::POSE_JOINTS){
            return false;
        }
        for(int j = 0; j < Manual::POSE_JOINTS; j++){
            pose.joints[j] = (list[j] | 0) * WireFormat::RADIANS_PER_TENTH;
        }
        pose.receivedMs = nowMs;
        return true;
    }
}

#endif
