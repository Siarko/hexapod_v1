#ifndef WEB_REMOTE_MESSAGES_H2S_H
#define WEB_REMOTE_MESSAGES_H2S_H

#include <math.h>
#include <stdio.h>
#include <ArduinoJson.h>
#include "../control/robotState.h"
#include "../blackbox/state.h"

/*
 * What the robot sends the remotes (cleanup F-PACKETS - they were packet objects with a String JSON): a message
 * {"type":..., "data":{...}} written into a buffer. Pure, host tested (test_remote_commands); docs/firmware.md Protocol.
 */
namespace Remote {

    /** robotState: ~30 fields in walk mode (partsUs, blackbox) */
    typedef StaticJsonDocument<JSON_OBJECT_SIZE(48)> MessageDocument;

    /** The document as text into out. @return its length, 0 if it does not fit */
    inline size_t write(const MessageDocument& doc, char* out, size_t size){
        size_t length = serializeJson(doc, out, size);
        return length + 1 < size ? length : 0;
    }

    /** tokenInfo {token}: 1 = this client holds the control token, 0 = another one, -1 = nobody */
    inline size_t tokenInfo(int view, char* out, size_t size){
        MessageDocument doc;
        doc["type"] = "tokenInfo";
        doc["data"]["token"] = view;
        return write(doc, out, size);
    }

    /**
     * robotState, every Control::STATE_PERIOD_MS:
     * {"type":"robotState","data":{"mode":"walk","accepts":true,"posture":"standing","height":50.0,...}}
     * mode: menu / walkStarting / walk / manualStarting / manual / calibration / servoTest; accepts: the sticks and
     * STAND UP / LIE DOWN work (walk mode, gait started); posture: resting / standingUp / standing / lyingDown (walk
     * mode only); stepHeight / maxStepHeight: foot lift now and the highest possible at this height (walk mode);
     * governor: the speed governor's share of the command (walk mode; 1 = not limited); roll / pitch: the body tilt,
     * degrees (walk mode; roll > 0 = the right side down, pitch > 0 = the front up); battery: volts or null if
     * unknown; partsUs: longest battery read, board UI, gait planner, servo writes, display drawing, display send
     * (I2C) over the last display frame (17 ticks), microseconds; blackbox: {state: noCard / idle / recording /
     * failed, file, kb, dropped, marks, errors}; heapKb: free heap; controller: "serial" / "simulator" / "app" / "none".
     */
    inline size_t robotState(const Control::RobotState& state, const char* controller, char* out, size_t size){
        // numbers as short text (a float goes out as 7.599999905): serialized() keeps a pointer - these live until
        // the document is written
        struct Text{
            char height[12], speedScale[12], governor[12], roll[12], pitch[12], stepHeight[12], maxStepHeight[12],
                battery[12], batteryMin[12], loopMs[12];
        } text;
        auto number = [](char* buffer, float value, int decimals){
            snprintf(buffer, 12, "%.*f", decimals, value);
            return serialized((const char*)buffer);
        };
        const float degrees = (float)(180 / M_PI);
        MessageDocument doc;
        doc["type"] = "robotState";
        JsonObject data = doc.createNestedObject("data");
        data["mode"] = Control::modeName(state.mode);
        data["accepts"] = Control::acceptsRemote(state);
        data["controller"] = controller;
        if(state.mode == BoardMode::WALK_STARTING || state.mode == BoardMode::MANUAL_STARTING){
            data["startsInMs"] = state.walkStartsInMs;
        }
        if(state.mode == BoardMode::WALK){
            data["gaitStarted"] = state.gaitStarted;
            data["posture"] = Control::postureName(state.posture);
            data["quadruped"] = state.quadruped;
            data["dancing"] = state.dancing;
            data["height"] = number(text.height, state.bodyHeight, 1);
            data["speedScale"] = number(text.speedScale, state.speedScale, 2);
            data["governor"] = number(text.governor, state.governorScale, 2);
            data["roll"] = number(text.roll, state.roll * degrees, 1);
            data["pitch"] = number(text.pitch, state.pitch * degrees, 1);
            data["stepHeight"] = number(text.stepHeight, state.stepHeight, 0);
            data["maxStepHeight"] = number(text.maxStepHeight, state.maxStepHeight, 0);
            data["control"] = state.controlFresh;
        }
        if(state.mode == BoardMode::MANUAL){
            data["holding"] = state.manualHolding;  // false while the legs are still being posed
            data["control"] = state.controlFresh;   // the remote's pose is fresh
        }
        if(state.batteryValid){
            data["battery"] = number(text.battery, state.batteryVolts, 2);
            data["batteryMin"] = number(text.batteryMin, state.batteryMinVolts, 2);
            data["batteryLow"] = state.batteryLow;
        }else{
            data["battery"] = nullptr;
        }
        data["loopMs"] = number(text.loopMs, state.loopMaxMs, 1);
        data["overruns"] = state.overruns;
        JsonArray parts = data.createNestedArray("partsUs");
        for(int i = 0; i < Control::PART_COUNT; i++){
            parts.add(state.partsUs[i]);
        }
        JsonObject blackbox = data.createNestedObject("blackbox");
        blackbox["state"] = Blackbox::stateName((Blackbox::State)state.blackboxState);
        blackbox["file"] = state.blackboxSession;
        blackbox["kb"] = state.blackboxBytes / 1024;
        blackbox["dropped"] = state.blackboxDropped;
        blackbox["marks"] = state.blackboxMarks;
        blackbox["errors"] = state.blackboxErrors;
        data["heapKb"] = state.freeHeap / 1024;
        return write(doc, out, size);
    }
}

#endif
