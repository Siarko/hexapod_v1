#ifndef ROBOT_STATE_PACKET_H2S_H
#define ROBOT_STATE_PACKET_H2S_H

#include "../AbstractDataPacket.h"
#include <stdio.h>
#include "../../control/robotState.h"
#include "../../blackbox/blackbox.h"

/**
 * Robot -> remotes, every Control::STATE_PERIOD_MS:
 * {"type":"robotState","data":{"mode":"walk","accepts":true,"posture":"standing","height":50.0,...}}
 * mode: menu / walkStarting / walk / manualStarting / manual / calibration / servoTest; accepts: the sticks and STAND UP / LIE DOWN
 * work (walk mode, gait started); posture: resting / standingUp / standing / lyingDown (walk mode only);
 * stepHeight / maxStepHeight: foot lift now and the highest possible at this height (walk mode);
 * governor: the speed governor's share of the command (walk mode; 1 = not limited); roll / pitch: the body
 * tilt, degrees (walk mode; roll > 0 = the right side down, pitch > 0 = the front up);
 * battery: volts or null if unknown; partsUs: longest battery read, board UI, gait planner, servo writes,
 * display drawing, display send (I2C) over the last display frame (17 ticks), microseconds;
 * blackbox: {state: noCard / idle / recording / failed, file, kb, dropped, marks, errors}; heapKb: free heap.
 * Include in one translation unit only (web/network.cpp) - it defines ID.
 */
class RobotStatePacket : public AbstractDataPacket{
    private:
    Control::RobotState state;
    /** Websocket::controllerName() - a string literal */
    const char* controller = "none";

    /**
     * Numbers as short text (a float goes out as 7.599999905) - serialized() keeps a pointer, nothing is
     * copied into the JSON document; the buffers live until createJson() has written it
     */
    char text[10][12];

    const char* format(int slot, float value, int decimals){
        snprintf(text[slot], sizeof(text[slot]), "%.*f", decimals, value);
        return text[slot];
    }

    public:
    static const String ID;

    void set(const Control::RobotState& value){
        state = value;
    }

    /** Who controls the robot: "serial", "simulator", "app", "none" */
    void setController(const char* name){
        controller = name;
    }

    virtual void deserialize(JsonVariant variant){}

    virtual void serialize(JsonObject object){
        object["mode"] = Control::modeName(state.mode);
        object["accepts"] = Control::acceptsRemote(state);
        object["controller"] = controller;
        if(state.mode == BoardMode::WALK_STARTING || state.mode == BoardMode::MANUAL_STARTING){
            object["startsInMs"] = state.walkStartsInMs;
        }
        if(state.mode == BoardMode::WALK){
            object["gaitStarted"] = state.gaitStarted;
            object["posture"] = Control::postureName(state.posture);
            object["quadruped"] = state.quadruped;
            object["dancing"] = state.dancing;
            object["height"] = serialized(format(0, state.bodyHeight, 1));
            object["speedScale"] = serialized(format(1, state.speedScale, 2));
            object["governor"] = serialized(format(7, state.governorScale, 2));
            object["roll"] = serialized(format(8, state.roll * RAD_TO_DEG, 1));
            object["pitch"] = serialized(format(9, state.pitch * RAD_TO_DEG, 1));
            object["stepHeight"] = serialized(format(5, state.stepHeight, 0));
            object["maxStepHeight"] = serialized(format(6, state.maxStepHeight, 0));
            object["control"] = state.controlFresh;
        }
        if(state.mode == BoardMode::MANUAL){
            object["holding"] = state.manualHolding;  // false while the legs are still being posed
            object["control"] = state.controlFresh;   // the remote's pose is fresh
        }
        if(state.batteryValid){
            object["battery"] = serialized(format(2, state.batteryVolts, 2));
            object["batteryMin"] = serialized(format(3, state.batteryMinVolts, 2));
            object["batteryLow"] = state.batteryLow;
        }else{
            object["battery"] = nullptr;
        }
        object["loopMs"] = serialized(format(4, state.loopMaxMs, 1));
        object["overruns"] = state.overruns;
        JsonArray parts = object.createNestedArray("partsUs");
        for(int i = 0; i < Control::PART_COUNT; i++){
            parts.add(state.partsUs[i]);
        }
        JsonObject blackbox = object.createNestedObject("blackbox");
        blackbox["state"] = Blackbox::stateName((Blackbox::State)state.blackboxState);
        blackbox["file"] = state.blackboxSession;
        blackbox["kb"] = state.blackboxBytes / 1024;
        blackbox["dropped"] = state.blackboxDropped;
        blackbox["marks"] = state.blackboxMarks;
        blackbox["errors"] = state.blackboxErrors;
        object["heapKb"] = state.freeHeap / 1024;
    }

    virtual String getID(){
        return RobotStatePacket::ID;
    }
};

const String RobotStatePacket::ID("robotState");

#endif
