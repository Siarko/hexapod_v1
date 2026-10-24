#ifndef BLACKBOX_STATE_H2S_H
#define BLACKBOX_STATE_H2S_H

#include <stdint.h>

namespace Blackbox {

    /** What the black box is doing (robotState.blackbox.state) */
    enum State : uint8_t { NO_CARD, IDLE, RECORDING, FAILED };

    inline const char* stateName(State s){
        switch(s){
            case NO_CARD: return "noCard";
            case IDLE: return "idle";
            case RECORDING: return "recording";
            case FAILED: return "failed";
        }
        return "unknown";
    }
}

#endif
