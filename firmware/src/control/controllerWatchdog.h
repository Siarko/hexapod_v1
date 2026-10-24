#ifndef CONTROL_CONTROLLER_WATCHDOG_H2S_H
#define CONTROL_CONTROLLER_WATCHDOG_H2S_H

#include <stdint.h>
#include "command.h"

namespace Control {

    /**
     * Nothing from the controller (a fresh command, in manual mode a fresh pose) for this long: it is lost, ms.
     * User 2026-10-24: 10 s - time for a client to reconnect, not so long that the black box records for nothing.
     */
    const uint32_t CONTROLLER_LOST_MS = 10000;
    /** Lost: lying down takes longer than this (it takes ~5 s) - the menu anyway, the servos hold their pose, ms */
    const uint32_t LOST_LIE_DOWN_TIMEOUT_MS = 20000;

    /**
     * Walk / manual mode: the controller lost (the simulator closed, the Wi-Fi client gone, the phone's screen off...)
     * -> the robot lies down, then goes to the menu - standing, the servos would keep working to hold it up (cleanup
     * B26). Armed by the first thing heard in the session: a robot nobody took over stays as it is. Once lost it stays
     * lost until begin() - a controller coming back while the robot lies down does not stand it up again.
     * No Arduino dependencies, unit tested on the host.
     */
    class ControllerWatchdog{
    public:
        enum State : uint8_t { IDLE, WATCHING, LOST };

        /** Walk / manual mode started */
        void begin(){
            state = IDLE;
        }

        /**
         * Once a tick in walk / manual mode.
         * @param heard a fresh command (walk) / pose (manual) this tick
         * @return true on the tick it got lost
         */
        bool update(bool heard, uint32_t nowMs){
            if(state == LOST){
                return false;
            }
            if(heard){
                lastHeardMs = nowMs;
                state = WATCHING;
                return false;
            }
            if(state == WATCHING && ageMs(lastHeardMs, nowMs) >= (int32_t)CONTROLLER_LOST_MS){
                state = LOST;
                lostMs = nowMs;
                return true;
            }
            return false;
        }

        bool isLost() const { return state == LOST; }
        State getState() const { return state; }

        /** Lost: time to give up waiting for the robot to lie down */
        bool lyingDownTimedOut(uint32_t nowMs) const {
            return state == LOST && ageMs(lostMs, nowMs) >= (int32_t)LOST_LIE_DOWN_TIMEOUT_MS;
        }

        /** What the gait gets while lost: no sticks, lie down (four legs mode left) */
        static Command lieDownCommand(uint32_t nowMs){
            Command command;
            command.active = false;
            command.receivedMs = nowMs;
            return command;
        }

    private:
        State state = IDLE;
        uint32_t lastHeardMs = 0, lostMs = 0;
    };
}

#endif
