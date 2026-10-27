#ifndef BUTTON_EVENTS_H2S_H
#define BUTTON_EVENTS_H2S_H

#include <stdint.h>

/*
 * On-board 5-way joystick: raw switch states -> debounced events. No Arduino dependencies, unit tested
 * on the host.
 * A state must hold for DEBOUNCE_MS to count. The directions fire when pressed and, if enabled with
 * setRepeating(), repeat while held. PRESS fires when released - holding it for LONG_PRESS_MS fires
 * LONG_PRESS instead (and nothing on release), so a long press never also acts as a short one.
 * At most one event per update(); the polling rate (every loop() pass) makes collisions irrelevant.
 */
namespace Buttons {

    enum Button { NONE = 0, PRESS, UP, DOWN, LEFT, RIGHT, LONG_PRESS };

    /** Raw states passed to Poller::update, in this order: PRESS, UP, DOWN, LEFT, RIGHT */
    const int COUNT = 5;

    const uint32_t DEBOUNCE_MS = 30;
    const uint32_t LONG_PRESS_MS = 1500;
    const uint32_t REPEAT_DELAY_MS = 500;
    const uint32_t REPEAT_INTERVAL_MS = 100;

    /** Bit of a button for Poller::setRepeating */
    inline int mask(Button button){ return 1 << (button - PRESS); }

    class Poller{
    public:
        /** @param bits masks (see mask()) of the directions that repeat while held */
        void setRepeating(int bits){ repeatMask = bits; }

        Button update(const bool raw[COUNT], uint32_t nowMs){
            Button event = NONE;
            for(int i = 0; i < COUNT; i++){
                Button button = (Button)(PRESS + i);
                if(raw[i] != rawState[i]){
                    rawState[i] = raw[i];
                    changedAt[i] = nowMs;
                }
                Button found = NONE;
                if(raw[i] != stableState[i] && nowMs - changedAt[i] >= DEBOUNCE_MS){
                    stableState[i] = raw[i];
                    pressedAt[i] = nowMs;
                    nextRepeatAt[i] = nowMs + REPEAT_DELAY_MS;
                    if(button == PRESS){
                        if(raw[i]){
                            longFired = false;
                        }else if(!longFired){
                            found = PRESS;
                        }
                    }else if(raw[i]){
                        found = button;
                    }
                }else if(stableState[i] && event == NONE){
                    if(button == PRESS){
                        if(!longFired && nowMs - pressedAt[i] >= LONG_PRESS_MS){
                            longFired = true;
                            found = LONG_PRESS;
                        }
                    }else if((repeatMask & mask(button)) && (int32_t)(nowMs - nextRepeatAt[i]) >= 0){
                        nextRepeatAt[i] += REPEAT_INTERVAL_MS;
                        found = button;
                    }
                }
                if(event == NONE){
                    event = found;
                }
            }
            return event;
        }

        /**
         * PRESS held this long and LONG_PRESS not fired yet (0 = not held) - the screens show the hold filling up
         * (an inline edit's cancel)
         */
        uint32_t pressHeldMs(uint32_t nowMs) const {
            return stableState[0] && !longFired ? nowMs - pressedAt[0] : 0;
        }

        /** Raw (not debounced) state of button i, same order as update() */
        bool isRaw(int i) const { return rawState[i]; }

    private:
        int repeatMask = 0;
        bool longFired = false;
        bool rawState[COUNT] = {};
        bool stableState[COUNT] = {};
        uint32_t changedAt[COUNT] = {};
        uint32_t pressedAt[COUNT] = {};
        uint32_t nextRepeatAt[COUNT] = {};
    };
}

#endif
