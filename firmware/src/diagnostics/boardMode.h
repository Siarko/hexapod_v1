#ifndef BOARD_MODE_H2S_H
#define BOARD_MODE_H2S_H

#include <stdint.h>
#include "buttonEvents.h"

/*
 * What the robot is doing, chosen with the on-board joystick. No Arduino dependencies, unit tested on the host.
 *
 * Boot: MENU - nothing is sent to the servos. UP/DOWN move the selection, PRESS picks:
 *   Walk         -> WALK_STARTING, after WALK_DELAY_MS -> WALK (the gait poses the legs and follows the remote)
 *   Calibration  -> CALIBRATION (servo calibration)
 *   Servo test   -> SERVO_TEST (servo-test build only)
 * Holding PRESS (LONG_PRESS) in any mode returns to the MENU. Leaving a mode stops sending servo
 * commands - the servos keep their last position.
 */
namespace BoardMode {

    using Buttons::Button;

    enum Mode { MENU, WALK_STARTING, WALK, CALIBRATION, SERVO_TEST };
    enum Item { ITEM_WALK = 0, ITEM_CALIBRATION, ITEM_SERVO_TEST };

    /** Between picking Walk and the first servo command - time to take the hand off the robot */
    const uint32_t WALK_DELAY_MS = 1000;

    inline const char* itemName(int item){
        switch(item){
            case ITEM_WALK: return "Walk";
            case ITEM_CALIBRATION: return "Servo calibration";
            default: return "Servo test";
        }
    }

    class Logic{
    public:
        /** @param withServoTest offer the servo test (servo-test build) */
        explicit Logic(bool withServoTest) : items(withServoTest ? 3 : 2){}

        /**
         * @return true if the button was used here (menu navigation, mode change); false = the active
         *         mode (calibration, servo test) should handle it
         */
        bool onButton(Button button, uint32_t nowMs){
            if(button == Buttons::LONG_PRESS){
                if(mode != MENU){
                    mode = MENU;
                }
                return true;
            }
            switch(mode){
                case MENU:
                    if(button == Buttons::UP){
                        selected = (selected + items - 1) % items;
                    }else if(button == Buttons::DOWN){
                        selected = (selected + 1) % items;
                    }else if(button == Buttons::PRESS){
                        pick(nowMs);
                    }
                    return true;
                case WALK_STARTING:
                case WALK:
                    return true;   // walking is controlled by the remote
                default:
                    return false;
            }
        }

        void update(uint32_t nowMs){
            if(mode == WALK_STARTING && nowMs - walkPickedMs >= WALK_DELAY_MS){
                mode = WALK;
            }
        }

        Mode getMode() const { return mode; }
        int getSelected() const { return selected; }
        int getItemCount() const { return items; }
        /** WALK_STARTING: time left before the legs move, ms */
        uint32_t walkStartsInMs(uint32_t nowMs) const {
            uint32_t elapsed = nowMs - walkPickedMs;
            return elapsed >= WALK_DELAY_MS ? 0 : WALK_DELAY_MS - elapsed;
        }

    private:
        int items;
        int selected = ITEM_WALK;
        Mode mode = MENU;
        uint32_t walkPickedMs = 0;

        void pick(uint32_t nowMs){
            switch(selected){
                case ITEM_WALK:
                    mode = WALK_STARTING;
                    walkPickedMs = nowMs;
                    break;
                case ITEM_CALIBRATION:
                    mode = CALIBRATION;
                    break;
                default:
                    mode = SERVO_TEST;
                    break;
            }
        }
    };
}

#endif
