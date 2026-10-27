#ifndef BOARD_MODE_H2S_H
#define BOARD_MODE_H2S_H

#include <stdint.h>
#include "buttonEvents.h"

/*
 * What the robot is doing, chosen with the on-board joystick. No Arduino dependencies, unit tested on the host.
 *
 * Boot: MENU - nothing is sent to the servos. UP/DOWN move the selection, PRESS picks:
 *   Walk         -> WALK_STARTING, after WALK_DELAY_MS -> WALK (the gait poses the legs and follows the remote)
 *   Manual       -> MANUAL_STARTING, after WALK_DELAY_MS -> MANUAL (the legs as the simulator sets them)
 *   Calibration  -> CALIBRATION (servo calibration)
 *   Settings     -> SETTINGS (the settings screens - BoardUi; no servo signal; LEFT on their first screen: the menu)
 *   Servo test   -> SERVO_TEST (servo-test build only)
 * Holding PRESS (LONG_PRESS) in any mode returns to the MENU. Leaving a mode stops sending servo
 * commands - the servos keep their last position. The remote (the controlling client) can switch between
 * walk and manual, also from the menu, and back to the menu (requestMode) - not to the calibration, the settings or
 * the servo test, nor out of them.
 */
namespace BoardMode {

    using Buttons::Button;

    /**
     * Wire format: the black box's tick.mode / modeRequest event and robotState's names (Control::modeName) - the values
     * never change, a new mode gets the next number (the decoders: tools/blackbox.py, the simulator's BlackboxFile;
     * test_control and the simulator's EnumParityTest pin them)
     */
    enum Mode { MENU = 0, WALK_STARTING = 1, WALK = 2, MANUAL_STARTING = 3, MANUAL = 4, CALIBRATION = 5, SERVO_TEST = 6,
                SETTINGS = 7 };
    enum Item { ITEM_WALK = 0, ITEM_MANUAL, ITEM_CALIBRATION, ITEM_SETTINGS, ITEM_SERVO_TEST };

    /** Between picking Walk / Manual and the first servo command - time to take the hand off the robot */
    const uint32_t WALK_DELAY_MS = 1000;

    inline const char* itemName(int item){
        switch(item){
            case ITEM_WALK: return "Walk";
            case ITEM_MANUAL: return "Manual (simulator)";
            case ITEM_CALIBRATION: return "Servo calibration";
            case ITEM_SETTINGS: return "Settings";
            default: return "Servo test";
        }
    }

    class Logic{
    public:
        /** @param withServoTest offer the servo test (servo-test build) */
        explicit Logic(bool withServoTest) : items(withServoTest ? 5 : 4){}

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
                    }else if(button == Buttons::PRESS || (button == Buttons::RIGHT && selected == ITEM_SETTINGS)){
                        pick(nowMs);   // RIGHT: the Settings item's ">" (the other items start a mode - PRESS only)
                    }
                    return true;
                case WALK_STARTING:
                case WALK:
                case MANUAL_STARTING:
                case MANUAL:
                    return true;   // controlled by the remote
                default:
                    return false;
            }
        }

        void update(uint32_t nowMs){
            if(nowMs - walkPickedMs >= WALK_DELAY_MS){
                if(mode == WALK_STARTING){
                    mode = WALK;
                }else if(mode == MANUAL_STARTING){
                    mode = MANUAL;
                }
            }
        }

        /**
         * The remote asks for WALK or MANUAL: from the menu with the start delay, between the two at once
         * (a starting one keeps its delay). MENU: from walk / manual like holding PRESS, in the menu nothing
         * changes. @return false if not allowed (other modes, calibration running...)
         */
        bool requestMode(Mode target, uint32_t nowMs){
            if(target == MENU){
                switch(mode){
                    case MENU:
                        return true;
                    case WALK_STARTING:
                    case WALK:
                    case MANUAL_STARTING:
                    case MANUAL:
                        mode = MENU;
                        return true;
                    default:
                        return false;
                }
            }
            if(target != WALK && target != MANUAL){
                return false;
            }
            bool walk = target == WALK;
            switch(mode){
                case MENU:
                    mode = walk ? WALK_STARTING : MANUAL_STARTING;
                    selected = walk ? ITEM_WALK : ITEM_MANUAL;
                    walkPickedMs = nowMs;
                    return true;
                case WALK_STARTING:
                case MANUAL_STARTING:
                    mode = walk ? WALK_STARTING : MANUAL_STARTING;
                    return true;
                case WALK:
                case MANUAL:
                    mode = target;
                    return true;
                default:
                    return false;
            }
        }

        /** The settings screens were left (LEFT on their first screen): back to the menu */
        void closeSettings(){
            if(mode == SETTINGS){
                mode = MENU;
            }
        }

        Mode getMode() const { return mode; }
        int getSelected() const { return selected; }
        int getItemCount() const { return items; }
        /** WALK_STARTING / MANUAL_STARTING: time left before the legs move, ms */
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
                case ITEM_MANUAL:
                    mode = MANUAL_STARTING;
                    walkPickedMs = nowMs;
                    break;
                case ITEM_CALIBRATION:
                    mode = CALIBRATION;
                    break;
                case ITEM_SETTINGS:
                    mode = SETTINGS;
                    break;
                default:
                    mode = SERVO_TEST;
                    break;
            }
        }
    };
}

#endif
