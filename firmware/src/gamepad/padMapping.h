#ifndef GAMEPAD_PAD_MAPPING_H2S_H
#define GAMEPAD_PAD_MAPPING_H2S_H

#include "padReports.h"
#include "../control/command.h"
#include "../diagnostics/boardMode.h"

/*
 * The gamepad's buttons -> the robot's commands (docs/firmware.md Gamepad): what the web app's buttons and sliders do,
 * on the pad. No Arduino dependencies, host tested (test_pad).
 *
 *   left stick   walk (y) + turn (x)          right stick  sideways (x) + body height (y); TILT: roll / pitch
 *   A            STAND UP / LIE DOWN          Y            TILT (the right stick tilts the body)
 *   X            LEVEL (the IMU)              B            4 LEGS / 6 LEGS
 *   View         DANCE (on four legs)         D-pad        up / down: speed; left / right: step height (dancing: tempo)
 *   Menu held 1 s   in the menu: walk mode; walking: the menu (like holding the board's PRESS)
 *
 * Like the web app: commands only in walk mode; walk mode starting takes over the robot's posture (a standing robot
 * stays up), DANCE only while on four legs. The sticks send 0 while the robot is down (STAND UP not pressed).
 */
namespace Pad {

    /** What the mapping needs to know about the robot */
    struct Robot{
        BoardMode::Mode mode = BoardMode::MENU;
        /** On its legs or getting there (the web app's isUp: standing, standing up, raising / lowering the front legs) */
        bool up = false;
        /** Walking on four (robotState.quadruped) */
        bool quadruped = false;
    };

    struct Output{
        /** A command to send (walk mode); false = nothing (the robot keeps its posture, the commands time out) */
        bool send = false;
        Control::Command command;
        /** Menu held: this mode wanted (WALK or MENU) */
        bool modeWanted = false;
        BoardMode::Mode mode = BoardMode::MENU;
    };

    class Mapper{
    public:
        static const uint32_t HOLD_MS = 1000;
        static const int SPEED_MIN = 20, SPEED_MAX = 160, SPEED_STEP = 20, SPEED_DEFAULT = 80;
        static const int STEP_MIN = 10, STEP_MAX = 40, STEP_STEP = 5, STEP_DEFAULT = 15;
        static const int TEMPO_MIN = 60, TEMPO_MAX = 160, TEMPO_STEP = 4, TEMPO_DEFAULT = 120;

        /** A (re)connected pad: buttons already down count only after they are released */
        void connected(){
            known = false;
            menuSince = 0;
            menuDone = true;
        }

        Output update(const State& pad, const Robot& robot, uint32_t nowMs){
            Output out;
            uint32_t pressed = known ? pad.buttons & ~last : 0;
            if(!known){
                menuDone = (pad.buttons & BTN_MENU) != 0;
            }
            known = true;
            last = pad.buttons;

            holdMenu(pad.buttons & BTN_MENU, robot.mode, nowMs, out);

            bool walk = robot.mode == BoardMode::WALK;
            if(walk && !wasWalk){
                active = robot.up;   // taking over: the robot keeps its posture
                quad = robot.quadruped;
                dance = false;
            }
            wasWalk = walk;

            if(pressed & BTN_UP) speed = clamp(speed + SPEED_STEP, SPEED_MIN, SPEED_MAX);
            if(pressed & BTN_DOWN) speed = clamp(speed - SPEED_STEP, SPEED_MIN, SPEED_MAX);
            int side = (pressed & BTN_RIGHT) ? 1 : (pressed & BTN_LEFT) ? -1 : 0;
            if(dance){
                tempo = clamp(tempo + side * TEMPO_STEP, TEMPO_MIN, TEMPO_MAX);
            }else{
                step = clamp(step + side * STEP_STEP, STEP_MIN, STEP_MAX);
            }
            if(!walk){
                return out;
            }
            if(pressed & BTN_A) active = !active;
            if(pressed & BTN_Y) tilt = !tilt;
            if(pressed & BTN_X) level = !level;
            if(pressed & BTN_B) quad = !quad;
            bool onFour = robot.quadruped && quad;
            if(pressed & BTN_VIEW) dance = onFour && !dance;
            if(!onFour) dance = false;

            out.send = true;
            Control::Command& c = out.command;
            c.leftX = active ? pad.lx : 0;
            c.leftY = active ? pad.ly : 0;
            c.rightX = active ? pad.rx : 0;
            c.rightY = active ? pad.ry : 0;
            c.maxSpeed = speed;
            c.stepHeight = step;
            c.active = active;
            c.tilt = tilt;
            c.quadruped = quad;
            c.dance = dance;
            c.tempo = tempo;
            c.level = level;
            c.receivedMs = nowMs;
            return out;
        }

        int getSpeed() const { return speed; }
        int getStepHeight() const { return step; }
        int getTempo() const { return tempo; }
        bool isActive() const { return active; }
        bool isTilt() const { return tilt; }
        bool isLevel() const { return level; }
        bool isQuadruped() const { return quad; }
        bool isDancing() const { return dance; }

    private:
        bool known = false;
        uint32_t last = 0;
        uint32_t menuSince = 0;
        bool menuDone = false;
        bool wasWalk = false;
        bool active = false, tilt = false, level = false, quad = false, dance = false;
        int speed = SPEED_DEFAULT, step = STEP_DEFAULT, tempo = TEMPO_DEFAULT;

        static int clamp(int v, int lo, int hi){
            return v < lo ? lo : v > hi ? hi : v;
        }

        /** Menu held HOLD_MS: once per hold */
        void holdMenu(bool down, BoardMode::Mode mode, uint32_t nowMs, Output& out){
            if(!down){
                menuSince = 0;
                menuDone = false;
                return;
            }
            if(menuDone){
                return;
            }
            if(menuSince == 0){
                menuSince = nowMs != 0 ? nowMs : 1;
                return;
            }
            if(nowMs - menuSince < HOLD_MS){
                return;
            }
            menuDone = true;
            if(mode == BoardMode::MENU){
                out.modeWanted = true;
                out.mode = BoardMode::WALK;
            }else if(mode == BoardMode::WALK || mode == BoardMode::WALK_STARTING || mode == BoardMode::MANUAL
                     || mode == BoardMode::MANUAL_STARTING){
                out.modeWanted = true;
                out.mode = BoardMode::MENU;
            }
        }
    };
}

#endif
