#ifndef GAMEPAD_PAD_MAPPING_H2S_H
#define GAMEPAD_PAD_MAPPING_H2S_H

#include <stdio.h>
#include "padReports.h"
#include "../control/command.h"
#include "../diagnostics/boardMode.h"

/*
 * The gamepad's inputs -> the robot's commands (docs/firmware.md Gamepad): what the web app's buttons and sliders do,
 * on the pad. Each action's slots are bound to the pad's sources (Bindings - per pad name in padProfiles, rebound on
 * the OLED's Gamepad > Buttons); the defaults: No Arduino dependencies, host tested (test_pad).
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

    /**
     * An input of the pad, read as 0..100 (sourceValue): a button (0 / 100), one side of a stick's axis (how far), a
     * trigger. Stored in NVS (padProfiles) - the numbers never change, new ones only at the end.
     */
    enum Source : uint8_t {
        SRC_NONE = 0,
        /** SRC_BUTTON + i: Button bit i (0..BUTTON_COUNT-1) */
        SRC_BUTTON = 1,
        SRC_LX_POS = SRC_BUTTON + BUTTON_COUNT, SRC_LX_NEG, SRC_LY_POS, SRC_LY_NEG,
        SRC_RX_POS, SRC_RX_NEG, SRC_RY_POS, SRC_RY_NEG,
        SRC_LT, SRC_RT,
        SOURCE_COUNT
    };

    inline Source buttonSource(int i){ return (Source)(SRC_BUTTON + i); }

    /** A half axis' other half (LY+ <-> LY-); anything else: SRC_NONE */
    inline Source oppositeHalf(Source s){
        if(s < SRC_LX_POS || s > SRC_RY_NEG){
            return SRC_NONE;
        }
        return (Source)(((s - SRC_LX_POS) ^ 1) + SRC_LX_POS);
    }

    /** 0..100 */
    inline int sourceValue(const State& st, Source s){
        if(s >= SRC_BUTTON && s < SRC_BUTTON + BUTTON_COUNT){
            return (st.buttons >> (s - SRC_BUTTON)) & 1 ? 100 : 0;
        }
        int v = 0;
        switch(s){
            case SRC_LX_POS: case SRC_LX_NEG: v = st.lx; break;
            case SRC_LY_POS: case SRC_LY_NEG: v = st.ly; break;
            case SRC_RX_POS: case SRC_RX_NEG: v = st.rx; break;
            case SRC_RY_POS: case SRC_RY_NEG: v = st.ry; break;
            case SRC_LT: return st.lt;
            case SRC_RT: return st.rt;
            default: return 0;
        }
        bool negative = ((s - SRC_LX_POS) & 1) != 0;
        v = negative ? -v : v;
        return v > 0 ? v : 0;
    }

    inline const char* sourceName(Source s){
        static const char* const AXES[] = {"LX+", "LX-", "LY+", "LY-", "RX+", "RX-", "RY+", "RY-", "LT", "RT"};
        if(s >= SRC_BUTTON && s < SRC_BUTTON + BUTTON_COUNT){
            return buttonName(s - SRC_BUTTON);
        }
        if(s >= SRC_LX_POS && s < SOURCE_COUNT){
            return AXES[s - SRC_LX_POS];
        }
        return "-";
    }

    /** A source by its sourceName ("-" = SRC_NONE); SOURCE_COUNT = no such source */
    inline Source sourceByName(const char* name){
        for(int s = SRC_NONE; s < SOURCE_COUNT; s++){
            if(strcmp(sourceName((Source)s), name) == 0){
                return (Source)s;
            }
        }
        return SOURCE_COUNT;
    }

    /** What the pad can be bound to: a press action has one slot, an analog / stepping one two (plus, minus) */
    enum Slot : uint8_t {
        SLOT_WALK_FORWARD, SLOT_WALK_BACK, SLOT_TURN_RIGHT, SLOT_TURN_LEFT,
        SLOT_SIDE_RIGHT, SLOT_SIDE_LEFT, SLOT_HEIGHT_UP, SLOT_HEIGHT_DOWN,
        SLOT_SPEED_UP, SLOT_SPEED_DOWN, SLOT_STEP_UP, SLOT_STEP_DOWN,
        SLOT_STAND, SLOT_TILT, SLOT_LEVEL, SLOT_QUAD, SLOT_DANCE, SLOT_MODE,
        SLOT_COUNT
    };

    /** A slot's name in the configuration exports (web/configFile.h) - never changes */
    inline const char* slotKey(int slot){
        static const char* const KEYS[SLOT_COUNT] = {
            "walkForward", "walkBack", "turnRight", "turnLeft", "sideRight", "sideLeft", "heightUp", "heightDown",
            "speedUp", "speedDown", "stepUp", "stepDown", "stand", "tilt", "level", "quad", "dance", "mode",
        };
        return slot >= 0 && slot < SLOT_COUNT ? KEYS[slot] : "";
    }

    /** A row of the Buttons screen */
    struct Action{
        const char* name;
        /** The plus slot (a press action: its only one) */
        Slot plus;
        /** The minus slot; SLOT_COUNT = a press action */
        Slot minus;
        /** What each slot does (the capture's prompt): "forward" / "back"; a press action: "press" */
        const char* plusName;
        const char* minusName;
    };

    const int ACTION_COUNT = 12;

    inline const Action& action(int i){
        static const Action ACTIONS[ACTION_COUNT] = {
            {"Walk", SLOT_WALK_FORWARD, SLOT_WALK_BACK, "forward", "back"},
            {"Turn", SLOT_TURN_RIGHT, SLOT_TURN_LEFT, "right", "left"},
            {"Side / roll", SLOT_SIDE_RIGHT, SLOT_SIDE_LEFT, "right", "left"},
            {"Height / pitch", SLOT_HEIGHT_UP, SLOT_HEIGHT_DOWN, "up", "down"},
            {"Speed", SLOT_SPEED_UP, SLOT_SPEED_DOWN, "faster", "slower"},
            {"Step / tempo", SLOT_STEP_UP, SLOT_STEP_DOWN, "higher", "lower"},
            {"Stand / lie", SLOT_STAND, SLOT_COUNT, "press", ""},
            {"Tilt mode", SLOT_TILT, SLOT_COUNT, "press", ""},
            {"Level", SLOT_LEVEL, SLOT_COUNT, "press", ""},
            {"4 / 6 legs", SLOT_QUAD, SLOT_COUNT, "press", ""},
            {"Dance", SLOT_DANCE, SLOT_COUNT, "press", ""},
            {"Walk / menu", SLOT_MODE, SLOT_COUNT, "hold 1 s", ""},
        };
        return ACTIONS[i >= 0 && i < ACTION_COUNT ? i : 0];
    }

    /** The action a slot belongs to (its row) */
    inline int actionOfSlot(int slot){
        for(int i = 0; i < ACTION_COUNT; i++){
            if(action(i).plus == slot || action(i).minus == slot){
                return i;
            }
        }
        return 0;
    }

    /** Each slot's source (SRC_NONE: not on the pad) */
    struct Bindings{
        uint8_t slot[SLOT_COUNT];
    };

    /** The layout of the web app's buttons (docs/firmware.md Gamepad) */
    inline Bindings defaultBindings(){
        Bindings b;
        const uint8_t DEFAULTS[SLOT_COUNT] = {
            SRC_LY_POS, SRC_LY_NEG, SRC_LX_POS, SRC_LX_NEG, SRC_RX_POS, SRC_RX_NEG, SRC_RY_POS, SRC_RY_NEG,
            (uint8_t)buttonSource(10), (uint8_t)buttonSource(11), (uint8_t)buttonSource(13), (uint8_t)buttonSource(12),
            (uint8_t)buttonSource(0), (uint8_t)buttonSource(3), (uint8_t)buttonSource(2), (uint8_t)buttonSource(1),
            (uint8_t)buttonSource(6), (uint8_t)buttonSource(7),
        };
        memcpy(b.slot, DEFAULTS, sizeof(b.slot));
        return b;
    }

    /**
     * A source onto a slot; one source drives one slot - taken from where it was. @return the slot it was taken from,
     * -1 = none (or the same slot)
     */
    inline int bind(Bindings& b, int slot, Source s){
        int was = -1;
        if(s != SRC_NONE){
            for(int i = 0; i < SLOT_COUNT; i++){
                if(i != slot && b.slot[i] == s){
                    b.slot[i] = SRC_NONE;
                    was = i;
                }
            }
        }
        b.slot[slot] = s;
        return was;
    }

    /** The slot a source drives; -1 = none */
    inline int slotOfSource(const Bindings& b, Source s){
        for(int i = 0; s != SRC_NONE && i < SLOT_COUNT; i++){
            if(b.slot[i] == s){
                return i;
            }
        }
        return -1;
    }

    /** An action's binding as shown: "A", a whole axis "LY" ("LY inv" the other way round), a pair "Up/Down" */
    inline void bindingText(const Bindings& b, int actionIndex, char* out, int size){
        const Action& a = action(actionIndex);
        Source plus = (Source)b.slot[a.plus];
        if(a.minus == SLOT_COUNT){
            snprintf(out, size, "%s", sourceName(plus));
            return;
        }
        Source minus = (Source)b.slot[a.minus];
        if(plus != SRC_NONE && oppositeHalf(plus) == minus){
            // "LX+" -> "LX"
            const char* name = sourceName(((plus - SRC_LX_POS) & 1) == 0 ? plus : minus);
            snprintf(out, size, "%.2s%s", name, ((plus - SRC_LX_POS) & 1) == 0 ? "" : " inv");
            return;
        }
        if(plus == SRC_NONE && minus == SRC_NONE){
            snprintf(out, size, "-");
            return;
        }
        snprintf(out, size, "%s/%s", sourceName(plus), sourceName(minus));
    }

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
        /** A press slot: down over this value, up again under RELEASE (a trigger / a stick as a button) */
        static const int PRESS = 50, RELEASE = 30;

        Mapper() : bindings(defaultBindings()) {}

        /** The pad's bindings (its profile); what is down now counts only after a release */
        void setBindings(const Bindings& b){
            bindings = b;
            known = false;
        }
        const Bindings& getBindings() const { return bindings; }

        /** A (re)connected pad: buttons already down count only after they are released */
        void connected(){
            known = false;
            menuSince = 0;
        }

        Output update(const State& pad, const Robot& robot, uint32_t nowMs){
            Output out;
            bool pressed[SLOT_COUNT] = {};
            for(int i = 0; i < SLOT_COUNT; i++){
                int v = sourceValue(pad, (Source)bindings.slot[i]);
                bool now = down[i] ? v > RELEASE : v >= PRESS;
                pressed[i] = known && now && !down[i];
                down[i] = now;
            }
            if(!known){
                menuDone = down[SLOT_MODE];
            }
            known = true;

            holdMenu(down[SLOT_MODE], robot.mode, nowMs, out);

            bool walk = robot.mode == BoardMode::WALK;
            if(walk && !wasWalk){
                active = robot.up;   // taking over: the robot keeps its posture
                quad = robot.quadruped;
                dance = false;
            }
            wasWalk = walk;

            if(pressed[SLOT_SPEED_UP]) speed = clamp(speed + SPEED_STEP, SPEED_MIN, SPEED_MAX);
            if(pressed[SLOT_SPEED_DOWN]) speed = clamp(speed - SPEED_STEP, SPEED_MIN, SPEED_MAX);
            int side = pressed[SLOT_STEP_UP] ? 1 : pressed[SLOT_STEP_DOWN] ? -1 : 0;
            if(dance){
                tempo = clamp(tempo + side * TEMPO_STEP, TEMPO_MIN, TEMPO_MAX);
            }else{
                step = clamp(step + side * STEP_STEP, STEP_MIN, STEP_MAX);
            }
            if(!walk){
                return out;
            }
            if(pressed[SLOT_STAND]) active = !active;
            if(pressed[SLOT_TILT]) tilt = !tilt;
            if(pressed[SLOT_LEVEL]) level = !level;
            if(pressed[SLOT_QUAD]) quad = !quad;
            bool onFour = robot.quadruped && quad;
            if(pressed[SLOT_DANCE]) dance = onFour && !dance;
            if(!onFour) dance = false;

            out.send = true;
            Control::Command& c = out.command;
            c.leftX = active ? pair(pad, SLOT_TURN_RIGHT, SLOT_TURN_LEFT) : 0;
            c.leftY = active ? pair(pad, SLOT_WALK_FORWARD, SLOT_WALK_BACK) : 0;
            c.rightX = active ? pair(pad, SLOT_SIDE_RIGHT, SLOT_SIDE_LEFT) : 0;
            c.rightY = active ? pair(pad, SLOT_HEIGHT_UP, SLOT_HEIGHT_DOWN) : 0;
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
        Bindings bindings;
        bool known = false;
        bool down[SLOT_COUNT] = {};
        uint32_t menuSince = 0;
        bool menuDone = false;
        bool wasWalk = false;
        bool active = false, tilt = false, level = false, quad = false, dance = false;
        int speed = SPEED_DEFAULT, step = STEP_DEFAULT, tempo = TEMPO_DEFAULT;

        static int clamp(int v, int lo, int hi){
            return v < lo ? lo : v > hi ? hi : v;
        }

        /** An analog action: plus - minus, -100..100 */
        int pair(const State& pad, Slot plus, Slot minus) const {
            return sourceValue(pad, (Source)bindings.slot[plus]) - sourceValue(pad, (Source)bindings.slot[minus]);
        }

        /** The mode slot held HOLD_MS: once per hold */
        void holdMenu(bool held, BoardMode::Mode mode, uint32_t nowMs, Output& out){
            if(!held){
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
