#ifndef UI_SCREEN_H2S_H
#define UI_SCREEN_H2S_H

#include "description.h"
#include <stdint.h>
#include "canvas.h"
#include "../diagnostics/buttonEvents.h"

namespace Ui {

    using Buttons::Button;

    class Screen;

    /** What a screen asks the stack (ScreenStack) to do after a button or an update */
    struct Result{
        enum Kind : uint8_t {
            NONE,
            /** Close this screen, back to the one below (never the root) */
            BACK,
            /** Open `screen` on top */
            PUSH,
            /** Close this screen and open `screen` instead (a busy screen -> its results) */
            REPLACE,
            /** Back to the root screen */
            ROOT
        };
        Kind kind;
        Screen* screen;
        /** A toast to show as well (ScreenStack::toast), nullptr = none */
        const char* message;

        static Result none(){ return {NONE, nullptr, nullptr}; }
        static Result back(){ return {BACK, nullptr, nullptr}; }
        static Result push(Screen* s){ return {PUSH, s, nullptr}; }
        static Result replace(Screen* s){ return {REPLACE, s, nullptr}; }
        static Result root(){ return {ROOT, nullptr, nullptr}; }
        /** The same, plus a toast */
        Result toast(const char* text) const { return {kind, screen, text}; }
    };

    /**
     * One screen of the OLED UI. Controls everywhere: UP / DOWN move, PRESS picks / toggles / edits, RIGHT enters a
     * submenu, LEFT goes back (the stack ignores BACK on the root); holding PRESS is the board's (back to the menu).
     * Screens are static objects - the stack holds pointers, nothing is allocated.
     */
    class Screen{
    public:
        virtual Result onButton(Button button, uint32_t nowMs) = 0;
        /** The whole screen into the buffer (an overlay: only its part, over the screens below) */
        virtual void draw(Canvas& canvas, uint32_t nowMs) = 0;
        /** Every tick while on top: waits, timeouts, results coming in */
        virtual Result update(uint32_t nowMs){ (void)nowMs; return Result::none(); }
        /** On top again: pushed, or the screen above closed */
        virtual void onShow(uint32_t nowMs){ (void)nowMs; }
        /** Directions repeating while held (Buttons::mask) - where they change a value or move a cursor */
        virtual int repeatMask() const { return 0; }
        /** Drawn over the screen below (a dialog) */
        virtual bool isOverlay() const { return false; }
        /** Holding PRESS goes to this screen (an inline edit's cancel), not to the board (back to the menu) */
        virtual bool wantsLongPress() const { return false; }
        /** RIGHT means nothing here - the board's problems list may take it */
        virtual bool isRightFree() const { return false; }
        /** Watched without touching the buttons (a live view): no screen saver while shown */
        virtual bool keepsAwake() const { return false; }
        /** What it shows, as text (the remote `ui` message); the default: only that it is some screen */
        virtual void describe(Description& out){ (void)out; }

        /** How far PRESS is held towards a long press, 0..1 (only for a screen that wantsLongPress; ScreenStack) */
        void setHold(float progress){ hold = progress; }

    protected:
        float hold = 0;
    };
}

#endif
