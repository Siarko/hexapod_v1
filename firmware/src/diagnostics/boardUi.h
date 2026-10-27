#ifndef BOARD_UI_H2S_H
#define BOARD_UI_H2S_H

#include <U8g2lib.h>
#include "buttonEvents.h"
#include "boardMode.h"
#include "calibrationMode.h"
#include "problemScreen.h"
#ifdef SERVO_TEST_MODE
#include "servoTest.h"
#endif

/*
 * On-board joystick + OLED: the start menu (BoardMode) and the modes that run on the board itself
 * (servo calibration, servo test). Walking is driven by the caller while getMode() == WALK.
 * The joystick pins are polled once per tick (20 ms): GPIO 36/39 give spurious interrupts while Wi-Fi is
 * on (ESP32 erratum).
 */
class BoardUi{
public:
    void begin();
    /**
     * Call once per control tick: polls the joystick, switches modes, drives the servos in calibration /
     * servo test.
     * @return the mode now - the caller drives the servos only in WALK
     */
    BoardMode::Mode update(uint32_t nowMs);
    /** Draw the active screen into the display buffer (not sent) - everything except WALK */
    void draw(uint32_t nowMs, U8G2& display);
    /** The remote asks for walk or manual (BoardMode::Logic::requestMode). @return false if not allowed now */
    bool requestMode(BoardMode::Mode mode, uint32_t nowMs){ return modes.requestMode(mode, nowMs); }
    /** WALK_STARTING / MANUAL_STARTING: time left before the legs move, ms */
    uint32_t walkStartsInMs(uint32_t nowMs) const { return modes.walkStartsInMs(nowMs); }
    /** A button from the remote (the button command) - taken as this tick's event if the joystick gives none */
    void inject(Buttons::Button button){ injected = button; }
    /** The problems popup: while it is open a short PRESS only closes it */
    ProblemScreen& problems(){ return problemScreen; }

private:
    Buttons::Poller buttons;
    Buttons::Button injected = Buttons::NONE;
#ifdef SERVO_TEST_MODE
    BoardMode::Logic modes = BoardMode::Logic(true);
    ServoTestMode servoTest;
#else
    BoardMode::Logic modes = BoardMode::Logic(false);
#endif
    CalibrationMode calibration;
    ProblemScreen problemScreen;
    BoardMode::Mode lastMode = BoardMode::MENU;

    void changeMode(BoardMode::Mode from, BoardMode::Mode to, uint32_t nowMs);
    void drawMenu(U8G2& display);
};

#endif
