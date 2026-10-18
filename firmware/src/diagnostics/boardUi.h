#ifndef BOARD_UI_H2S_H
#define BOARD_UI_H2S_H

#include <U8g2lib.h>
#include "buttonEvents.h"
#include "calibrationMode.h"
#ifdef SERVO_TEST_MODE
#include "servoTest.h"
#endif

/*
 * On-board joystick + OLED diagnostics, part of every firmware build.
 * Holding PRESS (LONG_PRESS_MS) enters/leaves the servo calibration. In the servo-test build the servo
 * test runs whenever the calibration does not.
 * The joystick pins are polled once per tick (20 ms): GPIO 36/39 give spurious interrupts while Wi-Fi is
 * on (ESP32 erratum).
 */
class BoardUi{
public:
    void begin();
    /**
     * Call once per control tick: polls the joystick, drives the servos in a diagnostic mode.
     * @return true while a diagnostic mode drives the servos and owns the display - the caller must not
     */
    bool update(uint32_t nowMs);
    /** Draw the active diagnostic mode into the display buffer (not sent) */
    void draw(uint32_t nowMs, U8G2& display);

private:
    Buttons::Poller buttons;
    CalibrationMode calibration;
    bool calibrating = false;
#ifdef SERVO_TEST_MODE
    ServoTestMode servoTest;
#endif
};

#endif
