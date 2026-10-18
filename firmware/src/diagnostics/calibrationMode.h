#ifndef CALIBRATION_MODE_H2S_H
#define CALIBRATION_MODE_H2S_H

#include <U8g2lib.h>
#include "calibrationLogic.h"
#include "../hardware/legConfig.h"

/*
 * Servo calibration on the board itself: ServoCal::Logic driven by the on-board joystick, OLED shows the
 * selected joint and its offset, PRESS saves the offsets to NVS and prints them to the serial port.
 * Edits LegConfig::calibration in place - the rest of the firmware sees the new offsets right away.
 */
class CalibrationMode{
public:
    void enter(uint32_t nowMs);
    void leave();
    void onButton(Buttons::Button button, uint32_t nowMs);
    /** Call once per control tick while the mode is active: drives the servos */
    void update(uint32_t nowMs);
    /** Draw the screen into the display buffer (not sent) */
    void draw(uint32_t nowMs, U8G2& display);

private:
    static const uint32_t MESSAGE_MS = 2000;

    ServoCal::Logic logic = ServoCal::Logic(LegConfig::SERVO_IDS, LegConfig::calibration);
    /** Shown for MESSAGE_MS after saving */
    const char* message = nullptr;
    uint32_t messageMs = 0;

    void save(uint32_t nowMs);
};

#endif
