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
    /** Call from loop() as often as possible while the mode is active */
    void update(uint32_t nowMs, U8G2& display);

private:
    static const uint32_t SERVO_INTERVAL_MS = 20;    // 50 Hz, same as the servo PWM
    static const uint32_t DISPLAY_INTERVAL_MS = 100;
    static const uint32_t MESSAGE_MS = 2000;

    ServoCal::Logic logic = ServoCal::Logic(LegConfig::SERVO_IDS, LegConfig::calibration);
    uint32_t lastServoMs = 0;
    uint32_t lastDisplayMs = 0;
    /** Shown for MESSAGE_MS after saving */
    const char* message = nullptr;
    uint32_t messageMs = 0;

    void save(uint32_t nowMs);
    void draw(uint32_t nowMs, U8G2& display);
};

#endif
