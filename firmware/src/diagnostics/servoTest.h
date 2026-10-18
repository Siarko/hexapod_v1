#ifndef SERVO_TEST_H2S_H
#define SERVO_TEST_H2S_H

#include <U8g2lib.h>
#include "servoTestLogic.h"

/*
 * Servo test mode on the board itself: the on-board 5-way joystick drives ServoTest::Logic,
 * the OLED shows the selection, the commanded angle and the raw button states.
 * Built with the servo-test environment: pio run -e servo-test -t upload
 */
class ServoTestMode{
public:
    void begin();
    /** Call from loop() as often as possible */
    void update(U8G2& display);

private:
    static const int BUTTON_COUNT = 5;
    static const uint32_t DEBOUNCE_MS = 30;
    static const uint32_t SERVO_INTERVAL_MS = 20;    // 50 Hz, same as the servo PWM
    static const uint32_t DISPLAY_INTERVAL_MS = 100;

    static const int SERVO_IDS[ServoTest::LEG_COUNT][3];
    static const LegMath::Calibration CALIBRATIONS[ServoTest::LEG_COUNT];
    ServoTest::Logic logic = ServoTest::Logic(SERVO_IDS, CALIBRATIONS);

    bool rawState[BUTTON_COUNT] = {};
    bool stableState[BUTTON_COUNT] = {};
    uint32_t changedAt[BUTTON_COUNT] = {};
    uint32_t lastServoMs = 0;
    uint32_t lastDisplayMs = 0;

    ServoTest::Button pollButtons(uint32_t nowMs);
    void draw(U8G2& display);
};

#endif
