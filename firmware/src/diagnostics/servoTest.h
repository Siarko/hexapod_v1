#ifndef SERVO_TEST_H2S_H
#define SERVO_TEST_H2S_H

#include <U8g2lib.h>
#include "servoTestLogic.h"
#include "../hardware/legConfig.h"

/*
 * Servo test mode on the board itself: the on-board 5-way joystick drives ServoTest::Logic,
 * the OLED shows the selection, the commanded angle and the raw button states.
 * Built with the servo-test environment: pio run -e servo-test -t upload
 */
class ServoTestMode{
public:
    void enter();
    /** Stops the sweep, the servos keep their position */
    void leave();
    void onButton(Buttons::Button button, uint32_t nowMs);
    /** Call from loop() as often as possible while the mode is active */
    void update(uint32_t nowMs, U8G2& display, const Buttons::Poller& buttons);

private:
    static const uint32_t SERVO_INTERVAL_MS = 20;    // 50 Hz, same as the servo PWM
    static const uint32_t DISPLAY_INTERVAL_MS = 100;

    ServoTest::Logic logic = ServoTest::Logic(LegConfig::SERVO_IDS, LegConfig::calibration);

    uint32_t lastServoMs = 0;
    uint32_t lastDisplayMs = 0;

    void draw(U8G2& display, const Buttons::Poller& buttons);
};

#endif
