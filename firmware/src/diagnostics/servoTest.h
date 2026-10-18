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
    /** Call once per control tick while the mode is active: drives the servos */
    void update(uint32_t nowMs);
    /** Draw the screen into the display buffer (not sent) */
    void draw(U8G2& display, const Buttons::Poller& buttons);

private:
    ServoTest::Logic logic = ServoTest::Logic(LegConfig::SERVO_IDS, LegConfig::calibration);
};

#endif
