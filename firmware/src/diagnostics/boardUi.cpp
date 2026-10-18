#include "boardUi.h"
#include <Arduino.h>
#include "../hardware/hardware.h"

// same order as Buttons::Poller::update
static const uint8_t PINS[Buttons::COUNT] = {JOY_PRESS, JOY_UP, JOY_DOWN, JOY_LEFT, JOY_RIGHT};

void BoardUi::begin(){
    for(int i = 0; i < Buttons::COUNT; i++){
        // pressed = HIGH. GPIO 34-39 have no internal pull resistors, the board must provide them
        pinMode(PINS[i], INPUT_PULLDOWN);
    }
#ifdef SERVO_TEST_MODE
    servoTest.enter();
#else
    Serial.println("Hold the joystick PRESS for servo calibration");
#endif
}

bool BoardUi::update(uint32_t now){
    bool raw[Buttons::COUNT];
    for(int i = 0; i < Buttons::COUNT; i++){
        raw[i] = digitalRead(PINS[i]) == HIGH;
    }
    Buttons::Button button = buttons.update(raw, now);

    if(button == Buttons::LONG_PRESS){
        calibrating = !calibrating;
        if(calibrating){
#ifdef SERVO_TEST_MODE
            servoTest.leave();
#endif
            calibration.enter(now);
            buttons.setRepeating(Buttons::mask(Buttons::UP) | Buttons::mask(Buttons::DOWN));
        }else{
            calibration.leave();
            buttons.setRepeating(0);
#ifdef SERVO_TEST_MODE
            servoTest.enter();
#endif
        }
        button = Buttons::NONE;
    }

    if(calibrating){
        if(button != Buttons::NONE){
            calibration.onButton(button, now);
        }
        calibration.update(now);
        return true;
    }
#ifdef SERVO_TEST_MODE
    if(button != Buttons::NONE){
        servoTest.onButton(button, now);
    }
    servoTest.update(now);
    return true;
#else
    return false;
#endif
}

void BoardUi::draw(uint32_t now, U8G2& display){
    if(calibrating){
        calibration.draw(now, display);
        return;
    }
#ifdef SERVO_TEST_MODE
    servoTest.draw(display, buttons);
#endif
}
