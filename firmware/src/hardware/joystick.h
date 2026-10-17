#ifndef JOYSTICK_H2S_H
#define JOYSTICK_H2S_H

#include "hardware.h"
#include <stdint.h>


class Joystick{

    public:
    static void init();
    static bool hasChanged();
    static uint8_t getState();

    
    static const uint8_t BUTTON_PRESS = 1;
    static const uint8_t BUTTON_UP = 2;
    static const uint8_t BUTTON_DOWN = 3;
    static const uint8_t BUTTON_LEFT = 4;
    static const uint8_t BUTTON_RIGHT = 5;
    

    private:
    static volatile uint8_t state;
    static bool changed;
    static volatile unsigned long lastTime;

    static void setState(uint8_t state);

    static void pressChange();
    static void upChange();
    static void downChange();
    static void leftChange();
    static void rightChange();

};

#endif