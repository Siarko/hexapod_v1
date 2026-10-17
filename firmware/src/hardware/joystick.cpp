#include "joystick.h"
#include <Arduino.h>

volatile uint8_t Joystick::state = 0;
bool Joystick::changed = false;
volatile unsigned long Joystick::lastTime = 0;

void Joystick::init(){
  pinMode(JOY_UP, INPUT_PULLDOWN);
  pinMode(JOY_DOWN, INPUT_PULLDOWN);
  pinMode(JOY_LEFT, INPUT_PULLDOWN);
  pinMode(JOY_RIGHT, INPUT_PULLDOWN);
  pinMode(JOY_PRESS, INPUT_PULLDOWN);

  attachInterrupt(JOY_PRESS, Joystick::pressChange, CHANGE);
  attachInterrupt(JOY_UP, Joystick::upChange, CHANGE);
  attachInterrupt(JOY_DOWN, Joystick::downChange, CHANGE);
  attachInterrupt(JOY_LEFT, Joystick::leftChange, CHANGE);
  attachInterrupt(JOY_RIGHT, Joystick::rightChange, CHANGE);
}

uint8_t Joystick::getState(){
    return Joystick::state;
}

void IRAM_ATTR Joystick::pressChange(){Joystick::setState(1);}
void IRAM_ATTR Joystick::upChange(){Joystick::setState(2);}
void IRAM_ATTR Joystick::downChange(){Joystick::setState(3);}
void IRAM_ATTR Joystick::leftChange(){Joystick::setState(4);}
void IRAM_ATTR Joystick::rightChange(){Joystick::setState(5);}

void IRAM_ATTR Joystick::setState(uint8_t state){
    if(micros()-Joystick::lastTime<10000){
        return;
    }
    Joystick::lastTime = micros();
    if(Joystick::state == state){
        Joystick::state = 0;
    }else{
    Joystick::state = state;
    }
    Joystick::changed = true;
}

bool Joystick::hasChanged(){
    bool result = Joystick::changed;
    Joystick::changed = false;
    return result;
}