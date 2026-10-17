#ifndef SERVO_H2S_H
#define SERVO_H2S_H

#include <map>
#include "hardware.h"
#include <Adafruit_PWMServoDriver.h>

class Servo{

private:
    
    static int internalPinChannel;
    static std::map<int, int> internalPins;
    static uint8_t internalPWMFreq;

    static Adafruit_PWMServoDriver* PCAPwm;

    static int servoTicks(float angle);
    static void _setAngle(int servo, float angle);

    public:
    static void setPCA(Adafruit_PWMServoDriver* pcaPwm);
    static void setInternalPWMFreq(uint8_t frequency);
    static void addInternalPwm(uint8_t id, uint8_t pin);
    static void setAngle(int id, float angle);

};



#endif