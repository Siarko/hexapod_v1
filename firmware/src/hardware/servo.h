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

    static void writeTicks(int servoId, uint16_t ticks);

    public:
    static void setPCA(Adafruit_PWMServoDriver* pcaPwm);
    static void setInternalPWMFreq(uint8_t frequency);
    static void addInternalPwm(uint8_t id, uint8_t pin);
    /**
     * Set servo angle in degrees (0..SERVO_MOVEMENT_ANGLE). Out of range angles are clamped,
     * NaN/infinity is ignored (nothing is sent).
     * @return false if the angle was not applied as given (clamped or ignored)
     */
    static bool setAngle(int id, float angle);

};



#endif