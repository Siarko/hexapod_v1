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
    static uint8_t pcaAddress;
    /** setAngles: off tick of every PCA9685 channel, and which ones are to be written */
    static uint16_t pcaTicks[16];
    static uint16_t pcaPending;

    static void writeTicks(int servoId, uint16_t ticks);

    public:
    /** @param address I2C address the driver was created with (setAngles writes the registers directly) */
    static void setPCA(Adafruit_PWMServoDriver* pcaPwm, uint8_t address = 0x40);
    static void setInternalPWMFreq(uint8_t frequency);
    static void addInternalPwm(uint8_t id, uint8_t pin);
    /**
     * Set servo angle in degrees (0..SERVO_MOVEMENT_ANGLE). Out of range angles are clamped,
     * NaN/infinity is ignored (nothing is sent).
     * @return false if the angle was not applied as given (clamped or ignored)
     */
    static bool setAngle(int id, float angle);
    /**
     * setAngle() for many servos: the PCA9685 channels go out in one I2C transaction per run of consecutive
     * channels (register auto-increment, enabled by Adafruit_PWMServoDriver::setPWMFreq) instead of one per
     * servo - 16 servos took ~7 ms of the 20 ms control tick.
     */
    static void setAngles(const int* ids, const float* angles, int count);

};



#endif