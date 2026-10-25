#ifndef SERVO_H2S_H
#define SERVO_H2S_H

#include "boardConfig.h"
#include <Adafruit_PWMServoDriver.h>

class Servo{
public:
    /** Servo ids are 0..MAX_SERVO_ID-1: 0..15 the PCA9685 channels, the rest only with addInternalPwm */
    static const int MAX_SERVO_ID = 32;

private:
    
    static int internalPinChannel;
    /** The LEDC channel of a servo driven by the ESP32 itself, -1 = on the PCA9685 (ids 0..15) */
    static int8_t ledcChannel[MAX_SERVO_ID];
    static uint8_t internalPWMFreq;

    static Adafruit_PWMServoDriver* PCAPwm;
    static uint8_t pcaAddress;
    /** setAngles: off tick of every PCA9685 channel, and which ones are to be written */
    static uint16_t pcaTicks[16];
    static uint16_t pcaPending;

    public:

    /** @param address I2C address the driver was created with (setAngles writes the registers directly) */
    static void setPCA(Adafruit_PWMServoDriver* pcaPwm, uint8_t address = Board::PCA_ADDRESS);
    static void setInternalPWMFreq(uint8_t frequency);
    static void addInternalPwm(uint8_t id, uint8_t pin);
    /**
     * Servo angles in degrees (0..Board::SERVO_RANGE_DEG, out of range clamped). NaN / infinity and ids that are
     * neither a PCA9685 channel nor an internal PWM (e.g. -1, a leg not configured) are ignored - nothing is sent.
     * The PCA9685 channels go out in one I2C transaction per run of consecutive channels (register
     * auto-increment, enabled by Adafruit_PWMServoDriver::setPWMFreq) instead of one per servo - 16 servos took
     * ~7 ms of the 20 ms control tick.
     */
    static void setAngles(const int* ids, const float* angles, int count);
    /**
     * No servo gets a pulse any more - as after power on (the PCA9685's reset state: every channel fully off; the
     * ESP32's own PWMs at 0): the servos go loose. The next setAngles drives a channel again (its OFF register's
     * full-off bit cleared by the ticks)
     */
    static void release();

};



#endif