#ifndef SERVO_MATH_H2S_H
#define SERVO_MATH_H2S_H

#include <math.h>
#include <stdint.h>
#include "boardConfig.h"

/*
 * Servo command math - no Arduino dependencies, unit tested on the host (pio test -e native).
 * Angles are servo commands in degrees: 0..Board::SERVO_RANGE_DEG maps linearly to SERVO_MIN_US..SERVO_MAX_US.
 */
namespace ServoMath {

    const float RANGE_DEG = Board::SERVO_RANGE_DEG;

    /** A real number within the servo travel */
    inline bool isInRange(float degrees){
        return isfinite(degrees) && degrees >= 0 && degrees <= RANGE_DEG;
    }

    /** Clamp to the servo travel (callers must reject NaN/inf first) */
    inline float clamp(float degrees){
        if(degrees < 0){ return 0; }
        if(degrees > RANGE_DEG){ return RANGE_DEG; }
        return degrees;
    }

    /** Pulse width in microseconds, angle clamped to the servo travel */
    inline float pulseUs(float degrees){
        return Board::SERVO_MIN_US + clamp(degrees) / RANGE_DEG * (Board::SERVO_MAX_US - Board::SERVO_MIN_US);
    }

    /** Duty cycle in ticks of a 12-bit PWM timer (PCA9685 / LEDC) running at the given frequency */
    inline uint16_t ticks(float degrees, float frequencyHz){
        return (uint16_t)lroundf(pulseUs(degrees) * frequencyHz * 4096.0f / 1000000.0f);
    }
}

#endif
