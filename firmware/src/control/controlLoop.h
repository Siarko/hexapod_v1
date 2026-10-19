#ifndef CONTROL_LOOP_H2S_H
#define CONTROL_LOOP_H2S_H

#include <Arduino.h>

/*
 * Fixed-rate tick for loop(): waitForNextTick() blocks until the next 20 ms boundary (50 Hz, the servo
 * PWM rate) and keeps statistics of the work done between ticks.
 * A tick that overran its period is counted and the schedule restarts from now - no burst of
 * catch-up ticks.
 */
class ControlLoop{
public:
    static const uint32_t PERIOD_MS = 20;

    void waitForNextTick(){
        uint32_t workUs = micros() - tickStartUs;
        if(started){
            if(workUs > maxWorkUs){
                maxWorkUs = workUs;
            }
            if(xTaskDelayUntil(&lastWake, pdMS_TO_TICKS(PERIOD_MS)) == pdFALSE){
                overruns++;
                lastWake = xTaskGetTickCount();
            }
        }else{
            started = true;
            lastWake = xTaskGetTickCount();
        }
        tickStartUs = micros();
        ticks++;
    }

    uint32_t getTicks() const { return ticks; }
    /** Work done in this tick so far, microseconds */
    uint32_t getElapsedUs() const { return micros() - tickStartUs; }
    /** Ticks whose work took longer than PERIOD_MS */
    uint32_t getOverruns() const { return overruns; }
    /** Longest work between two ticks since the last resetMaxWork(), microseconds */
    uint32_t getMaxWorkUs() const { return maxWorkUs; }
    void resetMaxWork(){ maxWorkUs = 0; }

private:
    bool started = false;
    TickType_t lastWake = 0;
    uint32_t tickStartUs = 0;
    uint32_t ticks = 0;
    uint32_t overruns = 0;
    uint32_t maxWorkUs = 0;
};

#endif
