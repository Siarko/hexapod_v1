#ifndef BATTERY_MATH_H2S_H
#define BATTERY_MATH_H2S_H

#include <stdint.h>

/*
 * Battery voltage from the sense input (IO33): VBAT -> zener (~6.8 V) -> 30.9k -> pin -> 9.53k -> GND
 * (docs/firmware.md, "Board hardware"). The zener takes an offset off, the divider scales the rest:
 *     VBAT = offset + scale * V_pin
 * No Arduino dependencies, unit tested on the host.
 * Below the zener voltage the pin reads ~0: the battery is then "below range", not 0 V.
 */
namespace Battery {

    struct Calibration{
        /** Battery voltage at 0 V on the pin (~ zener voltage), V */
        float offsetV;
        /** Battery volts per pin volt (~ (30.9k + 9.53k) / 9.53k) */
        float scale;
    };

    /** From the schematic - replace with a two point calibration against a multimeter */
    const Calibration NOMINAL = {6.8f, (30.9f + 9.53f) / 9.53f};

    /**
     * Raw ADC value (0..4095) under which the reading means "below the measurable range". The ESP32 ADC
     * reads 0 below roughly 75 mV at 0 dB, and the mV conversion then returns a constant (~75 mV), so
     * the raw value has to decide.
     */
    const int BELOW_RANGE_RAW = 1;
    /** Lowest per-cell voltage under load before the low battery warning, V */
    const float LOW_CELL_V = 3.5f;

    inline float volts(float pinMv, const Calibration& c){
        return c.offsetV + c.scale * pinMv / 1000.0f;
    }

    /**
     * Two point calibration: pin readings at two battery voltages measured with a multimeter.
     * @return false if the points are too close to tell
     */
    inline bool calibrate(float pinMv1, float batteryV1, float pinMv2, float batteryV2, Calibration& out){
        float dPin = (pinMv2 - pinMv1) / 1000.0f;
        if(dPin < 0.01f && dPin > -0.01f){
            return false;
        }
        out.scale = (batteryV2 - batteryV1) / dPin;
        out.offsetV = batteryV1 - out.scale * pinMv1 / 1000.0f;
        return true;
    }

    /**
     * Filtered battery voltage from pin readings taken every control tick:
     * a slow average for display, and the lowest value of a lightly filtered signal over the last full
     * second - sags under load last a few tens of ms and disappear in the average.
     */
    class Monitor{
    public:
        static const uint32_t WINDOW_MS = 1000;
        /** Smoothing factors per sample at 50 Hz: display ~1 s, sags ~60 ms */
        static constexpr float SLOW = 0.02f;
        static constexpr float FAST = 0.3f;

        Monitor(const Calibration& calibration, int cells) : calibration(calibration), cells(cells){}

        /**
         * @param pinMv calibrated pin voltage
         * @param raw   raw ADC value of the same reading (0 = nothing measurable)
         */
        void update(float pinMv, int raw, uint32_t nowMs){
            lastPinMv = pinMv;
            float v = volts(pinMv, calibration);
            if(!started){
                slow = fast = v;
                windowMin = lastWindowMin = v;
                windowStart = nowMs;
                started = true;
            }
            slow += (v - slow) * SLOW;
            fast += (v - fast) * FAST;
            if(fast < windowMin){
                windowMin = fast;
            }
            if(nowMs - windowStart >= WINDOW_MS){
                lastWindowMin = windowMin;
                windowMin = fast;
                windowStart = nowMs;
            }
            belowRange = raw < BELOW_RANGE_RAW;
        }

        bool hasReading() const { return started; }
        /** Averaged battery voltage, V */
        float getVolts() const { return slow; }
        /** Lowest voltage during the last full second, V */
        float getMinVolts() const { return lastWindowMin; }
        /** The pin reads ~0: the battery is below what can be measured (or not connected) */
        bool isBelowRange() const { return belowRange; }
        /** A reading in the measurable range - the volts mean something */
        bool isValid() const { return started && !belowRange; }
        bool isLow() const { return started && (belowRange || slow < cells * lowCellV); }
        float getLastPinMv() const { return lastPinMv; }
        int getCells() const { return cells; }
        /** The settings (Battery: cells, low per cell) */
        void setCells(int n){ cells = n; }
        void setLowCellVolts(float v){ lowCellV = v; }

    private:
        Calibration calibration;
        int cells;
        float lowCellV = LOW_CELL_V;
        bool started = false;
        bool belowRange = false;
        float slow = 0, fast = 0;
        float windowMin = 0, lastWindowMin = 0;
        uint32_t windowStart = 0;
        float lastPinMv = 0;
    };
}

#endif
