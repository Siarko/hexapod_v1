#include "battery.h"
#include <Arduino.h>
#include <stdio.h>
#include "hardware.h"

namespace BatterySense {

    static const Battery::Calibration CALIBRATION = {BATTERY_OFFSET_V, BATTERY_SCALE};
    static Battery::Monitor batteryMonitor(CALIBRATION, BATTERY_CELLS);
    static const uint32_t LOG_INTERVAL_MS = 5000;
    static uint32_t lastLogMs = 0;
    static int lastRaw = 0;

    void begin(){
        // 2S: at most ~0.4 V on the pin - the most sensitive range; 3S: up to ~1.4 V
        analogSetPinAttenuation(BATTERY_SENSE_PIN, BATTERY_CELLS <= 2 ? ADC_0db : ADC_11db);
        update(millis());
        Serial.printf("Battery -> %dS, pin %.0f mV, %.2f V\n", BATTERY_CELLS,
                      batteryMonitor.getLastPinMv(), batteryMonitor.getVolts());
    }

    void update(uint32_t nowMs){
        // mV calibrated with the eFuse reference of this chip; raw to tell "nothing measurable"
        int raw = analogRead(BATTERY_SENSE_PIN);
        batteryMonitor.update((float)analogReadMilliVolts(BATTERY_SENSE_PIN), raw, nowMs);
        lastRaw = raw;
        if(nowMs - lastLogMs >= LOG_INTERVAL_MS){
            lastLogMs = nowMs;
            // raw ADC value too: at the bottom of the range the mV conversion returns a constant
            Serial.printf("BAT %.2f V (min %.2f V in the last second, pin %.0f mV, raw %d)%s\n",
                          batteryMonitor.getVolts(), batteryMonitor.getMinVolts(), batteryMonitor.getLastPinMv(),
                          lastRaw,
                          batteryMonitor.isBelowRange() ? " below range" : batteryMonitor.isLow() ? " LOW" : "");
        }
    }

    const Battery::Monitor& monitor(){
        return batteryMonitor;
    }

    void describe(char* out, int size){
        if(batteryMonitor.isBelowRange()){
            snprintf(out, size, "BAT<%.0fV", BATTERY_OFFSET_V);
        }else if(batteryMonitor.isLow()){
            snprintf(out, size, "LOW %.1fV", batteryMonitor.getVolts());
        }else{
            snprintf(out, size, "%.2fV", batteryMonitor.getVolts());
        }
    }
}
