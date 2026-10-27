#include "battery.h"
#include <Arduino.h>
#include <esp_adc_cal.h>
#include <stdio.h>
#include "boardConfig.h"

namespace BatterySense {

    static const Battery::Calibration CALIBRATION = {Board::BATTERY_OFFSET_V, Board::BATTERY_SCALE};
    static Battery::Monitor batteryMonitor(CALIBRATION, Board::BATTERY_CELLS);
    static const uint32_t LOG_INTERVAL_MS = 5000;
    static uint32_t lastLogMs = 0;
    static int lastRaw = 0;
    /**
     * ADC characterisation (eFuse calibration of this chip), made once: analogReadMilliVolts() redoes it on
     * every call (~0.6-2 ms per control tick). Same function and parameters, so the same millivolts.
     */
    static esp_adc_cal_characteristics_t adcCharacteristics;

    void configure(int cells, float lowCellVolts){
        // 2S: at most ~0.4 V on the pin - the most sensitive range; 3S: up to ~1.4 V (the divider's calibration,
        // Board::BATTERY_OFFSET_V / SCALE, was measured at 2S only)
        adc_atten_t attenuation = cells <= 2 ? ADC_ATTEN_DB_0 : ADC_ATTEN_DB_11;
        analogSetPinAttenuation(Board::BATTERY_SENSE_PIN, (adc_attenuation_t)attenuation);
        // as analogReadMilliVolts(): ADC1 (pin 33), 12 bits, default Vref 1100 mV when the eFuse has none
        esp_adc_cal_characterize(ADC_UNIT_1, attenuation, ADC_WIDTH_BIT_12, 1100, &adcCharacteristics);
        batteryMonitor.setCells(cells);
        batteryMonitor.setLowCellVolts(lowCellVolts);
    }

    void begin(int cells, float lowCellVolts){
        configure(cells, lowCellVolts);
        update(millis());
        if(batteryMonitor.isBelowRange()){
            // the pin reads nothing (no battery, or under the zener's offset): the volts would be a constant
            Serial.printf("Battery -> %dS, below range (< %.1f V or not connected)\n", cells, Board::BATTERY_OFFSET_V);
        }else{
            Serial.printf("Battery -> %dS, pin %.0f mV, %.2f V\n", cells,
                          batteryMonitor.getLastPinMv(), batteryMonitor.getVolts());
        }
    }

    void update(uint32_t nowMs){
        // one reading: mV calibrated with the eFuse reference of this chip; raw to tell "nothing measurable"
        int raw = analogRead(Board::BATTERY_SENSE_PIN);
        float pinMv = (float)esp_adc_cal_raw_to_voltage(raw, &adcCharacteristics);
        batteryMonitor.update(pinMv, raw, nowMs);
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
            snprintf(out, size, "BAT<%.0fV", Board::BATTERY_OFFSET_V);
        }else if(batteryMonitor.isLow()){
            snprintf(out, size, "LOW %.1fV", batteryMonitor.getVolts());
        }else{
            snprintf(out, size, "%.2fV", batteryMonitor.getVolts());
        }
    }
}
