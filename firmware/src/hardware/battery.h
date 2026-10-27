#ifndef BATTERY_H2S_H
#define BATTERY_H2S_H

#include "batteryMath.h"

/*
 * Battery sense on the board (BATTERY_* in hardware.h): read once per control tick.
 */
namespace BatterySense {
    /** @param cells, lowCellVolts the settings (2S / 3S - the ADC's range; a cell under this = low) */
    void begin(int cells, float lowCellVolts);
    /** The settings changed: the cells (the ADC's range) and the low threshold */
    void configure(int cells, float lowCellVolts);
    /** Read the pin and update the monitor - call once per control tick */
    void update(uint32_t nowMs);
    const Battery::Monitor& monitor();
    /** Short text for the OLED: "7.84V", "LOW 6.9V", "BAT <7V" */
    void describe(char* out, int size);
}

#endif
