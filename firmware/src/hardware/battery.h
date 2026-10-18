#ifndef BATTERY_H2S_H
#define BATTERY_H2S_H

#include "batteryMath.h"

/*
 * Battery sense on the board (BATTERY_* in hardware.h): read once per control tick.
 */
namespace BatterySense {
    void begin();
    /** Read the pin and update the monitor - call once per control tick */
    void update(uint32_t nowMs);
    const Battery::Monitor& monitor();
    /** Short text for the OLED: "7.84V", "LOW 6.9V", "BAT <7V" */
    void describe(char* out, int size);
}

#endif
