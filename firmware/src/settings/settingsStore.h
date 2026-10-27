#ifndef SETTINGS_STORE_H2S_H
#define SETTINGS_STORE_H2S_H

#include "settings.h"

/*
 * The settings in NVS (namespace "hexset", a key per setting - Settings::spec) and the current values for every task:
 * the control loop (the OLED's settings screens) changes them, the web task (Wi-Fi), the battery, the display read
 * them - a copy under a lock, a version number tells a reader that something changed.
 */
namespace SettingsStore {
    /** setup(), before the network starts */
    void begin();
    /** A copy of the current values (any task) */
    Settings::Values get();
    /** Saves the fields that changed and makes v current. @return false: a write failed (v current anyway, until reboot) */
    bool set(const Settings::Values& v);
    /** Grows with every set() */
    uint32_t version();
}

#endif
