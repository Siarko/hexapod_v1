#ifndef GAMEPAD_PAD_PROFILES_H2S_H
#define GAMEPAD_PAD_PROFILES_H2S_H

#include <stdint.h>
#include <stdio.h>
#include "padMapping.h"

/*
 * The gamepad's bindings per pad (docs/firmware.md Gamepad): one profile per pad name in NVS namespace `padmap`, the
 * defaults (Pad::defaultBindings) while none is stored. The control loop's mapper and the OLED's Gamepad > Buttons
 * both use the active one - all in loop(), no lock.
 */
namespace PadProfiles {

    const int PROFILE_NAME_MAX = 31;

    /** A pad's stored bindings (the configuration exports: web/configFile.h) */
    struct Profile{
        char name[PROFILE_NAME_MAX + 1];
        Pad::Bindings bindings;
    };

    /** The NVS key of a pad's profile: "p" + 8 hex of the name's FNV-1a hash (keys are at most 15 characters) */
    inline void keyOf(const char* name, char out[10]){
        uint32_t h = 2166136261u;
        for(const char* c = name; *c != 0; c++){
            h = (h ^ (uint8_t)*c) * 16777619u;
        }
        snprintf(out, 10, "p%08x", (unsigned)h);
    }

    /** The paired pad's name: its profile becomes the active one (loaded when the name changes) */
    void use(const char* name);
    const Pad::Bindings& bindings();
    /** Changes at every new active profile / change - the mapper takes the bindings over when it moves */
    uint32_t revision();
    /** The active profile changed and saved. @return false: not saved (no pad, NVS) */
    bool change(const Pad::Bindings& b);
    /** The active profile back to the defaults (its NVS entry removed) */
    void reset();
    /** The stored profiles (any pad, paired or not) into out. @return how many (at most max) */
    int stored(Profile* out, int max);
    /**
     * A pad's profile saved (an import; the defaults: its entry removed); the active one taken over if it is that pad's.
     * @return false: not saved
     */
    bool store(const Profile& p);
}

#endif
