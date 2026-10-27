#include "padProfiles.h"
#include <Arduino.h>
#include <Preferences.h>

namespace PadProfiles {

    namespace {
        const char* PREFS = "padmap";
        const uint8_t VERSION = 1;

        /** As stored; slots added later at the end (a shorter blob: the rest at their defaults) */
        struct Blob{
            uint8_t version;
            uint8_t count;
            char name[PROFILE_NAME_MAX + 1];
            uint8_t slot[Pad::SLOT_COUNT];
        };

        Pad::Bindings active = Pad::defaultBindings();
        char activeName[PROFILE_NAME_MAX + 1] = "";
        uint32_t rev = 1;

        Pad::Bindings load(const char* name){
            Pad::Bindings b = Pad::defaultBindings();
            if(name[0] == 0){
                return b;
            }
            char key[10];
            keyOf(name, key);
            Preferences prefs;
            if(!prefs.begin(PREFS, true)){
                return b;   // nothing stored yet
            }
            Blob blob;
            size_t n = prefs.getBytesLength(key);
            if(n >= offsetof(Blob, slot) && n <= sizeof(blob) && prefs.getBytes(key, &blob, n) == n
               && blob.version == VERSION && strncmp(blob.name, name, PROFILE_NAME_MAX) == 0){
                int count = blob.count < Pad::SLOT_COUNT ? blob.count : Pad::SLOT_COUNT;
                count = (int)(n - offsetof(Blob, slot)) < count ? (int)(n - offsetof(Blob, slot)) : count;
                for(int i = 0; i < count; i++){
                    if(blob.slot[i] < Pad::SOURCE_COUNT){
                        b.slot[i] = blob.slot[i];
                    }
                }
                Serial.printf("PAD -> buttons: %s's own\n", name);
            }
            prefs.end();
            return b;
        }
    }

    void use(const char* name){
        if(strncmp(name, activeName, PROFILE_NAME_MAX) == 0){
            return;
        }
        snprintf(activeName, sizeof(activeName), "%s", name);
        active = load(activeName);
        rev++;
    }

    const Pad::Bindings& bindings(){
        return active;
    }

    uint32_t revision(){
        return rev;
    }

    bool change(const Pad::Bindings& b){
        active = b;
        rev++;
        if(activeName[0] == 0){
            return false;
        }
        Blob blob = {};
        blob.version = VERSION;
        blob.count = Pad::SLOT_COUNT;
        snprintf(blob.name, sizeof(blob.name), "%s", activeName);
        memcpy(blob.slot, b.slot, sizeof(blob.slot));
        char key[10];
        keyOf(activeName, key);
        Preferences prefs;
        bool ok = prefs.begin(PREFS, false) && prefs.putBytes(key, &blob, sizeof(blob)) == sizeof(blob);
        prefs.end();
        return ok;
    }

    void reset(){
        active = Pad::defaultBindings();
        rev++;
        if(activeName[0] == 0){
            return;
        }
        char key[10];
        keyOf(activeName, key);
        Preferences prefs;
        if(prefs.begin(PREFS, false)){
            prefs.remove(key);
            prefs.end();
        }
    }
}
