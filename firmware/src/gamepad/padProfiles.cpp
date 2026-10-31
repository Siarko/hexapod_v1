#include "padProfiles.h"
#include <Arduino.h>
#include <Preferences.h>
#include <nvs.h>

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

        /**
         * The blob under key read into b (over the defaults). @param name the pad's name it must be for (nullptr: any -
         * its name to nameOut). @return false: no valid profile there
         */
        bool readBlob(Preferences& prefs, const char* key, const char* name, Pad::Bindings& b, char* nameOut = nullptr){
            Blob blob;
            size_t n = prefs.getBytesLength(key);
            if(n < offsetof(Blob, slot) || n > sizeof(blob) || prefs.getBytes(key, &blob, n) != n || blob.version != VERSION){
                return false;
            }
            blob.name[PROFILE_NAME_MAX] = 0;
            if(name != nullptr && strncmp(blob.name, name, PROFILE_NAME_MAX) != 0){
                return false;
            }
            b = Pad::defaultBindings();
            int count = blob.count < Pad::SLOT_COUNT ? blob.count : Pad::SLOT_COUNT;
            count = (int)(n - offsetof(Blob, slot)) < count ? (int)(n - offsetof(Blob, slot)) : count;
            for(int i = 0; i < count; i++){
                if(blob.slot[i] < Pad::SOURCE_COUNT){
                    b.slot[i] = blob.slot[i];
                }
            }
            if(nameOut != nullptr){
                memcpy(nameOut, blob.name, PROFILE_NAME_MAX + 1);
            }
            return true;
        }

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
            if(readBlob(prefs, key, name, b)){
                Serial.printf("PAD -> buttons: %s's own\n", name);
            }
            prefs.end();
            return b;
        }

        bool save(const char* name, const Pad::Bindings& b){
            Blob blob = {};
            blob.version = VERSION;
            blob.count = Pad::SLOT_COUNT;
            snprintf(blob.name, sizeof(blob.name), "%s", name);
            memcpy(blob.slot, b.slot, sizeof(blob.slot));
            char key[10];
            keyOf(name, key);
            Preferences prefs;
            bool ok = prefs.begin(PREFS, false) && prefs.putBytes(key, &blob, sizeof(blob)) == sizeof(blob);
            prefs.end();
            return ok;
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
        return activeName[0] != 0 && save(activeName, b);
    }

    int stored(Profile* out, int max){
        int count = 0;
        Preferences prefs;
        if(!prefs.begin(PREFS, true)){
            return 0;
        }
        nvs_iterator_t it = nvs_entry_find("nvs", PREFS, NVS_TYPE_BLOB);
        while(it != nullptr && count < max){
            nvs_entry_info_t info;
            nvs_entry_info(it, &info);
            if(readBlob(prefs, info.key, nullptr, out[count].bindings, out[count].name)){
                count++;
            }
            it = nvs_entry_next(it);
        }
        nvs_release_iterator(it);
        prefs.end();
        return count;
    }

    bool store(const Profile& p){
        if(p.name[0] == 0){
            return false;
        }
        Pad::Bindings defaults = Pad::defaultBindings();
        if(memcmp(p.bindings.slot, defaults.slot, sizeof(defaults.slot)) == 0){
            // the defaults: no profile (like reset())
            char key[10];
            keyOf(p.name, key);
            Preferences prefs;
            if(prefs.begin(PREFS, false)){
                prefs.remove(key);
                prefs.end();
            }
        }else if(!save(p.name, p.bindings)){
            return false;
        }
        if(strncmp(p.name, activeName, PROFILE_NAME_MAX) == 0){
            active = p.bindings;
            rev++;
        }
        return true;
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
