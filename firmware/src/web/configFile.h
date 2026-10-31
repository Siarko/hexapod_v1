#ifndef WEB_CONFIG_FILE_H2S_H
#define WEB_CONFIG_FILE_H2S_H

#include <math.h>
#include <string.h>
#include <ArduinoJson.h>
#include "remoteMessages.h"
#include "../settings/settings.h"
#include "../gamepad/padMapping.h"
#include "../gamepad/padProfiles.h"

/*
 * A configuration export (docs/firmware.md Configuration exports): the file robot.py settings export writes to the SD
 * card's /config/<name>.json - edit it on a computer, import it back. No Arduino dependencies, host tested
 * (test_remote_commands).
 *
 *   {"format": "hexapod-config", "version": 2,
 *    "settings": {every setting, the passwords too},
 *    "servoOffsetsDeg": [[coxa, femur, tibia] x 6 legs, firmware legs 1-6],
 *    "pads": [{"name": "<the pad's name>", "buttons": {"<Pad::slotKey>": "<Pad::sourceName>", ...}}, ...]}
 *
 * Every section is optional on import (a version 1 file has the settings only): what is missing stays as it is. The
 * settings may be any subset; a pad's missing buttons are its defaults ("-" = not bound); the pads not in the file
 * keep their profiles (a pad with only default buttons: its profile removed). The IMU's level is not here: it is
 * calibrated again at every start.
 */
namespace Remote {

    const char* const CONFIG_FORMAT = "hexapod-config";
    const int CONFIG_VERSION = 2;
    /** The directory of the exports */
    const char* const CONFIG_DIR = "/config";
    /** The biggest export read back, bytes */
    const size_t CONFIG_MAX_BYTES = 8192;
    /** The JSON documents' capacity (the heap, only while exporting / importing) */
    const size_t CONFIG_DOC_BYTES = 8192;

    /** An export's name: 1-24 of A-Z a-z 0-9 _ - (a file name on any card, no path) */
    inline bool validConfigName(const char* name){
        size_t n = name != nullptr ? strlen(name) : 0;
        if(n == 0 || n > 24){
            return false;
        }
        for(size_t i = 0; i < n; i++){
            char c = name[i];
            if(!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '-')){
                return false;
            }
        }
        return true;
    }

    /** What an export holds (in RAM ~1 KB: allocated only while exporting / importing) */
    struct Config{
        static const int LEGS = 6;
        static const int MAX_PADS = 8;
        /** Anything beyond this is not a servo offset (LegConfig's own check) */
        static constexpr float MAX_OFFSET_DEG = 360.0f;

        Settings::Values settings;
        /** Read back: these sections were in the file */
        bool hasSettings = false, hasOffsets = false;
        /** [firmware leg][coxa, femur, tibia], degrees */
        float offsetsDeg[LEGS][3] = {};
        int padCount = 0;
        PadProfiles::Profile pads[MAX_PADS] = {};
    };

    /** c into doc (pointers to c's strings: c outlives doc). @return false: doc too small */
    inline bool configToJson(const Config& c, JsonDocument& doc){
        doc["format"] = CONFIG_FORMAT;
        doc["version"] = CONFIG_VERSION;
        fillSettingsValues(doc.createNestedObject("settings"), c.settings, true);
        JsonArray legs = doc.createNestedArray("servoOffsetsDeg");
        for(int l = 0; l < Config::LEGS; l++){
            JsonArray joints = legs.createNestedArray();
            for(int j = 0; j < 3; j++){
                joints.add(round(c.offsetsDeg[l][j] * 100.0) / 100.0);   // as a double: "12.3", not "12.30000019"
            }
        }
        JsonArray pads = doc.createNestedArray("pads");
        for(int p = 0; p < c.padCount; p++){
            JsonObject pad = pads.createNestedObject();
            pad["name"] = (const char*)c.pads[p].name;
            JsonObject buttons = pad.createNestedObject("buttons");
            for(int s = 0; s < Pad::SLOT_COUNT; s++){
                buttons[Pad::slotKey(s)] = Pad::sourceName((Pad::Source)c.pads[p].bindings.slot[s]);
            }
        }
        return !doc.overflowed();
    }

    /**
     * A pad's {"name", "buttons"} -> p (the defaults, the file's buttons bound over them). @return false: error / badKey
     * say why
     */
    inline bool padFromJson(JsonObjectConst pad, PadProfiles::Profile& p, const char*& badKey, const char*& error){
        const char* name = pad["name"] | "";
        size_t length = strlen(name);
        if(length == 0 || length > (size_t)PadProfiles::PROFILE_NAME_MAX){
            badKey = "pads";
            error = "a pad's name: 1-31 characters";
            return false;
        }
        memcpy(p.name, name, length + 1);
        p.bindings = Pad::defaultBindings();
        JsonObjectConst buttons = pad["buttons"];
        if(buttons.isNull()){
            return true;   // the defaults
        }
        bool bound[Pad::SOURCE_COUNT] = {};
        for(JsonPairConst kv : buttons){
            badKey = kv.key().c_str();
            int slot = 0;
            while(slot < Pad::SLOT_COUNT && strcmp(Pad::slotKey(slot), badKey) != 0){
                slot++;
            }
            if(slot == Pad::SLOT_COUNT){
                error = "unknown button action";
                return false;
            }
            Pad::Source source = Pad::sourceByName(kv.value() | "?");
            if(source == Pad::SOURCE_COUNT){
                error = "unknown pad input (A, LB, LY+, LT, - ...)";
                return false;
            }
            if(source != Pad::SRC_NONE && bound[source]){
                error = "a pad input bound twice";
                return false;
            }
            bound[source] = true;
            Pad::bind(p.bindings, slot, source);   // takes it from a default slot the file does not name
        }
        return true;
    }

    /**
     * An export read back -> c (c.settings: the current ones, the file's over them; all or nothing - c changes only if
     * the whole file is valid). The text is parsed in place (its strings end up in c, copied).
     * @return false: error says why (not an export, a newer version, a bad value: badKey)
     */
    inline bool configFromJson(char* text, Config& c, const char*& badKey, const char*& error){
        badKey = "";
        DynamicJsonDocument doc(CONFIG_DOC_BYTES);
        if(doc.capacity() == 0){
            error = "no memory";
            return false;
        }
        if(deserializeJson(doc, text) != DeserializationError::Ok){
            error = "not JSON (or too big)";
            return false;
        }
        if(strcmp(doc["format"] | "", CONFIG_FORMAT) != 0){
            error = "not a hexapod configuration";
            return false;
        }
        if((doc["version"] | 0) < 1 || (doc["version"] | 0) > CONFIG_VERSION){
            error = "made by a newer firmware";
            return false;
        }
        Settings::Values settings = c.settings;
        JsonObjectConst values = doc["settings"];
        if(!values.isNull() && !parseSettingsValues(values, settings, badKey, error)){
            return false;
        }
        float offsets[Config::LEGS][3];
        JsonArrayConst legs = doc["servoOffsetsDeg"];
        if(!legs.isNull()){
            badKey = "servoOffsetsDeg";
            if(legs.size() != Config::LEGS){
                error = "6 legs of [coxa, femur, tibia]";
                return false;
            }
            for(int l = 0; l < Config::LEGS; l++){
                JsonArrayConst joints = legs[l];
                if(joints.size() != 3){
                    error = "6 legs of [coxa, femur, tibia]";
                    return false;
                }
                for(int j = 0; j < 3; j++){
                    float v = joints[j] | NAN;
                    if(!joints[j].is<float>() || !isfinite(v) || fabsf(v) > Config::MAX_OFFSET_DEG){
                        error = "an offset: degrees, -360..360";
                        return false;
                    }
                    offsets[l][j] = v;
                }
            }
        }
        JsonArrayConst pads = doc["pads"];
        if(!pads.isNull() && pads.size() > (size_t)Config::MAX_PADS){
            badKey = "pads";
            error = "at most 8 pads";
            return false;
        }
        // the pads last: parsed straight into c only once everything else is valid
        PadProfiles::Profile padsRead[Config::MAX_PADS];
        int padCount = 0;
        for(JsonObjectConst pad : pads){
            if(!padFromJson(pad, padsRead[padCount], badKey, error)){
                return false;
            }
            padCount++;
        }
        c.settings = settings;
        c.hasSettings = !values.isNull();
        c.hasOffsets = !legs.isNull();
        if(c.hasOffsets){
            memcpy(c.offsetsDeg, offsets, sizeof(offsets));
        }
        c.padCount = padCount;
        memcpy(c.pads, padsRead, sizeof(PadProfiles::Profile) * padCount);
        badKey = "";
        return true;
    }
}

#endif
