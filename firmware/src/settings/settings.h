#ifndef SETTINGS_SETTINGS_H2S_H
#define SETTINGS_SETTINGS_H2S_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

/*
 * The robot's settings changed on the robot itself (user 2026-10-27: "warstwa ustawień które możemy zmieniać w samym
 * robocie za pomocą joysticka i oled") - docs/firmware.md Settings. Kept in NVS a key per setting (settingsStore.cpp),
 * not on the SD card: the Wi-Fi must work without the card. A setting missing or invalid in the store = its default,
 * so adding one never breaks the others. No Arduino dependencies, host tested (test_settings).
 */
namespace Settings {

    enum WifiMode : uint8_t {
        /** The robot's own access point */
        WIFI_HOTSPOT = 0,
        /** Joins a network; the hotspot after WIFI_CONNECT_TIMEOUT_MS without it */
        WIFI_NETWORK = 1,
        /** No Wi-Fi at all (user 2026-10-27): the robot over USB and its own screen only */
        WIFI_DISABLED = 2,
        /**
         * No Wi-Fi, a Bluetooth gamepad instead (user 2026-10-27: one or the other, never both - the Wi-Fi's memory is
         * what Bluetooth needs). Chosen at boot: a change to or from it restarts the board (needsBoardRestart)
         */
        WIFI_BLUETOOTH = 3,
        WIFI_MODE_COUNT
    };

    /** The modes' names (the OLED, the protocol's wifiMode) */
    inline const char* wifiModeName(uint8_t mode){
        static const char* const NAMES[WIFI_MODE_COUNT] = {"hotspot", "wifi", "disabled", "bluetooth"};
        return mode < WIFI_MODE_COUNT ? NAMES[mode] : "?";
    }

    /** The order the OLED's Mode steps through (the stored numbers stay as they were) */
    const uint8_t WIFI_MODE_ORDER[WIFI_MODE_COUNT] = {WIFI_HOTSPOT, WIFI_NETWORK, WIFI_BLUETOOTH, WIFI_DISABLED};

    /** The mode `delta` steps from `mode` in WIFI_MODE_ORDER, wrapping */
    inline uint8_t stepWifiMode(uint8_t mode, int delta){
        int at = 0;
        for(int i = 0; i < WIFI_MODE_COUNT; i++){
            if(WIFI_MODE_ORDER[i] == mode){
                at = i;
            }
        }
        return WIFI_MODE_ORDER[((at + delta) % WIFI_MODE_COUNT + WIFI_MODE_COUNT) % WIFI_MODE_COUNT];
    }

    /** Bluetooth is set up at boot only (its memory is given to the heap otherwise): a change to or from it = a restart */
    inline bool needsBoardRestart(uint8_t from, uint8_t to){
        return (from == WIFI_BLUETOOTH) != (to == WIFI_BLUETOOTH);
    }

    /** @return the mode with this name, -1 = none */
    inline int wifiModeByName(const char* name){
        for(int m = 0; m < WIFI_MODE_COUNT; m++){
            if(strcmp(wifiModeName(m), name) == 0){
                return m;
            }
        }
        return -1;
    }

    const int WIFI_NAME_MAX = 32;
    const int WIFI_PASSWORD_MAX = 63;
    /** WPA2: 8..63 characters */
    const int WIFI_PASSWORD_MIN = 8;
    const int HOSTNAME_MAX = 32;
    const int CHANNEL_MAX = 13;
    const uint16_t LOW_CELL_MIN_MV = 3300, LOW_CELL_MAX_MV = 3800, LOW_CELL_STEP_MV = 50;
    const int BRIGHTNESS_LEVELS = 3;
    /**
     * The screen saver after this many minutes without a button (0 = never) - OLED burn-in: a bouncing logo while the robot
     * stands still, the display off while it moves
     */
    const uint8_t SLEEP_CHOICES[] = {0, 1, 5, 10};
    const int SLEEP_CHOICE_COUNT = 4;

    struct Values{
        uint8_t wifiMode = WIFI_HOTSPOT;
        char hotspotName[WIFI_NAME_MAX + 1] = "H2S_HEX";
        char hotspotPassword[WIFI_PASSWORD_MAX + 1] = "36496481";
        uint8_t hotspotChannel = 1;
        char networkName[WIFI_NAME_MAX + 1] = "";
        /** Empty = an open network */
        char networkPassword[WIFI_PASSWORD_MAX + 1] = "";
        /** The robot's name in the network (DHCP) */
        char hostname[HOSTNAME_MAX + 1] = "hexapod";
        uint8_t batteryCells = 2;
        /** A cell under this = battery low, mV */
        uint16_t lowCellMv = 3500;
        /** 0..BRIGHTNESS_LEVELS-1 */
        uint8_t brightness = BRIGHTNESS_LEVELS - 1;
        uint8_t sleepMinutes = 0;
    };

    enum Field : uint8_t {
        WIFI_MODE, HOTSPOT_NAME, HOTSPOT_PASSWORD, HOTSPOT_CHANNEL, NETWORK_NAME, NETWORK_PASSWORD, HOSTNAME,
        BATTERY_CELLS, LOW_CELL_MV, BRIGHTNESS, SLEEP_MINUTES, FIELD_COUNT
    };

    enum Kind : uint8_t { U8, U16, TEXT };

    /** What applying a change needs */
    enum Apply : uint8_t { APPLY_NOW, APPLY_WIFI };

    struct Spec{
        /** NVS key (at most 15 characters) */
        const char* key;
        Kind kind;
        size_t offset;
        size_t size;
        Apply apply;
        /** Never in a log / the black box */
        bool secret;
    };

    inline const Spec& spec(Field f){
        static const Spec SPECS[FIELD_COUNT] = {
            {"wifiMode", U8, offsetof(Values, wifiMode), 1, APPLY_WIFI, false},
            {"apName", TEXT, offsetof(Values, hotspotName), WIFI_NAME_MAX + 1, APPLY_WIFI, false},
            {"apPass", TEXT, offsetof(Values, hotspotPassword), WIFI_PASSWORD_MAX + 1, APPLY_WIFI, true},
            {"apChannel", U8, offsetof(Values, hotspotChannel), 1, APPLY_WIFI, false},
            {"netName", TEXT, offsetof(Values, networkName), WIFI_NAME_MAX + 1, APPLY_WIFI, false},
            {"netPass", TEXT, offsetof(Values, networkPassword), WIFI_PASSWORD_MAX + 1, APPLY_WIFI, true},
            {"hostname", TEXT, offsetof(Values, hostname), HOSTNAME_MAX + 1, APPLY_WIFI, false},
            {"cells", U8, offsetof(Values, batteryCells), 1, APPLY_NOW, false},
            {"lowCellMv", U16, offsetof(Values, lowCellMv), 2, APPLY_NOW, false},
            {"brightness", U8, offsetof(Values, brightness), 1, APPLY_NOW, false},
            {"sleepMin", U8, offsetof(Values, sleepMinutes), 1, APPLY_NOW, false},
        };
        return SPECS[f];
    }

    inline bool printable(const char* s){
        for(; *s; s++){
            if(*s < 32 || *s > 126){
                return false;
            }
        }
        return true;
    }

    /** A network name: 1..WIFI_NAME_MAX printable characters */
    inline bool validName(const char* s){
        size_t n = strlen(s);
        return n >= 1 && n <= (size_t)WIFI_NAME_MAX && printable(s);
    }

    /** A WPA2 password: WIFI_PASSWORD_MIN..WIFI_PASSWORD_MAX printable; empty only where allowed (an open network) */
    inline bool validPassword(const char* s, bool emptyAllowed){
        size_t n = strlen(s);
        return (n == 0 && emptyAllowed) || (n >= (size_t)WIFI_PASSWORD_MIN && n <= (size_t)WIFI_PASSWORD_MAX && printable(s));
    }

    /** A DHCP host name: letters, digits, '-', not starting or ending with '-' */
    inline bool validHostname(const char* s){
        size_t n = strlen(s);
        if(n < 1 || n > (size_t)HOSTNAME_MAX || s[0] == '-' || s[n - 1] == '-'){
            return false;
        }
        for(; *s; s++){
            bool ok = (*s >= 'a' && *s <= 'z') || (*s >= 'A' && *s <= 'Z') || (*s >= '0' && *s <= '9') || *s == '-';
            if(!ok){
                return false;
            }
        }
        return true;
    }

    inline bool validSleep(uint8_t minutes){
        for(int i = 0; i < SLEEP_CHOICE_COUNT; i++){
            if(SLEEP_CHOICES[i] == minutes){
                return true;
            }
        }
        return false;
    }

    /** One field of v is valid */
    inline bool valid(const Values& v, Field f){
        switch(f){
            case WIFI_MODE: return v.wifiMode < WIFI_MODE_COUNT;
            case HOTSPOT_NAME: return validName(v.hotspotName);
            case HOTSPOT_PASSWORD: return validPassword(v.hotspotPassword, false);
            case HOTSPOT_CHANNEL: return v.hotspotChannel >= 1 && v.hotspotChannel <= CHANNEL_MAX;
            case NETWORK_NAME: return v.networkName[0] == 0 || validName(v.networkName);
            case NETWORK_PASSWORD: return validPassword(v.networkPassword, true);
            case HOSTNAME: return validHostname(v.hostname);
            case BATTERY_CELLS: return v.batteryCells == 2 || v.batteryCells == 3;
            case LOW_CELL_MV:
                return v.lowCellMv >= LOW_CELL_MIN_MV && v.lowCellMv <= LOW_CELL_MAX_MV
                    && (v.lowCellMv - LOW_CELL_MIN_MV) % LOW_CELL_STEP_MV == 0;
            case BRIGHTNESS: return v.brightness < BRIGHTNESS_LEVELS;
            case SLEEP_MINUTES: return validSleep(v.sleepMinutes);
            default: return false;
        }
    }

    /** What a valid value of the field looks like (an error's text for the remotes) */
    inline const char* rule(Field f){
        switch(f){
            case WIFI_MODE: return "hotspot, wifi, bluetooth or disabled";
            case HOTSPOT_NAME: return "1-32 printable characters";
            case HOTSPOT_PASSWORD: return "8-63 printable characters";
            case HOTSPOT_CHANNEL: return "1-13";
            case NETWORK_NAME: return "up to 32 printable characters";
            case NETWORK_PASSWORD: return "empty (open) or 8-63 printable characters";
            case HOSTNAME: return "1-32 of a-z 0-9 -, not starting / ending with -";
            case BATTERY_CELLS: return "2 or 3";
            case LOW_CELL_MV: return "3300-3800 in steps of 50";
            case BRIGHTNESS: return "0-2";
            case SLEEP_MINUTES: return "0, 1, 5 or 10";
            default: return "";
        }
    }

    /** The field with this NVS key (the remotes use the same names), FIELD_COUNT = none */
    inline Field fieldByKey(const char* key){
        for(int f = 0; f < FIELD_COUNT; f++){
            if(strcmp(spec((Field)f).key, key) == 0){
                return (Field)f;
            }
        }
        return FIELD_COUNT;
    }

    /** The field's bytes in v */
    inline void* fieldOf(Values& v, Field f){ return (uint8_t*)&v + spec(f).offset; }
    inline const void* fieldOf(const Values& v, Field f){ return (const uint8_t*)&v + spec(f).offset; }

    /** The field's default copied into v */
    inline void reset(Values& v, Field f){
        static const Values DEFAULTS;
        memcpy(fieldOf(v, f), fieldOf(DEFAULTS, f), spec(f).size);
    }

    inline bool same(const Values& a, const Values& b, Field f){
        if(spec(f).kind == TEXT){
            return strcmp((const char*)fieldOf(a, f), (const char*)fieldOf(b, f)) == 0;
        }
        return memcmp(fieldOf(a, f), fieldOf(b, f), spec(f).size) == 0;
    }

    /** Any field that needs `apply` differs */
    inline bool differ(const Values& a, const Values& b, Apply apply){
        for(int f = 0; f < FIELD_COUNT; f++){
            if(spec((Field)f).apply == apply && !same(a, b, (Field)f)){
                return true;
            }
        }
        return false;
    }

    /** The Wi-Fi fields back to their defaults (the boot recovery: PRESS held) */
    inline void resetWifi(Values& v){
        for(int f = 0; f < FIELD_COUNT; f++){
            if(spec((Field)f).apply == APPLY_WIFI){
                reset(v, (Field)f);
            }
        }
    }

    /** Where the values are kept (NVS on the robot, a map in the tests) */
    class Backend{
    public:
        /** @return false: not stored (or another size) */
        virtual bool read(const char* key, void* out, size_t size) = 0;
        /** Text: up to its terminating 0. @return false: not stored */
        virtual bool readText(const char* key, char* out, size_t size) = 0;
        /** @return true if written and read back */
        virtual bool write(const char* key, const void* value, size_t size) = 0;
        virtual bool writeText(const char* key, const char* value) = 0;
    };

    /** Every field from the backend; missing / invalid ones = defaults. @return how many were defaulted */
    inline int load(Backend& backend, Values& v){
        v = Values();
        int defaulted = 0;
        for(int i = 0; i < FIELD_COUNT; i++){
            Field f = (Field)i;
            const Spec& s = spec(f);
            bool read = s.kind == TEXT ? backend.readText(s.key, (char*)fieldOf(v, f), s.size)
                                       : backend.read(s.key, fieldOf(v, f), s.size);
            if(s.kind == TEXT){
                ((char*)fieldOf(v, f))[s.size - 1] = 0;
            }
            if(!read || !valid(v, f)){
                reset(v, f);
                defaulted++;
            }
        }
        return defaulted;
    }

    /** The fields of v that differ from `stored` (all when stored is null). @return false if any write failed */
    inline bool save(Backend& backend, const Values& v, const Values* stored){
        bool ok = true;
        for(int i = 0; i < FIELD_COUNT; i++){
            Field f = (Field)i;
            if(stored != nullptr && same(v, *stored, f)){
                continue;
            }
            const Spec& s = spec(f);
            ok &= s.kind == TEXT ? backend.writeText(s.key, (const char*)fieldOf(v, f))
                                 : backend.write(s.key, fieldOf(v, f), s.size);
        }
        return ok;
    }
}

#endif
