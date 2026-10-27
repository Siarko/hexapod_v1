#include "settingsStore.h"
#include <Arduino.h>
#include <Preferences.h>

namespace SettingsStore {

    static const char* NVS_NAMESPACE = "hexset";

    /** Settings::Backend over Preferences - every write read back (legConfig.cpp: a write once came back NOT_FOUND) */
    class NvsBackend : public Settings::Backend{
    public:
        explicit NvsBackend(Preferences& prefs) : prefs(prefs){}

        bool read(const char* key, void* out, size_t size) override {
            return prefs.isKey(key) && prefs.getBytesLength(key) == size && prefs.getBytes(key, out, size) == size;
        }
        bool readText(const char* key, char* out, size_t size) override {
            if(!prefs.isKey(key)){
                return false;
            }
            out[0] = 0;
            prefs.getString(key, out, size);
            return true;
        }
        bool write(const char* key, const void* value, size_t size) override {
            uint8_t check[8];
            return size <= sizeof(check) && prefs.putBytes(key, value, size) == size
                && prefs.getBytes(key, check, size) == size && memcmp(check, value, size) == 0;
        }
        bool writeText(const char* key, const char* value) override {
            char check[Settings::WIFI_PASSWORD_MAX + 2];
            prefs.putString(key, value);
            check[0] = 0;
            return prefs.isKey(key) && prefs.getString(key, check, sizeof(check)) >= 0 && strcmp(check, value) == 0;
        }

    private:
        Preferences& prefs;
    };

    static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
    static Settings::Values current;
    static volatile uint32_t changes = 0;

    void begin(){
        Preferences prefs;
        Settings::Values loaded;
        if(prefs.begin(NVS_NAMESPACE, true)){
            NvsBackend backend(prefs);
            int defaulted = Settings::load(backend, loaded);
            prefs.end();
            Serial.printf("Settings -> NVS, %d of %d at their defaults\n", defaulted, Settings::FIELD_COUNT);
        }else{
            Serial.print("Settings -> nothing saved yet: the defaults\n");
        }
        portENTER_CRITICAL(&lock);
        current = loaded;
        changes++;
        portEXIT_CRITICAL(&lock);
    }

    Settings::Values get(){
        portENTER_CRITICAL(&lock);
        Settings::Values copy = current;
        portEXIT_CRITICAL(&lock);
        return copy;
    }

    bool set(const Settings::Values& v){
        Settings::Values stored = get();
        Preferences prefs;
        bool ok = prefs.begin(NVS_NAMESPACE, false);
        if(ok){
            NvsBackend backend(prefs);
            ok = Settings::save(backend, v, &stored);
            prefs.end();
        }
        for(int f = 0; f < Settings::FIELD_COUNT; f++){
            const Settings::Spec& s = Settings::spec((Settings::Field)f);
            if(Settings::same(v, stored, (Settings::Field)f)){
                continue;
            }
            if(s.secret){
                Serial.printf("Settings -> %s changed\n", s.key);
            }else if(s.kind == Settings::TEXT){
                Serial.printf("Settings -> %s = %s\n", s.key, (const char*)Settings::fieldOf(v, (Settings::Field)f));
            }else{
                Serial.printf("Settings -> %s = %d\n", s.key, s.kind == Settings::U16 ? *(const uint16_t*)Settings::fieldOf(v, (Settings::Field)f)
                                                                                        : *(const uint8_t*)Settings::fieldOf(v, (Settings::Field)f));
            }
        }
        if(!ok){
            Serial.print("Settings -> SAVE FAILED (used until reboot)\n");
        }
        portENTER_CRITICAL(&lock);
        current = v;
        changes++;
        portEXIT_CRITICAL(&lock);
        return ok;
    }

    uint32_t version(){
        return changes;
    }
}
