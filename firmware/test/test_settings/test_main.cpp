#include <unity.h>
#include <map>
#include <string>
#include <vector>
#include "../../src/settings/settings.h"

using namespace Settings;

void setUp(void){}
void tearDown(void){}

/** NVS in memory: bytes per key, and the writes counted */
class MapBackend : public Backend{
public:
    std::map<std::string, std::vector<uint8_t>> bytes;
    std::map<std::string, std::string> texts;
    int writes = 0;
    bool read(const char* key, void* out, size_t size) override {
        auto it = bytes.find(key);
        if(it == bytes.end() || it->second.size() != size){
            return false;
        }
        memcpy(out, it->second.data(), size);
        return true;
    }
    bool readText(const char* key, char* out, size_t size) override {
        auto it = texts.find(key);
        if(it == texts.end() || it->second.size() >= size){
            return false;
        }
        strcpy(out, it->second.c_str());
        return true;
    }
    bool write(const char* key, const void* value, size_t size) override {
        writes++;
        bytes[key] = std::vector<uint8_t>((const uint8_t*)value, (const uint8_t*)value + size);
        return true;
    }
    bool writeText(const char* key, const char* value) override {
        writes++;
        texts[key] = value;
        return true;
    }
};

void test_defaults_are_valid_and_are_todays_hotspot(void){
    Values v;
    for(int f = 0; f < FIELD_COUNT; f++){
        TEST_ASSERT_TRUE_MESSAGE(valid(v, (Field)f), spec((Field)f).key);
    }
    TEST_ASSERT_EQUAL(WIFI_HOTSPOT, v.wifiMode);
    TEST_ASSERT_EQUAL_STRING("H2S_HEX", v.hotspotName);
    TEST_ASSERT_EQUAL_STRING("36496481", v.hotspotPassword);
    TEST_ASSERT_EQUAL(2, v.batteryCells);
    TEST_ASSERT_EQUAL(3500, v.lowCellMv);
}

void test_nvs_keys_fit_and_are_unique(void){
    for(int a = 0; a < FIELD_COUNT; a++){
        TEST_ASSERT_TRUE(strlen(spec((Field)a).key) <= 15);
        for(int b = a + 1; b < FIELD_COUNT; b++){
            TEST_ASSERT_TRUE(strcmp(spec((Field)a).key, spec((Field)b).key) != 0);
        }
    }
}

void test_empty_store_loads_the_defaults(void){
    MapBackend store;
    Values v;
    v.batteryCells = 3;
    TEST_ASSERT_EQUAL(FIELD_COUNT, load(store, v));
    TEST_ASSERT_EQUAL(2, v.batteryCells);
}

void test_round_trip_and_only_changes_are_written(void){
    MapBackend store;
    Values v;
    strcpy(v.networkName, "Dom 5G");
    strcpy(v.networkPassword, "tajne haslo!");
    v.wifiMode = WIFI_NETWORK;
    v.lowCellMv = 3650;
    v.sleepMinutes = 5;
    TEST_ASSERT_TRUE(save(store, v, nullptr));
    TEST_ASSERT_EQUAL(FIELD_COUNT, store.writes);
    Values back;
    TEST_ASSERT_EQUAL(0, load(store, back));
    TEST_ASSERT_EQUAL_STRING("Dom 5G", back.networkName);
    TEST_ASSERT_EQUAL_STRING("tajne haslo!", back.networkPassword);
    TEST_ASSERT_EQUAL(WIFI_NETWORK, back.wifiMode);
    TEST_ASSERT_EQUAL(3650, back.lowCellMv);
    TEST_ASSERT_EQUAL(5, back.sleepMinutes);
    Values changed = back;
    changed.brightness = 0;
    store.writes = 0;
    TEST_ASSERT_TRUE(save(store, changed, &back));
    TEST_ASSERT_EQUAL(1, store.writes);
}

void test_an_invalid_stored_value_falls_back_to_its_default_only(void){
    MapBackend store;
    Values v;
    v.hotspotChannel = 6;
    save(store, v, nullptr);
    store.texts["apPass"] = "short";        // not a WPA2 password
    uint8_t cells = 7;
    store.write("cells", &cells, 1);
    Values back;
    TEST_ASSERT_EQUAL(2, load(store, back));
    TEST_ASSERT_EQUAL_STRING("36496481", back.hotspotPassword);
    TEST_ASSERT_EQUAL(2, back.batteryCells);
    TEST_ASSERT_EQUAL(6, back.hotspotChannel);   // the rest kept
}

void test_validation(void){
    TEST_ASSERT_TRUE(validName("a"));
    TEST_ASSERT_FALSE(validName(""));
    TEST_ASSERT_FALSE(validName("123456789012345678901234567890123"));   // 33
    TEST_ASSERT_FALSE(validName("tab\there"));
    TEST_ASSERT_TRUE(validPassword("", true));
    TEST_ASSERT_FALSE(validPassword("", false));
    TEST_ASSERT_FALSE(validPassword("1234567", false));
    TEST_ASSERT_TRUE(validPassword("12345678", false));
    TEST_ASSERT_TRUE(validHostname("hexapod-2"));
    TEST_ASSERT_FALSE(validHostname("-hexapod"));
    TEST_ASSERT_FALSE(validHostname("hexa pod"));
    TEST_ASSERT_FALSE(validHostname("hexa_pod"));
    Values v;
    v.lowCellMv = 3525;   // off the 50 mV steps
    TEST_ASSERT_FALSE(valid(v, LOW_CELL_MV));
    v.sleepMinutes = 3;
    TEST_ASSERT_FALSE(valid(v, SLEEP_MINUTES));
    v.hotspotChannel = 14;
    TEST_ASSERT_FALSE(valid(v, HOTSPOT_CHANNEL));
    v.wifiMode = WIFI_DISABLED;
    TEST_ASSERT_TRUE(valid(v, WIFI_MODE));
    v.wifiMode = WIFI_MODE_COUNT;
    TEST_ASSERT_FALSE(valid(v, WIFI_MODE));
    TEST_ASSERT_EQUAL(WIFI_DISABLED, wifiModeByName("disabled"));
    TEST_ASSERT_EQUAL_STRING("wifi", wifiModeName(WIFI_NETWORK));
    TEST_ASSERT_EQUAL(WIFI_BLUETOOTH, wifiModeByName("bluetooth"));
    TEST_ASSERT_EQUAL(-1, wifiModeByName("cable"));
    v.networkName[0] = 0;   // no network yet: fine
    TEST_ASSERT_TRUE(valid(v, NETWORK_NAME));
}

void test_differ_by_what_applying_needs(void){
    Values a, b;
    TEST_ASSERT_FALSE(differ(a, b, APPLY_WIFI));
    b.brightness = 0;
    TEST_ASSERT_FALSE(differ(a, b, APPLY_WIFI));
    TEST_ASSERT_TRUE(differ(a, b, APPLY_NOW));
    strcpy(b.hotspotName, "Other");
    TEST_ASSERT_TRUE(differ(a, b, APPLY_WIFI));
    resetWifi(b);
    TEST_ASSERT_FALSE(differ(a, b, APPLY_WIFI));
    TEST_ASSERT_TRUE(differ(a, b, APPLY_NOW));   // not a Wi-Fi field: kept
}

void test_bluetooth_mode_order_and_restart(void){
    // the OLED's order: hotspot, wifi, bluetooth, disabled (the stored numbers unchanged)
    TEST_ASSERT_EQUAL(WIFI_NETWORK, stepWifiMode(WIFI_HOTSPOT, 1));
    TEST_ASSERT_EQUAL(WIFI_BLUETOOTH, stepWifiMode(WIFI_NETWORK, 1));
    TEST_ASSERT_EQUAL(WIFI_DISABLED, stepWifiMode(WIFI_BLUETOOTH, 1));
    TEST_ASSERT_EQUAL(WIFI_HOTSPOT, stepWifiMode(WIFI_DISABLED, 1));
    TEST_ASSERT_EQUAL(WIFI_DISABLED, stepWifiMode(WIFI_HOTSPOT, -1));
    TEST_ASSERT_EQUAL(2, WIFI_DISABLED);
    TEST_ASSERT_EQUAL(3, WIFI_BLUETOOTH);
    TEST_ASSERT_TRUE(needsBoardRestart(WIFI_NETWORK, WIFI_BLUETOOTH));
    TEST_ASSERT_TRUE(needsBoardRestart(WIFI_BLUETOOTH, WIFI_DISABLED));
    TEST_ASSERT_FALSE(needsBoardRestart(WIFI_NETWORK, WIFI_DISABLED));
    TEST_ASSERT_FALSE(needsBoardRestart(WIFI_BLUETOOTH, WIFI_BLUETOOTH));
}

int main(int, char**){
    UNITY_BEGIN();
    RUN_TEST(test_defaults_are_valid_and_are_todays_hotspot);
    RUN_TEST(test_nvs_keys_fit_and_are_unique);
    RUN_TEST(test_empty_store_loads_the_defaults);
    RUN_TEST(test_round_trip_and_only_changes_are_written);
    RUN_TEST(test_an_invalid_stored_value_falls_back_to_its_default_only);
    RUN_TEST(test_validation);
    RUN_TEST(test_differ_by_what_applying_needs);
    RUN_TEST(test_bluetooth_mode_order_and_restart);
    return UNITY_END();
}
