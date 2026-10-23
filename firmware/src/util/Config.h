#ifndef CONFIG_H2S_H
#define CONFIG_H2S_H

#include <FS.h>
#include "../hardware/sdCard.h"
#include <ArduinoJson.h>

#define CONFIG_FILE_PATH "/config.cf"
#define CONFIG_JSON_SIZE JSON_OBJECT_SIZE(20)

#define CONFIG_KEY_CREATE_HOTSPOT "createHotspot"
#define CONFIG_KEY_HOTSPOT_SSID "hotspotSSID"
#define CONFIG_KEY_HOTSPOT_PASSWORD "hotspotPassword"
#define CONFIG_KEY_WIFI_SSID "wifiSSID"
#define CONFIG_KEY_WIFI_PASSWORD "wifiPassword"


class Config{
    private:
    bool storageAvailable = true;

    public:

    /* CONFIG VALUES */
    bool createHotspot = true;
    String hotspotSSID = "H2S_HEX";
    String hotspotPassword = "36496481";
    String wifiSSID = "";
    String wifiPassword = "";
    /* CONFIG VALUES END */

    void setStorageAvailable(bool state){
        this->storageAvailable = state;
    }

    bool isStorageAvailable(){
        return this->storageAvailable;
    }

    /* Use for saving config file to sd card */
    void saveConfig(){
        if(!this->isStorageAvailable()){
            return;
        }
        File configFile = SdCard::fs().open(CONFIG_FILE_PATH, "w");
        StaticJsonDocument<CONFIG_JSON_SIZE> document;
        document[CONFIG_KEY_CREATE_HOTSPOT] = this->createHotspot;
        document[CONFIG_KEY_HOTSPOT_SSID] = this->hotspotSSID;
        document[CONFIG_KEY_HOTSPOT_PASSWORD] = this->hotspotPassword;
        document[CONFIG_KEY_WIFI_SSID] = this->wifiSSID;
        document[CONFIG_KEY_WIFI_PASSWORD] = this->wifiPassword;
        serializeJson(document, configFile);
        configFile.close();
    }

    void load(){
        if(!this->isStorageAvailable()){
            return;
        }
        if(!SdCard::fs().exists(CONFIG_FILE_PATH)){
            this->saveConfig();
        }
        File configFile = SdCard::fs().open(CONFIG_FILE_PATH, "r");
        StaticJsonDocument<CONFIG_JSON_SIZE> document;
        deserializeJson(document, configFile);
        configFile.close();

        this->createHotspot = document[CONFIG_KEY_CREATE_HOTSPOT].as<bool>();
        this->hotspotSSID = document[CONFIG_KEY_HOTSPOT_SSID].as<String>();
        this->hotspotPassword = document[CONFIG_KEY_HOTSPOT_PASSWORD].as<String>();
        this->wifiSSID = document[CONFIG_KEY_WIFI_SSID].as<String>();
        this->wifiPassword = document[CONFIG_KEY_WIFI_PASSWORD].as<String>();
    }

};

#endif