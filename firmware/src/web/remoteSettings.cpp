#include "remoteSettings.h"
#include <Arduino.h>
#include "websocket.h"
#include "link.h"
#include "remoteMessages.h"
#include "../settings/settingsStore.h"
#include "../hardware/sdCard.h"
#include "sdFiles.h"

namespace RemoteSettings {

    static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
    static volatile bool getWanted = false, setWanted = false, scanWanted = false;
    static volatile bool exportWanted = false, importWanted = false, listWanted = false;
    static uint32_t getClient = 0, setClient = 0, scanClient = 0, exportClient = 0, importClient = 0, listClient = 0;
    static char exportName[25] = "", importName[25] = "";
    static bool getSecrets = false;
    static Settings::Values setValues;
    /** The answers' text (1 KB): allocated by poll() only while it answers (not kept in RAM) */
    static const size_t TEXT_SIZE = 1024;
    static char* text = nullptr;

    void requestGet(uint32_t clientId, bool secrets){
        portENTER_CRITICAL(&lock);
        getClient = clientId;
        getSecrets = secrets;
        getWanted = true;
        portEXIT_CRITICAL(&lock);
    }

    void requestExport(uint32_t clientId, const char* name){
        portENTER_CRITICAL(&lock);
        exportClient = clientId;
        snprintf(exportName, sizeof(exportName), "%s", name);
        exportWanted = true;
        portEXIT_CRITICAL(&lock);
    }

    void requestImport(uint32_t clientId, const char* name){
        portENTER_CRITICAL(&lock);
        importClient = clientId;
        snprintf(importName, sizeof(importName), "%s", name);
        importWanted = true;
        portEXIT_CRITICAL(&lock);
    }

    void requestList(uint32_t clientId){
        portENTER_CRITICAL(&lock);
        listClient = clientId;
        listWanted = true;
        portEXIT_CRITICAL(&lock);
    }

    void requestSet(uint32_t clientId, const Settings::Values& values){
        portENTER_CRITICAL(&lock);
        setClient = clientId;
        setValues = values;
        setWanted = true;
        portEXIT_CRITICAL(&lock);
    }

    void requestScan(uint32_t clientId){
        portENTER_CRITICAL(&lock);
        scanClient = clientId;
        scanWanted = true;
        portEXIT_CRITICAL(&lock);
    }

    /**
     * Why a change is refused now, nullptr = accepted: in the menu, or in walk mode lying down (the simulator's Control
     * robot keeps the robot in walk mode - its legs still then)
     */
    static const char* notEditable(Control::Channels& channels){
        Control::RobotState state;
        if(!channels.states.read(state)){
            return "the robot is starting";
        }
        switch(state.mode){
            case BoardMode::MENU: return nullptr;
            case BoardMode::WALK:
                return state.posture == Gait::GaitPlanner::RESTING ? nullptr : "the robot is standing - lie it down first";
            case BoardMode::SETTINGS: return "the settings are open on the robot's screen";
            case BoardMode::CALIBRATION: return "the servo calibration is running";
            default: return "the robot is moving its legs (manual / starting)";
        }
    }

    static void sendSettings(uint32_t client, bool secrets, Control::Channels& channels){
        size_t n = Remote::settingsMessage(SettingsStore::get(), secrets, notEditable(channels), Link::status(), text,
                                           TEXT_SIZE);
        if(n > 0){
            Websocket::sendTo(client, text, n);
        }
    }

    static void pollWithText(Control::Channels& channels);

    /** A Wi-Fi scan asked for by a remote is running (its results go to scanFor) */
    static bool scanning = false;

    static bool scanningNow(){
        return scanning;
    }

    void poll(Control::Channels& channels){
        bool scanDone = false;
        if(scanningNow()){
            Link::ScanResults results = Link::scanResults();
            scanDone = results.state == Link::SCAN_DONE || results.state == Link::SCAN_FAILED;
        }
        if(!getWanted && !setWanted && !scanDone && !(scanWanted && !scanningNow()) && !exportWanted && !importWanted
           && !listWanted){
            return;   // nothing to answer: no buffer
        }
        text = (char*)malloc(TEXT_SIZE);
        if(text == nullptr){
            return;   // tried again at the next poll
        }
        pollWithText(channels);
        free(text);
        text = nullptr;
    }

    /** New settings from a remote (settingsSet, an import): saved in the menu, the answers, the restarts asked */
    static void applySettings(uint32_t client, const Settings::Values& values, Control::Channels& channels){
        const char* refused = notEditable(channels);
        bool wifi = false, board = false;
        bool saved = false;
        if(refused == nullptr){
            wifi = Settings::differ(values, SettingsStore::get(), Settings::APPLY_WIFI);
            board = Settings::needsBoardRestart(SettingsStore::get().wifiMode, values.wifiMode);
            saved = SettingsStore::set(values);
            if(wifi){
                Link::requestRestart();   // the answers below go out first (the restart: the next web loop)
            }
            Serial.printf("WEB -> settings changed by a remote%s\n", board ? ", the board restarts" : wifi ? ", the Wi-Fi restarts" : "");
        }
        size_t n = Remote::settingsResult(refused == nullptr && saved, "",
                                          refused != nullptr ? refused : saved ? "" : "not saved (NVS) - used until reboot",
                                          wifi, text, TEXT_SIZE, board);
        Websocket::sendTo(client, text, n);
        sendSettings(client, true, channels);
    }

    /** The settings to /config/<name>.json. @return nullptr, or why not */
    static const char* exportConfig(const char* name){
        size_t n = Remote::configExport(SettingsStore::get(), text, TEXT_SIZE);
        if(n == 0){
            return "too big";
        }
        String path = String(Remote::CONFIG_DIR) + "/" + name + ".json";
        File file;
        SdFiles::Outcome opened = SdFiles::openPart(path, file);
        if(!opened.ok()){
            return opened.message;
        }
        size_t written = file.write((const uint8_t*)text, n);
        SdFiles::Outcome done = SdFiles::finishPart(path, file, written, n);
        return done.ok() ? nullptr : done.message;
    }

    /** /config/<name>.json read into values (over the current ones). @return nullptr, or why not (badKey: the setting) */
    static const char* importConfig(const char* name, Settings::Values& values, const char*& badKey){
        String path = String(Remote::CONFIG_DIR) + "/" + name + ".json";
        size_t n = 0;
        {
            SdCard::Guard guard;
            File file = SdCard::fs().open(path, FILE_READ);
            if(!file){
                return "no such export";
            }
            if(file.size() >= TEXT_SIZE){
                file.close();
                return "too big";
            }
            n = file.read((uint8_t*)text, TEXT_SIZE - 1);
            file.close();
        }
        text[n] = 0;
        const char* error = "";
        return Remote::configImport(text, values, badKey, error) ? nullptr : error;
    }

    /** settingsExports: the names of /config's *.json */
    static void listConfigs(uint32_t client){
        static const int MAX = 20;
        char names[MAX][25];
        const char* list[MAX];
        int count = 0;
        {
            SdCard::Guard guard;
            File dir = SdCard::fs().open(Remote::CONFIG_DIR);
            for(File entry = dir ? dir.openNextFile() : File(); entry && count < MAX; entry = dir.openNextFile()){
                const char* base = strrchr(entry.name(), '/');
                base = base != nullptr ? base + 1 : entry.name();
                size_t len = strlen(base);
                if(!entry.isDirectory() && len > 5 && len - 5 < sizeof(names[0]) && strcmp(base + len - 5, ".json") == 0){
                    memcpy(names[count], base, len - 5);
                    names[count][len - 5] = 0;
                    list[count] = names[count];
                    count++;
                }
                entry.close();
            }
            if(dir){
                dir.close();
            }
        }
        size_t n = Remote::configList(list, count, text, TEXT_SIZE);
        Websocket::sendTo(client, text, n);
    }

    static void pollWithText(Control::Channels& channels){
        static uint32_t scanFor = 0;
        if(getWanted){
            portENTER_CRITICAL(&lock);
            uint32_t client = getClient;
            bool secrets = getSecrets;
            getWanted = false;
            portEXIT_CRITICAL(&lock);
            sendSettings(client, secrets, channels);
        }
        if(setWanted){
            portENTER_CRITICAL(&lock);
            uint32_t client = setClient;
            Settings::Values values = setValues;
            setWanted = false;
            portEXIT_CRITICAL(&lock);
            applySettings(client, values, channels);
        }
        if(exportWanted){
            portENTER_CRITICAL(&lock);
            uint32_t client = exportClient;
            char name[sizeof(exportName)];
            memcpy(name, exportName, sizeof(name));
            exportWanted = false;
            portEXIT_CRITICAL(&lock);
            const char* error = exportConfig(name);
            size_t n = Remote::configExportResult(error == nullptr, name, error != nullptr ? error : "", text, TEXT_SIZE);
            Websocket::sendTo(client, text, n);
        }
        if(importWanted){
            portENTER_CRITICAL(&lock);
            uint32_t client = importClient;
            char name[sizeof(importName)];
            memcpy(name, importName, sizeof(name));
            importWanted = false;
            portEXIT_CRITICAL(&lock);
            Settings::Values values = SettingsStore::get();
            const char* key = "";
            const char* error = importConfig(name, values, key);
            if(error != nullptr){
                size_t n = Remote::settingsResult(false, key, error, false, text, TEXT_SIZE);
                Websocket::sendTo(client, text, n);
            }else{
                Serial.printf("WEB -> settings imported from %s/%s.json\n", Remote::CONFIG_DIR, name);
                applySettings(client, values, channels);
            }
        }
        if(listWanted){
            portENTER_CRITICAL(&lock);
            uint32_t client = listClient;
            listWanted = false;
            portEXIT_CRITICAL(&lock);
            listConfigs(client);
        }
        if(scanWanted && !scanning){
            portENTER_CRITICAL(&lock);
            scanFor = scanClient;
            scanWanted = false;
            portEXIT_CRITICAL(&lock);
            Link::requestScan();
            scanning = true;
        }
        if(scanning){
            Link::ScanResults results = Link::scanResults();
            if(results.state == Link::SCAN_DONE || results.state == Link::SCAN_FAILED){
                scanning = false;
                size_t n = Remote::wifiScanMessage(results, text, TEXT_SIZE);
                if(n > 0){
                    Websocket::sendTo(scanFor, text, n);
                }
            }
        }
    }
}
