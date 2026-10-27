#include "remoteSettings.h"
#include <Arduino.h>
#include "websocket.h"
#include "link.h"
#include "remoteMessages.h"
#include "../settings/settingsStore.h"

namespace RemoteSettings {

    static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
    static volatile bool getWanted = false, setWanted = false, scanWanted = false;
    static uint32_t getClient = 0, setClient = 0, scanClient = 0;
    static bool getSecrets = false;
    static Settings::Values setValues;
    static char text[1024];

    void requestGet(uint32_t clientId, bool secrets){
        portENTER_CRITICAL(&lock);
        getClient = clientId;
        getSecrets = secrets;
        getWanted = true;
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
                                           sizeof(text));
        if(n > 0){
            Websocket::sendTo(client, text, n);
        }
    }

    void poll(Control::Channels& channels){
        static bool scanning = false;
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
                                              wifi, text, sizeof(text), board);
            Websocket::sendTo(client, text, n);
            sendSettings(client, true, channels);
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
                size_t n = Remote::wifiScanMessage(results, text, sizeof(text));
                if(n > 0){
                    Websocket::sendTo(scanFor, text, n);
                }
            }
        }
    }
}
