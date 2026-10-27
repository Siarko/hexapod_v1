#ifndef WEB_LINK_H2S_H
#define WEB_LINK_H2S_H

#include <stdint.h>
#include "../settings/settings.h"

/*
 * The Wi-Fi link as the settings ask for it (settings/settings.h; the web task owns the Wi-Fi - web/network.cpp): the
 * hotspot, or a network with the hotspot after WIFI_CONNECT_TIMEOUT_MS when the network can't be joined. Any task may
 * read its state and ask for a restart (new settings) or a scan of the networks around (the OLED's settings screens).
 */
namespace Link {

    enum State : uint8_t {
        OFF = 0,
        /** The robot's access point (the settings ask for it) */
        HOTSPOT,
        /** Joining the network */
        CONNECTING,
        CONNECTED,
        /** The network could not be joined: the access point instead */
        FALLBACK
    };

    inline const char* stateName(State s){
        switch(s){
            case HOTSPOT: return "hotspot";
            case CONNECTING: return "joining";
            case CONNECTED: return "connected";
            case FALLBACK: return "fallback hotspot";
            default: return "off";
        }
    }

    struct Status{
        State state = OFF;
        /** The hotspot's or the network's name */
        char name[Settings::WIFI_NAME_MAX + 1] = "";
        /** The robot's address there */
        char ip[16] = "";
        char mac[18] = "";
        /** Devices on the hotspot */
        uint8_t stations = 0;
        /** WebSocket clients */
        uint8_t clients = 0;
        /** Signal of the network, dBm (CONNECTED) */
        int8_t rssi = 0;
    };

    /** A copy of the link's state (refreshed every half second by the web task) */
    Status status();

    /** Restart the Wi-Fi with the current settings (SettingsStore) - the web task does it */
    void requestRestart();

    const int SCAN_MAX = 12;
    enum ScanState : uint8_t { SCAN_IDLE = 0, SCAN_RUNNING, SCAN_DONE, SCAN_FAILED };

    struct Network{
        char name[Settings::WIFI_NAME_MAX + 1];
        int8_t rssi;
        bool secured;
    };

    struct ScanResults{
        ScanState state = SCAN_IDLE;
        uint8_t count = 0;
        /** Strongest first, each name once */
        Network networks[SCAN_MAX];
    };

    /** A scan of the networks around (the hotspot keeps running, its clients may notice a short hiccup) */
    void requestScan();
    /** The scan's results so far (state RUNNING until done) */
    ScanResults scanResults();
}

#endif
