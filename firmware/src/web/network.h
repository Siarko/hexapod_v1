#ifndef WEB_NETWORK_H2S_H
#define WEB_NETWORK_H2S_H

#include "../control/channels.h"

namespace Network {
    /**
     * The web task on core 0: Wi-Fi (web/link.h, as the settings say), the HTTP server + WebSocket, the serial link;
     * remote packets to the channels, robotState / telemetry / servo limits from them to the clients. Starts the
     * channels first. @param sdAvailable the web app is served from the SD card
     */
    void start(bool sdAvailable, Control::Channels& channels);
}

#endif
