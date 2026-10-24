#ifndef WEB_NETWORK_H2S_H
#define WEB_NETWORK_H2S_H

#include "../control/channels.h"
#include "../util/Config.h"

namespace Network {
    /**
     * The web task on core 0: Wi-Fi (the hotspot), the HTTP server + WebSocket, the serial link; remote packets to
     * the channels, robotState / telemetry / servo limits from them to the clients. Starts the channels first.
     */
    void start(Config& config, Control::Channels& channels);
}

#endif
