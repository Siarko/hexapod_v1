#ifndef WEBSOCKET_H2S_H
#define WEBSOCKET_H2S_H

#include <vector>
#include <map>
#include <functional>

#include <ESPAsyncWebServer.h>
#include "AbstractDataPacket.h"

class Websocket{
    public:
    
    static AsyncWebSocket* init();
    static AsyncWebSocket* getServer();
    static void handleEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len);

    static AbstractDataPacket* getPacketById(String packetId);

    static void send(AsyncWebSocketClient *client, AbstractDataPacket* packet);
    static void send(AbstractDataPacket* packet);
    static void passPacketToAdmin(AbstractDataPacket* packet);
    /** Who holds the control token, to every client - each from its own point of view (1 = you, 0 = another, -1 = nobody) */
    static void sendTokenInfoToAll();

    /** Some client asked for the telemetry ({"type":"telemetry","data":{"on":true}}) */
    static bool hasTelemetryClients();
    /** The text to every client that asked for the telemetry, unless its send queue is full. @return how many got it */
    static int sendTelemetry(const char* text, size_t length);

    /**
     * {type:"testReset"} restarts the board (esp_restart) - to test the black box's tail after a reset.
     * Only while allowed (the control loop allows it in the menu: no servo is driven then).
     */
    static void setTestResetAllowed(bool allowed){ testResetAllowed = allowed; }
    /** A packet type the remotes may send (besides the built-in ones) - before the server starts */
    static void addPacket(AbstractDataPacket* packet);
    static void addPacketHandler(String packetType, void (*_handler)(AbstractDataPacket*));
    static void executePacketHandler(String packetType, AbstractDataPacket* packet);

    private:
    static std::vector<uint32_t> adminClientIds;
    static std::vector<AbstractDataPacket*> packetPool;
    static AsyncWebSocket* wsServer;
    static std::map<String, void(*)(AbstractDataPacket*)> packetHandlers;

    static volatile bool testResetAllowed;
    static const int MAX_TELEMETRY_CLIENTS = 4;
    /** Client ids, 0 = free; written by the AsyncTCP task, read by the web task - under telemetryLock */
    static uint32_t telemetryClients[MAX_TELEMETRY_CLIENTS];
    static portMUX_TYPE telemetryLock;
    static void setTelemetry(uint32_t clientId, bool on);

    static void setClientType(uint32_t clientId, bool type);
    static bool getClientType(uint32_t clientId);
    static void freeClient(uint32_t clientId);


    static void onConnect(AsyncWebSocket *server, AsyncWebSocketClient *client);
    static void onDisconnect(AsyncWebSocket *server, AsyncWebSocketClient *client);
    static void onMessage(AsyncWebSocket *server, AsyncWebSocketClient *client, uint8_t *data);
    static void onError(AsyncWebSocket *server, AsyncWebSocketClient *client, uint8_t *data);
};

#endif