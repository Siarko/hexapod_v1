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

    static void addPacketHandler(String packetType, void (*_handler)(AbstractDataPacket*));
    static void executePacketHandler(String packetType, AbstractDataPacket* packet);

    private:
    static std::vector<uint32_t> adminClientIds;
    static std::vector<AbstractDataPacket*> packetPool;
    static AsyncWebSocket* wsServer;
    static std::map<String, void(*)(AbstractDataPacket*)> packetHandlers;

    static void setClientType(uint32_t clientId, bool type);
    static bool getClientType(uint32_t clientId);
    static void freeClient(uint32_t clientId);


    static void onConnect(AsyncWebSocket *server, AsyncWebSocketClient *client);
    static void onDisconnect(AsyncWebSocket *server, AsyncWebSocketClient *client);
    static void onMessage(AsyncWebSocket *server, AsyncWebSocketClient *client, uint8_t *data);
    static void onError(AsyncWebSocket *server, AsyncWebSocketClient *client, uint8_t *data);
};

#endif