#include "websocket.h"
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <functional>

#include "dataPacketTypes/TokenInfoPacket.h"
#include "controlToken.h"
#include "dataPacketTypes/ControllUpdatePacket.h"
#include "../blackbox/blackbox.h"
#include "serialLink.h"

AsyncWebSocket* Websocket::wsServer = nullptr;
std::vector<AbstractDataPacket*> Websocket::packetPool;
std::map<String, void(*)(AbstractDataPacket*)> Websocket::packetHandlers;
uint32_t Websocket::telemetryClients[Websocket::MAX_TELEMETRY_CLIENTS] = {};
std::atomic<bool> Websocket::telemetryStarted(false);
std::atomic<bool> Websocket::tokenFreed(false);
uint32_t Websocket::simulatorClients[Websocket::MAX_TELEMETRY_CLIENTS] = {};
volatile bool Websocket::testResetAllowed = false;
portMUX_TYPE Websocket::telemetryLock = portMUX_INITIALIZER_UNLOCKED;
/** Who controls the robot - lock-free (web/controlToken.h says why) */
static ControlToken token;

/* CLIENT SETS (client ids are never 0 - AsyncWebSocket counts from 1) */
/** Adds / removes the id in a small set of client ids (0 = a free slot); the caller holds telemetryLock */
static void setMember(uint32_t* set, int size, uint32_t clientId, bool on){
    int freeSlot = -1;
    bool found = false;
    for(int i = 0; i < size; i++){
        if(set[i] == clientId){
            found = true;
            if(!on){
                set[i] = 0;
            }
        }else if(set[i] == 0 && freeSlot < 0){
            freeSlot = i;
        }
    }
    if(on && !found && freeSlot >= 0){
        set[freeSlot] = clientId;
    }
}
void Websocket::setTelemetry(uint32_t clientId, bool on){
    portENTER_CRITICAL(&telemetryLock);
    setMember(telemetryClients, MAX_TELEMETRY_CLIENTS, clientId, on);
    portEXIT_CRITICAL(&telemetryLock);
    if(on){
        telemetryStarted = true;
    }
}
void Websocket::setSimulator(uint32_t clientId, bool on){
    portENTER_CRITICAL(&telemetryLock);
    setMember(simulatorClients, MAX_TELEMETRY_CLIENTS, clientId, on);
    portEXIT_CRITICAL(&telemetryLock);
}

/* CONTROL PRIORITY (user 2026-10-23): the serial link, then the simulator over Wi-Fi, then the other remotes */
static ControlToken::Level levelOf(uint32_t clientId){
    if(clientId == Websocket::SERIAL_CLIENT){
        return ControlToken::SERIAL_LINK;   // the connection decides: the simulator over USB, the tools
    }
    return Websocket::isSimulator(clientId) ? ControlToken::SIMULATOR : ControlToken::APP;
}
bool Websocket::isSimulator(uint32_t clientId){
    bool found = false;
    portENTER_CRITICAL(&telemetryLock);
    for(int i = 0; i < MAX_TELEMETRY_CLIENTS; i++){
        found |= simulatorClients[i] == clientId;
    }
    portEXIT_CRITICAL(&telemetryLock);
    return found;
}
const char* Websocket::controllerName(){
    uint32_t holder = token.holder();
    if(holder == 0){
        return "none";
    }
    switch(levelOf(holder)){
        case ControlToken::SERIAL_LINK: return "serial";
        case ControlToken::SIMULATOR: return "simulator";
        default: return "app";
    }
}
bool Websocket::hasTelemetryClients(){
    bool any = false;
    portENTER_CRITICAL(&telemetryLock);
    for(int i = 0; i < MAX_TELEMETRY_CLIENTS; i++){
        any |= telemetryClients[i] != 0;
    }
    portEXIT_CRITICAL(&telemetryLock);
    return any;
}
int Websocket::sendTelemetry(const char* text, size_t length){
    uint32_t ids[MAX_TELEMETRY_CLIENTS];
    portENTER_CRITICAL(&telemetryLock);
    memcpy(ids, telemetryClients, sizeof(ids));
    portEXIT_CRITICAL(&telemetryLock);
    int sent = 0;
    for(int i = 0; i < MAX_TELEMETRY_CLIENTS; i++){
        if(ids[i] == SERIAL_CLIENT){
            sent += SerialLink::sendJson(text, length);
            continue;
        }
        AsyncWebSocketClient* client = ids[i] ? Websocket::getServer()->client(ids[i]) : nullptr;
        // a slow client misses messages instead of getting them late
        if(client != nullptr && keepsUp(client, length) && client->text(text, length)){
            sent++;
        }
    }
    return sent;
}

AsyncWebSocket* Websocket::getServer(){
    return Websocket::wsServer;
}

/* PACKET CODE */
AbstractDataPacket* Websocket::getPacketById(String packetId){
    for(int i = 0; i < Websocket::packetPool.size(); i++){
        if(Websocket::packetPool[i]->getID().equals(packetId)){
            return Websocket::packetPool[i];
        }
    }
    return nullptr;
}
void Websocket::send(AsyncWebSocketClient *client, AbstractDataPacket* packet){
    client->text(packet->createJson());
}
void Websocket::sendTo(uint32_t clientId, AbstractDataPacket* packet){
    String json = packet->createJson();
    if(clientId == SERIAL_CLIENT){
        SerialLink::sendJson(json.c_str(), json.length());
        return;
    }
    AsyncWebSocketClient* client = Websocket::getServer()->client(clientId);
    if(client != nullptr){
        client->text(json);
    }
}
void Websocket::send(AbstractDataPacket* packet){
    String json = packet->createJson();
    Websocket::getServer()->textAll(json);
    SerialLink::sendJson(json.c_str(), json.length());
}
void Websocket::freeTokenOfLostController(){
    uint32_t holder = token.holder();
    if(token.release(holder)){
        tokenFreed = true;
    }
}
bool Websocket::keepsUp(AsyncWebSocketClient* client, size_t length){
    if(client->status() != WS_CONNECTED || client->queueLen() > 0){
        return false;
    }
    AsyncClient* tcp = client->client();
    if(tcp == nullptr){
        return false;
    }
    // the buffer's free space read from this task: a stale value only delays / skips one message
    size_t space = tcp->space();
    size_t waiting = space < CONFIG_LWIP_TCP_SND_BUF_DEFAULT ? CONFIG_LWIP_TCP_SND_BUF_DEFAULT - space : 0;
    return space >= length && (waiting == 0 || waiting + length <= LIVE_MAX_WAITING);
}
void Websocket::sendLive(AbstractDataPacket* packet){
    String json = packet->createJson();
    for(AsyncWebSocketClient& client : Websocket::getServer()->getClients()){
        if(keepsUp(&client, json.length())){
            client.text(json);
        }
    }
    SerialLink::sendJson(json.c_str(), json.length());
}
void Websocket::sendTokenInfoToAll(){
    for(AsyncWebSocketClient& client : Websocket::getServer()->getClients()){
        if(client.status() == WS_CONNECTED){
            TokenInfoPacket tokenPacket(token.viewFor(client.id()));
            Websocket::send(&client, &tokenPacket);
        }
    }
    if(SerialLink::isActive()){
        TokenInfoPacket tokenPacket(token.viewFor(SERIAL_CLIENT));
        Websocket::sendTo(SERIAL_CLIENT, &tokenPacket);
    }
}
void Websocket::addPacket(AbstractDataPacket* packet){
    Websocket::packetPool.push_back(packet);
}
void Websocket::addPacketHandler(String packetType, void(*_handler)(AbstractDataPacket*) ){
    Websocket::packetHandlers[packetType] = _handler;
}
void Websocket::executePacketHandler(String packetType, AbstractDataPacket* packet){
    auto it = Websocket::packetHandlers.find(packetType);
    if(it != Websocket::packetHandlers.end()){
        it->second(packet);
    }
}

AsyncWebSocket* Websocket::init(){
    Websocket::wsServer = new AsyncWebSocket("/ws");
    Websocket::wsServer->onEvent(Websocket::handleEvent);

    Websocket::packetPool.push_back(new ControllUpdatePacket());
    
    return Websocket::wsServer;
}

void Websocket::handleEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len){
    if(type == WS_EVT_CONNECT){
        Websocket::onConnect(server, client);
    }else if(type == WS_EVT_DISCONNECT){
        Websocket::onDisconnect(server, client);
    }else if(type == WS_EVT_DATA){
         AwsFrameInfo *info = (AwsFrameInfo*)arg;
        if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
            data[len] = 0;
            Websocket::onMessage(server, client, data);
        }
    }else if(type == WS_EVT_ERROR){
        Websocket::onError(server, client, data);
    }
}

void Websocket::onConnect(AsyncWebSocket *server, AsyncWebSocketClient *client){
    Serial.printf("WEB -> WebSocket client #%u connected from %s\n", client->id(), client->remoteIP().toString().c_str());
    // its view only - connecting takes no token (until 2026-10-23 the first WebSocket client got it, even from
    // the serial client, and an observing simulator connected first kept the phone's commands out)
    TokenInfoPacket tokenPacket(token.viewFor(client->id()));
    Websocket::send(client, &tokenPacket);
}

void Websocket::onDisconnect(AsyncWebSocket *server, AsyncWebSocketClient *client){
    Serial.printf("WEB -> WebSocket client #%u disconnected\n", client->id());
    Websocket::setTelemetry(client->id(), false);
    Websocket::setSimulator(client->id(), false);
    if(token.release(client->id())){
        Websocket::sendTokenInfoToAll();
    }
}
void Websocket::onError(AsyncWebSocket *server, AsyncWebSocketClient *client, uint8_t *data){}
void Websocket::onMessage(AsyncWebSocket *server, AsyncWebSocketClient *client, uint8_t *data){
    Websocket::handleMessage(client->id(), client->remoteIP().toString().c_str(), (char*)data);
}

void Websocket::handleMessage(uint32_t clientId, const char* who, char* data){
    // the AsyncTCP task (WebSocket) and the web task (serial) share the packets (their parse buffers). Lock order:
    // this mutex, then the library's locks - never taken in onConnect / onDisconnect, which run under the library's
    // client list lock (the token is lock-free for them)
    static SemaphoreHandle_t lock = xSemaphoreCreateMutex();
    xSemaphoreTake(lock, portMAX_DELAY);
    handleMessageLocked(clientId, who, data);
    xSemaphoreGive(lock);
}

void Websocket::handleMessageLocked(uint32_t clientId, const char* who, char* data){
    StaticJsonDocument<JSON_OBJECT_SIZE(40)> doc;
    DeserializationError err = deserializeJson(doc, data);
    if(err){
        Serial.printf("JSON Deserialization error: %s\n", err.c_str());
        return;
    }
    // read-only, anyone may watch (the simulator as an observer) - before the token is granted
    if(doc["type"] == "telemetry"){
        Websocket::setTelemetry(clientId, doc["data"]["on"] | false);
        return;
    }
    // a software reset to test the black box (menu only - no servo is driven); nothing is flushed first
    if(doc["type"] == "testReset"){
        if(Websocket::testResetAllowed){
            Serial.print("WEB -> test reset\n");
            esp_restart();
        }
        Serial.print("WEB -> test reset refused (only in the menu)\n");
        return;
    }
    // "Mark in log": anyone may - it only writes into the black box
    if(doc["type"] == "mark"){
        Blackbox::mark(millis(), doc["data"]["text"] | "");
        return;
    }
    // the simulator says who it is (any connection): over Wi-Fi it gets the simulator's control priority
    if(doc["type"] == "hello"){
        if(clientId != SERIAL_CLIENT && strcmp(doc["data"]["client"] | "", "simulator") == 0){
            Websocket::setSimulator(clientId, true);
        }
        return;
    }
    // the sender becomes the controller (the simulator's "Control robot") unless a client of a higher priority
    // holds it: the other remotes' commands are ignored from now on; it gives the token back with tokenFree,
    // then the next remote to send a command takes it
    if(doc["type"] == "takeControl"){
        if(token.take(clientId, levelOf)){
            Websocket::sendTokenInfoToAll();
            Serial.printf("WEB -> control token taken by %s\n", who);
        }else{
            TokenInfoPacket tokenPacket(token.viewFor(clientId));
            Websocket::sendTo(clientId, &tokenPacket);
            Serial.printf("WEB -> control token refused to %s (%s holds it)\n", who, Websocket::controllerName());
        }
        return;
    }
    if(doc["type"] == "tokenFree"){
        if(token.release(clientId)){
            Websocket::sendTokenInfoToAll();
        }
        return;
    }

    String requestType((const char*)doc["type"]);
    AbstractDataPacket* packet = Websocket::getPacketById(requestType);
    if(packet == nullptr){
        Serial.printf("No parser found for request type: %s\n", requestType.c_str());
        return;
    }
    // a command: takes the token if nobody holds it, ignored if another client does
    if(!token.isOwner(clientId)){
        if(!token.takeIfFree(clientId)){
            return;
        }
        Websocket::sendTokenInfoToAll();
        Serial.printf("WEB -> control token granted to %s\n", who);
    }
    if(doc.containsKey("data")){
        JsonVariant variant = doc["data"];
        packet->deserialize(variant);
        Websocket::executePacketHandler(requestType, packet);
    }
}
