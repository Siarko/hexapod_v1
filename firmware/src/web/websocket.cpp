#include "websocket.h"
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <util/GString.h>
#include <algorithm>
#include <functional>

#include "dataPacketTypes/TokenInfoPacket.h"
#include "dataPacketTypes/ControllUpdatePacket.h"
#include "dataPacketTypes/AdminRetransmissionPacket.h"
#include "../blackbox/blackbox.h"
#include "serialLink.h"

/** Received packets echoed to the serial port (JSON:...) at most this often, ms */
static const uint32_t SERIAL_LOG_INTERVAL_MS = 500;

std::vector<uint32_t> Websocket::adminClientIds;
AsyncWebSocket* Websocket::wsServer = nullptr;
std::vector<AbstractDataPacket*> Websocket::packetPool;
std::map<String, void(*)(AbstractDataPacket*)> Websocket::packetHandlers;
uint32_t Websocket::telemetryClients[Websocket::MAX_TELEMETRY_CLIENTS] = {};
volatile bool Websocket::testResetAllowed = false;
portMUX_TYPE Websocket::telemetryLock = portMUX_INITIALIZER_UNLOCKED;

/* TELEMETRY (client ids are never 0 - AsyncWebSocket counts from 1) */
void Websocket::setTelemetry(uint32_t clientId, bool on){
    portENTER_CRITICAL(&telemetryLock);
    int freeSlot = -1;
    bool found = false;
    for(int i = 0; i < MAX_TELEMETRY_CLIENTS; i++){
        if(telemetryClients[i] == clientId){
            found = true;
            if(!on){
                telemetryClients[i] = 0;
            }
        }else if(telemetryClients[i] == 0 && freeSlot < 0){
            freeSlot = i;
        }
    }
    if(on && !found && freeSlot >= 0){
        telemetryClients[freeSlot] = clientId;
    }
    portEXIT_CRITICAL(&telemetryLock);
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
        // a slow client misses messages instead of filling the memory
        if(client != nullptr && client->canSend() && client->text(text, length)){
            sent++;
        }
    }
    return sent;
}

AsyncWebSocket* Websocket::getServer(){
    return Websocket::wsServer;
}

/* CLIENT TYPES (ADMIN/NORMAL) */
void Websocket::setClientType(uint32_t clientId, bool type){
    auto iterator = std::find(Websocket::adminClientIds.begin(), Websocket::adminClientIds.end(), clientId);
    if(iterator != Websocket::adminClientIds.end()){
        if(!type){
            Websocket::adminClientIds.erase(iterator);
        }
    }else{
        Websocket::adminClientIds.push_back(clientId);
    }
    
}
bool Websocket::getClientType(uint32_t clientId){
    return std::find(Websocket::adminClientIds.begin(), Websocket::adminClientIds.end(), clientId) != Websocket::adminClientIds.end();
}
void Websocket::freeClient(uint32_t clientId){
    Websocket::setClientType(clientId, false);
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
void Websocket::sendTokenInfoToAll(){
    TokenInfoPacket* tokenPacket = (TokenInfoPacket*)Websocket::getPacketById(TokenInfoPacket::ID);
    for(AsyncWebSocketClient& client : Websocket::getServer()->getClients()){
        if(client.status() == WS_CONNECTED){
            tokenPacket->setRequestingClient(client.id());
            Websocket::send(&client, tokenPacket);
        }
    }
    if(SerialLink::isActive()){
        tokenPacket->setRequestingClient(SERIAL_CLIENT);
        Websocket::sendTo(SERIAL_CLIENT, tokenPacket);
    }
}
void Websocket::passPacketToAdmin(AbstractDataPacket* dataPacket){
    AdminRetransmissionPacket* retransmissionPacket = (AdminRetransmissionPacket*)Websocket::getPacketById(AdminRetransmissionPacket::ID);
    retransmissionPacket->encapsulate(dataPacket);
    for(uint32_t adminclientId: Websocket::adminClientIds){
        AsyncWebSocketClient* client = Websocket::getServer()->client(adminclientId);
        if(client != nullptr){
            Websocket::send(client, retransmissionPacket);
        }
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

    Websocket::packetPool.push_back(new TokenInfoPacket());
    Websocket::packetPool.push_back(new ControllUpdatePacket());
    Websocket::packetPool.push_back(new AdminRetransmissionPacket());
    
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
    TokenInfoPacket* tokenPacket = (TokenInfoPacket*)Websocket::getPacketById(TokenInfoPacket::ID);
    tokenPacket->setRequestingClient(client->id());
    if(server->count() == 1){
        tokenPacket->setToken(client->id());
    }
    Websocket::send(client, tokenPacket);
}

void Websocket::onDisconnect(AsyncWebSocket *server, AsyncWebSocketClient *client){
    Serial.printf("WEB -> WebSocket client #%u disconnected\n", client->id());
    Websocket::freeClient(client->id());
    Websocket::setTelemetry(client->id(), false);
    TokenInfoPacket* tokenPacket = (TokenInfoPacket*)Websocket::getPacketById(TokenInfoPacket::ID);
    tokenPacket->setRequestingClient(client->id());
    if(tokenPacket->isAuthorized()){
        tokenPacket->freeToken();
        Websocket::send(tokenPacket);
    }
}
void Websocket::onError(AsyncWebSocket *server, AsyncWebSocketClient *client, uint8_t *data){}
void Websocket::onMessage(AsyncWebSocket *server, AsyncWebSocketClient *client, uint8_t *data){
    Websocket::handleMessage(client->id(), client->remoteIP().toString().c_str(), (char*)data);
}

void Websocket::handleMessage(uint32_t clientId, const char* who, char* data){
    // the AsyncTCP task (WebSocket) and the web task (serial) share the packets and the token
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
            Serial.println("WEB -> test reset");
            esp_restart();
        }
        Serial.println("WEB -> test reset refused (only in the menu)");
        return;
    }
    // "Mark in log": anyone may - it only writes into the black box
    if(doc["type"] == "mark"){
        Blackbox::mark(millis(), doc["data"]["text"] | "");
        return;
    }
    TokenInfoPacket* tokenPacket = (TokenInfoPacket*)Websocket::getPacketById(TokenInfoPacket::ID);
    // the sender becomes the controller (the simulator's "Control robot"): the other remotes' commands are
    // ignored from now on; it gives the token back with tokenFree, then the next remote to send takes it
    if(doc["type"] == "takeControl"){
        tokenPacket->setToken(clientId);
        Websocket::sendTokenInfoToAll();
        Serial.printf("WEB -> control token taken by %s\n", who);
        return;
    }
    tokenPacket->setRequestingClient(clientId);
    bool isAdmin = Websocket::getClientType(clientId);
    //no one is authorized - grant perms to first user that sends packets 
    if(tokenPacket->isFree()){
        tokenPacket->setToken(clientId+1);
        Websocket::send(tokenPacket);
        tokenPacket->setToken(clientId);
        Websocket::sendTo(clientId, tokenPacket);
        Serial.printf("Usage token granted to %s\n", who);
    }


    //self authorization - for admin
    if(doc["type"] == "setSelfAdmin"){
        Websocket::setClientType(clientId, true);
        return;
    }
    //client is authorized and is dumping token
    if((tokenPacket->isAuthorized() || isAdmin) && doc["type"] == "tokenFree"){
        tokenPacket->freeToken();
        Websocket::send(tokenPacket);
        return;
    }
    //client not authorized and not admin - ignore packet
    if(!tokenPacket->isAuthorized() && !Websocket::getClientType(clientId)){
        return;
    }

    String requestType((const char*)doc["type"]);
    AbstractDataPacket* packet = Websocket::getPacketById(requestType);
    if(packet != nullptr){
        if(doc.containsKey("data")){
            JsonVariant variant = doc["data"];
            packet->deserialize(variant);
            Websocket::executePacketHandler(requestType, packet);
            //if not admin packet then retransmit to admins
            if(!Websocket::getClientType(clientId)){
                Websocket::passPacketToAdmin(packet);
            }
            // for a computer on the serial port; at most a few per second - a line takes ~9 ms at 115200 Bd
            // and the remote sends 20 packets/s
            static uint32_t lastLogMs = 0;
            if(Serial && !SerialLink::isActive() && millis() - lastLogMs >= SERIAL_LOG_INTERVAL_MS){
                lastLogMs = millis();
                AdminRetransmissionPacket* retransmissionPacket = (AdminRetransmissionPacket*)Websocket::getPacketById(AdminRetransmissionPacket::ID);
                retransmissionPacket->encapsulate(packet);
                Serial.printf("JSON:%s\n", retransmissionPacket->createJson().c_str());
            }
            
        }
    }else{
        Serial.printf("No parser found for request type: %s\n", requestType.c_str());
    }

}
